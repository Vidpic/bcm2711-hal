//! [`embassy-usb`](https://docs.rs/embassy-usb) driver for the DWC2
//! controller (`embassy-usb` feature).
//!
//! The register sequences are those of the `usb-device` driver in the
//! parent module (core init, RX FIFO handling, endpoint re-arm on the
//! BCM2711's v2.80a core); this module puts the `embassy-usb-driver`
//! interface on top. The USB stack then runs as an ordinary task, without
//! an idle hook:
//!
//! ```ignore
//! let usb = bcm2711_hal::usb::Usb::new(p.USB).unwrap();
//! let driver = bcm2711_hal::usb::embassy::Driver::new(usb, EP_MEMORY);
//! let mut builder = embassy_usb::Builder::new(driver, config, ..);
//! let class = CdcAcmClass::new(&mut builder, STATE, 64);
//! let mut usb = builder.build();
//! spawner.spawn(usb_task(usb)); // usb.run().await
//! ```
//!
//! # Waking
//!
//! Every future of the driver first services the controller (bus events,
//! RX FIFO, IN completions), so whichever task polls drives it.
//!
//! - **Polled** (default): a future that cannot finish wakes itself again
//!   at once. Works with any executor and no interrupt set-up; keeps the
//!   executor busy.
//! - **Interrupt-driven** ([`enable_interrupts`]): the controller's
//!   interrupt masks the core's global interrupt and wakes all USB
//!   futures; the next one to run services the controller and unmasks it
//!   again. With `embassy::Executor` the core sleeps in between.
//!   OUT data a class has not read yet stays in the RX FIFO, and the RX
//!   interrupt stays masked until the class reads it.
//!
//! # Limits
//!
//! Full speed, [`ENDPOINT_COUNT`] endpoints (EP0 included), one packet per
//! transfer, no isochronous endpoints, no remote wake-up.

use super::fifo::{BufferState, FifoAllocator, OutBuffer, alloc_number, discard_fifo_words};
use super::hw::{apply_fifo_layout, configure_in_raw, configure_out_raw, core_init, deactivate};
use super::{ENDPOINT_COUNT, Usb, reg, regs, spin_until};
use crate::asynch::{WakerSlot, wait_irq_or_poll};
use crate::pac::Mmio;
use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, Ordering};
use critical_section::{CriticalSection, Mutex};
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointError, EndpointInfo, EndpointType,
    Event, Unsupported,
};

const EV_RESET: u8 = 1 << 0;
const EV_SUSPEND: u8 = 1 << 1;
const EV_RESUME: u8 = 1 << 2;

#[derive(Clone, Copy)]
struct EpConfig {
    type_bits: u32,
    max_packet_size: u16,
}

struct OutSlot {
    config: EpConfig,
    buffer: OutBuffer,
}

struct Inner {
    memory: *mut u32,
    fifo: FifoAllocator,
    bitmap_in: u8,
    bitmap_out: u8,
    ins: [Option<EpConfig>; ENDPOINT_COUNT],
    outs: [Option<OutSlot>; ENDPOINT_COUNT],
    /// IN endpoints with a packet queued and not yet completed.
    in_busy: u16,
    /// Bus events not yet returned by `Bus::poll`.
    events: u8,
    /// The RX FIFO's head packet waits for a class to read its endpoint.
    rx_blocked: bool,
}

// SAFETY: `memory` and the OUT buffers point into the `'static` endpoint
// memory given to `Driver::new`; all access goes through `STATE`'s
// critical-section mutex.
unsafe impl Send for Inner {}

static STATE: Mutex<RefCell<Option<Inner>>> = Mutex::new(RefCell::new(None));
static IN_WAKERS: [WakerSlot; ENDPOINT_COUNT] = [const { WakerSlot::new() }; ENDPOINT_COUNT];
static OUT_WAKERS: [WakerSlot; ENDPOINT_COUNT] = [const { WakerSlot::new() }; ENDPOINT_COUNT];
static BUS_WAKER: WakerSlot = WakerSlot::new();
static IRQ_ON: AtomicBool = AtomicBool::new(false);

fn irq_on() -> bool {
    IRQ_ON.load(Ordering::Acquire)
}

/// Runs `f` on the driver state inside a critical section, after servicing
/// the controller.
fn with_state<R>(f: impl FnOnce(CriticalSection<'_>, Mmio, &mut Inner) -> R) -> R {
    critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        let inner = state.as_mut().expect("usb::embassy::Driver not created");
        let r = regs();
        service(r, inner);
        f(cs, r, inner)
    })
}

/// Handles bus events, moves OUT packets from the RX FIFO into the endpoint
/// buffers and notes completed IN transfers; in interrupt mode unmasks the
/// interrupt again at the end.
fn service(r: Mmio, s: &mut Inner) {
    let sts = r.read(reg::GINTSTS);

    if sts & reg::GINT_USBRST != 0 {
        r.write(reg::GINTSTS, reg::GINT_USBRST);
        r.write(reg::DAINTMSK, 0);
        for (n, _) in s.ins.iter().enumerate().filter(|(_, e)| e.is_some()) {
            deactivate(r, reg::diepctl(n), reg::diepint(n), n);
        }
        for (n, slot) in s.outs.iter_mut().enumerate() {
            if let Some(slot) = slot {
                deactivate(r, reg::doepctl(n), reg::doepint(n), n);
                slot.buffer.state = BufferState::Empty;
            }
        }
        r.set_bits(reg::GRSTCTL, reg::GRSTCTL_RXFFLSH);
        spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_RXFFLSH == 0);
        s.in_busy = 0;
        s.rx_blocked = false;
    }

    if sts & reg::GINT_ENUMDONE != 0 {
        r.write(reg::GINTSTS, reg::GINT_ENUMDONE);
        r.modify(
            reg::GUSBCFG,
            reg::GUSBCFG_TRDT_MASK,
            super::TRDT_UTMI_8BIT << reg::GUSBCFG_TRDT_SHIFT,
        );
        // FIFOs and EP0; the class endpoints follow when the host
        // configures the device (`endpoint_set_enabled`).
        apply_fifo_layout(r, s.fifo.layout());
        if let Some(ep) = s.ins[0] {
            configure_in_raw(r, 0, ep.type_bits, ep.max_packet_size);
        }
        if let Some(slot) = &s.outs[0] {
            configure_out_raw(r, 0, slot.config.type_bits, slot.config.max_packet_size);
        }
        r.write(reg::DAINTMSK, 1 | 1 << 16);
        r.clear_bits(reg::DCFG, reg::DCFG_DEVADDR_MASK);
        s.in_busy = 0;
        s.events |= EV_RESET;
    }
    if sts & reg::GINT_WKUPINT != 0 {
        r.write(reg::GINTSTS, reg::GINT_WKUPINT);
        s.events |= EV_RESUME;
    }
    if sts & reg::GINT_USBSUSP != 0 {
        r.write(reg::GINTSTS, reg::GINT_USBSUSP);
        s.events |= EV_SUSPEND;
    }
    if s.events != 0 {
        BUS_WAKER.wake();
    }

    s.rx_blocked = false;
    for _ in 0..2 * ENDPOINT_COUNT + 2 {
        if r.read(reg::GINTSTS) & reg::GINT_RXFLVL == 0 {
            break;
        }
        if !handle_rx(r, s) {
            s.rx_blocked = true;
            break;
        }
    }

    let mut busy = s.in_busy;
    while busy != 0 {
        let n = busy.trailing_zeros() as usize;
        busy &= busy - 1;
        if r.read(reg::diepint(n)) & reg::EPINT_XFERCOMPL != 0 {
            r.write(reg::diepint(n), reg::EPINT_XFERCOMPL);
            s.in_busy &= !(1 << n);
            IN_WAKERS[n].wake();
        }
    }

    if irq_on() {
        let rx = if s.rx_blocked { 0 } else { reg::GINT_RXFLVL };
        r.modify(reg::GINTMSK, reg::GINT_RXFLVL, rx);
        r.set_bits(reg::GAHBCFG, reg::GAHBCFG_GINT);
    }
}

/// Handles the RX FIFO's head entry. Returns false if it has to stay
/// there because its endpoint's buffer is still full.
fn handle_rx(r: Mmio, s: &mut Inner) -> bool {
    let status = r.read(reg::GRXSTSR);
    let n = (status & 0xF) as usize;
    let size = ((status >> 4) & 0x7FF) as u16;
    let pktsts = (status >> 17) & 0xF;
    match pktsts {
        reg::PKTSTS_OUT_DATA | reg::PKTSTS_SETUP_DATA => {
            let setup = pktsts == reg::PKTSTS_SETUP_DATA;
            if setup && r.read(reg::dieptsiz(n)) & reg::EPTSIZ_PKTCNT_MASK != 0 {
                // A SETUP aborts IN data still queued on the control
                // endpoint.
                r.modify(
                    reg::GRSTCTL,
                    reg::GRSTCTL_TXFNUM_MASK | reg::GRSTCTL_TXFFLSH,
                    ((n as u32) << reg::GRSTCTL_TXFNUM_SHIFT) | reg::GRSTCTL_TXFFLSH,
                );
                spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_TXFFLSH == 0);
                s.in_busy &= !(1 << n);
            }
            match s.outs.get_mut(n).and_then(Option::as_mut) {
                Some(slot) => {
                    // A new SETUP replaces unread control data.
                    if setup && slot.buffer.state == BufferState::DataOut {
                        slot.buffer.state = BufferState::Empty;
                    }
                    if slot.buffer.state != BufferState::Empty {
                        return false;
                    }
                    let _ = r.read(reg::GRXSTSP);
                    slot.buffer.fill_from_fifo(r, size, setup);
                    OUT_WAKERS[n].wake();
                }
                None => {
                    let _ = r.read(reg::GRXSTSP);
                    discard_fifo_words(r, (size as usize).div_ceil(4));
                }
            }
        }
        reg::PKTSTS_OUT_DONE | reg::PKTSTS_SETUP_DONE => {
            let _ = r.read(reg::GRXSTSP);
            // v2.8x cores clear EPENA after a transfer: re-arm.
            r.set_bits(reg::doepctl(n), reg::EPCTL_CNAK | reg::EPCTL_EPENA);
        }
        _ => {
            let _ = r.read(reg::GRXSTSP);
        }
    }
    true
}

/// Switches the driver's futures to interrupt-driven waking (see the
/// module docs): registers [`on_interrupt`] for the controller's
/// interrupt and enables it in the GIC. Call `interrupt::init()` first and
/// unmask IRQs on the core that runs the USB tasks.
pub fn enable_interrupts() {
    crate::interrupt::register(super::INTERRUPT, on_interrupt);
    IRQ_ON.store(true, Ordering::Release);
    super::enable_interrupt();
    wake_all();
}

/// Back to polled waking; disables the controller's interrupt.
pub fn disable_interrupts() {
    IRQ_ON.store(false, Ordering::Release);
    super::disable_interrupt();
    crate::interrupt::unregister(super::INTERRUPT);
    wake_all();
}

/// The controller's interrupt handler: masks the core's global interrupt
/// (the cause stays pending, the line is level-triggered) and wakes every
/// USB future; the first to run services the controller and unmasks it.
pub fn on_interrupt() {
    critical_section::with(|_| regs().clear_bits(reg::GAHBCFG, reg::GAHBCFG_GINT));
    wake_all();
}

fn wake_all() {
    BUS_WAKER.wake();
    for w in IN_WAKERS.iter().chain(OUT_WAKERS.iter()) {
        w.wake();
    }
}

/// The `embassy-usb` driver. Create it, allocate the endpoints through
/// `embassy_usb::Builder`, and run the device.
pub struct Driver {
    _usb: Usb,
}

impl Driver {
    /// Takes the powered controller. `ep_memory` holds the OUT endpoint
    /// buffers (one max-size packet each); 1024 words are plenty.
    pub fn new(usb: Usb, ep_memory: &'static mut [u32]) -> Self {
        let inner = Inner {
            memory: ep_memory.as_mut_ptr(),
            fifo: FifoAllocator::new(ep_memory.len()),
            bitmap_in: 0,
            bitmap_out: 0,
            ins: [None; ENDPOINT_COUNT],
            outs: [const { None }; ENDPOINT_COUNT],
            in_busy: 0,
            events: 0,
            rx_blocked: false,
        };
        critical_section::with(|cs| STATE.borrow_ref_mut(cs).replace(inner));
        Self { _usb: usb }
    }

    fn alloc(
        &mut self,
        dir: Direction,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<EndpointInfo, EndpointAllocError> {
        if ep_type == EndpointType::Isochronous {
            return Err(EndpointAllocError);
        }
        let config = EpConfig {
            type_bits: ep_type as u8 as u32,
            max_packet_size,
        };
        critical_section::with(|cs| {
            let mut state = STATE.borrow_ref_mut(cs);
            let s = state.as_mut().ok_or(EndpointAllocError)?;
            let number = ep_addr.map(|a| a.index());
            let index = match dir {
                Direction::In => {
                    let mut bitmap = s.bitmap_in;
                    let index =
                        alloc_number(&mut bitmap, number).map_err(|_| EndpointAllocError)?;
                    s.fifo
                        .alloc_tx(index, max_packet_size)
                        .map_err(|_| EndpointAllocError)?;
                    s.bitmap_in = bitmap;
                    s.ins[index] = Some(config);
                    index
                }
                Direction::Out => {
                    let mut bitmap = s.bitmap_out;
                    let index =
                        alloc_number(&mut bitmap, number).map_err(|_| EndpointAllocError)?;
                    let (offset, words) = s
                        .fifo
                        .alloc_rx(max_packet_size)
                        .map_err(|_| EndpointAllocError)?;
                    s.bitmap_out = bitmap;
                    s.outs[index] = Some(OutSlot {
                        config,
                        buffer: OutBuffer {
                            // SAFETY: `alloc_rx` keeps the range inside the
                            // endpoint memory.
                            ptr: unsafe { s.memory.add(offset) },
                            words,
                            size: 0,
                            state: BufferState::Empty,
                        },
                    });
                    index
                }
            };
            Ok(EndpointInfo {
                addr: EndpointAddress::from_parts(index, dir),
                ep_type,
                max_packet_size,
                interval_ms,
            })
        })
    }
}

impl<'a> embassy_usb_driver::Driver<'a> for Driver {
    type EndpointOut = EndpointOut;
    type EndpointIn = EndpointIn;
    type ControlPipe = ControlPipe;
    type Bus = Bus;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<EndpointOut, EndpointAllocError> {
        let info = self.alloc(
            Direction::Out,
            ep_type,
            ep_addr,
            max_packet_size,
            interval_ms,
        )?;
        Ok(EndpointOut { info })
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<EndpointIn, EndpointAllocError> {
        let info = self.alloc(
            Direction::In,
            ep_type,
            ep_addr,
            max_packet_size,
            interval_ms,
        )?;
        Ok(EndpointIn { info })
    }

    fn start(mut self, control_max_packet_size: u16) -> (Bus, ControlPipe) {
        let ep0 = Some(EndpointAddress::from_parts(0, Direction::Out));
        let out = self
            .alloc(
                Direction::Out,
                EndpointType::Control,
                ep0,
                control_max_packet_size,
                0,
            )
            .expect("EP0 OUT");
        let ep0 = Some(EndpointAddress::from_parts(0, Direction::In));
        let inp = self
            .alloc(
                Direction::In,
                EndpointType::Control,
                ep0,
                control_max_packet_size,
                0,
            )
            .expect("EP0 IN");
        (
            Bus { powered: false },
            ControlPipe {
                max_packet_size: control_max_packet_size,
                ep_in: EndpointIn { info: inp },
                ep_out: EndpointOut { info: out },
            },
        )
    }
}

/// The bus half of the driver.
pub struct Bus {
    powered: bool,
}

impl embassy_usb_driver::Bus for Bus {
    async fn enable(&mut self) {
        critical_section::with(|_| core_init(regs()));
    }

    async fn disable(&mut self) {
        critical_section::with(|_| {
            let r = regs();
            r.set_bits(reg::DCTL, reg::DCTL_SFTDISCON);
            r.clear_bits(reg::GAHBCFG, reg::GAHBCFG_GINT);
        });
    }

    async fn poll(&mut self) -> Event {
        if !self.powered {
            // No VBUS sensing: report power once, which makes the stack
            // call `enable`.
            self.powered = true;
            return Event::PowerDetected;
        }
        wait_irq_or_poll(
            &BUS_WAKER,
            irq_on,
            || {},
            || {
                with_state(|_, _, s| {
                    let ev = if s.events & EV_RESET != 0 {
                        // A reset supersedes older suspend/resume events.
                        s.events = 0;
                        Event::Reset
                    } else if s.events & EV_RESUME != 0 {
                        s.events &= !EV_RESUME;
                        Event::Resume
                    } else if s.events & EV_SUSPEND != 0 {
                        s.events &= !EV_SUSPEND;
                        Event::Suspend
                    } else {
                        return None;
                    };
                    Some(ev)
                })
            },
        )
        .await
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        let n = ep_addr.index();
        if n == 0 || n >= ENDPOINT_COUNT {
            return;
        }
        with_state(|_, r, s| match ep_addr.direction() {
            Direction::In => {
                let Some(ep) = s.ins[n] else { return };
                if enabled {
                    configure_in_raw(r, n, ep.type_bits, ep.max_packet_size);
                    r.set_bits(reg::DAINTMSK, 1 << n);
                } else {
                    deactivate(r, reg::diepctl(n), reg::diepint(n), n);
                    r.clear_bits(reg::DAINTMSK, 1 << n);
                    s.in_busy &= !(1 << n);
                }
                IN_WAKERS[n].wake();
            }
            Direction::Out => {
                let Some(slot) = s.outs[n].as_mut() else {
                    return;
                };
                if enabled {
                    configure_out_raw(r, n, slot.config.type_bits, slot.config.max_packet_size);
                } else {
                    deactivate(r, reg::doepctl(n), reg::doepint(n), n);
                    slot.buffer.state = BufferState::Empty;
                }
                OUT_WAKERS[n].wake();
            }
        });
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let Some(ctl) = ctl_register(ep_addr) else {
            return;
        };
        let bits = if stalled { reg::EPCTL_STALL } else { 0 };
        critical_section::with(|_| regs().modify(ctl, reg::EPCTL_STALL, bits));
        wake_endpoint(ep_addr);
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        ctl_register(ep_addr).is_none_or(|ctl| regs().read(ctl) & reg::EPCTL_STALL != 0)
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

fn ctl_register(ep_addr: EndpointAddress) -> Option<usize> {
    let n = ep_addr.index();
    (n < ENDPOINT_COUNT).then(|| match ep_addr.direction() {
        Direction::Out => reg::doepctl(n),
        Direction::In => reg::diepctl(n),
    })
}

fn wake_endpoint(ep_addr: EndpointAddress) {
    let n = ep_addr.index().min(ENDPOINT_COUNT - 1);
    match ep_addr.direction() {
        Direction::Out => OUT_WAKERS[n].wake(),
        Direction::In => IN_WAKERS[n].wake(),
    }
}

/// Whether an endpoint half is active (EP0 always is).
fn is_active(r: Mmio, ctl: usize, n: usize) -> bool {
    n == 0 || r.read(ctl) & reg::EPCTL_USBACTEP != 0
}

/// An OUT endpoint.
pub struct EndpointOut {
    info: EndpointInfo,
}

impl embassy_usb_driver::Endpoint for EndpointOut {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let n = self.info.addr.index();
        wait_irq_or_poll(
            &OUT_WAKERS[n],
            irq_on,
            || {},
            || with_state(|_, r, _| is_active(r, reg::doepctl(n), n).then_some(())),
        )
        .await
    }
}

impl embassy_usb_driver::EndpointOut for EndpointOut {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let n = self.info.addr.index();
        wait_irq_or_poll(
            &OUT_WAKERS[n],
            irq_on,
            || {},
            || {
                with_state(|_, r, s| {
                    if !is_active(r, reg::doepctl(n), n) {
                        return Some(Err(EndpointError::Disabled));
                    }
                    let slot = s.outs[n].as_mut()?;
                    match slot.buffer.state {
                        BufferState::Empty => None,
                        // A SETUP arrived instead: the control transfer
                        // this read belongs to is over.
                        BufferState::DataSetup => Some(Err(EndpointError::Disabled)),
                        BufferState::DataOut => Some(match slot.buffer.read_packet(buf) {
                            Ok(len) => Ok(len),
                            Err(_) => {
                                // Drop it, or the endpoint stays jammed.
                                slot.buffer.state = BufferState::Empty;
                                Err(EndpointError::BufferOverflow)
                            }
                        }),
                    }
                })
            },
        )
        .await
    }
}

/// An IN endpoint.
pub struct EndpointIn {
    info: EndpointInfo,
}

impl embassy_usb_driver::Endpoint for EndpointIn {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let n = self.info.addr.index();
        wait_irq_or_poll(
            &IN_WAKERS[n],
            irq_on,
            || {},
            || with_state(|_, r, _| is_active(r, reg::diepctl(n), n).then_some(())),
        )
        .await
    }
}

impl embassy_usb_driver::EndpointIn for EndpointIn {
    /// Queues one packet once the previous one has gone out and the TX
    /// FIFO has room; returns without waiting for the host to fetch it.
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if buf.len() > self.info.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        let n = self.info.addr.index();
        wait_irq_or_poll(
            &IN_WAKERS[n],
            irq_on,
            || {},
            || {
                with_state(|_, r, s| {
                    if !is_active(r, reg::diepctl(n), n) {
                        return Some(Err(EndpointError::Disabled));
                    }
                    if s.in_busy & (1 << n) != 0 {
                        return None;
                    }
                    let words = buf.len().div_ceil(4);
                    if words > (r.read(reg::dtxfsts(n)) & 0xFFFF) as usize {
                        return None;
                    }
                    r.write(
                        reg::dieptsiz(n),
                        (1 << reg::EPTSIZ_MC_SHIFT)
                            | (1 << reg::EPTSIZ_PKTCNT_SHIFT)
                            | buf.len() as u32,
                    );
                    r.set_bits(reg::diepctl(n), reg::EPCTL_CNAK | reg::EPCTL_EPENA);
                    for chunk in buf.chunks(4) {
                        let mut word = [0u8; 4];
                        word[..chunk.len()].copy_from_slice(chunk);
                        r.write(reg::fifo(n), u32::from_ne_bytes(word));
                    }
                    s.in_busy |= 1 << n;
                    Some(Ok(()))
                })
            },
        )
        .await
    }
}

/// The control pipe (EP0).
pub struct ControlPipe {
    max_packet_size: u16,
    ep_in: EndpointIn,
    ep_out: EndpointOut,
}

impl embassy_usb_driver::ControlPipe for ControlPipe {
    fn max_packet_size(&self) -> usize {
        self.max_packet_size as usize
    }

    async fn setup(&mut self) -> [u8; 8] {
        wait_irq_or_poll(
            &OUT_WAKERS[0],
            irq_on,
            || {},
            || {
                with_state(|_, _, s| {
                    let slot = s.outs[0].as_mut()?;
                    if slot.buffer.state != BufferState::DataSetup {
                        return None;
                    }
                    let mut data = [0u8; 8];
                    let words = slot.buffer.words_mut();
                    data[..4].copy_from_slice(&words[0].to_ne_bytes());
                    data[4..].copy_from_slice(&words[1].to_ne_bytes());
                    slot.buffer.state = BufferState::Empty;
                    Some(data)
                })
            },
        )
        .await
    }

    async fn data_out(
        &mut self,
        buf: &mut [u8],
        _first: bool,
        _last: bool,
    ) -> Result<usize, EndpointError> {
        embassy_usb_driver::EndpointOut::read(&mut self.ep_out, buf).await
    }

    async fn data_in(
        &mut self,
        data: &[u8],
        _first: bool,
        last: bool,
    ) -> Result<(), EndpointError> {
        embassy_usb_driver::EndpointIn::write(&mut self.ep_in, data).await?;
        if last {
            // Status stage: the host's zero-length OUT packet.
            embassy_usb_driver::EndpointOut::read(&mut self.ep_out, &mut []).await?;
        }
        Ok(())
    }

    async fn accept(&mut self) {
        let _ = embassy_usb_driver::EndpointIn::write(&mut self.ep_in, &[]).await;
    }

    async fn reject(&mut self) {
        critical_section::with(|_| {
            let r = regs();
            r.set_bits(reg::diepctl(0), reg::EPCTL_STALL);
            r.set_bits(reg::doepctl(0), reg::EPCTL_STALL);
        });
    }

    /// The DWC2 takes the new address before the status stage (as the
    /// `usb-device` driver's `QUIRK_SET_ADDRESS_BEFORE_STATUS`).
    async fn accept_set_address(&mut self, addr: u8) {
        critical_section::with(|_| {
            regs().modify(
                reg::DCFG,
                reg::DCFG_DEVADDR_MASK,
                (addr as u32) << reg::DCFG_DEVADDR_SHIFT,
            )
        });
        self.accept().await;
    }
}
