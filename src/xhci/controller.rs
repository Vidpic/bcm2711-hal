//! The controller: bring-up, ports, interrupts, event and command handling.

use super::context::Speed;
use super::device::PortStatus;
use super::error::Error;
use super::mem::{MEM, MEM_TAKEN, Mem, dma_addr};
use super::regs::*;
use super::ring::{EventRing, Ring};
use super::trb::{Trb, cc, trb_type};
use super::{EVENT_TRBS, MAX_SCRATCHPADS, MAX_SLOTS, NUM_RINGS, RING_TRBS};
use crate::arch;
use crate::arch_timer::{self, Duration};
use crate::pcie::{self, Device as PciDevice, Pcie};
use core::sync::atomic::Ordering;

#[derive(Clone, Copy, Debug)]
pub(super) struct SlotState {
    pub(super) in_use: bool,
    /// Ring index per DCI (`u8::MAX` = none).
    pub(super) rings: [u8; 32],
}

pub(super) const NO_RING: u8 = u8::MAX;

impl SlotState {
    const EMPTY: Self = Self {
        in_use: false,
        rings: [NO_RING; 32],
    };
}

/// The transfer in flight.
#[derive(Clone, Copy, Debug)]
pub(super) struct Pending {
    pub(super) slot: u8,
    pub(super) dci: u8,
    pub(super) first: u64,
    pub(super) last: u64,
    pub(super) data_trb: u64,
    pub(super) len: u32,
    pub(super) actual: Option<u32>,
    pub(super) done: Option<u8>,
}

/// A command awaiting completion.
#[derive(Clone, Copy, Debug)]
struct PendingCommand {
    trb: u64,
    result: Option<(u8, u8)>,
}

/// The xHCI controller.
pub struct Xhci {
    cap: usize,
    op: usize,
    rt: usize,
    db: usize,
    version: u16,
    pub(super) max_ports: u8,
    pub(super) max_slots: u8,
    ctx_words: usize,
    pub(super) mem: *mut Mem,
    cmd: Ring,
    event: EventRing,
    pub(super) rings: [Ring; NUM_RINGS],
    ring_used: [bool; NUM_RINGS],
    pub(super) slots: [SlotState; MAX_SLOTS + 1],
    pub(super) pending: Option<Pending>,
    command: Option<PendingCommand>,
    port_changes: u64,
}

impl core::fmt::Debug for Xhci {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Xhci")
            .field("base", &(self.cap as *const u8))
            .field("version", &self.version)
            .field("ports", &self.max_ports)
            .field("slots", &self.max_slots)
            .finish_non_exhaustive()
    }
}

const CMD_TIMEOUT: Duration = Duration::millis(2000);
pub(super) const CONTROL_TIMEOUT: Duration = Duration::millis(1000);

impl Xhci {
    /// Takes over the xHCI function `dev` found by [`Pcie::enumerate`]:
    /// checks its class, enables memory decoding and bus mastering and
    /// calls [`Self::new`] on BAR 0.
    ///
    /// A VL805 at 01:00.0 (the on-board controller of the Pi 4B and Pi 400,
    /// or a VL805 card in a CM4 carrier) first gets its firmware through
    /// [`Pcie::vl805_init`], which does nothing when the controller already
    /// reports a firmware revision. The same call works on every board.
    pub fn from_pcie(pcie: &Pcie, dev: &PciDevice) -> Result<Self, Error> {
        if dev.class != pcie::PCI_CLASS_SERIAL_USB_XHCI {
            return Err(Error::NotXhci);
        }
        if dev.is_vl805() && dev.bdf == pcie::Bdf::new(1, 0, 0) {
            pcie.vl805_init(dev).map_err(Error::Vl805)?;
        }
        let bar = dev.bars[0]
            .filter(|b| !b.io && b.cpu_address != 0)
            .ok_or(Error::NotXhci)?;
        let cmd = pcie
            .read_config16(dev.bdf, 0x04)
            .map_err(|_| Error::NotXhci)?;
        pcie.write_config16(dev.bdf, 0x04, cmd | 0b110)
            .map_err(|_| Error::NotXhci)?;
        // SAFETY: BAR 0 of an xHCI function, assigned by the enumeration
        // and mapped as device memory by `Pcie::new`.
        unsafe { Self::new(bar.cpu_address as usize) }
    }

    /// Resets and starts the controller whose registers are at `base`:
    /// halt, HCRST, device context array, scratchpads, command ring, event
    /// ring on interrupter 0 (interrupts off), run, port power on.
    ///
    /// # Safety
    /// `base` must be the mapped BAR 0 of an xHCI controller that nothing
    /// else drives, with bus mastering enabled.
    pub unsafe fn new(base: usize) -> Result<Self, Error> {
        if MEM_TAKEN.swap(true, Ordering::AcqRel) {
            return Err(Error::InUse);
        }
        let r = unsafe { Self::init(base) };
        if r.is_err() {
            MEM_TAKEN.store(false, Ordering::Release);
        }
        r
    }

    unsafe fn init(base: usize) -> Result<Self, Error> {
        let caplen = (rd32(base + CAPLENGTH) & 0xFF) as usize;
        let version = (rd32(base + CAPLENGTH) >> 16) as u16;
        let hcs1 = rd32(base + HCSPARAMS1);
        let hcs2 = rd32(base + HCSPARAMS2);
        let hcc1 = rd32(base + HCCPARAMS1);
        let op = base + caplen;
        let rt = base + (rd32(base + RTSOFF) & !0x1F) as usize;
        let db = base + (rd32(base + DBOFF) & !0x3) as usize;
        let max_slots = ((hcs1 & 0xFF) as usize).min(MAX_SLOTS) as u8;
        let max_ports = (hcs1 >> 24) as u8;
        let scratch = (((hcs2 >> 21) & 0x1F) << 5 | (hcs2 >> 27)) as u16;
        let ctx_words = if hcc1 & HCC_CSZ != 0 { 16 } else { 8 };

        if scratch as usize > MAX_SCRATCHPADS {
            return Err(Error::TooManyScratchpads(scratch));
        }
        if !wait_until(Duration::millis(1000), || rd32(op + USBSTS) & STS_CNR == 0) {
            return Err(Error::ControllerTimeout);
        }
        // Halt, then reset.
        wr32(op + USBCMD, rd32(op + USBCMD) & !CMD_RS);
        if !wait_until(Duration::millis(100), || rd32(op + USBSTS) & STS_HCH != 0) {
            return Err(Error::ControllerTimeout);
        }
        wr32(op + USBCMD, CMD_HCRST);
        // Some controllers need a moment before HCRST may be read back.
        arch_timer::wait(Duration::millis(1));
        if !wait_until(Duration::millis(1000), || {
            rd32(op + USBCMD) & CMD_HCRST == 0 && rd32(op + USBSTS) & STS_CNR == 0
        }) {
            return Err(Error::ControllerTimeout);
        }
        if rd32(op + PAGESIZE) & 1 == 0 {
            return Err(Error::PageSize);
        }

        let mem = (&raw mut MEM).cast::<Mem>();
        // SAFETY: MEM_TAKEN gives this instance exclusive use; zeroing makes
        // every field valid (all plain integers).
        unsafe { core::ptr::write_bytes(mem.cast::<u8>(), 0, size_of::<Mem>()) };
        let end = mem as usize + size_of::<Mem>();
        if pcie::dma_address(end as u64).is_none() {
            return Err(Error::DmaAddress);
        }

        let mut x = Self {
            cap: base,
            op,
            rt,
            db,
            version,
            max_ports,
            max_slots,
            ctx_words,
            mem,
            cmd: Ring::empty(),
            event: EventRing {
                base: core::ptr::null_mut(),
                len: EVENT_TRBS,
                idx: 0,
                cycle: true,
            },
            rings: [const { Ring::empty() }; NUM_RINGS],
            ring_used: [false; NUM_RINGS],
            slots: [SlotState::EMPTY; MAX_SLOTS + 1],
            pending: None,
            command: None,
            port_changes: 0,
        };

        unsafe {
            let m = &mut *mem;
            // Scratchpads: array of page pointers in DCBAA[0].
            if scratch > 0 {
                for i in 0..scratch as usize {
                    m.scratch_array.0[i] = dma_addr(m.scratch_pages[i].0.as_ptr());
                }
                m.dcbaa.0[0] = dma_addr(m.scratch_array.0.as_ptr());
            }
            x.cmd.init(m.cmd.0.as_mut_ptr(), RING_TRBS);
            x.event.base = m.event.as_mut_ptr().cast::<Trb>();
            m.erst.0[0] = dma_addr(x.event.base);
            m.erst.0[1] = EVENT_TRBS as u64;
            for (i, r) in m.rings.iter_mut().enumerate() {
                x.rings[i].base = r.0.as_mut_ptr();
            }
        }
        arch::dsb();

        wr32(op + CONFIG, (rd32(op + CONFIG) & !0xFF) | max_slots as u32);
        wr64(op + DCBAAP, dma_addr(unsafe { (*mem).dcbaa.0.as_ptr() }));
        wr64(op + CRCR, x.cmd.enqueue_pointer());
        wr32(rt + ERSTSZ, 1);
        wr64(rt + ERDP, x.event.dequeue_pointer());
        wr64(rt + ERSTBA, dma_addr(unsafe { (*mem).erst.0.as_ptr() }));
        // 4000 x 250 ns = 1 ms moderation once interrupts are enabled.
        wr32(rt + IMOD, 4000);
        wr32(rt + IMAN, IMAN_IP);

        wr32(op + USBCMD, CMD_RS);
        if !wait_until(Duration::millis(100), || rd32(op + USBSTS) & STS_HCH == 0) {
            return Err(Error::ControllerTimeout);
        }

        if hcc1 & HCC_PPC != 0 {
            for p in 1..=max_ports {
                let a = x.portsc(p);
                let v = rd32(a);
                if v & PORT_PP == 0 {
                    wr32(a, (v & PORT_NEUTRAL) | PORT_PP);
                }
            }
            arch_timer::wait(Duration::millis(20));
        }
        x.check_health()?;
        Ok(x)
    }

    /// Interface version (HCIVERSION, e.g. 0x0100).
    pub fn version(&self) -> u16 {
        self.version
    }

    /// Number of root ports (USB 2 and USB 3 ports are numbered
    /// separately, even when they share a connector).
    pub fn num_ports(&self) -> u8 {
        self.max_ports
    }

    /// Device slots in use by this driver (≤ [`MAX_SLOTS`]).
    pub fn num_slots(&self) -> u8 {
        self.max_slots
    }

    fn portsc(&self, port: u8) -> usize {
        self.op + PORTSC_BASE + 0x10 * (port as usize - 1)
    }

    fn check_port(&self, port: u8) -> Result<(), Error> {
        if port == 0 || port > self.max_ports {
            Err(Error::InvalidPort)
        } else {
            Ok(())
        }
    }

    pub(super) fn check_health(&self) -> Result<(), Error> {
        if rd32(self.op + USBSTS) & (STS_HSE | STS_HCE) != 0 {
            Err(Error::HostError)
        } else {
            Ok(())
        }
    }

    /// Status of root port `port` (1-based).
    pub fn port_status(&self, port: u8) -> Result<PortStatus, Error> {
        self.check_port(port)?;
        Ok(PortStatus {
            raw: rd32(self.portsc(port)),
        })
    }

    /// Ports whose status changed since the last call (bit n = port n),
    /// from Port Status Change events seen by [`Self::poll`].
    pub fn take_port_changes(&mut self) -> u64 {
        self.poll();
        core::mem::take(&mut self.port_changes)
    }

    /// Resets root port `port` if it is not enabled yet (USB 2 ports; a
    /// USB 3 port enables itself when its link trains), waits for the
    /// reset recovery time and returns the device's speed.
    pub fn reset_port(&mut self, port: u8) -> Result<Speed, Error> {
        self.check_port(port)?;
        let a = self.portsc(port);
        let v = rd32(a);
        if v & PORT_CCS == 0 {
            return Err(Error::NoDevice);
        }
        if v & PORT_PED == 0 {
            wr32(a, (v & PORT_NEUTRAL) | PORT_PR);
            let ok = wait_until(Duration::millis(500), || {
                let s = rd32(a);
                s & PORT_PR == 0 && s & PORT_PED != 0
            });
            if !ok {
                return Err(Error::PortNotEnabled);
            }
        }
        // Acknowledge whatever the reset changed.
        let v = rd32(a);
        wr32(a, (v & PORT_NEUTRAL) | (v & PORT_CHANGES));
        arch_timer::wait(Duration::millis(10)); // TRSTRCY
        PortStatus { raw: rd32(a) }
            .speed()
            .ok_or(Error::PortNotEnabled)
    }

    /// Turns interrupter 0 on or off (USBCMD.INTE, IMAN.IE). The
    /// controller then raises its PCIe interrupt (INTx, or MSI/MSI-X if
    /// configured) for every event, at most once per millisecond.
    pub fn enable_interrupts(&mut self, on: bool) {
        wr32(self.rt + IMAN, if on { IMAN_IE | IMAN_IP } else { IMAN_IP });
        let cmd = rd32(self.op + USBCMD);
        wr32(
            self.op + USBCMD,
            if on { cmd | CMD_INTE } else { cmd & !CMD_INTE },
        );
    }

    /// Acknowledges the controller's interrupt (USBSTS.EINT and IMAN.IP),
    /// for an INTx/MSI handler. Returns whether it was pending. Call
    /// [`Self::poll`] afterwards to handle the events.
    pub fn ack_interrupt(&mut self) -> bool {
        let sts = rd32(self.op + USBSTS);
        let iman = rd32(self.rt + IMAN);
        wr32(self.op + USBSTS, sts & (STS_EINT | STS_PCD));
        wr32(self.rt + IMAN, (iman & IMAN_IE) | IMAN_IP);
        sts & STS_EINT != 0 || iman & IMAN_IP != 0
    }

    /// Handles all events on the event ring: completes the pending command
    /// and transfer, records port changes (and clears the port's change
    /// bits so the next change raises an event again).
    pub fn poll(&mut self) {
        let mut any = false;
        while let Some(ev) = self.event.peek() {
            self.handle_event(ev);
            self.event.advance();
            any = true;
        }
        if any {
            // Re-arm the interrupter: with MSI a new message is only sent
            // once IMAN.IP has been cleared.
            self.ack_interrupt();
            wr32(
                self.rt + ERDP,
                self.event.dequeue_pointer() as u32 | ERDP_EHB,
            );
            wr32(
                self.rt + ERDP + 4,
                (self.event.dequeue_pointer() >> 32) as u32,
            );
        }
    }

    fn handle_event(&mut self, ev: Trb) {
        match ev.kind() {
            trb_type::COMMAND_COMPLETION => {
                if let Some(c) = self.command.as_mut()
                    && c.trb == ev.param
                {
                    c.result = Some((ev.completion_code(), ev.slot()));
                }
            }
            trb_type::TRANSFER_EVENT => {
                let Some(p) = self.pending.as_mut() else {
                    return;
                };
                if p.slot != ev.slot() || p.dci != ev.endpoint() {
                    return;
                }
                if ev.param < p.first || ev.param > p.last {
                    return; // late event of an abandoned TD
                }
                let code = ev.completion_code();
                let residual = ev.status & 0xFF_FFFF;
                if ev.param == p.data_trb && (code == cc::SUCCESS || code == cc::SHORT_PACKET) {
                    p.actual = Some(p.len.saturating_sub(residual));
                }
                if ev.param == p.last || !(code == cc::SUCCESS || code == cc::SHORT_PACKET) {
                    p.done = Some(code);
                }
            }
            trb_type::PORT_STATUS_CHANGE => {
                let port = (ev.param >> 24) as u8;
                if port >= 1 && port <= self.max_ports {
                    if port <= 64 {
                        self.port_changes |= 1 << (port - 1);
                    }
                    let a = self.portsc(port);
                    let v = rd32(a);
                    wr32(a, (v & PORT_NEUTRAL) | (v & PORT_CHANGES));
                }
            }
            _ => {}
        }
    }

    pub(super) fn ring_doorbell(&self, slot: u8, target: u8) {
        arch::dsb();
        wr32(self.db + 4 * slot as usize, target as u32);
    }

    /// Runs a command and waits for its completion: (code, slot id).
    pub(super) fn command(&mut self, trb: Trb) -> Result<(u8, u8), Error> {
        self.check_health()?;
        self.cmd.reserve(1, trb_type::NOOP_COMMAND);
        let addr = self.cmd.push(trb);
        self.command = Some(PendingCommand {
            trb: addr,
            result: None,
        });
        self.ring_doorbell(0, 0);
        let start = arch_timer::now();
        loop {
            self.poll();
            if let Some(r) = self.command.and_then(|c| c.result) {
                self.command = None;
                return Ok(r);
            }
            if arch_timer::now() - start > CMD_TIMEOUT {
                self.command = None;
                return Err(Error::CommandTimeout);
            }
        }
    }

    pub(super) fn command_ok(&mut self, trb: Trb) -> Result<u8, Error> {
        match self.command(trb)? {
            (cc::SUCCESS, slot) => Ok(slot),
            (code, _) => Err(Error::Command(code)),
        }
    }

    // --- Memory helpers ---------------------------------------------------

    fn input_ctx(&mut self) -> *mut u32 {
        unsafe { (*self.mem).input.0.as_mut_ptr() }
    }

    pub(super) fn device_ctx(&mut self, slot: u8) -> *mut u32 {
        unsafe { (*self.mem).dev_ctx[slot as usize - 1].0.as_mut_ptr() }
    }

    pub(super) fn bounce(&mut self) -> *mut u8 {
        unsafe { (*self.mem).bounce.as_mut_ptr() }
    }

    /// Clears the input context and sets its add flags.
    pub(super) fn input_reset(&mut self, add: u32) {
        let p = self.input_ctx();
        for i in 0..33 * 16 {
            unsafe { p.add(i).write_volatile(0) };
        }
        unsafe { p.add(1).write_volatile(add) };
    }

    /// Writes `words` at the start of input context entry `index` (1 =
    /// slot, 1 + dci = endpoint).
    pub(super) fn input_write(&mut self, index: usize, words: &[u32]) {
        let p = unsafe { self.input_ctx().add(index * self.ctx_words) };
        for (i, w) in words.iter().enumerate() {
            unsafe { p.add(i).write_volatile(*w) };
        }
    }

    pub(super) fn input_pointer(&mut self) -> u64 {
        dma_addr(self.input_ctx())
    }

    /// Reads dword `i` of the slot context in the output device context.
    pub(super) fn device_slot_word(&mut self, slot: u8, i: usize) -> u32 {
        unsafe { self.device_ctx(slot).add(i).read_volatile() }
    }

    pub(super) fn alloc_ring(&mut self) -> Result<u8, Error> {
        let i = self
            .ring_used
            .iter()
            .position(|u| !u)
            .ok_or(Error::NoRings)?;
        self.ring_used[i] = true;
        let base = self.rings[i].base;
        // SAFETY: ring i's segment, now owned by the caller.
        unsafe { self.rings[i].init(base, RING_TRBS) };
        Ok(i as u8)
    }

    pub(super) fn free_slot_state(&mut self, slot: u8) {
        let s = &mut self.slots[slot as usize];
        for r in s.rings.iter_mut() {
            if *r != NO_RING {
                self.ring_used[*r as usize] = false;
                *r = NO_RING;
            }
        }
        s.in_use = false;
        unsafe { (*self.mem).dcbaa.0[slot as usize] = 0 };
    }

    /// Stops the controller (clears Run/Stop, waits for halt) and releases
    /// the memory block for a new [`Xhci`].
    pub fn halt(self) {
        let cmd = rd32(self.op + USBCMD);
        wr32(self.op + USBCMD, cmd & !(CMD_RS | CMD_INTE));
        wait_until(Duration::millis(100), || {
            rd32(self.op + USBSTS) & STS_HCH != 0
        });
        MEM_TAKEN.store(false, Ordering::Release);
    }
}
