//! The `usb-device` bus driver ([`UsbBus`]).

use super::fifo::{BufferState, FifoAllocator, OutBuffer, alloc_number, discard_fifo_words};
use super::hw::{apply_fifo_layout, configure_in_raw, configure_out_raw, core_init, deactivate};
use super::{ENDPOINT_COUNT, TRDT_UTMI_8BIT, Usb, reg, regs, spin_until};
use crate::pac::Mmio;
use core::cell::RefCell;
use critical_section::{CriticalSection, Mutex};
use usb_device::bus::{PollResult, UsbBusAllocator};
use usb_device::endpoint::{EndpointAddress, EndpointType};
use usb_device::{Result as UsbResult, UsbDirection, UsbError};

/// EPTYPE field value of an endpoint type (the low bits of bmAttributes).
pub(super) fn ep_type_bits(ep_type: EndpointType) -> u32 {
    (ep_type.to_bm_attributes() & 0b11) as u32
}

/// Static configuration of one endpoint half.
#[derive(Clone, Copy, Debug)]
struct EndpointInfo {
    index: usize,
    ep_type: EndpointType,
    max_packet_size: u16,
}

struct EndpointOut {
    info: EndpointInfo,
    buffer: Mutex<RefCell<OutBuffer>>,
}

/// The `usb-device` bus driver for the BCM2711's DWC2 controller.
pub struct UsbBus {
    usb: Usb,
    memory: *mut u32,
    fifo: FifoAllocator,
    bitmap_in: u8,
    bitmap_out: u8,
    endpoints_in: [Option<EndpointInfo>; ENDPOINT_COUNT],
    endpoints_out: [Option<EndpointOut>; ENDPOINT_COUNT],
}

// SAFETY: `memory` is only used while allocating endpoints (`&mut self`);
// the OUT buffers carved from it are behind critical-section mutexes, and
// every register sequence runs inside a critical section.
unsafe impl Sync for UsbBus {}
unsafe impl Send for UsbBus {}

impl UsbBus {
    /// Creates the bus. `ep_memory` holds the OUT endpoint buffers (one
    /// max-size packet each); 1024 words are plenty.
    pub fn new(usb: Usb, ep_memory: &'static mut [u32]) -> UsbBusAllocator<Self> {
        UsbBusAllocator::new(Self {
            usb,
            memory: ep_memory.as_mut_ptr(),
            fifo: FifoAllocator::new(ep_memory.len()),
            bitmap_in: 0,
            bitmap_out: 0,
            endpoints_in: [None; ENDPOINT_COUNT],
            endpoints_out: [const { None }; ENDPOINT_COUNT],
        })
    }

    /// Returns the controller.
    pub fn free(self) -> Usb {
        self.usb
    }

    /// Soft-disconnects for a few milliseconds, so the host enumerates the
    /// device again.
    pub fn reconnect(&self, delay: &mut impl embedded_hal::delay::DelayNs) {
        let r = regs();
        critical_section::with(|_| r.set_bits(reg::DCTL, reg::DCTL_SFTDISCON));
        delay.delay_ms(3);
        critical_section::with(|_| r.clear_bits(reg::DCTL, reg::DCTL_SFTDISCON));
        delay.delay_ms(3);
    }

    /// Lays out the FIFOs and arms all endpoints (after a bus reset).
    fn configure_all(&self, r: Mmio) {
        apply_fifo_layout(r, self.fifo.layout());

        for ep in self.endpoints_in.iter().flatten() {
            r.set_bits(reg::DAINTMSK, 1 << ep.index);
            configure_in(r, ep);
        }
        for ep in self.endpoints_out.iter().flatten() {
            if ep.info.index == 0 {
                r.set_bits(reg::DAINTMSK, 1 << 16);
            }
            configure_out(r, &ep.info);
        }
    }

    /// Deactivates all endpoints (on a bus reset).
    fn deconfigure_all(&self, r: Mmio) {
        r.write(reg::DAINTMSK, 0);
        let halves = self
            .endpoints_in
            .iter()
            .flatten()
            .map(|ep| (reg::diepctl(ep.index), reg::diepint(ep.index), ep.index))
            .chain(self.endpoints_out.iter().flatten().map(|ep| {
                (
                    reg::doepctl(ep.info.index),
                    reg::doepint(ep.info.index),
                    ep.info.index,
                )
            }));
        for (ctl, int, n) in halves {
            deactivate(r, ctl, int, n);
        }
    }

    /// Handles the RX FIFO's head entry; returns the endpoints with OUT
    /// data.
    fn handle_rx(&self, cs: CriticalSection<'_>, r: Mmio) -> u16 {
        let status = r.read(reg::GRXSTSR);
        let epnum = (status & 0xF) as usize;
        let size = ((status >> 4) & 0x7FF) as u16;
        let pktsts = (status >> 17) & 0xF;
        let mut ep_out = 0;

        match pktsts {
            reg::PKTSTS_OUT_DATA | reg::PKTSTS_SETUP_DATA => {
                let setup = pktsts == reg::PKTSTS_SETUP_DATA;
                if !setup {
                    ep_out |= 1 << epnum;
                } else if r.read(reg::dieptsiz(epnum)) & reg::EPTSIZ_PKTCNT_MASK != 0 {
                    // A SETUP aborts IN data still queued on the control
                    // endpoint.
                    r.modify(
                        reg::GRSTCTL,
                        reg::GRSTCTL_TXFNUM_MASK | reg::GRSTCTL_TXFFLSH,
                        ((epnum as u32) << reg::GRSTCTL_TXFNUM_SHIFT) | reg::GRSTCTL_TXFFLSH,
                    );
                    spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_TXFFLSH == 0);
                }
                match self.endpoints_out.get(epnum).and_then(Option::as_ref) {
                    Some(ep) => {
                        let mut buffer = ep.buffer.borrow_ref_mut(cs);
                        // Otherwise the entry stays in the FIFO until the
                        // class has read the previous packet.
                        if buffer.state == BufferState::Empty {
                            let _ = r.read(reg::GRXSTSP);
                            buffer.fill_from_fifo(r, size, setup);
                        }
                    }
                    None => {
                        // No such endpoint: drop the packet.
                        let _ = r.read(reg::GRXSTSP);
                        discard_fifo_words(r, (size as usize).div_ceil(4));
                    }
                }
            }
            reg::PKTSTS_OUT_DONE | reg::PKTSTS_SETUP_DONE => {
                let _ = r.read(reg::GRXSTSP);
                // v2.8x cores clear EPENA after a transfer: re-arm.
                r.set_bits(reg::doepctl(epnum), reg::EPCTL_CNAK | reg::EPCTL_EPENA);
            }
            _ => {
                let _ = r.read(reg::GRXSTSP);
            }
        }
        ep_out
    }
}

fn configure_in(r: Mmio, ep: &EndpointInfo) {
    configure_in_raw(r, ep.index, ep_type_bits(ep.ep_type), ep.max_packet_size);
}

fn configure_out(r: Mmio, ep: &EndpointInfo) {
    configure_out_raw(r, ep.index, ep_type_bits(ep.ep_type), ep.max_packet_size);
}

impl usb_device::bus::UsbBus for UsbBus {
    fn alloc_ep(
        &mut self,
        ep_dir: UsbDirection,
        ep_addr: Option<EndpointAddress>,
        ep_type: EndpointType,
        max_packet_size: u16,
        _interval: u8,
    ) -> UsbResult<EndpointAddress> {
        let number = ep_addr.map(|a| a.index());
        match ep_dir {
            UsbDirection::In => {
                let mut bitmap = self.bitmap_in;
                let index = alloc_number(&mut bitmap, number)?;
                self.fifo.alloc_tx(index, max_packet_size)?;
                self.bitmap_in = bitmap;
                self.endpoints_in[index] = Some(EndpointInfo {
                    index,
                    ep_type,
                    max_packet_size,
                });
                Ok(EndpointAddress::from_parts(index, ep_dir))
            }
            UsbDirection::Out => {
                let mut bitmap = self.bitmap_out;
                let index = alloc_number(&mut bitmap, number)?;
                let (offset, words) = self.fifo.alloc_rx(max_packet_size)?;
                self.bitmap_out = bitmap;
                let buffer = OutBuffer {
                    // SAFETY: `alloc_rx` keeps `offset + words` inside the
                    // endpoint memory.
                    ptr: unsafe { self.memory.add(offset) },
                    words,
                    size: 0,
                    state: BufferState::Empty,
                };
                self.endpoints_out[index] = Some(EndpointOut {
                    info: EndpointInfo {
                        index,
                        ep_type,
                        max_packet_size,
                    },
                    buffer: Mutex::new(RefCell::new(buffer)),
                });
                Ok(EndpointAddress::from_parts(index, ep_dir))
            }
        }
    }

    fn enable(&mut self) {
        let r = regs();
        critical_section::with(|_| core_init(r));
    }

    fn reset(&self) {
        let r = regs();
        critical_section::with(|_| {
            self.configure_all(r);
            r.clear_bits(reg::DCFG, reg::DCFG_DEVADDR_MASK);
        });
    }

    fn set_device_address(&self, addr: u8) {
        critical_section::with(|_| {
            regs().modify(
                reg::DCFG,
                reg::DCFG_DEVADDR_MASK,
                (addr as u32) << reg::DCFG_DEVADDR_SHIFT,
            );
        });
    }

    fn write(&self, ep_addr: EndpointAddress, buf: &[u8]) -> UsbResult<usize> {
        if !ep_addr.is_in() {
            return Err(UsbError::InvalidEndpoint);
        }
        let ep = self
            .endpoints_in
            .get(ep_addr.index())
            .and_then(Option::as_ref)
            .ok_or(UsbError::InvalidEndpoint)?;
        let n = ep.index;
        let r = regs();
        critical_section::with(|_| {
            if n != 0 && r.read(reg::diepctl(n)) & reg::EPCTL_EPENA != 0 {
                return Err(UsbError::WouldBlock);
            }
            if buf.len() > ep.max_packet_size as usize {
                return Err(UsbError::BufferOverflow);
            }
            let words = buf.len().div_ceil(4);
            if words > (r.read(reg::dtxfsts(n)) & 0xFFFF) as usize {
                return Err(UsbError::WouldBlock);
            }

            r.write(
                reg::dieptsiz(n),
                (1 << reg::EPTSIZ_MC_SHIFT) | (1 << reg::EPTSIZ_PKTCNT_SHIFT) | buf.len() as u32,
            );
            r.set_bits(reg::diepctl(n), reg::EPCTL_CNAK | reg::EPCTL_EPENA);

            for chunk in buf.chunks(4) {
                let mut word = [0u8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                r.write(reg::fifo(n), u32::from_ne_bytes(word));
            }
            Ok(buf.len())
        })
    }

    fn read(&self, ep_addr: EndpointAddress, buf: &mut [u8]) -> UsbResult<usize> {
        if !ep_addr.is_out() {
            return Err(UsbError::InvalidEndpoint);
        }
        let ep = self
            .endpoints_out
            .get(ep_addr.index())
            .and_then(Option::as_ref)
            .ok_or(UsbError::InvalidEndpoint)?;
        critical_section::with(|cs| ep.buffer.borrow_ref_mut(cs).read_packet(buf))
    }

    fn set_stalled(&self, ep_addr: EndpointAddress, stalled: bool) {
        let Some(ctl) = ctl_register(ep_addr) else {
            return;
        };
        let bits = if stalled { reg::EPCTL_STALL } else { 0 };
        critical_section::with(|_| regs().modify(ctl, reg::EPCTL_STALL, bits));
    }

    fn is_stalled(&self, ep_addr: EndpointAddress) -> bool {
        ctl_register(ep_addr).is_none_or(|ctl| regs().read(ctl) & reg::EPCTL_STALL != 0)
    }

    fn suspend(&self) {}

    fn resume(&self) {}

    fn poll(&self) -> PollResult {
        let r = regs();
        critical_section::with(|cs| {
            let sts = r.read(reg::GINTSTS);

            if sts & reg::GINT_USBRST != 0 {
                r.write(reg::GINTSTS, reg::GINT_USBRST);
                self.deconfigure_all(r);
                r.set_bits(reg::GRSTCTL, reg::GRSTCTL_RXFFLSH);
                spin_until(|| r.read(reg::GRSTCTL) & reg::GRSTCTL_RXFFLSH == 0);
            }

            if sts & reg::GINT_ENUMDONE != 0 {
                r.write(reg::GINTSTS, reg::GINT_ENUMDONE);
                r.modify(
                    reg::GUSBCFG,
                    reg::GUSBCFG_TRDT_MASK,
                    TRDT_UTMI_8BIT << reg::GUSBCFG_TRDT_SHIFT,
                );
                return PollResult::Reset;
            }
            if sts & reg::GINT_WKUPINT != 0 {
                r.write(reg::GINTSTS, reg::GINT_WKUPINT);
                return PollResult::Resume;
            }
            if sts & reg::GINT_USBSUSP != 0 {
                r.write(reg::GINTSTS, reg::GINT_USBSUSP);
                return PollResult::Suspend;
            }

            // RXFLVL and IEPINT clear themselves once their causes are gone.
            let mut ep_out = 0u16;
            let mut ep_in_complete = 0u16;
            let mut ep_setup = 0u16;

            if sts & reg::GINT_RXFLVL != 0 {
                ep_out |= self.handle_rx(cs, r);
            }

            if sts & reg::GINT_IEPINT != 0 {
                for ep in self.endpoints_in.iter().flatten() {
                    if r.read(reg::diepint(ep.index)) & reg::EPINT_XFERCOMPL != 0 {
                        r.write(reg::diepint(ep.index), reg::EPINT_XFERCOMPL);
                        ep_in_complete |= 1 << ep.index;
                    }
                }
            }

            for ep in self.endpoints_out.iter().flatten() {
                match ep.buffer.borrow_ref(cs).state {
                    BufferState::DataOut => ep_out |= 1 << ep.info.index,
                    BufferState::DataSetup => ep_setup |= 1 << ep.info.index,
                    BufferState::Empty => {}
                }
            }

            if ep_out | ep_in_complete | ep_setup != 0 {
                PollResult::Data {
                    ep_out,
                    ep_in_complete,
                    ep_setup,
                }
            } else {
                PollResult::None
            }
        })
    }

    const QUIRK_SET_ADDRESS_BEFORE_STATUS: bool = true;
}

/// D{I,O}EPCTL of an endpoint, `None` past [`ENDPOINT_COUNT`].
fn ctl_register(ep_addr: EndpointAddress) -> Option<usize> {
    let n = ep_addr.index();
    (n < ENDPOINT_COUNT).then(|| match ep_addr.direction() {
        UsbDirection::Out => reg::doepctl(n),
        UsbDirection::In => reg::diepctl(n),
    })
}
