//! Enumeration: slot setup, addressing, configuration, detach.

use super::MAX_SLOTS;
use super::context::{
    Speed, Topology, endpoint_context, endpoint_type, interrupt_interval, slot_context,
};
use super::controller::{CONTROL_TIMEOUT, NO_RING, SlotState, Xhci};
use super::device::Device;
use super::error::Error;
use super::mem::dma_addr;
use super::trb::{Trb, cc, dci, trb_type};
use crate::arch;
use crate::arch_timer::{self, Duration};
use crate::usb_host::{
    Descriptor, DeviceDescriptor, EndpointDescriptor, EndpointType, MAX_CONFIG_LEN, SetupPacket,
    descriptor_type,
};

impl Xhci {
    // --- Enumeration --------------------------------------------------------

    /// Resets root port `port` and attaches the device on it
    /// ([`Self::attach`]).
    pub fn attach_root(&mut self, port: u8) -> Result<Device, Error> {
        let speed = self.reset_port(port)?;
        self.attach(Topology::root(port), speed)
    }

    /// Runs Enable Slot and Address Device, reads the device and
    /// configuration descriptors, configures the endpoints of the first
    /// configuration (alternate setting 0) and sends SET_CONFIGURATION.
    /// The port must be reset already.
    pub fn attach(&mut self, topo: Topology, speed: Speed) -> Result<Device, Error> {
        let slot = match self.command(Trb::command(trb_type::ENABLE_SLOT, 0, 0))? {
            (cc::SUCCESS, s) => s,
            (cc::NO_SLOTS, _) => return Err(Error::NoSlots),
            (code, _) => return Err(Error::Command(code)),
        };
        if slot == 0 || slot as usize > MAX_SLOTS || slot > self.max_slots {
            let _ = self.command(Trb::command(trb_type::DISABLE_SLOT, slot, 0));
            return Err(Error::NoSlots);
        }
        match self.setup_slot(slot, topo, speed) {
            Ok(d) => Ok(d),
            Err(e) => {
                let _ = self.command(Trb::command(trb_type::DISABLE_SLOT, slot, 0));
                self.free_slot_state(slot);
                Err(e)
            }
        }
    }

    fn setup_slot(&mut self, slot: u8, topo: Topology, speed: Speed) -> Result<Device, Error> {
        self.slots[slot as usize] = SlotState {
            in_use: true,
            rings: [NO_RING; 32],
        };
        let ctx = self.device_ctx(slot);
        for i in 0..33 * 16 {
            unsafe { ctx.add(i).write_volatile(0) };
        }
        unsafe { (*self.mem).dcbaa.0[slot as usize] = dma_addr(ctx) };
        let ep0 = self.alloc_ring()?;
        self.slots[slot as usize].rings[1] = ep0;

        // Address Device: slot + EP0 contexts.
        let mut mps0 = speed.default_mps0();
        self.input_reset(0b11);
        self.input_write(1, &slot_context(topo, speed, 1));
        let deq = self.rings[ep0 as usize].enqueue_pointer();
        self.input_write(2, &endpoint_context(4, mps0, 0, 0, deq));
        arch::dsb();
        let input = self.input_pointer();
        self.command_ok(Trb::command(trb_type::ADDRESS_DEVICE, slot, input))?;
        arch_timer::wait(Duration::millis(2)); // SET_ADDRESS recovery

        // bMaxPacketSize0 from the first 8 bytes.
        let mut head = [0u8; 8];
        let n = self.control(
            slot,
            SetupPacket::get_descriptor(descriptor_type::DEVICE, 0, 8),
            None,
            Some(&mut head),
            CONTROL_TIMEOUT,
        )?;
        if n < 8 {
            return Err(Error::BadDescriptor);
        }
        let real = if speed.is_super() {
            1u16.checked_shl(head[7] as u32).unwrap_or(512)
        } else {
            head[7] as u16
        };
        if real != 0 && real != mps0 {
            mps0 = real;
            self.input_reset(0b10);
            self.input_write(2, &endpoint_context(4, mps0, 0, 0, 0));
            arch::dsb();
            let input = self.input_pointer();
            self.command_ok(Trb::command(trb_type::EVALUATE_CONTEXT, slot, input))?;
        }

        let mut dd = [0u8; 18];
        let n = self.control(
            slot,
            SetupPacket::get_descriptor(descriptor_type::DEVICE, 0, 18),
            None,
            Some(&mut dd),
            CONTROL_TIMEOUT,
        )?;
        let descriptor = DeviceDescriptor::parse(&dd[..n]).map_err(|_| Error::BadDescriptor)?;

        let mut dev = Device {
            slot,
            speed,
            topology: topo,
            descriptor,
            config: [0; MAX_CONFIG_LEN],
            config_len: 0,
            configuration_value: 0,
            hub_ports: 0,
        };
        let mut head = [0u8; 9];
        let n = self.control(
            slot,
            SetupPacket::get_descriptor(descriptor_type::CONFIGURATION, 0, 9),
            None,
            Some(&mut head),
            CONTROL_TIMEOUT,
        )?;
        if n < 9 || head[1] != descriptor_type::CONFIGURATION {
            return Err(Error::BadDescriptor);
        }
        let total = (u16::from_le_bytes([head[2], head[3]]) as usize).min(MAX_CONFIG_LEN);
        let mut config = [0u8; MAX_CONFIG_LEN];
        let n = self.control(
            slot,
            SetupPacket::get_descriptor(descriptor_type::CONFIGURATION, 0, total as u16),
            None,
            Some(&mut config[..total]),
            CONTROL_TIMEOUT,
        )?;
        dev.config = config;
        dev.config_len = n;
        dev.configuration_value = head[5];

        self.configure_endpoints(&dev)?;
        let setup = SetupPacket {
            request_type: 0x00,
            request: 9,
            value: dev.configuration_value as u16,
            index: 0,
            length: 0,
        };
        self.control(slot, setup, None, None, CONTROL_TIMEOUT)?;
        Ok(dev)
    }

    /// Runs Configure Endpoint for the bulk and interrupt endpoints of
    /// alternate setting 0.
    fn configure_endpoints(&mut self, dev: &Device) -> Result<(), Error> {
        let slot = dev.slot;
        let speed = dev.speed;
        // (dci, descriptor, max burst) of each endpoint, gathered first:
        // rings are allocated before the input context is written.
        let mut eps: [(u8, EndpointDescriptor, u8); 30] = [(
            0,
            EndpointDescriptor {
                address: 0,
                kind: EndpointType::Control,
                max_packet_size: 0,
                interval: 0,
            },
            0,
        ); 30];
        let mut count = 0;
        let mut alt0 = false;
        let mut last: Option<usize> = None;
        for d in dev.descriptors() {
            match d {
                Descriptor::Interface(i) => {
                    alt0 = i.alternate == 0;
                    last = None;
                }
                Descriptor::Endpoint(e) if alt0 => {
                    last = None;
                    if endpoint_type(e.kind, e.is_in()).is_none() || e.number() == 0 {
                        continue;
                    }
                    if count < eps.len() {
                        eps[count] = (dci(e.address), e, 0);
                        last = Some(count);
                        count += 1;
                    }
                }
                // SuperSpeed endpoint companion: bMaxBurst.
                Descriptor::Other(0x30, b) if b.len() >= 3 => {
                    if let Some(i) = last.take() {
                        eps[i].2 = b[2];
                    }
                }
                _ => {}
            }
        }
        if count == 0 {
            return Ok(());
        }
        let mut add = 1u32; // slot context
        let mut max_dci = 1u8;
        for (d, _, _) in eps[..count].iter() {
            add |= 1 << d;
            max_dci = max_dci.max(*d);
        }
        let mut rings = [NO_RING; 30];
        for (i, (d, _, _)) in eps[..count].iter().enumerate() {
            let existing = self.slots[slot as usize].rings[*d as usize];
            rings[i] = if existing != NO_RING {
                existing
            } else {
                self.alloc_ring()?
            };
            self.slots[slot as usize].rings[*d as usize] = rings[i];
        }
        self.input_reset(add);
        let slot_words = [
            (self.device_slot_word(slot, 0) & !(0x1F << 27)) | (max_dci as u32) << 27,
            self.device_slot_word(slot, 1),
            self.device_slot_word(slot, 2),
        ];
        self.input_write(1, &slot_words);
        for (i, (d, e, burst)) in eps[..count].iter().enumerate() {
            let kind = endpoint_type(e.kind, e.is_in()).unwrap();
            let interval = if e.kind == EndpointType::Interrupt {
                interrupt_interval(speed, e.interval)
            } else {
                0
            };
            let burst = if speed.is_super() { *burst } else { 0 };
            let deq = self.rings[rings[i] as usize].enqueue_pointer();
            let ctx = endpoint_context(kind, e.max_packet_size, burst, interval, deq);
            self.input_write(1 + *d as usize, &ctx);
        }
        arch::dsb();
        let input = self.input_pointer();
        self.command_ok(Trb::command(trb_type::CONFIGURE_ENDPOINT, slot, input))?;
        Ok(())
    }

    /// Disables the device's slot and frees its rings.
    pub fn detach(&mut self, dev: Device) -> Result<(), Error> {
        let r = self.command_ok(Trb::command(trb_type::DISABLE_SLOT, dev.slot, 0));
        self.free_slot_state(dev.slot);
        r.map(|_| ())
    }

    /// Reads string descriptor `index` (language 0x0409) as UTF-16LE code
    /// units into `out`; returns how many.
    pub fn string_descriptor(
        &mut self,
        dev: &Device,
        index: u8,
        out: &mut [u16],
    ) -> Result<usize, Error> {
        if index == 0 {
            return Ok(0);
        }
        let mut b = [0u8; 255];
        let mut setup = SetupPacket::get_descriptor(descriptor_type::STRING, index, 255);
        setup.index = 0x0409;
        let n = self.control_in(dev, setup, &mut b, CONTROL_TIMEOUT)?;
        if n < 2 || b[1] != descriptor_type::STRING {
            return Err(Error::BadDescriptor);
        }
        let len = (b[0] as usize).min(n);
        let mut count = 0;
        for (slot, c) in out.iter_mut().zip(b[2..len].as_chunks::<2>().0) {
            *slot = u16::from_le_bytes(*c);
            count += 1;
        }
        Ok(count)
    }
}
