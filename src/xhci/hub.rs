//! Hub configuration, hub ports and attaching the whole tree.

use super::context::Speed;
use super::controller::{CONTROL_TIMEOUT, Xhci};
use super::device::Device;
use super::error::Error;
use super::trb::{Trb, trb_type};
use crate::arch;
use crate::arch_timer::{self, Duration};
use crate::usb_host::SetupPacket;

impl Xhci {
    // --- Hubs ---------------------------------------------------------------

    /// Makes the controller treat `dev` as a hub: reads the hub
    /// descriptor (USB 2 or SuperSpeed), sets SET_HUB_DEPTH for USB 3
    /// hubs, updates the slot context (Hub, Number of Ports, TT think time)
    /// and powers all ports. Returns the number of ports.
    pub fn configure_hub(&mut self, dev: &mut Device) -> Result<u8, Error> {
        if !dev.is_hub() {
            return Err(Error::Unsupported);
        }
        let ss = dev.speed.is_super();
        if ss {
            let setup = SetupPacket {
                request_type: 0x20,
                request: 12, // SET_HUB_DEPTH
                value: dev.topology.depth as u16,
                index: 0,
                length: 0,
            };
            self.control(dev.slot, setup, None, None, CONTROL_TIMEOUT)?;
        }
        let kind = if ss { 0x2A } else { 0x29 };
        let mut hd = [0u8; 12];
        let setup = SetupPacket {
            request_type: 0xA0,
            request: 6,
            value: (kind as u16) << 8,
            index: 0,
            length: if ss { 12 } else { 9 },
        };
        let n = self.control(dev.slot, setup, None, Some(&mut hd), CONTROL_TIMEOUT)?;
        if n < 7 || hd[1] != kind {
            return Err(Error::BadDescriptor);
        }
        let ports = hd[2];
        let characteristics = u16::from_le_bytes([hd[3], hd[4]]);
        let power_good_ms = hd[5] as u32 * 2;
        let ttt = if dev.speed == Speed::High {
            ((characteristics >> 5) & 3) as u32
        } else {
            0
        };

        self.input_reset(1);
        let w0 = self.device_slot_word(dev.slot, 0) | 1 << 26; // Hub
        let w1 = (self.device_slot_word(dev.slot, 1) & 0x00FF_FFFF) | (ports as u32) << 24;
        let w2 = (self.device_slot_word(dev.slot, 2) & !(3 << 16)) | ttt << 16;
        self.input_write(1, &[w0, w1, w2]);
        arch::dsb();
        let input = self.input_pointer();
        self.command_ok(Trb::command(trb_type::CONFIGURE_ENDPOINT, dev.slot, input))?;

        for p in 1..=ports {
            self.hub_feature(dev, true, 8, p)?; // PORT_POWER
        }
        arch_timer::wait(Duration::millis(power_good_ms.max(100) as u64));
        dev.hub_ports = ports;
        Ok(ports)
    }

    fn hub_feature(
        &mut self,
        hub: &Device,
        set: bool,
        feature: u16,
        port: u8,
    ) -> Result<(), Error> {
        let setup = SetupPacket {
            request_type: 0x23,
            request: if set { 3 } else { 1 },
            value: feature,
            index: port as u16,
            length: 0,
        };
        self.control(hub.slot, setup, None, None, CONTROL_TIMEOUT)
            .map(|_| ())
    }

    /// GET_STATUS of hub port `port`: (wPortStatus, wPortChange).
    pub fn hub_port_status(&mut self, hub: &Device, port: u8) -> Result<(u16, u16), Error> {
        let mut s = [0u8; 4];
        let setup = SetupPacket {
            request_type: 0xA3,
            request: 0,
            value: 0,
            index: port as u16,
            length: 4,
        };
        let n = self.control(hub.slot, setup, None, Some(&mut s), CONTROL_TIMEOUT)?;
        if n < 4 {
            return Err(Error::BadDescriptor);
        }
        Ok((
            u16::from_le_bytes([s[0], s[1]]),
            u16::from_le_bytes([s[2], s[3]]),
        ))
    }

    /// Resets hub port `port` and attaches the device on it.
    pub fn attach_behind_hub(&mut self, hub: &Device, port: u8) -> Result<Device, Error> {
        if port == 0 || port > hub.hub_ports {
            return Err(Error::InvalidPort);
        }
        let (status, _) = self.hub_port_status(hub, port)?;
        if status & 1 == 0 {
            return Err(Error::NoDevice);
        }
        self.hub_feature(hub, false, 16, port)?; // C_PORT_CONNECTION
        self.hub_feature(hub, true, 4, port)?; // PORT_RESET
        let start = arch_timer::now();
        let status = loop {
            arch_timer::wait(Duration::millis(10));
            let (s, c) = self.hub_port_status(hub, port)?;
            if s & (1 << 4) == 0 && (c & (1 << 4) != 0 || s & 2 != 0) {
                break s;
            }
            if arch_timer::now() - start > Duration::millis(500) {
                return Err(Error::PortNotEnabled);
            }
        };
        self.hub_feature(hub, false, 20, port)?; // C_PORT_RESET
        if status & 2 == 0 {
            return Err(Error::PortNotEnabled);
        }
        arch_timer::wait(Duration::millis(10));
        let speed = if hub.speed.is_super() {
            hub.speed
        } else if status & (1 << 9) != 0 {
            Speed::Low
        } else if status & (1 << 10) != 0 {
            Speed::High
        } else {
            Speed::Full
        };
        let topo = hub
            .topology
            .child(hub.slot, hub.speed, port, speed)
            .ok_or(Error::Unsupported)?;
        self.attach(topo, speed)
    }

    /// Attaches every connected device: root ports first, then the ports
    /// of every hub found (hubs are configured on the way, breadth first,
    /// up to five tiers). Fills `out` and returns how many devices it
    /// holds; devices that fail to attach are skipped.
    pub fn attach_all(&mut self, out: &mut [Option<Device>]) -> Result<usize, Error> {
        let mut n = 0;
        for p in 1..=self.max_ports {
            if n == out.len() {
                break;
            }
            if !self.port_status(p)?.connected() {
                continue;
            }
            if let Ok(d) = self.attach_root(p) {
                out[n] = Some(d);
                n += 1;
            }
        }
        let mut i = 0;
        while i < n {
            let mut hub = match out[i].take() {
                Some(d) => d,
                None => {
                    i += 1;
                    continue;
                }
            };
            if hub.is_hub() && hub.hub_ports == 0 && self.configure_hub(&mut hub).is_ok() {
                for p in 1..=hub.hub_ports {
                    if n == out.len() {
                        break;
                    }
                    if let Ok(d) = self.attach_behind_hub(&hub, p) {
                        out[n] = Some(d);
                        n += 1;
                    }
                }
            }
            out[i] = Some(hub);
            i += 1;
        }
        Ok(n)
    }
}
