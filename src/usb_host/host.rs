//! The host controller driver ([`UsbHost`]): bring-up, port handling,
//! enumeration and the blocking and non-blocking transfer API.

use super::channel::{ChanState, Req, Stage, alloc, programmed_len, toggle_index};
use super::hw::*;
use super::irq::{
    Events, SHARED, channel_buf, hprt_ack, irqs_masked, on_interrupt, port_speed, start,
};
use super::{
    BUF_LEN, CONTROL_MAX, CONTROL_TIMEOUT, Device, DeviceDescriptor, EndpointDescriptor,
    EndpointType, Error, MAX_CHANNELS, MAX_CONFIG_LEN, Pid, PortEvent, SETUP_OFF, SetupPacket,
    Speed, TransferHandle, descriptor_type, regs,
};
use crate::arch_timer::{self, Duration};
use crate::cache;
use crate::mailbox;
use crate::pac;

fn wait_bits(offset: usize, mask: u32, set: bool, timeout: Duration) -> bool {
    let start = arch_timer::now();
    loop {
        let v = regs().read(offset);
        if (if set { v } else { !v }) & mask == mask {
            return true;
        }
        if arch_timer::now() - start > timeout {
            return false;
        }
        core::hint::spin_loop();
    }
}

fn delay(d: Duration) {
    arch_timer::wait(d);
}

/// Writes HPRT0 with `set` and `clear` applied, never writing 1 to the
/// write-1-to-clear bits (a 1 in PRTENA would disable the port).
/// Inside a critical section, so the interrupt handler's acknowledge
/// write cannot land between the read and the write.
fn hprt_modify(set: u32, clear: u32) {
    critical_section::with(|_| {
        let v = regs().read(HPRT0) & !HPRT0_W1C;
        regs().write(HPRT0, (v & !clear) | set);
    });
}

/// The DWC2 controller in host mode.
#[derive(Debug)]
pub struct UsbHost {
    _usb: pac::USB,
    channels: u32,
    irq_mode: bool,
}

impl UsbHost {
    /// Powers the controller through the firmware, resets the core,
    /// configures the UTMI+ PHY (8-bit, as the device-mode driver), forces
    /// host mode, sizes the FIFOs, halts all channels and switches on port
    /// power.
    pub fn new(usb: pac::USB) -> Result<Self, Error> {
        match mailbox::set_power_state(mailbox::Device::Usb, true) {
            Ok(true) => {}
            Ok(false) => return Err(Error::PowerDomainOff),
            Err(e) => return Err(Error::Mailbox(e)),
        }
        let r = regs();
        let t = Duration::millis(100);

        // Core init (EDK2 DwCoreInit, PHY bits as in the device-mode
        // driver: UTMI+ (ULPI_UTMI_SEL = 0), 8 bit (PHYIF16 = 0), HS PHY).
        let mut cfg = r.read(GUSBCFG);
        cfg &= !GUSBCFG_TERM_SEL_DL_PULSE;
        r.write(GUSBCFG, cfg);
        core_reset()?;
        cfg = r.read(GUSBCFG);
        cfg &= !(GUSBCFG_ULPI_UTMI_SEL | GUSBCFG_PHYIF16 | GUSBCFG_PHYSEL | GUSBCFG_DDRSEL);
        cfg = (cfg & !GUSBCFG_TRDT_MASK) | (9 << 10);
        cfg &= !(GUSBCFG_ULPI_FSLS | GUSBCFG_ULPI_CLK_SUS_M | GUSBCFG_HNPCAP | GUSBCFG_SRPCAP);
        cfg = (cfg & !GUSBCFG_FORCEDEVMODE) | GUSBCFG_FORCEHOSTMODE;
        r.write(GUSBCFG, cfg);
        core_reset()?;
        // A forced mode change takes effect after up to 25 ms (Linux dwc2
        // `dwc2_force_mode`); wait a bit longer.
        delay(Duration::millis(50));
        if r.read(GINTSTS) & GINTSTS_CURMODE_HOST == 0 {
            return Err(Error::NotHostMode);
        }
        r.write(GAHBCFG, GAHBCFG_DMAEN | GAHBCFG_WAIT_AXI_WRITES);

        // Host init (EDK2 DwHcInit).
        r.write(PCGCCTL, 0);
        // FS/LS PHY clock 30/60 MHz: the UTMI+ PHY.
        r.modify(HCFG, HCFG_FSLSPCLKSEL_MASK, 0);
        r.write(GRXFSIZ, RX_FIFO_WORDS);
        r.write(GNPTXFSIZ, NPTX_FIFO_WORDS << 16 | RX_FIFO_WORDS);
        r.write(
            HPTXFSIZ,
            PTX_FIFO_WORDS << 16 | (RX_FIFO_WORDS + NPTX_FIFO_WORDS),
        );
        r.clear_bits(GOTGCTL, GOTGCTL_HSTSETHNPEN);
        r.write(GRSTCTL, GRSTCTL_TXFFLSH | 0x10 << 6);
        if !wait_bits(GRSTCTL, GRSTCTL_TXFFLSH, false, t) {
            return Err(Error::CoreTimeout);
        }
        r.write(GRSTCTL, GRSTCTL_RXFFLSH);
        if !wait_bits(GRSTCTL, GRSTCTL_RXFFLSH, false, t) {
            return Err(Error::CoreTimeout);
        }
        let channels = ((r.read(GHWCFG2) >> 14) & 0xF) + 1;
        for ch in 0..channels as usize {
            r.modify(
                hcchar(ch),
                HCCHAR_CHEN | HCCHAR_EPDIR_IN | HCCHAR_CHDIS,
                HCCHAR_CHDIS,
            );
        }
        for ch in 0..channels as usize {
            r.modify(
                hcchar(ch),
                HCCHAR_CHEN | HCCHAR_EPDIR_IN | HCCHAR_CHDIS,
                HCCHAR_CHEN | HCCHAR_CHDIS,
            );
            if !wait_bits(hcchar(ch), HCCHAR_CHEN, false, t) {
                return Err(Error::ChannelStuck);
            }
        }
        hprt_modify(HPRT0_PWR, 0);
        let channels = channels.min(MAX_CHANNELS as u32);
        // Interrupt sources (also latched in polled mode): channel halts,
        // port changes, disconnects; SOF is unmasked on demand.
        r.write(HAINTMSK, (1 << channels) - 1);
        r.write(GINTSTS, 0xFFFF_FFFF);
        r.write(
            GINTMSK,
            GINTSTS_HCHINT | GINTSTS_PRTINT | GINTSTS_DISCONNINT,
        );
        critical_section::with(|cs| {
            let mut s = SHARED.borrow_ref_mut(cs);
            s.channels = channels as usize;
            for c in s.chan.iter_mut() {
                if c.state != ChanState::Stuck {
                    c.state = ChanState::Free;
                }
            }
            s.events = Events::new();
            s.connected = r.read(HPRT0) & HPRT0_CONNSTS != 0;
        });
        Ok(Self {
            _usb: usb,
            channels,
            irq_mode: false,
        })
    }

    /// Number of host channels the core has (GHWCFG2).
    pub fn num_channels(&self) -> u32 {
        self.channels
    }

    /// Raw HPRT0.
    pub fn port_status(&self) -> u32 {
        regs().read(HPRT0)
    }

    /// Whether a device is connected.
    pub fn is_connected(&self) -> bool {
        regs().read(HPRT0) & HPRT0_CONNSTS != 0
    }

    /// Waits for a device, debounces (100 ms, USB 2.0 7.1.7.3), resets the
    /// port (50 ms) and returns the speed the port enabled with.
    pub fn wait_for_device(&mut self, timeout: Duration) -> Result<Speed, Error> {
        if !wait_bits(HPRT0, HPRT0_CONNSTS, true, timeout) {
            return Err(Error::NoDevice);
        }
        delay(Duration::millis(100));
        self.reset_port()
    }

    /// Resets the port and returns the device speed.
    pub fn reset_port(&mut self) -> Result<Speed, Error> {
        hprt_modify(HPRT0_RST, 0);
        delay(Duration::millis(50));
        hprt_modify(0, HPRT0_RST);
        // Reset recovery (USB 2.0: 10 ms).
        delay(Duration::millis(20));
        let p = regs().read(HPRT0);
        // Acknowledge the change bits (in interrupt mode the handler may
        // have done so already and queued `PortEvent::Enabled`).
        critical_section::with(|_| regs().write(HPRT0, hprt_ack(regs().read(HPRT0))));
        if p & HPRT0_OVRCURRACT != 0 {
            return Err(Error::OverCurrent);
        }
        if p & HPRT0_ENA == 0 {
            return Err(Error::PortNotEnabled);
        }
        Ok(port_speed(p))
    }

    /// Enumerates the device on the root port: reads the device descriptor,
    /// assigns address 1, reads the first configuration and selects it.
    pub fn enumerate(&mut self, speed: Speed) -> Result<Device, Error> {
        let mut dev = Device {
            address: 0,
            speed,
            max_packet0: if speed == Speed::High { 64 } else { 8 },
            descriptor: DeviceDescriptor::default(),
            config: [0; MAX_CONFIG_LEN],
            config_len: 0,
            configuration_value: 0,
            toggles: [Pid::Data0; 32],
        };
        let mut buf = [0u8; 18];
        // First 8 bytes at address 0 to learn bMaxPacketSize0.
        let n = self.control_in(
            &mut dev,
            SetupPacket::get_descriptor(descriptor_type::DEVICE, 0, 8),
            &mut buf[..8],
        )?;
        if n < 8 {
            return Err(Error::BadDescriptor);
        }
        dev.max_packet0 = match buf[7] {
            8 | 16 | 32 | 64 => buf[7] as u16,
            _ => return Err(Error::BadDescriptor),
        };
        self.control_out(
            &mut dev,
            SetupPacket {
                request_type: 0x00,
                request: 5,
                value: 1,
                index: 0,
                length: 0,
            },
            &[],
        )?;
        dev.address = 1;
        // SET_ADDRESS recovery (USB 2.0 9.2.6.3: 2 ms).
        delay(Duration::millis(10));
        let n = self.control_in(
            &mut dev,
            SetupPacket::get_descriptor(descriptor_type::DEVICE, 0, 18),
            &mut buf,
        )?;
        dev.descriptor = DeviceDescriptor::parse(&buf[..n])?;

        let mut head = [0u8; 9];
        let n = self.control_in(
            &mut dev,
            SetupPacket::get_descriptor(descriptor_type::CONFIGURATION, 0, 9),
            &mut head,
        )?;
        if n < 9 || head[1] != descriptor_type::CONFIGURATION {
            return Err(Error::BadDescriptor);
        }
        let total = (u16::from_le_bytes([head[2], head[3]]) as usize).min(MAX_CONFIG_LEN);
        let mut config = [0u8; MAX_CONFIG_LEN];
        let n = self.control_in(
            &mut dev,
            SetupPacket::get_descriptor(descriptor_type::CONFIGURATION, 0, total as u16),
            &mut config[..total],
        )?;
        dev.config = config;
        dev.config_len = n;
        dev.configuration_value = head[5];
        self.control_out(
            &mut dev,
            SetupPacket {
                request_type: 0x00,
                request: 9,
                value: head[5] as u16,
                index: 0,
                length: 0,
            },
            &[],
        )?;
        dev.toggles = [Pid::Data0; 32];
        Ok(dev)
    }

    /// Reads string descriptor `index` (language 0x0409) as UTF-16 code
    /// units into `out`; returns the number of units.
    pub fn string_descriptor(
        &mut self,
        dev: &mut Device,
        index: u8,
        out: &mut [u16],
    ) -> Result<usize, Error> {
        if index == 0 {
            return Ok(0);
        }
        let mut raw = [0u8; 255];
        let mut setup = SetupPacket::get_descriptor(descriptor_type::STRING, index, 255);
        setup.index = 0x0409;
        let n = self.control_in(dev, setup, &mut raw)?;
        if n < 2 || raw[1] != descriptor_type::STRING {
            return Err(Error::BadDescriptor);
        }
        let units = ((raw[0] as usize).min(n) - 2) / 2;
        let units = units.min(out.len());
        for (i, u) in out[..units].iter_mut().enumerate() {
            *u = u16::from_le_bytes([raw[2 + 2 * i], raw[3 + 2 * i]]);
        }
        Ok(units)
    }

    /// Control transfer with an IN data stage; returns the bytes received.
    /// At most [`CONTROL_MAX`] bytes.
    pub fn control_in(
        &mut self,
        dev: &mut Device,
        setup: SetupPacket,
        data: &mut [u8],
    ) -> Result<usize, Error> {
        let len = (setup.length as usize).min(data.len());
        let mut setup = setup;
        setup.length = len as u16;
        let h = self.submit_control(dev, setup, &[])?;
        self.wait(h, dev, data, CONTROL_TIMEOUT)
    }

    /// Control transfer with an OUT (or no) data stage. At most
    /// [`CONTROL_MAX`] bytes.
    pub fn control_out(
        &mut self,
        dev: &mut Device,
        setup: SetupPacket,
        data: &[u8],
    ) -> Result<(), Error> {
        if data.len() > setup.length as usize {
            return Err(Error::BufferTooSmall);
        }
        let h = self.submit_control(dev, setup, data)?;
        self.wait(h, dev, &mut [], CONTROL_TIMEOUT).map(|_| ())
    }

    /// Bulk IN from `ep` (a descriptor of `dev`) into `data`; returns the
    /// byte count (shorter on a short packet). Longer buffers are moved in
    /// [`BUF_LEN`] chunks; `timeout` applies to each chunk.
    pub fn bulk_in(
        &mut self,
        dev: &mut Device,
        ep: &EndpointDescriptor,
        data: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        let mut done = 0;
        loop {
            let want = (data.len() - done).min(BUF_LEN);
            let h = self.submit_bulk_in(dev, ep, want)?;
            let got = self.wait(h, dev, &mut data[done..done + want], timeout)?;
            done += got;
            // Done when the buffer is full or the device sent a short packet.
            if done >= data.len() || got < want || got == 0 {
                return Ok(done);
            }
        }
    }

    /// Bulk OUT of `data` to `ep`, in [`BUF_LEN`] chunks.
    pub fn bulk_out(
        &mut self,
        dev: &mut Device,
        ep: &EndpointDescriptor,
        data: &[u8],
        timeout: Duration,
    ) -> Result<(), Error> {
        let mut done = 0;
        loop {
            let len = (data.len() - done).min(BUF_LEN);
            let h = self.submit_bulk_out(dev, ep, &data[done..done + len])?;
            self.wait(h, dev, &mut [], timeout)?;
            done += len;
            if done >= data.len() {
                return Ok(());
            }
        }
    }

    /// One interrupt IN transaction from `ep`. `Err(Nak)` means no new
    /// data; poll again after `ep.interval` frames (or use
    /// [`Self::submit_interrupt_in`], which waits for data).
    pub fn interrupt_in(
        &mut self,
        dev: &mut Device,
        ep: &EndpointDescriptor,
        data: &mut [u8],
    ) -> Result<usize, Error> {
        let len = (ep.max_packet_size as usize).min(data.len());
        let h = self.submit(Req::periodic_in(dev, ep, len, false), &[])?;
        self.wait(h, dev, &mut data[..len], Duration::millis(20))
    }

    // --- Non-blocking API ---------------------------------------------

    /// Starts a control transfer; the direction comes from
    /// `setup.request_type` bit 7, the length from `setup.length` (at most
    /// [`CONTROL_MAX`]). For OUT requests `data` is the data stage. Collect
    /// the result with [`Self::finish`] or [`Self::wait`].
    pub fn submit_control(
        &mut self,
        dev: &Device,
        setup: SetupPacket,
        data: &[u8],
    ) -> Result<TransferHandle, Error> {
        let len = setup.length as usize;
        if len > CONTROL_MAX || (!setup.is_in() && data.len() > len) {
            return Err(Error::BufferTooSmall);
        }
        let len = if setup.is_in() { len } else { data.len() };
        let mut req = Req::new(
            dev,
            0,
            EndpointType::Control,
            dev.max_packet0,
            setup.is_in(),
            len,
        );
        req.stage = Stage::Setup;
        req.setup = setup.to_bytes();
        self.submit(req, data)
    }

    /// Starts a bulk IN transfer of up to `len` (at most [`BUF_LEN`])
    /// bytes. NAKs are retried by the core until the transfer is
    /// cancelled.
    pub fn submit_bulk_in(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        len: usize,
    ) -> Result<TransferHandle, Error> {
        let mut req = Req::new(
            dev,
            ep.number(),
            EndpointType::Bulk,
            ep.max_packet_size,
            true,
            len,
        );
        req.pid = dev.toggles[toggle_index(ep.number(), true)];
        self.submit(req, &[])
    }

    /// Starts a bulk OUT transfer of `data` (at most [`BUF_LEN`] bytes; an
    /// empty slice sends a zero-length packet).
    pub fn submit_bulk_out(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        data: &[u8],
    ) -> Result<TransferHandle, Error> {
        let mut req = Req::new(
            dev,
            ep.number(),
            EndpointType::Bulk,
            ep.max_packet_size,
            false,
            data.len(),
        );
        req.pid = dev.toggles[toggle_index(ep.number(), false)];
        self.submit(req, data)
    }

    /// Starts polling an interrupt IN endpoint: the transaction is retried
    /// every `bInterval` (micro)frames while the device NAKs, and the
    /// transfer completes with the first report (up to `len` bytes, at most
    /// `max_packet_size`). Typical use: a HID report, resubmitted after
    /// each [`Self::finish`].
    pub fn submit_interrupt_in(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        len: usize,
    ) -> Result<TransferHandle, Error> {
        let len = len.min(ep.max_packet_size as usize);
        self.submit(Req::periodic_in(dev, ep, len, true), &[])
    }

    /// The state of a transfer: `None` while it runs, else its result
    /// (bytes moved). Does not free the channel; see [`Self::finish`].
    pub fn poll_transfer(&self, h: TransferHandle) -> Option<Result<usize, Error>> {
        critical_section::with(|cs| {
            let s = SHARED.borrow_ref(cs);
            match s.chan.get(h.channel as usize) {
                Some(c) if c.generation == h.generation => match c.state {
                    ChanState::Done(r, _) => Some(r),
                    ChanState::Free => Some(Err(Error::Cancelled)),
                    ChanState::Stuck => Some(Err(Error::ChannelStuck)),
                    _ => None,
                },
                _ => Some(Err(Error::Cancelled)),
            }
        })
    }

    /// Completes a finished transfer: copies IN data into `data`, updates
    /// the endpoint's data toggle in `dev` and frees the channel. Returns
    /// `None` (and keeps the transfer) while it is still running.
    pub fn finish(
        &mut self,
        h: TransferHandle,
        dev: &mut Device,
        data: &mut [u8],
    ) -> Option<Result<usize, Error>> {
        let (result, req) = critical_section::with(|cs| {
            let mut s = SHARED.borrow_ref_mut(cs);
            let c = s.chan.get_mut(h.channel as usize)?;
            if c.generation != h.generation {
                return Some((Err(Error::Cancelled), c.req));
            }
            match c.state {
                ChanState::Done(r, pid) => {
                    let req = c.req;
                    c.state = ChanState::Free;
                    Some((r.map(|n| (n, pid)), req))
                }
                ChanState::Stuck => Some((Err(Error::ChannelStuck), c.req)),
                ChanState::Free => Some((Err(Error::Cancelled), c.req)),
                _ => None,
            }
        })?;
        Some(result.map(|(n, pid)| {
            if req.kind != EndpointType::Control {
                dev.toggles[toggle_index(req.ep, req.dir_in)] = pid;
            }
            if req.dir_in {
                let buf = channel_buf(h.channel as usize);
                let n = n.min(data.len());
                cache::invalidate(buf.as_mut_ptr(), n.max(1));
                data[..n].copy_from_slice(&buf[..n]);
                n
            } else {
                n
            }
        }))
    }

    /// Waits for a transfer and [`Self::finish`]es it; cancels it after
    /// `timeout` (`Err(Timeout)`). With the interrupt registered the work
    /// happens in the ISR and this only watches the completion flag;
    /// without, it runs [`Self::poll`] itself.
    pub fn wait(
        &mut self,
        h: TransferHandle,
        dev: &mut Device,
        data: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        let start = arch_timer::now();
        loop {
            if !self.irq_mode || irqs_masked() {
                self.poll();
            }
            if let Some(r) = self.finish(h, dev, data) {
                return r;
            }
            if arch_timer::now() - start > timeout {
                self.cancel(h);
                return match self.finish(h, dev, data) {
                    Some(Err(e)) => Err(e),
                    Some(Ok(n)) => Ok(n),
                    None => Err(Error::Timeout),
                };
            }
            core::hint::spin_loop();
        }
    }

    /// Stops a running transfer. Its result becomes `Err(Timeout)` once
    /// the channel has halted (at most a few ms; a channel that never
    /// halts is retired as `ChannelStuck`).
    pub fn cancel(&mut self, h: TransferHandle) {
        let started = critical_section::with(|cs| {
            let mut s = SHARED.borrow_ref_mut(cs);
            let Some(c) = s.chan.get_mut(h.channel as usize) else {
                return false;
            };
            if c.generation != h.generation {
                return false;
            }
            match c.state {
                ChanState::Active => {
                    c.cancel = true;
                    // Disabling an enabled channel: CHEN and CHDIS both 1.
                    regs().set_bits(hcchar(h.channel as usize), HCCHAR_CHEN | HCCHAR_CHDIS);
                    true
                }
                ChanState::WaitFrame(_) => {
                    c.state = ChanState::Done(Err(Error::Timeout), c.req.pid);
                    false
                }
                _ => false,
            }
        });
        if !started {
            return;
        }
        let start = arch_timer::now();
        while arch_timer::now() - start < Duration::millis(10) {
            if !self.irq_mode || irqs_masked() {
                self.poll();
            }
            if self.poll_transfer(h).is_some() {
                return;
            }
        }
        critical_section::with(|cs| {
            let mut s = SHARED.borrow_ref_mut(cs);
            if let Some(c) = s.chan.get_mut(h.channel as usize)
                && c.generation == h.generation
                && c.state == ChanState::Active
            {
                c.state = ChanState::Stuck;
            }
        });
    }

    /// Takes the oldest port event (connect, disconnect, enable after
    /// reset, over-current) recorded by the interrupt handler.
    pub fn take_event(&mut self) -> Option<PortEvent> {
        if !self.irq_mode || irqs_masked() {
            self.poll();
        }
        critical_section::with(|cs| SHARED.borrow_ref_mut(cs).events.pop())
    }

    /// Runs the interrupt handler once from thread context: the polled mode
    /// (also safe to call with the interrupt registered).
    pub fn poll(&mut self) {
        on_interrupt();
    }

    /// Switches to interrupt-driven operation: registers [`on_interrupt`]
    /// for `Interrupt::Usb` (VC IRQ 9, GIC 105), enables it in the GIC and
    /// sets GAHBCFG.GINT. Call `interrupt::init()` first and unmask IRQs
    /// with `interrupt::enable_irqs()`.
    pub fn register_interrupt(&mut self) {
        crate::interrupt::register(crate::interrupt::Interrupt::Usb, on_interrupt);
        crate::interrupt::enable(crate::interrupt::Interrupt::Usb);
        regs().set_bits(GAHBCFG, GAHBCFG_GLBL_INTR_EN);
        self.irq_mode = true;
    }

    /// Back to polled operation (clears GAHBCFG.GINT, disables the GIC
    /// line).
    pub fn unregister_interrupt(&mut self) {
        regs().clear_bits(GAHBCFG, GAHBCFG_GLBL_INTR_EN);
        crate::interrupt::disable(crate::interrupt::Interrupt::Usb);
        crate::interrupt::unregister(crate::interrupt::Interrupt::Usb);
        self.irq_mode = false;
    }

    /// Whether [`Self::register_interrupt`] is in effect.
    pub fn interrupt_driven(&self) -> bool {
        self.irq_mode
    }

    /// Allocates a channel, prepares its bounce buffer and starts `req`.
    fn submit(&mut self, req: Req, out: &[u8]) -> Result<TransferHandle, Error> {
        if req.kind == EndpointType::Isochronous {
            return Err(Error::Unsupported);
        }
        let limit = if req.kind == EndpointType::Control {
            CONTROL_MAX
        } else {
            BUF_LEN
        };
        let prog = programmed_len(req.len, req.mps, req.dir_in);
        if req.len > limit || prog > limit {
            return Err(Error::BufferTooSmall);
        }
        if !self.irq_mode || irqs_masked() {
            self.poll();
        }
        critical_section::with(|cs| {
            let mut s = SHARED.borrow_ref_mut(cs);
            let n = s.channels;
            let ch = alloc(&s.chan[..n]).ok_or(Error::NoChannel)?;
            let buf = channel_buf(ch);
            if !req.dir_in {
                buf[..out.len()].copy_from_slice(out);
            }
            if req.kind == EndpointType::Control {
                buf[SETUP_OFF..SETUP_OFF + 8].copy_from_slice(&req.setup);
            }
            // Write back what the CPU wrote, drop stale lines for IN data.
            cache::clean_invalidate(buf.as_ptr(), BUF_LEN);
            let c = &mut s.chan[ch];
            c.generation = c.generation.wrapping_add(1);
            c.req = req;
            c.retries = 0;
            c.cancel = false;
            c.state = ChanState::Active;
            let generation = c.generation;
            start(ch, &c.req);
            Ok(TransferHandle {
                channel: ch as u8,
                generation,
            })
        })
    }
}

fn core_reset() -> Result<(), Error> {
    let t = Duration::millis(100);
    if !wait_bits(GRSTCTL, GRSTCTL_AHBIDLE, true, t) {
        return Err(Error::CoreTimeout);
    }
    regs().write(GRSTCTL, GRSTCTL_CSFTRST);
    if !wait_bits(GRSTCTL, GRSTCTL_CSFTRST, false, t) {
        return Err(Error::CoreTimeout);
    }
    // EDK2 waits 100 ms after a core soft reset.
    delay(Duration::millis(100));
    Ok(())
}
