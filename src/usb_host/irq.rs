//! State shared with the interrupt handler, the channel bounce buffers and
//! the handler itself.

#[cfg(doc)]
use super::UsbHost;
use super::channel::{Chan, ChanState, Next, Req, on_halt, stage_params};
use super::hw::*;
use super::{BUF_LEN, EndpointType, Error, MAX_CHANNELS, PortEvent, Speed, regs};
use crate::pac;

/// Fixed-size queue of port events (oldest dropped on overflow).
pub(super) struct Events {
    buf: [PortEvent; 8],
    head: usize,
    len: usize,
}

impl Events {
    pub(super) const fn new() -> Self {
        Events {
            buf: [PortEvent::Disconnected; 8],
            head: 0,
            len: 0,
        }
    }

    pub(super) fn push(&mut self, e: PortEvent) {
        if self.len == self.buf.len() {
            self.head = (self.head + 1) % self.buf.len();
            self.len -= 1;
        }
        self.buf[(self.head + self.len) % self.buf.len()] = e;
        self.len += 1;
    }

    pub(super) fn pop(&mut self) -> Option<PortEvent> {
        if self.len == 0 {
            return None;
        }
        let e = self.buf[self.head];
        self.head = (self.head + 1) % self.buf.len();
        self.len -= 1;
        Some(e)
    }
}

pub(super) struct Shared {
    /// Channels in use (GHWCFG2), 0 until `UsbHost::new`.
    pub(super) channels: usize,
    pub(super) chan: [Chan; MAX_CHANNELS],
    pub(super) events: Events,
    pub(super) connected: bool,
}

pub(super) static SHARED: critical_section::Mutex<core::cell::RefCell<Shared>> =
    critical_section::Mutex::new(core::cell::RefCell::new(Shared {
        channels: 0,
        chan: [Chan::FREE; MAX_CHANNELS],
        events: Events::new(),
        connected: false,
    }));

#[repr(C, align(64))]
struct Pool([[u8; BUF_LEN]; MAX_CHANNELS]);

static mut POOL: Pool = Pool([[0; BUF_LEN]; MAX_CHANNELS]);

pub(super) fn channel_buf(ch: usize) -> &'static mut [u8; BUF_LEN] {
    // SAFETY: each channel's buffer is used by that channel's single
    // transfer: written before it starts, read after it finished.
    let pool = &raw mut POOL;
    unsafe { &mut (*pool).0[ch] }
}

pub(super) fn irqs_masked() -> bool {
    let daif = crate::arch::irq_save();
    crate::arch::irq_restore(daif);
    daif & (1 << 7) != 0
}

/// Programs and enables channel `ch` for the current stage of `r`.
pub(super) fn start(ch: usize, r: &Req) {
    let reg = regs();
    let p = stage_params(r);
    reg.write(hcint(ch), 0x3FFF);
    reg.write(hcintmsk(ch), HCINT_CHHLTD);
    let mut chr = (r.addr as u32) << HCCHAR_DEVADDR_SHIFT
        | (r.ep as u32 & 0xF) << HCCHAR_EPNUM_SHIFT
        | (r.kind as u32) << HCCHAR_EPTYPE_SHIFT
        | (r.mps as u32 & 0x7FF);
    if p.dir_in {
        chr |= HCCHAR_EPDIR_IN;
    }
    if r.speed == Speed::Low {
        chr |= HCCHAR_LSPDDEV;
    }
    if r.kind == EndpointType::Interrupt && reg.read(HFNUM) & 1 == 0 {
        // Periodic: schedule for the next (odd) frame.
        chr |= HCCHAR_ODDFRM;
    }
    reg.write(hcchar(ch), chr);
    reg.write(hcsplt(ch), 0);
    let buf = channel_buf(ch);
    // Static buffers lie in the first GiB; bus_address cannot fail here.
    let bus = pac::bus_address(buf.as_ptr() as usize + p.offset).unwrap_or(0);
    reg.write(hcdma(ch), bus);
    reg.write(
        hctsiz(ch),
        (p.len as u32 & HCTSIZ_XFERSIZE_MASK)
            | (p.packets & 0x3FF) << HCTSIZ_PKTCNT_SHIFT
            | (p.pid as u32) << HCTSIZ_PID_SHIFT,
    );
    reg.write(hcchar(ch), chr | HCCHAR_MULTICNT_1 | HCCHAR_CHEN);
}

/// The interrupt handler: channel completions, port changes, disconnects,
/// SOF-driven restarts of interrupt endpoints. Register it with
/// [`UsbHost::register_interrupt`]; [`UsbHost::poll`] calls it in polled
/// mode. Runs entirely inside a critical section, never blocks.
pub fn on_interrupt() {
    critical_section::with(|cs| {
        let mut s = SHARED.borrow_ref_mut(cs);
        if s.channels == 0 {
            return;
        }
        let r = regs();
        let sts = r.read(GINTSTS) & r.read(GINTMSK);

        if sts & GINTSTS_HCHINT != 0 {
            let haint = r.read(HAINT);
            for ch in 0..s.channels {
                if haint & (1 << ch) == 0 {
                    continue;
                }
                let int = r.read(hcint(ch));
                let tsiz = r.read(hctsiz(ch));
                r.write(hcint(ch), 0xFFFF_FFFF);
                let c = &mut s.chan[ch];
                if c.state != ChanState::Active {
                    continue;
                }
                match on_halt(c, int, tsiz) {
                    Next::Restart => start(ch, &c.req),
                    Next::Later => {
                        let frame = (r.read(HFNUM) & 0xFFFF) as u16;
                        c.state = ChanState::WaitFrame(frame.wrapping_add(c.req.interval));
                    }
                    Next::Done(res, pid) => {
                        c.state = ChanState::Done(res, pid);
                        r.write(hcintmsk(ch), 0);
                    }
                }
            }
        }

        if sts & GINTSTS_SOF != 0 {
            r.write(GINTSTS, GINTSTS_SOF);
            let frame = (r.read(HFNUM) & 0xFFFF) as u16;
            for ch in 0..s.channels {
                let c = &mut s.chan[ch];
                if let ChanState::WaitFrame(at) = c.state
                    && frame.wrapping_sub(at) < 0x8000
                {
                    c.state = ChanState::Active;
                    start(ch, &c.req);
                }
            }
        }
        // SOF only while an interrupt endpoint waits for its frame.
        let waiting = s.chan[..s.channels]
            .iter()
            .any(|c| matches!(c.state, ChanState::WaitFrame(_)));
        r.modify(GINTMSK, GINTSTS_SOF, if waiting { GINTSTS_SOF } else { 0 });

        if sts & GINTSTS_PRTINT != 0 {
            let p = r.read(HPRT0);
            if p & HPRT0_CONNDET != 0 {
                let now = p & HPRT0_CONNSTS != 0;
                if now != s.connected {
                    s.connected = now;
                    s.events.push(if now {
                        PortEvent::Connected
                    } else {
                        PortEvent::Disconnected
                    });
                }
            }
            if p & HPRT0_ENCHNG != 0 && p & HPRT0_ENA != 0 {
                s.events.push(PortEvent::Enabled(port_speed(p)));
            }
            if p & HPRT0_OVRCURRCHNG != 0 && p & HPRT0_OVRCURRACT != 0 {
                s.events.push(PortEvent::OverCurrent);
            }
            r.write(HPRT0, hprt_ack(p));
        }

        if sts & GINTSTS_DISCONNINT != 0 {
            r.write(GINTSTS, GINTSTS_DISCONNINT);
            if s.connected {
                s.connected = false;
                s.events.push(PortEvent::Disconnected);
            }
            // Fail what was running; the channels are disabled.
            for ch in 0..s.channels {
                let c = &mut s.chan[ch];
                if matches!(c.state, ChanState::Active | ChanState::WaitFrame(_)) {
                    if c.state == ChanState::Active {
                        r.set_bits(hcchar(ch), HCCHAR_CHEN | HCCHAR_CHDIS);
                    }
                    c.state = ChanState::Done(Err(Error::NoDevice), c.req.pid);
                }
            }
        }
    });
}

/// HPRT0 value that acknowledges the change bits without touching ENA
/// (writing 1 to ENA disables the port).
pub(super) fn hprt_ack(p: u32) -> u32 {
    (p & !HPRT0_ENA) | HPRT0_CONNDET | HPRT0_ENCHNG | HPRT0_OVRCURRCHNG
}

pub(super) fn port_speed(p: u32) -> Speed {
    match (p >> HPRT0_SPD_SHIFT) & 3 {
        0 => Speed::High,
        1 => Speed::Full,
        _ => Speed::Low,
    }
}
