//! Per-channel transfer state machine: requests, control stages and the
//! decision after a channel halt (pure, unit-tested on the host).

use super::hw::*;
use super::{Device, EndpointDescriptor, EndpointType, Error, MAX_PACKETS, Pid, SETUP_OFF, Speed};

/// Control transfer stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stage {
    /// Not a control transfer.
    None,
    Setup,
    Data,
    Status,
}

/// What a channel is asked to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Req {
    pub(super) addr: u8,
    pub(super) ep: u8,
    pub(super) kind: EndpointType,
    pub(super) mps: u16,
    pub(super) speed: Speed,
    /// Data direction (control: of the data stage).
    pub(super) dir_in: bool,
    /// Data length (control: of the data stage).
    pub(super) len: usize,
    /// Data PID for bulk/interrupt.
    pub(super) pid: Pid,
    /// Interrupt IN: keep retrying NAKs every `interval` frames.
    pub(super) periodic: bool,
    /// (Micro)frames between interrupt polls.
    pub(super) interval: u16,
    pub(super) stage: Stage,
    pub(super) setup: [u8; 8],
    /// Control: bytes moved in the data stage.
    pub(super) bytes: usize,
}

impl Req {
    pub(super) const IDLE: Req = Req {
        addr: 0,
        ep: 0,
        kind: EndpointType::Control,
        mps: 8,
        speed: Speed::Full,
        dir_in: false,
        len: 0,
        pid: Pid::Data0,
        periodic: false,
        interval: 1,
        stage: Stage::None,
        setup: [0; 8],
        bytes: 0,
    };

    pub(super) fn new(
        dev: &Device,
        ep: u8,
        kind: EndpointType,
        mps: u16,
        dir_in: bool,
        len: usize,
    ) -> Self {
        Req {
            addr: dev.address,
            ep,
            kind,
            mps: mps.max(1),
            speed: dev.speed,
            dir_in,
            len,
            ..Req::IDLE
        }
    }

    pub(super) fn periodic_in(
        dev: &Device,
        ep: &EndpointDescriptor,
        len: usize,
        periodic: bool,
    ) -> Self {
        let mut r = Req::new(
            dev,
            ep.number(),
            EndpointType::Interrupt,
            ep.max_packet_size,
            true,
            len,
        );
        r.pid = dev.toggles[toggle_index(ep.number(), true)];
        r.periodic = periodic;
        r.interval = interval_frames(dev.speed, ep.interval);
        r
    }
}

/// Channel register values for the current stage of a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct StageParams {
    pub(super) dir_in: bool,
    pub(super) pid: Pid,
    /// HCTSIZ.XFERSIZE (IN: whole packets).
    pub(super) len: usize,
    pub(super) packets: u32,
    /// Offset of the data in the channel's bounce buffer.
    pub(super) offset: usize,
}

pub(super) fn stage_params(r: &Req) -> StageParams {
    let data = |dir_in: bool, pid: Pid, len: usize| {
        let mps = r.mps.max(1) as usize;
        let len = programmed_len(len, r.mps, dir_in);
        StageParams {
            dir_in,
            pid,
            len,
            packets: (len.div_ceil(mps).max(1) as u32).min(MAX_PACKETS),
            offset: 0,
        }
    };
    match r.stage {
        Stage::None => data(r.dir_in, r.pid, r.len),
        Stage::Setup => StageParams {
            dir_in: false,
            pid: Pid::Setup,
            len: 8,
            packets: 1,
            offset: SETUP_OFF,
        },
        Stage::Data => data(r.dir_in, Pid::Data1, r.len),
        // Status: zero-length packet in the opposite direction of the data
        // stage, IN if there was none; always DATA1.
        Stage::Status => data(!(r.dir_in && r.len > 0), Pid::Data1, 0),
    }
}

/// IN transfers are programmed in whole packets.
pub(super) fn programmed_len(len: usize, mps: u16, dir_in: bool) -> usize {
    let mps = mps.max(1) as usize;
    if dir_in {
        len.div_ceil(mps).max(1) * mps
    } else {
        len
    }
}

/// Polling period of an interrupt endpoint in frames (FS/LS: ms) or
/// microframes (HS: 2^(bInterval-1)).
pub(super) fn interval_frames(speed: Speed, b_interval: u8) -> u16 {
    match speed {
        Speed::High => 1u16 << (b_interval.clamp(1, 16) - 1).min(15),
        _ => (b_interval as u16).max(1),
    }
}

pub(super) fn toggle_index(ep: u8, is_in: bool) -> usize {
    (ep as usize & 15) + if is_in { 16 } else { 0 }
}

/// Channel state, shared with the interrupt handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ChanState {
    Free,
    /// Programmed and enabled; waiting for CHHLTD.
    Active,
    /// Interrupt IN after a NAK: restart at this frame number.
    WaitFrame(u16),
    /// Finished: result and the data PID for the next transfer.
    Done(Result<usize, Error>, Pid),
    /// Did not halt after a disable; never reused.
    Stuck,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Chan {
    pub(super) state: ChanState,
    pub(super) generation: u16,
    pub(super) req: Req,
    pub(super) retries: u8,
    pub(super) cancel: bool,
}

impl Chan {
    pub(super) const FREE: Chan = Chan {
        state: ChanState::Free,
        generation: 0,
        req: Req::IDLE,
        retries: 0,
        cancel: false,
    };
}

/// First free channel.
pub(super) fn alloc(chans: &[Chan]) -> Option<usize> {
    chans.iter().position(|c| c.state == ChanState::Free)
}

/// What happens after a channel halted (pure, see tests).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Next {
    /// Program the (next) stage again.
    Restart,
    /// Wait for a later frame (interrupt IN NAK).
    Later,
    /// Finished.
    Done(Result<usize, Error>, Pid),
}

/// Decides the next step of a channel from HCINT and HCTSIZ after CHHLTD.
/// Updates `c.req` (stage, bytes) and `c.retries`.
pub(super) fn on_halt(c: &mut Chan, int: u32, tsiz: u32) -> Next {
    if c.cancel {
        return Next::Done(Err(Error::Timeout), c.req.pid);
    }
    let p = stage_params(&c.req);
    match classify(int) {
        Ok(()) => {
            let left = (tsiz & HCTSIZ_XFERSIZE_MASK) as usize;
            let moved = if p.dir_in {
                p.len.saturating_sub(left)
            } else {
                p.len
            };
            c.retries = 0;
            match c.req.stage {
                Stage::None => Next::Done(
                    Ok(moved.min(c.req.len)),
                    Pid::from_bits(tsiz >> HCTSIZ_PID_SHIFT),
                ),
                Stage::Setup => {
                    c.req.stage = if c.req.len > 0 {
                        Stage::Data
                    } else {
                        Stage::Status
                    };
                    Next::Restart
                }
                Stage::Data => {
                    c.req.bytes = moved.min(c.req.len);
                    c.req.stage = Stage::Status;
                    Next::Restart
                }
                Stage::Status => Next::Done(Ok(c.req.bytes), c.req.pid),
            }
        }
        Err(Fail(Error::Nak)) if c.req.periodic => Next::Later,
        Err(Retry) if c.retries < 3 => {
            c.retries += 1;
            Next::Restart
        }
        Err(Retry) => Next::Done(Err(Error::Transaction), c.req.pid),
        Err(Fail(e)) => Next::Done(Err(e), c.req.pid),
    }
}

pub(super) enum Outcome {
    Retry,
    Fail(Error),
}
use Outcome::{Fail, Retry};

/// Maps the halt reason in HCINT to a result (EDK2 `Wait4Chhltd`). Checked
/// in this order: AHB error, STALL, babble, data toggle error, transfer
/// complete, transaction error or frame overrun (retried), NAK. A halt
/// with no reason bit is restarted, as Circle does.
pub(super) fn classify(int: u32) -> Result<(), Outcome> {
    if int & HCINT_AHBERR != 0 {
        Err(Fail(Error::Ahb))
    } else if int & HCINT_STALL != 0 {
        Err(Fail(Error::Stall))
    } else if int & HCINT_BBLERR != 0 {
        Err(Fail(Error::Babble))
    } else if int & HCINT_DATATGLERR != 0 {
        Err(Fail(Error::DataToggle))
    } else if int & HCINT_XFERCOMP != 0 {
        Ok(())
    } else if int & (HCINT_XACTERR | HCINT_FRMOVRUN) != 0 {
        Err(Retry)
    } else if int & HCINT_NAK != 0 {
        Err(Fail(Error::Nak))
    } else {
        // CHHLTD alone: restart the transaction (Circle).
        Err(Retry)
    }
}
