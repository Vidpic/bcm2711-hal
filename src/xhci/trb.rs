//! Transfer request blocks: layout, types, completion codes, constructors.

use crate::usb_host::SetupPacket;

// ---------------------------------------------------------------------------
// TRBs (xHCI 1.2, 6.4)

/// A transfer request block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct Trb {
    /// Parameter (pointer or immediate data).
    pub param: u64,
    /// Status (lengths, completion code).
    pub status: u32,
    /// Control (cycle bit, flags, type).
    pub control: u32,
}

/// TRB types.
#[allow(missing_docs)]
pub mod trb_type {
    pub const NORMAL: u32 = 1;
    pub const SETUP: u32 = 2;
    pub const DATA: u32 = 3;
    pub const STATUS: u32 = 4;
    pub const LINK: u32 = 6;
    pub const NOOP: u32 = 8;
    pub const ENABLE_SLOT: u32 = 9;
    pub const DISABLE_SLOT: u32 = 10;
    pub const ADDRESS_DEVICE: u32 = 11;
    pub const CONFIGURE_ENDPOINT: u32 = 12;
    pub const EVALUATE_CONTEXT: u32 = 13;
    pub const RESET_ENDPOINT: u32 = 14;
    pub const STOP_ENDPOINT: u32 = 15;
    pub const SET_TR_DEQUEUE: u32 = 16;
    pub const NOOP_COMMAND: u32 = 23;
    pub const TRANSFER_EVENT: u32 = 32;
    pub const COMMAND_COMPLETION: u32 = 33;
    pub const PORT_STATUS_CHANGE: u32 = 34;
    pub const HOST_CONTROLLER: u32 = 37;
}

pub(super) const TRB_CYCLE: u32 = 1 << 0;
pub(super) const TRB_TC: u32 = 1 << 1; // link: toggle cycle
const TRB_ISP: u32 = 1 << 2;
pub(super) const TRB_CHAIN: u32 = 1 << 4;
const TRB_IOC: u32 = 1 << 5;
pub(super) const TRB_IDT: u32 = 1 << 6;
pub(super) const TRB_DIR_IN: u32 = 1 << 16;

/// Completion codes (xHCI 1.2, 6.4.5) used by the driver.
#[allow(missing_docs)]
pub mod cc {
    pub const SUCCESS: u8 = 1;
    pub const DATA_BUFFER: u8 = 2;
    pub const BABBLE: u8 = 3;
    pub const TRANSACTION: u8 = 4;
    pub const TRB: u8 = 5;
    pub const STALL: u8 = 6;
    pub const NO_SLOTS: u8 = 9;
    pub const SHORT_PACKET: u8 = 13;
    pub const CONTEXT_STATE: u8 = 19;
    pub const STOPPED: u8 = 26;
    pub const STOPPED_LENGTH_INVALID: u8 = 27;
}

const fn trb_kind(control: u32) -> u32 {
    (control >> 10) & 0x3F
}

pub(super) const fn with_type(kind: u32) -> u32 {
    kind << 10
}

impl Trb {
    /// Setup stage with the 8 SETUP bytes as immediate data.
    pub fn setup(setup: SetupPacket) -> Self {
        let trt = match (setup.length, setup.is_in()) {
            (0, _) => 0,
            (_, false) => 2,
            (_, true) => 3,
        };
        Self {
            param: u64::from_le_bytes(setup.to_bytes()),
            status: 8,
            control: with_type(trb_type::SETUP) | TRB_IDT | trt << 16,
        }
    }

    /// Data stage of `len` bytes at `addr`.
    pub fn data(addr: u64, len: u32, is_in: bool) -> Self {
        Self {
            param: addr,
            status: len & 0x1_FFFF,
            control: with_type(trb_type::DATA) | TRB_ISP | if is_in { TRB_DIR_IN } else { 0 },
        }
    }

    /// Status stage (direction opposite to the data stage; IN without
    /// data), interrupt on completion.
    pub fn status(data_in: bool, has_data: bool) -> Self {
        let dir_in = !(has_data && data_in);
        Self {
            param: 0,
            status: 0,
            control: with_type(trb_type::STATUS) | TRB_IOC | if dir_in { TRB_DIR_IN } else { 0 },
        }
    }

    /// Normal TRB (bulk/interrupt), the whole TD: ISP and IOC.
    pub fn normal(addr: u64, len: u32) -> Self {
        Self {
            param: addr,
            status: len & 0x1_FFFF,
            control: with_type(trb_type::NORMAL) | TRB_ISP | TRB_IOC,
        }
    }

    /// Command TRB of `kind` for `slot`.
    pub fn command(kind: u32, slot: u8, param: u64) -> Self {
        Self {
            param,
            status: 0,
            control: with_type(kind) | (slot as u32) << 24,
        }
    }

    /// Command TRB addressing endpoint `dci` of `slot`.
    pub fn endpoint_command(kind: u32, slot: u8, dci: u8, param: u64) -> Self {
        let mut t = Self::command(kind, slot, param);
        t.control |= (dci as u32 & 0x1F) << 16;
        t
    }

    /// TRB type.
    pub fn kind(&self) -> u32 {
        trb_kind(self.control)
    }

    /// Completion code of an event TRB.
    pub fn completion_code(&self) -> u8 {
        (self.status >> 24) as u8
    }

    /// Slot id of an event or command TRB.
    pub fn slot(&self) -> u8 {
        (self.control >> 24) as u8
    }

    /// Endpoint id (DCI) of a transfer event.
    pub fn endpoint(&self) -> u8 {
        ((self.control >> 16) & 0x1F) as u8
    }
}

/// Device context index of an endpoint address (EP0 = 1, OUT n = 2n,
/// IN n = 2n + 1).
pub const fn dci(endpoint_address: u8) -> u8 {
    let n = endpoint_address & 0xF;
    if n == 0 {
        1
    } else {
        2 * n + (endpoint_address >> 7)
    }
}
