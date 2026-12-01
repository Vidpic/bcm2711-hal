//! Register offsets and bits, R1/OCR bits, command encoding and clock dividers.

// --- Registers (SD Host Controller Simplified Specification 3.00) ---------

pub(super) const BLKSIZECNT: usize = 0x04;
pub(super) const ARGUMENT: usize = 0x08;
pub(super) const CMDTM: usize = 0x0C;
pub(super) const RESP0: usize = 0x10;
pub(super) const DATA: usize = 0x20;
pub(super) const PRESENT_STATE: usize = 0x24;
pub(super) const HOST_CTRL_WORD: usize = 0x28;
pub(super) const CLOCK_WORD: usize = 0x2C;
pub(super) const INT_STATUS: usize = 0x30;
pub(super) const INT_ENABLE: usize = 0x34;
pub(super) const INT_SIGNAL: usize = 0x38;
pub(super) const CAPABILITIES: usize = 0x40;
pub(super) const SLOT_VERSION: usize = 0xFC;

// PRESENT_STATE
pub(super) const PS_CMD_INHIBIT: u32 = 1 << 0;
pub(super) const PS_DAT_INHIBIT: u32 = 1 << 1;
pub(super) const PS_DAT_ACTIVE: u32 = 1 << 2;
pub(super) const PS_CARD_INSERTED: u32 = 1 << 16;
pub(super) const PS_WRITE_ENABLED: u32 = 1 << 19;
pub(super) const PS_DAT0_LEVEL: u32 = 1 << 20;

// HOST_CONTROL (byte 0 of 0x28), POWER_CONTROL (byte 1)
pub(super) const HC_4BIT: u32 = 1 << 1;
pub(super) const HC_HIGH_SPEED: u32 = 1 << 2;
pub(super) const HC_8BIT: u32 = 1 << 5;
pub(super) const POWER_ON: u32 = 1 << 8;
pub(super) const POWER_330: u32 = 0b111 << 9;

// CLOCK_CONTROL (halfword 0 of 0x2C), TIMEOUT (byte 2), RESET (byte 3)
pub(super) const CLK_INT_EN: u32 = 1 << 0;
pub(super) const CLK_INT_STABLE: u32 = 1 << 1;
pub(super) const CLK_SD_EN: u32 = 1 << 2;
pub(super) const TIMEOUT_MAX: u32 = 0xE << 16;
pub(super) const RESET_ALL: u32 = 1 << 24;
pub(super) const RESET_CMD: u32 = 1 << 25;
pub(super) const RESET_DATA: u32 = 1 << 26;

// INT_STATUS
pub(super) const INT_CMD_DONE: u32 = 1 << 0;
pub(super) const INT_XFER_DONE: u32 = 1 << 1;
pub(super) const INT_WRITE_READY: u32 = 1 << 4;
pub(super) const INT_READ_READY: u32 = 1 << 5;
pub(super) const INT_ERROR: u32 = 1 << 15;
pub(super) const INT_ERROR_MASK: u32 = 0xFFFF_0000;
/// Error summary or any error bit (some cores set the bits first).
pub(super) const INT_ANY_ERROR: u32 = INT_ERROR | INT_ERROR_MASK;
/// Everything except the card interrupt (bit 8), which would latch on
/// SDIO cards.
pub(super) const INT_ENABLE_ALL: u32 = 0xFFFF_FEFF;

// CAPABILITIES
pub(super) const CAP_8BIT: u32 = 1 << 18;
pub(super) const CAP_HIGH_SPEED: u32 = 1 << 21;

// COMMAND register flags (upper half of CMDTM)
pub(super) const RESP_NONE: u32 = 0b00;
pub(super) const RESP_136: u32 = 0b01;
pub(super) const RESP_48: u32 = 0b10;
pub(super) const RESP_48_BUSY: u32 = 0b11;
pub(super) const CMD_CRC: u32 = 1 << 3;
pub(super) const CMD_INDEX: u32 = 1 << 4;
pub(super) const CMD_DATA: u32 = 1 << 5;

// TRANSFER_MODE (lower half of CMDTM)
pub(super) const TM_BLOCK_COUNT_EN: u32 = 1 << 1;
pub(super) const TM_AUTO_CMD12: u32 = 1 << 2;
pub(super) const TM_READ: u32 = 1 << 4;
pub(super) const TM_MULTI: u32 = 1 << 5;

/// Card status (R1) bits that mean the command failed.
pub(super) const R1_ERRORS: u32 = 0xFDF9_8088;
pub(super) const R1_READY_FOR_DATA: u32 = 1 << 8;
pub(super) const R1_STATE_TRAN: u32 = 4;
pub(super) const R1_SWITCH_ERROR: u32 = 1 << 7;

/// OCR voltage window 2.7-3.6 V.
pub(super) const OCR_VOLTAGES: u32 = 0x00FF_8000;
pub(super) const OCR_BUSY_DONE: u32 = 1 << 31;
pub(super) const OCR_HCS: u32 = 1 << 30;

/// Block length.
pub const BLOCK_LEN: usize = 512;

/// Response formats.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Resp {
    None,
    R1,
    R1b,
    R2,
    R3,
}

impl Resp {
    pub(super) const fn flags(self) -> u32 {
        match self {
            Resp::None => RESP_NONE,
            Resp::R1 => RESP_48 | CMD_CRC | CMD_INDEX,
            Resp::R1b => RESP_48_BUSY | CMD_CRC | CMD_INDEX,
            Resp::R2 => RESP_136 | CMD_CRC,
            Resp::R3 => RESP_48,
        }
    }
}

/// A data phase of a command.
#[derive(Clone, Copy)]
pub(super) struct DataSetup {
    pub(super) block_size: u32,
    pub(super) blocks: u32,
    pub(super) read: bool,
}

/// SDHCI clock control field and resulting rate for `target_hz` from
/// `base_hz`. Version 3 controllers (`v3`) have a 10-bit divider N giving
/// base / 2N (N = 0: base); older ones a power of two 1..=256.
pub const fn clock_divider(base_hz: u32, target_hz: u32, v3: bool) -> (u32, u32) {
    if target_hz == 0 {
        return (0, 0);
    }
    if v3 {
        if base_hz <= target_hz {
            return (0, base_hz);
        }
        let mut n = base_hz.div_ceil(2 * target_hz);
        if n > 1023 {
            n = 1023;
        }
        let field = ((n & 0xFF) << 8) | (((n >> 8) & 0x3) << 6);
        (field, base_hz / (2 * n))
    } else {
        let mut d = 1u32;
        while d < 256 && base_hz / d > target_hz {
            d *= 2;
        }
        ((d / 2) << 8, base_hz / d)
    }
}

/// Byte offset and shift of a sub-word register.
pub(super) const fn word_of(reg: usize) -> (usize, u32) {
    (reg & !3, ((reg & 3) * 8) as u32)
}
