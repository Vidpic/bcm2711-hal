//! VideoCore mailbox property interface (channel 8): board information,
//! clocks, power domains, temperature, voltages, OTP, EDID, firmware GPIOs,
//! GPU memory and more.
//!
//! Single-tag requests go through [`call`]; requests whose tags must be
//! processed together (the framebuffer allocation, see
//! [`crate::framebuffer`]) through [`PropertyMessage`]. Each call cleans
//! the message from the data cache, posts its bus address and waits for the
//! reply (at most 100 ms). Calls are serialised by a critical section, so
//! the mailbox can be used from any core.
//!
//! The tag list follows Linux' `include/soc/bcm2835/raspberrypi-firmware.h`
//! (Raspberry Pi kernel) and U-Boot's `arch/arm/mach-bcm283x`; the tag
//! payloads follow the Linux drivers using them (cited per function) and
//! the Raspberry Pi firmware wiki ("Mailbox property interface"). None of
//! this is part of the BCM2711 datasheet.

mod board;
mod clocks;
mod gpu_mem;
mod message;
mod peripherals;
mod power;

#[cfg(test)]
mod tests;

pub use board::*;
pub use clocks::*;
pub use gpu_mem::*;
pub use message::{MAX_VALUE_WORDS, PropertyMessage, TagHandle, call};
use message::{get_second, get1};
pub use peripherals::*;
pub use power::*;

/// Property tags.
#[allow(missing_docs)]
pub mod tag {
    pub const FIRMWARE_REVISION: u32 = 0x0000_0001;
    pub const FIRMWARE_VARIANT: u32 = 0x0000_0002;
    pub const FIRMWARE_HASH: u32 = 0x0000_0003;
    pub const BOARD_MODEL: u32 = 0x0001_0001;
    pub const BOARD_REVISION: u32 = 0x0001_0002;
    pub const BOARD_MAC: u32 = 0x0001_0003;
    pub const BOARD_SERIAL: u32 = 0x0001_0004;
    pub const ARM_MEMORY: u32 = 0x0001_0005;
    pub const VC_MEMORY: u32 = 0x0001_0006;
    pub const GET_CLOCKS: u32 = 0x0001_0007;
    pub const GET_POWER_STATE: u32 = 0x0002_0001;
    pub const GET_TIMING: u32 = 0x0002_0002;
    pub const SET_POWER_STATE: u32 = 0x0002_8001;
    pub const GET_CLOCK_STATE: u32 = 0x0003_0001;
    pub const SET_CLOCK_STATE: u32 = 0x0003_8001;
    pub const GET_CLOCK_RATE: u32 = 0x0003_0002;
    pub const GET_CLOCK_RATE_MEASURED: u32 = 0x0003_0047;
    pub const SET_CLOCK_RATE: u32 = 0x0003_8002;
    pub const GET_MAX_CLOCK_RATE: u32 = 0x0003_0004;
    pub const GET_MIN_CLOCK_RATE: u32 = 0x0003_0007;
    pub const GET_VOLTAGE: u32 = 0x0003_0003;
    pub const GET_MAX_VOLTAGE: u32 = 0x0003_0005;
    pub const GET_MIN_VOLTAGE: u32 = 0x0003_0008;
    pub const GET_TEMPERATURE: u32 = 0x0003_0006;
    pub const GET_TURBO: u32 = 0x0003_0009;
    pub const SET_TURBO: u32 = 0x0003_8009;
    pub const GET_MAX_TEMPERATURE: u32 = 0x0003_000A;
    pub const ALLOCATE_MEMORY: u32 = 0x0003_000C;
    pub const LOCK_MEMORY: u32 = 0x0003_000D;
    pub const UNLOCK_MEMORY: u32 = 0x0003_000E;
    pub const RELEASE_MEMORY: u32 = 0x0003_000F;
    pub const GET_EDID_BLOCK: u32 = 0x0003_0020;
    pub const GET_CUSTOMER_OTP: u32 = 0x0003_0021;
    pub const SET_CUSTOMER_OTP: u32 = 0x0003_8021;
    pub const GET_EDID_BLOCK_DISPLAY: u32 = 0x0003_0023;
    pub const GET_DOMAIN_STATE: u32 = 0x0003_0030;
    pub const SET_DOMAIN_STATE: u32 = 0x0003_8030;
    pub const GET_GPIO_STATE: u32 = 0x0003_0041;
    pub const SET_GPIO_STATE: u32 = 0x0003_8041;
    pub const SET_SDHOST_CLOCK: u32 = 0x0003_8042;
    pub const GET_GPIO_CONFIG: u32 = 0x0003_0043;
    pub const SET_GPIO_CONFIG: u32 = 0x0003_8043;
    pub const GET_THROTTLED: u32 = 0x0003_0046;
    pub const NOTIFY_REBOOT: u32 = 0x0003_0048;
    pub const GET_POE_HAT_VAL: u32 = 0x0003_0049;
    /// As Linux' `raspberrypi-firmware.h` (used by the PoE HAT PWM driver);
    /// EDK2's `RpiMbox.h` lists 0x0003_0050 but never uses it.
    pub const SET_POE_HAT_VAL: u32 = 0x0003_8049;
    /// VideoCore system timer counter (Linux and EDK2 headers; no
    /// wrapper: the ARM reads the system timer directly).
    pub const GET_STC: u32 = 0x0003_000B;
    /// Firmware-mediated peripheral register read/write (Linux and EDK2
    /// headers; request layout undocumented, no wrapper).
    pub const GET_PERIPH_REG: u32 = 0x0003_0045;
    /// See [`GET_PERIPH_REG`].
    pub const SET_PERIPH_REG: u32 = 0x0003_8045;
    pub const NOTIFY_XHCI_RESET: u32 = 0x0003_0058;
    pub const GET_REBOOT_FLAGS: u32 = 0x0003_0064;
    pub const SET_REBOOT_FLAGS: u32 = 0x0003_8064;
    /// Not in the Linux header; used by `rpi-otp-private-key`.
    pub const GET_PRIVATE_KEY: u32 = 0x0003_0081;
    pub const FRAMEBUFFER_ALLOCATE: u32 = 0x0004_0001;
    pub const FRAMEBUFFER_BLANK: u32 = 0x0004_0002;
    pub const FRAMEBUFFER_GET_PHYSICAL_WIDTH_HEIGHT: u32 = 0x0004_0003;
    pub const FRAMEBUFFER_GET_VIRTUAL_WIDTH_HEIGHT: u32 = 0x0004_0004;
    pub const FRAMEBUFFER_GET_DEPTH: u32 = 0x0004_0005;
    pub const FRAMEBUFFER_GET_PIXEL_ORDER: u32 = 0x0004_0006;
    pub const FRAMEBUFFER_GET_ALPHA_MODE: u32 = 0x0004_0007;
    pub const FRAMEBUFFER_GET_PITCH: u32 = 0x0004_0008;
    pub const FRAMEBUFFER_GET_VIRTUAL_OFFSET: u32 = 0x0004_0009;
    pub const FRAMEBUFFER_GET_OVERSCAN: u32 = 0x0004_000A;
    pub const FRAMEBUFFER_GET_PALETTE: u32 = 0x0004_000B;
    pub const FRAMEBUFFER_GET_NUM_DISPLAYS: u32 = 0x0004_0013;
    pub const FRAMEBUFFER_GET_DISPLAY_ID: u32 = 0x0004_0016;
    pub const FRAMEBUFFER_RELEASE: u32 = 0x0004_8001;
    pub const FRAMEBUFFER_SET_PHYSICAL_WIDTH_HEIGHT: u32 = 0x0004_8003;
    pub const FRAMEBUFFER_SET_VIRTUAL_WIDTH_HEIGHT: u32 = 0x0004_8004;
    pub const FRAMEBUFFER_SET_DEPTH: u32 = 0x0004_8005;
    pub const FRAMEBUFFER_SET_PIXEL_ORDER: u32 = 0x0004_8006;
    pub const FRAMEBUFFER_SET_ALPHA_MODE: u32 = 0x0004_8007;
    pub const FRAMEBUFFER_SET_VIRTUAL_OFFSET: u32 = 0x0004_8009;
    pub const FRAMEBUFFER_SET_OVERSCAN: u32 = 0x0004_800A;
    pub const FRAMEBUFFER_SET_PALETTE: u32 = 0x0004_800B;
    pub const FRAMEBUFFER_SET_VSYNC: u32 = 0x0004_800E;
    pub const FRAMEBUFFER_SET_BACKLIGHT: u32 = 0x0004_800F;
    pub const FRAMEBUFFER_SET_DISPLAY_NUM: u32 = 0x0004_8013;
    pub const GET_COMMAND_LINE: u32 = 0x0005_0001;
    pub const GET_DMA_CHANNELS: u32 = 0x0006_0001;
}

/// Errors of a mailbox call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// No reply within 100 ms.
    Timeout,
    /// The firmware could not parse the request.
    ParseError,
    /// The firmware did not answer the tag (unknown tag or bad value).
    TagNotHandled(u32),
    /// The request or response does not fit the buffer.
    TooLong,
    /// The firmware answered, but reported a failure in the payload (e.g.
    /// a non-zero status word, an EDID block that does not exist, a
    /// framebuffer it could not allocate).
    Failed(u32),
}
