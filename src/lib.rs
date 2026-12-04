//! Hardware abstraction layer for the Broadcom BCM2711, the SoC of the
//! Raspberry Pi 4, Pi 400 and Compute Module 4, for bare-metal AArch64.
//!
//! Drivers implement the [`embedded-hal`] 1.0 traits (digital, delay, I2C,
//! SPI, PWM), [`embedded-hal-nb`] serial and [`embedded-io`], so
//! platform-agnostic device drivers work on top of them. With the `async`
//! feature they also implement `embedded-hal-async` and
//! `embedded-io-async`.
//!
//! # Getting started
//!
//! ```ignore
//! #![no_std]
//! #![no_main]
//!
//! use bcm2711_hal::{self as hal, entry, pac};
//! use embedded_hal::delay::DelayNs;
//! use panic_halt as _;
//!
//! entry!(main);
//!
//! fn main() -> ! {
//!     let p = pac::Peripherals::take().unwrap();
//!     let pins = hal::gpio::Pins::new(p.GPIO);
//!     let mut led = pins.gpio42.into_push_pull_output(); // activity LED
//!     let mut delay = hal::arch_timer::Delay::new();
//!     loop {
//!         led.toggle();
//!         delay.delay_ms(500);
//!     }
//! }
//! ```
//!
//! Build for `aarch64-unknown-none`, link with `-Tlink.x` (see
//! `.cargo/config.toml`), convert to a raw image with `objcopy -O binary`
//! and boot it as `kernel8.img` with the `boot/config.txt` of this
//! repository.
//!
//! # Assumptions
//!
//! - Low peripheral mode (the default): peripherals at 0xFE00_0000.
//! - Booted by the VideoCore firmware with `arm_64bit=1`, image at 0x80000.
//! - Clocks as set in `boot/config.txt` (`core_freq` fixed, so the I2C,
//!   SPI and mini UART dividers stay valid; `init_uart_clock=48000000`).
//!
//! # Modules
//!
//! | Module | Peripheral |
//! |---|---|
//! | [`gpio`] | GPIO pins, events, pads |
//! | [`uart`] | PL011 UART0, 2, 3, 4, 5 |
//! | [`aux`] | mini UART (UART1), SPI1, SPI2 |
//! | [`spi`] | SPI0, 3, 4, 5, 6 masters |
//! | [`i2c`] | BSC I2C masters 0, 1, 3, 4, 5, 6 |
//! | [`pwm`] | PWM0, PWM1 |
//! | [`pcm`] | PCM / I2S |
//! | [`dma`] | DMA controller (normal, lite and DMA4 channels) |
//! | [`clocks`] | clock manager (GPCLK0-2, PWM, PCM, SMI, UART and EMMC clocks), firmware clocks |
//! | [`timer`] | system timer (1 MHz, alarms) |
//! | [`arch_timer`] | ARM generic timer (54 MHz), delay, per-core timer |
//! | [`time`] | `core::time` `Instant`, sleeps and delay on the generic timer, idle hook |
//! | [`arm_timer`] | SP804-style ARM timer |
//! | [`watchdog`] | PM watchdog, reset, reset reason |
//! | [`rng`] | RNG200 hardware random number generator |
//! | [`interrupt`] | GIC-400, interrupt handlers |
//! | [`arm_local`] | core mailboxes, local timer |
//! | [`mailbox`] | VideoCore property interface (board info, clocks, power, temperature) |
//! | [`otp`] | OTP rows (read-only, direct) |
//! | [`multicore`] | starting cores 1-3, reusing them, an executor per core |
//! | [`cache`] | data cache maintenance |
//! | [`sdhci`] | SD cards / eMMC (EMMC2, Arasan EMMC) |
//! | [`fat`] | sectors of a file on the FAT boot partition, read-only, for in-place writes |
//! | [`pcie`] | PCIe root complex, enumeration, VL805 |
//! | [`framebuffer`] | firmware framebuffer, text console |
//! | [`firmware_gpio`] | firmware-owned expander GPIOs |
//! | [`avs`] | SoC temperature sensor |
//! | [`bsc_slave`] | I2C / SPI slave |
//! | [`smi`] | secondary memory interface (parallel bus) |
//! | [`legacy_irq`] | ARMC legacy interrupt controller |
//! | [`pmu`] | CPU performance counters |
//! | [`power`] | low-power waits (WFE, event stream), CPU load, ARM clock, frequency governor |
//! | [`system`] | reboot, reboot into a partition, tryboot, power off |
//! | [`update`] | A/B OS updates (`autoboot.txt` or kernel slot files, tryboot), bootloader update files, SHA-256 |
//! | [`eeprom`] | bootloader SPI EEPROM, read-only (JEDEC ID, config, version) |
//! | `usb` | USB 2.0 device (DWC2), `usb` feature |
//! | `usb_host` | USB 2.0 host on the DWC2 (one device, polled or interrupt-driven), `usb-host` feature |
//! | `xhci` | USB 3 host on a PCIe xHCI controller (VL805, CM4 PCIe cards): root ports and hubs, control/bulk/interrupt, mass storage, `xhci` feature |
//! | `ethernet` | GENET Ethernet, `ethernet` feature; `smoltcp` device with the `smoltcp` feature, `embassy-net` driver with the `embassy-net` feature |
//! | `embassy` | `embassy-time` driver, an executor per core that sleeps in WFE, `embassy-time` / `embassy-executor` features |
//! | `asynch` | helpers of the `embedded-hal-async` / `embedded-io-async` drivers (GPIO, UART, mini UART, I2C, SPI, delay), `async` feature |
//!
//! [`embedded-hal`]: https://docs.rs/embedded-hal
//! [`embedded-hal-nb`]: https://docs.rs/embedded-hal-nb
//! [`embedded-io`]: https://docs.rs/embedded-io

#![no_std]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod arch;
pub mod arch_timer;
pub mod arm_local;
pub mod arm_timer;
#[cfg(any(feature = "async", feature = "embassy-usb"))]
pub mod asynch;
// `aux` is a reserved file name on Windows, so the files live elsewhere.
#[path = "auxiliary/mod.rs"]
pub mod aux;
pub mod avs;
pub mod bsc_slave;
pub mod cache;
pub mod clocks;
pub mod dma;
pub mod eeprom;
pub mod fat;
pub mod firmware_gpio;
pub mod framebuffer;
pub mod gpio;
pub mod i2c;
pub mod interrupt;
pub mod legacy_irq;
pub mod mailbox;
pub mod otp;
pub mod pac;
pub mod pcie;
pub mod pcm;
pub mod pmu;
pub mod power;
pub mod pwm;
pub mod rng;
pub mod sdhci;
pub mod smi;
pub mod spi;
pub mod system;
pub mod time;
pub mod timer;
pub mod typelevel;
pub mod uart;
pub mod update;
pub mod watchdog;

#[cfg(all(feature = "heap", feature = "rt", target_arch = "aarch64"))]
pub mod heap;
#[cfg(all(feature = "heap", not(feature = "rt"), target_arch = "aarch64"))]
compile_error!("feature `heap` needs `rt`, which provides the heap region");
#[cfg(feature = "rt")]
pub mod multicore;
#[cfg(feature = "rt")]
pub mod rt;

#[cfg(all(feature = "critical-section-impl", target_arch = "aarch64"))]
mod critical_section_impl;
#[cfg(all(
    feature = "critical-section-single-core",
    not(feature = "critical-section-impl"),
    target_arch = "aarch64"
))]
mod critical_section_single_core;

#[cfg(all(
    feature = "critical-section-single-core",
    feature = "critical-section-impl"
))]
compile_error!(
    "features `critical-section-impl` and `critical-section-single-core` are mutually \
     exclusive; disable default features to use the single-core one"
);

#[cfg(feature = "ethernet")]
pub mod ethernet;

#[cfg(feature = "embassy-time")]
pub mod embassy;

#[cfg(feature = "usb")]
pub mod usb;
#[cfg(feature = "usb-host")]
pub mod usb_host;
#[cfg(feature = "xhci")]
pub mod xhci;

pub use fugit;

/// Commonly used traits.
pub mod prelude {
    pub use crate::timer::Alarm as _;
    pub use embedded_hal::delay::DelayNs as _;
    pub use embedded_hal::digital::{InputPin as _, OutputPin as _, StatefulOutputPin as _};
    pub use embedded_hal::i2c::I2c as _;
    pub use embedded_hal::pwm::SetDutyCycle as _;
    pub use embedded_hal::spi::SpiBus as _;
    pub use embedded_hal_nb::serial::{Read as _, Write as _};
    pub use fugit::{ExtU32 as _, ExtU64 as _, RateExtU32 as _};
}
