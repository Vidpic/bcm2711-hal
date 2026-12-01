//! Peripheral access: base addresses, a raw register handle and the
//! [`Peripherals`] singleton.
//!
//! Addresses are ARM physical addresses in the default "low peripheral"
//! mode (`arm_peri_high` not set in config.txt): the main peripherals from
//! 0xFC00_0000, the ARM-local block (incl. the GIC-400) from 0xFF80_0000.
//! The datasheet lists legacy bus addresses (0x7Exx_xxxx); the ARM sees
//! those at 0xFExx_xxxx. DMA engines need the bus address, see
//! [`bus_address`].
//!
//! There is no SVD file for the BCM2711, so drivers access registers by
//! offset through [`Mmio`] instead of generated register structs.

use core::marker::PhantomData;

/// Start of the main peripheral window (legacy bus address 0x7C00_0000).
pub const PERIPHERAL_BASE: usize = 0xFC00_0000;

/// A 32-bit memory-mapped register block at a fixed address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mmio {
    base: usize,
}

impl Mmio {
    /// Creates a handle for the register block at `base`.
    pub const fn new(base: usize) -> Self {
        Self { base }
    }

    /// Base address of the block.
    pub const fn base(self) -> usize {
        self.base
    }

    /// Reads the register at byte offset `offset`.
    #[inline(always)]
    pub fn read(self, offset: usize) -> u32 {
        // SAFETY: `base` is a peripheral block mapped as device memory.
        unsafe { core::ptr::read_volatile((self.base + offset) as *const u32) }
    }

    /// Writes the register at byte offset `offset`.
    #[inline(always)]
    pub fn write(self, offset: usize, value: u32) {
        // SAFETY: `base` is a peripheral block mapped as device memory.
        unsafe { core::ptr::write_volatile((self.base + offset) as *mut u32, value) }
    }

    /// Read-modify-write of the bits in `mask`. Not atomic: callers that
    /// share a register across cores or with interrupt handlers wrap this
    /// in a critical section.
    #[inline(always)]
    pub fn modify(self, offset: usize, mask: u32, value: u32) {
        let old = self.read(offset);
        self.write(offset, (old & !mask) | (value & mask));
    }

    /// Sets the bits in `bits` (read-modify-write).
    #[inline(always)]
    pub fn set_bits(self, offset: usize, bits: u32) {
        self.modify(offset, bits, bits);
    }

    /// Clears the bits in `bits` (read-modify-write).
    #[inline(always)]
    pub fn clear_bits(self, offset: usize, bits: u32) {
        self.modify(offset, bits, 0);
    }
}

/// A peripheral instance with a fixed register base.
pub trait Peripheral {
    /// ARM physical address of the register block.
    const BASE: usize;

    /// Register handle.
    fn regs() -> Mmio {
        Mmio::new(Self::BASE)
    }
}

/// Converts an ARM physical address of a main peripheral (0xFC00_0000 to
/// 0xFF7F_FFFF) or of RAM in the first GiB to the legacy bus address DMA
/// engines and the VideoCore use: peripherals at 0x7Cxx_xxxx-0x7Fxx_xxxx,
/// RAM through the uncached alias at 0xC000_0000.
///
/// Returns `None` for addresses the legacy DMA cannot reach (RAM above
/// 1 GiB, ARM-local registers).
pub const fn bus_address(phys: usize) -> Option<u32> {
    if phys >= PERIPHERAL_BASE && phys < 0xFF80_0000 {
        Some((phys - PERIPHERAL_BASE + 0x7C00_0000) as u32)
    } else if phys < 0x4000_0000 {
        Some(phys as u32 | 0xC000_0000)
    } else {
        None
    }
}

macro_rules! peripherals {
    ($($(#[$m:meta])* $name:ident: $base:expr,)*) => {
        $(
            $(#[$m])*
            #[allow(non_camel_case_types, clippy::upper_case_acronyms)]
            #[derive(Debug)]
            pub struct $name {
                _marker: PhantomData<*const ()>,
            }

            impl Peripheral for $name {
                const BASE: usize = $base;
            }

            impl $name {
                /// Register base (ARM physical address).
                pub const BASE: usize = $base;

                /// Creates the handle out of thin air.
                ///
                /// # Safety
                /// The caller must make sure no other owner of this
                /// peripheral exists, or that sharing it is harmless.
                pub const unsafe fn steal() -> Self {
                    Self { _marker: PhantomData }
                }
            }

            // SAFETY: the handle is a token; access is through MMIO.
            unsafe impl Send for $name {}
        )*

        /// All peripherals, each owned at most once.
        #[allow(non_snake_case)]
        #[derive(Debug)]
        pub struct Peripherals {
            $(
                $(#[$m])*
                pub $name: $name,
            )*
        }

        impl Peripherals {
            /// Returns the peripherals the first time it is called, `None`
            /// afterwards.
            pub fn take() -> Option<Self> {
                critical_section::with(|_| {
                    // SAFETY: inside a critical section.
                    unsafe {
                        if TAKEN {
                            None
                        } else {
                            TAKEN = true;
                            Some(Self::steal())
                        }
                    }
                })
            }

            /// Returns the peripherals without checking.
            ///
            /// # Safety
            /// Creates aliasing handles if called more than once or after
            /// [`Peripherals::take`].
            pub unsafe fn steal() -> Self {
                Self {
                    $($name: unsafe { $name::steal() },)*
                }
            }
        }
    };
}

static mut TAKEN: bool = false;

peripherals! {
    /// System timer: free-running 1 MHz counter with four compare channels.
    SYSTIMER: 0xFE00_3000,
    /// DMA controller, channels 0-14 (channel 15 belongs to the VPU; its
    /// datasheet address 0x7EE0_5000 mirrors the BSC blocks from the ARM).
    DMA: 0xFE00_7000,
    /// ARM-side block (ARMC): legacy interrupt controller at +0x200, the
    /// SP804-like ARM timer at +0x400.
    ARMC: 0xFE00_B000,
    /// VideoCore mailbox (ARM <-> VPU), property channel 8.
    MBOX: 0xFE00_B880,
    /// Power management: watchdog, reset control, GPIO pad control.
    PM: 0xFE10_0000,
    /// Clock manager (CPRMAN): general purpose, PWM and PCM clocks.
    CM: 0xFE10_1000,
    /// Hardware random number generator (RNG200).
    RNG: 0xFE10_4000,
    /// GPIO controller, pins 0-57.
    GPIO: 0xFE20_0000,
    /// PL011 UART0.
    UART0: 0xFE20_1000,
    /// PL011 UART2.
    UART2: 0xFE20_1400,
    /// PL011 UART3.
    UART3: 0xFE20_1600,
    /// PL011 UART4.
    UART4: 0xFE20_1800,
    /// PL011 UART5.
    UART5: 0xFE20_1A00,
    /// Legacy SD host controller (SDHOST), not used for the SD slot on the
    /// BCM2711 boards.
    SDHOST: 0xFE20_2000,
    /// PCM / I2S audio interface.
    PCM: 0xFE20_3000,
    /// SPI0 master.
    SPI0: 0xFE20_4000,
    /// SPI3 master.
    SPI3: 0xFE20_4600,
    /// SPI4 master.
    SPI4: 0xFE20_4800,
    /// SPI5 master.
    SPI5: 0xFE20_4A00,
    /// SPI6 master.
    SPI6: 0xFE20_4C00,
    /// BSC (I2C) master 0.
    I2C0: 0xFE20_5000,
    /// BSC (I2C) master 1.
    I2C1: 0xFE80_4000,
    /// BSC (I2C) master 3.
    I2C3: 0xFE20_5600,
    /// BSC (I2C) master 4.
    I2C4: 0xFE20_5800,
    /// BSC (I2C) master 5. The BCM2711 datasheet (and Circle) give
    /// 0x7E20_5A80, Linux' device tree 0x7E20_5A00 with a 0x200 window
    /// (the `i2c5` overlay used on Pi 4 boards). Both are in use on real
    /// hardware, so the BSC registers most likely repeat within the window;
    /// this crate follows Linux. Zephyr's `bcm2711.dtsi` also uses
    /// 0xFE20_5A00, so it is Linux + Zephyr against datasheet + Circle; the
    /// VideoCore firmware does not touch I2C3-6 at all.
    I2C5: 0xFE20_5A00,
    /// BSC (I2C) master 6.
    I2C6: 0xFE20_5C00,
    /// PWM0 (two channels).
    PWM0: 0xFE20_C000,
    /// PWM1 (two channels).
    PWM1: 0xFE20_C800,
    /// Auxiliaries: mini UART (UART1), SPI1, SPI2.
    AUX: 0xFE21_5000,
    /// OTP controller (one-time programmable rows; see `otp`). Not in the
    /// BCM2711 datasheet; Broadcom's BCM2708 `otp.h` and the firmware use
    /// 0x7E20_F000.
    OTP: 0xFE20_F000,
    /// I2C / SPI slave (BSC slave), documented in the BCM2835 datasheet.
    BSC_SLAVE: 0xFE21_4000,
    /// Arasan SDHCI controller (EMMC, "emmc1"): SDIO WiFi on the Pi 4B,
    /// routable to GPIO 22-27 / 34-39.
    EMMC: 0xFE30_0000,
    /// SDHCI controller EMMC2: the SD card slot (Pi 4B) or the eMMC (CM4).
    EMMC2: 0xFE34_0000,
    /// Secondary memory interface (SMI): parallel 8/9/16/18-bit bus.
    SMI: 0xFE60_0000,
    /// Synopsys DWC2 USB 2.0 OTG controller.
    USB: 0xFE98_0000,
    /// Broadcom STB PCIe 2.0 root complex (one lane). Outbound memory
    /// window at 0x6_0000_0000 (map it with `rt::mmu::map_device_gib`).
    PCIE: 0xFD50_0000,
    /// AVS monitor (temperature sensor at +0x200).
    AVS: 0xFD5D_2000,
    /// GENET v5 Ethernet MAC.
    GENET: 0xFD58_0000,
    /// ARM-local block: core mailboxes, local timer, interrupt routing.
    ARM_LOCAL: 0xFF80_0000,
    /// GIC-400 interrupt controller (distributor +0x1000, CPU interface
    /// +0x2000).
    GIC: 0xFF84_0000,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bus_addresses() {
        assert_eq!(bus_address(0xFE20_1000), Some(0x7E20_1000));
        assert_eq!(bus_address(0x0010_0000), Some(0xC010_0000));
        assert_eq!(bus_address(0x4000_0000), None);
        assert_eq!(bus_address(0xFF84_0000), None);
    }
}
