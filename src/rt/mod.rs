//! Boot runtime (`rt` feature): `_start`, EL2 -> EL1, stacks, BSS, MMU,
//! exception vectors and the [`entry!`](crate::entry) macro.
//!
//! The VideoCore firmware loads `kernel8.img` at 0x80000 and starts core 0
//! there in EL2 (`arm_64bit=1`); cores 1-3 wait in the firmware's spin table
//! (see [`crate::multicore`]). `_start`:
//!
//! 1. parks any core other than 0,
//! 2. stops the PM watchdog (`PM_RSTC = PASSWORD | 0x102`, as Linux'
//!    `bcm2835_wdt_stop`); some boot setups leave a reset armed,
//! 3. parks if the image does not run at its link address (0x80000; set
//!    `kernel_address=0x80000` in config.txt),
//! 4. calls the board's early hook `PreInit` (see [below](self#early-hook)),
//! 5. drops from EL2 to EL1 (AArch64, EL1 owns the physical timer, no FP
//!    traps),
//! 6. sets up the stack, zeroes `.bss`,
//! 7. installs the vectors, enables the MMU and caches ([`mmu`]), and maps
//!    the RAM above 1 GiB as far as the board has it,
//! 8. calls the function named in `entry!`.
//!
//! # What the firmware's armstub already did
//!
//! The Raspberry Pi armstub (`armstub8.S` in `raspberrypi/tools`, built
//! with `GIC=1 BCM2711=1`; BSD-3-Clause; it runs at EL3 on every core
//! before jumping to 0x80000 in non-secure EL2) does, per core:
//!
//! - ARM_LOCAL: `ARM_CONTROL = 0` (timer from the crystal, increment by 1),
//!   `LOCAL_PRESCALER = 0x8000_0000` (divide by 1);
//! - L2CTLR_EL1 |= 0x22 (L2 read/write latency 3), CNTFRQ_EL0 = 54 MHz,
//!   CNTVOFF_EL2 = 0, CPTR_EL3 = 0 (no FP traps), SCR_EL3 = RW | HCE | SMD
//!   | NS (+ RES1 bits 4, 5), ACTLR_EL3 = 0x73 (lower ELs may access
//!   CPUACTLR/CPUECTLR/L2CTLR/L2ECTLR/L2ACTLR), CPUECTLR_EL1 = SMPEN (needed
//!   on the Cortex-A72 before caches and MMU are on, Cortex-A72 TRM "CPU
//!   Extended Control Register");
//! - GIC-400: every IGROUPR bit for 256 interrupt ids set (all group 1,
//!   i.e. non-secure), `GICC_CTLR = 0x1E7`, `GICC_PMR = 0xFF`;
//!   `GICD_CTLR = 3` is written by cores 1-3 only (all cores pass through
//!   the stub at power-on, so the distributor ends up enabled);
//! - SCTLR_EL2 = 0x30C5_0830 (MMU/caches off), then ERET to EL2h with
//!   DAIF masked;
//! - core 0 jumps to the kernel with x0 = the device tree address the
//!   firmware stored at 0xF8 (`dtb_ptr32`; 0 without a DTB) and x1-x3 = 0.
//!   This runtime keeps x0 for [`boot_dtb`];
//! - cores 1-3 spin in WFE polling their slot at 0xD8 + 8 n (core 3's slot
//!   at 0xF0 first holds the stub magic 0x5AFE570B, which the firmware
//!   clears after reading it) and enter the released address with x0 = 0.
//!
//! This runtime relies on all of it; with `armstub=` replaced by something
//! else these steps have to be done there.
//!
//! # State left by the VideoCore firmware
//!
//! Observed in the register accesses of `start4.elf` (firmware of
//! 2026-11); details in [`crate::watchdog`]:
//!
//! - PM_RSTC = 0x3202 ([`boot_reset_config`]): watchdog not armed
//!   (unless `kernel_watchdog_timeout` is set), sources D and S set to full
//!   reset, QRCFG = 3. `_start` replaces it with the reset value 0x102;
//!   left at 0x3202, the board can reset about a second later.
//! - PM_RSTS: the firmware clears the watchdog reset flags before the ARM
//!   starts, so `Watchdog::reset_reason` rarely shows a watchdog reset.
//! - GPIO: the firmware writes all function-select (GPFSEL0-5) and pull
//!   (GPIO_PUP_PDN_CNTRL0-3) registers, from the `gpio=` lines of
//!   config.txt and its own pin use; pins reflect config.txt, not the
//!   reset defaults. The pad registers do not all hold their reset value
//!   0x1B: with firmware 0x6a0eea79, GPIO 0-27 (PM+0x2C) read 0x1F
//!   (16 mA) and GPIO 28-45 (PM+0x30) 0x19 (4 mA); PM+0x28, +0x34 and
//!   +0x38 read 0x1B, PM+0x3C 0. See `gpio::set_pads`.
//! - Power domains (PM_IMAGE, PM_GRAFX, PM_PROC, PM_USB) are managed by the
//!   firmware; switch blocks such as USB on through the mailbox
//!   (`mailbox::set_power_state`) rather than through PM directly.
//!
//! # Memory map
//!
//! Identity mapped, set up by [`mmu`]:
//!
//! | Range                  | Attributes                              |
//! |------------------------|-----------------------------------------|
//! | 0 - 1 GiB              | normal write-back, 2 MiB blocks         |
//! | `.dma` section         | normal non-cacheable                    |
//! | 1 - 2 GiB              | normal write-back on 2-8 GiB boards     |
//! | 2 - 3 GiB              | normal write-back on 4-8 GiB boards     |
//! | 3 - 4 GiB              | device nGnRnE (peripherals, GIC, GENET) |
//! | 4 - 8 GiB              | normal write-back on 8 GiB boards       |
//!
//! The RAM size comes from the board revision code, read through the
//! mailbox before `main`; unmapped ranges fault instead of reaching
//! addresses without RAM.
//!
//! # Exceptions
//!
//! IRQs are not nested: the vector entry runs with IRQs masked and the
//! handler must not unmask them (the saved ELR/SPSR would be overwritten
//! by a second IRQ).
//!
//! IRQs call `IrqHandler()`, by default [`crate::interrupt::dispatch`],
//! which runs the handlers registered with `interrupt::register`. All
//! caller-saved general and SIMD registers are saved, so handlers are
//! plain Rust functions. FIQs call `FiqHandler()`; the default returns, so
//! an application that unmasks FIQs and routes a source there must define
//! its own. Synchronous exceptions and SErrors call
//! `ExceptionHandler(&ExceptionInfo) -> !` (default: park the core). An
//! application overrides any of them by defining the symbol:
//!
//! ```ignore
//! #[unsafe(no_mangle)]
//! extern "C" fn ExceptionHandler(info: &bcm2711_hal::rt::ExceptionInfo) -> ! { loop {} }
//! ```
//!
//! The default `ExceptionHandler` only parks the core, so an application
//! that must leave its hardware in a safe state on a fault (switch off a
//! load, close relays) defines its own and does that first.
//!
//! # Early hook
//!
//! `_start` calls `PreInit` on core 0 right after stopping the watchdog and
//! checking the load address, before anything else: still in the exception
//! level the firmware entered (EL2), MMU and caches off, **no stack**,
//! `.bss` not yet zeroed. It is
//! for board code that has to run before the rest can fail, such as a
//! "the image started" signal on an LED. The default returns at once.
//!
//! Define it in assembly (`global_asm!`), as a plain routine:
//!
//! - return with `ret` (x30 holds the return address; save it in a
//!   scratch register before calling anything else),
//! - use only x0-x18 (x19-x29 hold state of `_start`),
//! - no stack, no Rust code (Rust needs a stack), no memory but MMIO and
//!   your own `.data`/`.rodata` (`.bss` is zeroed afterwards).
//!
//! ```ignore
//! core::arch::global_asm!(
//!     ".global PreInit",
//!     "PreInit:",
//!     "    ldr  x0, =0xFE200000",   // GPIO
//!     "    mov  w1, #(1 << 10)",
//!     "    str  w1, [x0, #0x2c]",   // GPCLR1: GPIO42 (activity LED) low
//!     "    ret",
//! );
//! ```

use crate::arch;
use core::arch::{asm, global_asm};

global_asm!(include_str!("boot.s"), options(raw));

/// What [`ExceptionHandler`](self#exceptions) is told about an exception.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct ExceptionInfo {
    /// 0 = synchronous, 3 = SError, 4 = from a lower EL (unexpected).
    pub kind: u64,
    /// ESR_EL1: exception class (bits 31:26) and syndrome.
    pub esr: u64,
    /// ELR_EL1: address of the faulting instruction.
    pub elr: u64,
    /// FAR_EL1: faulting data address (for aborts).
    pub far: u64,
    /// SPSR_EL1.
    pub spsr: u64,
}

impl ExceptionInfo {
    /// Exception class (ESR_EL1.EC).
    pub fn class(&self) -> u8 {
        ((self.esr >> 26) & 0x3F) as u8
    }

    /// Short description of the exception class.
    pub fn class_name(&self) -> &'static str {
        match self.class() {
            0x00 => "unknown",
            0x01 => "WFI/WFE trap",
            0x07 => "FP/SIMD access trap",
            0x0E => "illegal execution state",
            0x15 => "SVC",
            0x18 => "MSR/MRS trap",
            0x20 | 0x21 => "instruction abort",
            0x22 => "PC alignment fault",
            0x24 | 0x25 => "data abort",
            0x26 => "SP alignment fault",
            0x2C => "FP exception",
            0x2F => "SError",
            0x3C => "BRK",
            _ => "other",
        }
    }
}

#[unsafe(no_mangle)]
extern "C" fn DefaultExceptionHandler(_info: &ExceptionInfo) -> ! {
    loop {
        arch::wfe();
    }
}

#[unsafe(no_mangle)]
extern "C" fn DefaultIrqHandler() {
    crate::interrupt::dispatch();
}

#[unsafe(no_mangle)]
extern "C" fn DefaultFiqHandler() {
    // FIQs stay masked (DAIF.F) unless the application unmasks them; with
    // nothing routed to FIQ this only runs for a spurious one.
}

unsafe extern "C" {
    static __bcm2711_vectors: u8;
    static __dma_start: u8;
    static __dma_end: u8;
    static __heap_start: u8;
    static __heap_end: u8;
    static __stacks_start: u8;
    static __stack_size: u8;
    fn __bcm2711_main() -> !;
}

/// PM_RSTC as found at entry, before `_start` stopped the watchdog.
static mut BOOT_PM_RSTC: u32 = 0;

/// x0 at entry: the device tree address passed by the armstub.
static mut BOOT_DTB: usize = 0;

/// Stack tops of the cores, read by `__bcm2711_secondary_start`.
#[unsafe(no_mangle)]
#[allow(non_upper_case_globals)]
pub(crate) static mut __bcm2711_core_stack: [u64; 4] = [0; 4];

#[unsafe(no_mangle)]
extern "C" fn __bcm2711_rt_main(pm_rstc: u64, dtb: u64) -> ! {
    unsafe {
        BOOT_PM_RSTC = pm_rstc as u32;
        BOOT_DTB = dtb as usize;
    }
    install_vectors();
    mmu::init();
    mmu::map_ram();
    unsafe { __bcm2711_main() }
}

#[unsafe(no_mangle)]
extern "C" fn __bcm2711_secondary_main(core: u64) -> ! {
    install_vectors();
    mmu::enable();
    crate::multicore::secondary_entry(core as usize)
}

/// Points VBAR_EL1 at the vector table of this crate.
pub fn install_vectors() {
    unsafe {
        asm!(
            "msr vbar_el1, {0}",
            "isb",
            in(reg) &raw const __bcm2711_vectors,
        );
    }
}

/// Address of the flattened device tree the firmware loaded and the
/// armstub passed in x0 (`device_tree_address` in config.txt), if any. The
/// firmware has patched it (memory size, MAC address, serial number,
/// command line), so it is a source for board facts. Checks the FDT magic
/// (0xD00DFEED, big endian).
pub fn boot_dtb() -> Option<*const u8> {
    let addr = unsafe { BOOT_DTB };
    if addr == 0 || addr % 8 != 0 {
        return None;
    }
    let magic = unsafe { core::ptr::read_volatile(addr as *const u32) };
    (u32::from_be(magic) == 0xD00D_FEED).then_some(addr as *const u8)
}

/// PM_RSTC at entry, before the watchdog was stopped.
pub fn boot_pm_rstc() -> u32 {
    unsafe { BOOT_PM_RSTC }
}

/// [`boot_pm_rstc`] decoded.
pub fn boot_reset_config() -> crate::watchdog::ResetConfig {
    crate::watchdog::ResetConfig(boot_pm_rstc() & crate::watchdog::ResetConfig::MASK)
}

/// The heap region from `link.x` (`__heap_size`), as (start, length). The
/// runtime does not set up an allocator; pass this to one, or enable the
/// `heap` feature (the `heap` module), which does.
pub fn heap_region() -> (*mut u8, usize) {
    let start = &raw const __heap_start as usize;
    let end = &raw const __heap_end as usize;
    (start as *mut u8, end - start)
}

/// The non-cacheable `.dma` region from `link.x`, as (start, length).
pub fn dma_region() -> (*mut u8, usize) {
    let start = &raw const __dma_start as usize;
    let end = &raw const __dma_end as usize;
    (start as *mut u8, end - start)
}

/// Stack size per core from `link.x`.
pub fn stack_size() -> usize {
    &raw const __stack_size as usize
}

/// Top of the stack reserved for `core` in `link.x`.
pub(crate) fn stack_top(core: usize) -> usize {
    &raw const __stacks_start as usize + (core + 1) * stack_size()
}

/// Defines the program entry point, called by the runtime on core 0 in EL1
/// with the MMU and caches on and IRQs masked.
///
/// ```ignore
/// bcm2711_hal::entry!(main);
/// fn main() -> ! { loop {} }
/// ```
#[macro_export]
macro_rules! entry {
    ($path:path) => {
        #[unsafe(export_name = "__bcm2711_main")]
        pub unsafe extern "C" fn __bcm2711_main() -> ! {
            let f: fn() -> ! = $path;
            f()
        }
    };
}

/// Translation tables and MMU control.
pub mod mmu {
    use super::*;

    /// A translation table: 512 descriptors, 4 KiB aligned.
    #[repr(C, align(4096))]
    struct Table([u64; 512]);

    /// Level 1: 1 GiB entries.
    static mut L1: Table = Table([0; 512]);
    /// Level 2 for the first GiB: 2 MiB entries.
    static mut L2: Table = Table([0; 512]);

    const TABLE: u64 = 0b11;
    const VALID_BLOCK: u64 = 0b01;
    const ATTR_NORMAL: u64 = 0 << 2;
    const ATTR_DEVICE: u64 = 1 << 2;
    const ATTR_NORMAL_NC: u64 = 2 << 2;
    const INNER_SHAREABLE: u64 = 3 << 8;
    const ACCESS_FLAG: u64 = 1 << 10;
    const PXN: u64 = 1 << 53;
    const UXN: u64 = 1 << 54;

    const NORMAL: u64 = VALID_BLOCK | ATTR_NORMAL | INNER_SHAREABLE | ACCESS_FLAG;
    const NORMAL_NC: u64 = VALID_BLOCK | ATTR_NORMAL_NC | INNER_SHAREABLE | ACCESS_FLAG | PXN | UXN;
    const DEVICE: u64 = VALID_BLOCK | ATTR_DEVICE | ACCESS_FLAG | PXN | UXN;

    /// attr0 = normal write-back RW-allocate, attr1 = device-nGnRnE,
    /// attr2 = normal non-cacheable.
    const MAIR: u64 = 0xff | (0x44 << 16);
    /// T0SZ=25 (39-bit VA), walks inner/outer WB, inner shareable, 4 KiB
    /// granule, TTBR1 walks off (TG1 = 4 KiB, 0b00 is reserved), 36-bit PA.
    const TCR: u64 = 25 | (1 << 8) | (1 << 10) | (3 << 12) | (1 << 23) | (2 << 30) | (1 << 32);
    /// SCTLR_EL1: M, C, I.
    const SCTLR_ENABLE: u64 = (1 << 0) | (1 << 2) | (1 << 12);
    const BLOCK_2M: u64 = 1 << 21;

    /// Builds the tables and enables the MMU on the calling core. Called
    /// once by the runtime on core 0.
    pub(crate) fn init() {
        let (dma, dma_len) = dma_region();
        let dma = dma as u64..dma as u64 + dma_len as u64;
        unsafe {
            let l1 = &raw mut L1;
            let l2 = &raw mut L2;
            for i in 0..512u64 {
                let addr = i * BLOCK_2M;
                (*l2).0[i as usize] = addr
                    | if dma.contains(&addr) {
                        NORMAL_NC
                    } else {
                        NORMAL
                    };
            }
            (*l1).0[0] = l2 as u64 | TABLE;
            // 1-3 GiB and RAM above 4 GiB: `map_ram`, once the RAM size
            // is known. Unmapped until then, so no speculative access
            // reaches an address without RAM behind it.
            (*l1).0[3] = (3 << 30) | DEVICE;

            // Written with the caches off: drop stale lines, so the table
            // walker reads RAM.
            let start = l1 as usize;
            let end = l2 as usize + core::mem::size_of::<Table>();
            arch::dsb();
            let mut line = start;
            while line < end {
                arch::dc_ivac(line);
                line += 64;
            }
            asm!("dsb sy", "ic iallu", "dsb sy", "isb");
        }
        enable();
    }

    /// Maps the RAM above the first GiB as normal write-back memory, sized
    /// from the RAM size in the board revision code: 1-2 GiB on 2 GiB
    /// boards, 1-3 GiB on 4 GiB boards, plus 4-8 GiB on 8 GiB boards.
    /// Nothing more on 1 GiB boards. If the firmware does not answer or
    /// reports no size, 1-3 GiB are mapped (the layout before the size was
    /// checked). Called once by the runtime on core 0 after [`init`].
    pub(crate) fn map_ram() {
        let gib = crate::mailbox::board_revision_early()
            .ok()
            .and_then(|r| r.memory_mib())
            .map_or(3, |mib| mib as usize / 1024);
        unsafe {
            let l1 = &raw mut L1;
            for i in (1..3).chain(4..512).take_while(|&i| i < gib) {
                (*l1).0[i] = ((i as u64) << 30) | NORMAL;
                map_changed(l1 as usize + 8 * i);
            }
        }
    }

    /// Enables the MMU with the tables built by [`init`] on the calling
    /// core (secondary cores).
    pub(crate) fn enable() {
        unsafe {
            asm!(
                "dsb ish",
                "msr mair_el1, {mair}",
                "msr tcr_el1, {tcr}",
                "msr ttbr0_el1, {ttbr}",
                "isb",
                "tlbi vmalle1",
                "dsb ish",
                "isb",
                "mrs {tmp}, sctlr_el1",
                "orr {tmp}, {tmp}, {enable}",
                "msr sctlr_el1, {tmp}",
                "isb",
                mair = in(reg) MAIR,
                tcr = in(reg) TCR,
                ttbr = in(reg) &raw const L1 as u64,
                enable = in(reg) SCTLR_ENABLE,
                tmp = out(reg) _,
            );
        }
    }

    /// Maps the 1 GiB at `gib * 1 GiB` (identity, `gib` 4..512, i.e. above
    /// the first 4 GiB) as device memory, e.g. `map_device_gib(24)` for the
    /// PCIe window at 0x6_0000_0000. Affects all cores.
    ///
    /// # Safety
    /// Device memory must not hold normal data; nothing may be mapped there
    /// already.
    pub unsafe fn map_device_gib(gib: usize) {
        assert!(
            (4..512).contains(&gib),
            "map_device_gib: index {gib} out of range"
        );
        unsafe {
            let l1 = &raw mut L1;
            (*l1).0[gib] = ((gib as u64) << 30) | DEVICE;
            map_changed(l1 as usize + 8 * gib);
        }
    }

    /// Maps the 1 GiB at `gib * 1 GiB` (`gib` 4..512) as normal write-back
    /// memory. The runtime already maps the RAM above 4 GiB of 8 GiB
    /// boards; this is for other normal memory there.
    ///
    /// # Safety
    /// There must be RAM behind the range.
    pub unsafe fn map_normal_gib(gib: usize) {
        assert!(
            (4..512).contains(&gib),
            "map_normal_gib: index {gib} out of range"
        );
        unsafe {
            let l1 = &raw mut L1;
            (*l1).0[gib] = ((gib as u64) << 30) | NORMAL;
            map_changed(l1 as usize + 8 * gib);
        }
    }

    /// Makes a changed descriptor visible to the table walkers of all cores.
    unsafe fn map_changed(descriptor: usize) {
        arch::dsb();
        arch::dc_civac(descriptor);
        unsafe { asm!("dsb ish", "tlbi vmalle1is", "dsb ish", "isb") };
    }

    /// Whether the MMU is on for the calling core.
    pub fn enabled() -> bool {
        let sctlr: u64;
        unsafe { asm!("mrs {}, sctlr_el1", out(reg) sctlr) };
        sctlr & 1 != 0
    }
}
