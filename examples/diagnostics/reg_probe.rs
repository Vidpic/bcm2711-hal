//! Read-only register census: reads every 32-bit word of the peripheral
//! blocks (and the pages between them) to find what the datasheet leaves
//! out: undocumented registers, mirrors, reset values, live counters.
//!
//! Output on UART0 (GPIO14 TX, 115200 8N1), one block after the other:
//!
//! ```text
//! @ GPIO fe200000 +0x1000 ...
//!   987 non-zero, 0 live, 0 faulted
//!   +0e4 4aa95565
//!   +0f8..+ffc 6770696f        (run of identical words)
//!   +024 0003ffdf L 0003ffcc   (changed between two reads)
//!   +12c F esr=bf000002        (read raised an SError, caught)
//! ```
//!
//! Zero words are not printed. A block whose words repeat with a period
//! shorter than its window is printed for one period only.
//!
//! # Findings (firmware 0x6a0eea79)
//!
//! - Undecoded offsets inside most blocks read back an ASCII tag of the
//!   block, big-endian: "time" (system timer), "dma0".."dma:", "DMAX", "pm",
//!   "cm", "a2w", "gpio", "pcm ", "spi0", "i2c0", "pwm0", "otp0", "aux0",
//!   "smi_", "ARM6"/"ARMT" (ARMC, byte-swapped), the RNG200 0xdeadbeef. The
//!   tag marks where a register file ends. Write-only registers read the tag.
//! - Addresses no block decodes return the last data seen on the bus, not
//!   0: the census below primes the bus with a known word before each read.
//! - EMMC2, AVS: undecoded offsets raise an SError (ESR 0xbf000002).
//! - The USB controller stalls the bus while its power domain is off.
//! - ARMC +0x800..+0x81c: a read returns 0 and sets the word to 1
//!   (hardware semaphores, test-and-set on read), aliased at +0x900,
//!   +0xa00 and +0xb00; +0x8e0 (and its aliases) then reads 0x00ff5555, two
//!   bits per semaphore. Skipped.
//! - 0xFEE05000 (the datasheet's DMA channel 15) mirrors 0xFE205000 (BSC):
//!   address bits 23:22 are not decoded there.
//! - The 0x7E20_0000 peripheral group (GPIO .. AUX) repeats every 128 KiB
//!   in 0x7E08_0000-0x7E0F_FFFF, 0x7E22_0000-0x7E2F_FFFF and
//!   0x7E38_0000-0x7E3F_FFFF; within each copy, +0x17000-+0x1FFFF faults.
//!   SMI repeats every 4 KiB up to 0x7E60_FFFF.
//! - Blocks the BCM2711 datasheet does not list answer at 0x7E00_1000,
//!   0x7E00_2000, 0x7E00_4000 (tag " txp"), 0x7E00_5000, 0x7E00_9000
//!   ("ARBA"), 0x7E00_A000, 0x7E00_E000 ("AXMC"), 0x7E00_F000 ("HDCU"),
//!   0x7E01_0000, 0x7E10_3000 ("avs"), 0x7E20_4E00 ("arba"), 0x7E20_5E00
//!   ("i2c8", configured by the firmware like I2C0), 0x7E20_6000/7000/A000
//!   and 0x7E21_6000 (pixel valves, as in Linux), 0x7E20_8000 ("dpi"),
//!   0x7E21_1000 ("gpc "), 0x7E21_2000 ("slow"), 0x7E21_3000 ("AVSP"),
//!   0x7E80_0000/1000, 0x7E80_2000 ("imc"), 0x7E80_3000 ("crba"),
//!   0x7E80_6000, 0x7E80_8000.
//! - PCIe registers stall the bus while the bridge is held in reset (before
//!   `pcie::Pcie::new`); not read here.
//! - Write probe (implemented bits): BSC A 7, DIV/CLKT/DLEN 16, DEL 32;
//!   SPI CLK/DLEN 16, LTOH 4; PL011 IFLS 12 bits (0xfff, the documented
//!   6 plus a second copy of both fields), IMSC 11, ITCR 3, ITOP 6; BSC
//!   slave IFLS 12; PWM DMAC 0x8000ffff; PCM MODE 29, DREQ 0x7f7f7f7f; SMI
//!   A/DA 0x33f, DC 0x11ffffff; DMA CONBLK_AD 0xffffffe0; GIC priority
//!   4 bits (16 levels), targets 4 CPUs. Every register restored.
//! - Undocumented: GPIO +0xa4/+0xa8 all-ones after boot, one RW
//!   bit per GPIO 0-57 (clearing them briefly had no visible effect);
//!   GPIO +0xd0 22 RW bits (reset 1); GPIO +0xf4 29 RW bits, reset
//!   0x09555696 in 2-bit pull-style fields. 0x7E205200-0x7E2052FF reads a
//!   constant 0x00008001 and ignores writes. "arba" +0x000: RW bits
//!   0x87800000, and the write changed its state (0x08000000 before,
//!   0x40000000 after, not restorable). ARMC +0x000 written with all ones
//!   stalls the bus.
//!
//! # Safety on the board (CM4 IO board)
//!
//! The read census writes nothing. Registers whose read has a side effect
//! are skipped (FIFO data registers pop, GIC IAR acknowledges, the mailbox
//! read register takes a VideoCore message, DWC2 GRXSTSP pops, ARMC
//! semaphores). The USB power domain is switched on through the firmware
//! (as `usb::Usb::new` does) before the USB block is read.
//!
//! The write probe (`WRITES`, then `WRITES_UNKNOWN`) writes all ones, all
//! zeros and the old value back to configuration registers of idle
//! controllers, which shows the implemented bits. It never touches control
//! or enable registers, write-1-to-clear status, FIFOs, GPIO functions, PM,
//! clocks, PLLs, UART0 or anything the firmware uses (I2C0, the "i2c8"
//! block, DMA enables). The undocumented registers come last: GPIO
//! +0xa4/+0xa8/+0xd0/+0xf4 can change pin pulls or input enables for a few
//! microseconds, the ARMC words may affect the ARM's bus access. Meant for
//! the IO board, not for a carrier with loads on the GPIOs.
//!
//! Faulting reads and writes are caught. A stalling access hangs the
//! program (no watchdog: the firmware clears PM_RSTS and RAM state does
//! not survive a watchdog reset, so an automatic resume would loop). The
//! last `@` line, or the register printed before its write, names the
//! culprit.

#![no_std]
#![no_main]
// `*(&raw mut STATIC)` keeps the 2024 edition from creating references to statics.
#![allow(clippy::deref_addrof)]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::pac::{self, Mmio};
use bcm2711_hal::rt::ExceptionInfo;
use bcm2711_hal::uart::{NoPin, Uart, UartConfig};
use bcm2711_hal::{self as hal, arch, entry, mailbox};
use core::arch::{asm, global_asm};
use core::fmt::Write;

entry!(main);

// ---------------------------------------------------------------------------
// Fault-tolerant read

/// Saved callee-saved state of `probe_read32`, restored on a fault:
/// x19-x30 (0-11), sp (12), d8-d15 (13-20), armed flag (21).
#[unsafe(no_mangle)]
static mut PROBE_CTX: [u64; 22] = [0; 22];

/// The last caught fault: kind (0 sync, 3 SError), ESR, FAR.
static mut LAST_FAULT: [u64; 3] = [0; 3];

unsafe extern "C" {
    /// Reads the 32-bit word at `addr`. Bits 31:0 hold the value; bit 32 is
    /// set if the read faulted (details in `LAST_FAULT`).
    fn probe_read32(addr: usize) -> u64;
    /// Writes `value` to `addr` and waits for the write to complete. Returns
    /// 0, or bit 32 set if the write faulted.
    fn probe_write32(addr: usize, value: u32) -> u64;
    fn probe_fault_resume();
}

global_asm!(include_str!("reg_probe.s"), options(raw));

/// Replaces the runtime's default (park the core): a fault inside
/// `probe_read32` resumes at `probe_fault_resume`, anything else is
/// printed and parks.
#[unsafe(no_mangle)]
extern "C" fn ExceptionHandler(info: &ExceptionInfo) -> ! {
    // SAFETY: single core; the probe sets the flag right before the read.
    unsafe {
        let ctx = &raw mut PROBE_CTX;
        if (*ctx)[21] == 1 {
            *(&raw mut LAST_FAULT) = [info.kind, info.esr, info.far];
            asm!(
                "msr elr_el1, {elr}",
                "msr spsr_el1, {spsr}",
                "eret",
                elr = in(reg) probe_fault_resume as *const () as usize,
                spsr = in(reg) 0x3c5u64, // EL1h, DAIF masked
                options(noreturn)
            );
        }
    }
    let mut u = RawUart;
    let _ = writeln!(
        u,
        "\nUNEXPECTED EXCEPTION kind {} {} esr {:#x} elr {:#x} far {:#x}",
        info.kind,
        info.class_name(),
        info.esr,
        info.elr,
        info.far
    );
    loop {
        arch::wfe();
    }
}

#[panic_handler]
fn panic(p: &core::panic::PanicInfo) -> ! {
    let _ = writeln!(RawUart, "\nPANIC {p}");
    loop {
        arch::wfe();
    }
}

/// UART0 written directly, for the exception and panic paths.
struct RawUart;

impl Write for RawUart {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let u = Mmio::new(pac::UART0::BASE);
        for b in s.bytes() {
            while u.read(0x18) & (1 << 5) != 0 {} // FR.TXFF
            u.write(0x00, b as u32);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// What to scan

/// A block: name, base, window length, offsets not to read (side effects),
/// as inclusive ranges.
struct Region {
    name: &'static str,
    base: usize,
    len: usize,
    skip: &'static [(usize, usize)],
}

const fn r(name: &'static str, base: usize, len: usize, skip: &'static [(usize, usize)]) -> Region {
    Region {
        name,
        base,
        len,
        skip,
    }
}

const PL011_SKIP: &[(usize, usize)] = &[(0x00, 0x00)]; // DR pops the RX FIFO
const SPI_SKIP: &[(usize, usize)] = &[(0x04, 0x04)]; // FIFO
const BSC_SKIP: &[(usize, usize)] = &[(0x10, 0x10)]; // FIFO
const SDHCI_SKIP: &[(usize, usize)] = &[(0x20, 0x20)]; // BUFFER DATA PORT

/// Blocks that answer reads.
const REGIONS: &[Region] = &[
    r("SYSTIMER", 0xFE00_3000, 0x1000, &[]),
    r("DMA0-14", 0xFE00_7000, 0x1000, &[]),
    // 0x800-0x81c: semaphores (read = test-and-set), aliased at 0x900,
    // 0xa00, 0xb00. Mailbox 0 read (0x880) takes a message; 0x8a0 is
    // mailbox 1's data register.
    r(
        "ARMC",
        0xFE00_B000,
        0x1000,
        &[
            (0x800, 0x83f),
            (0x880, 0x880),
            (0x8a0, 0x8a0),
            (0x900, 0x93f),
            (0xa00, 0xa3f),
            (0xb00, 0xb3f),
        ],
    ),
    r("PM", 0xFE10_0000, 0x1000, &[]),
    r("CM", 0xFE10_1000, 0x1000, &[]),
    r("A2W", 0xFE10_2000, 0x1000, &[]),
    r("RNG", 0xFE10_4000, 0x1000, &[(0x20, 0x20)]), // FIFO data
    r("GPIO", 0xFE20_0000, 0x1000, &[]),
    r("UART0", 0xFE20_1000, 0x200, PL011_SKIP),
    r("UART2", 0xFE20_1400, 0x200, PL011_SKIP),
    r("UART3", 0xFE20_1600, 0x200, PL011_SKIP),
    r("UART4", 0xFE20_1800, 0x200, PL011_SKIP),
    r("UART5", 0xFE20_1A00, 0x200, PL011_SKIP),
    r("SDHOST", 0xFE20_2000, 0x1000, &[(0x40, 0x40)]), // SDDATA
    r("PCM", 0xFE20_3000, 0x1000, &[(0x04, 0x04)]),    // FIFO
    r("SPI0", 0xFE20_4000, 0x200, SPI_SKIP),
    r("SPI3", 0xFE20_4600, 0x200, SPI_SKIP),
    r("SPI4", 0xFE20_4800, 0x200, SPI_SKIP),
    r("SPI5", 0xFE20_4A00, 0x200, SPI_SKIP),
    r("SPI6", 0xFE20_4C00, 0x200, SPI_SKIP),
    r("arba?", 0xFE20_4E00, 0x200, &[]),
    r("I2C0", 0xFE20_5000, 0x200, BSC_SKIP),
    r("I2C3", 0xFE20_5600, 0x200, BSC_SKIP),
    r("I2C4", 0xFE20_5800, 0x200, BSC_SKIP),
    r("I2C5", 0xFE20_5A00, 0x200, BSC_SKIP),
    r("I2C6", 0xFE20_5C00, 0x200, BSC_SKIP),
    r("i2c8?", 0xFE20_5E00, 0x200, BSC_SKIP),
    r("PWM0", 0xFE20_C000, 0x800, &[]),
    r("PWM1", 0xFE20_C800, 0x800, &[]),
    r("OTP", 0xFE20_F000, 0x1000, &[]),
    r("BSC_SLAVE", 0xFE21_4000, 0x1000, &[(0x00, 0x00)]), // DR
    // Mini UART IO, SPI1/SPI2 IO and TXHOLD pop or push the FIFOs.
    r(
        "AUX",
        0xFE21_5000,
        0x1000,
        &[(0x40, 0x40), (0xa0, 0xbf), (0xe0, 0xff)],
    ),
    r("I2C1", 0xFE80_4000, 0x1000, BSC_SKIP),
    r("SMI", 0xFE60_0000, 0x1000, &[(0x0c, 0x0c), (0x3c, 0x3c)]),
    r("EMMC", 0xFE30_0000, 0x1000, SDHCI_SKIP),
    r("EMMC2", 0xFE34_0000, 0x1000, SDHCI_SKIP),
    r("ARM_LOCAL", 0xFF80_0000, 0x1000, &[]),
    r("GICD", 0xFF84_1000, 0x1000, &[]),
    // IAR and AIAR acknowledge an interrupt.
    r("GICC", 0xFF84_2000, 0x1000, &[(0x0c, 0x0c), (0x20, 0x20)]),
    r("AVS", 0xFD5D_2000, 0x1000, &[]),
];

/// Undocumented blocks found by the page census, read in full.
const FOUND: &[Region] = &[
    r("fe001000?", 0xFE00_1000, 0x1000, &[]),
    r("fe002000?", 0xFE00_2000, 0x1000, &[]),
    r("txp?", 0xFE00_4000, 0x1000, &[]),
    r("fe005000?", 0xFE00_5000, 0x1000, &[]),
    r("ARBA?", 0xFE00_9000, 0x1000, &[]),
    r("fe00a000?", 0xFE00_A000, 0x1000, &[]),
    r("AXMC?", 0xFE00_E000, 0x1000, &[]),
    r("HDCU?", 0xFE00_F000, 0x1000, &[]),
    r("fe010000?", 0xFE01_0000, 0x1000, &[]),
    r("avs?", 0xFE10_3000, 0x1000, &[]),
    r("PV0?", 0xFE20_6000, 0x1000, &[]),
    r("PV1?", 0xFE20_7000, 0x1000, &[]),
    r("DPI?", 0xFE20_8000, 0x1000, &[]),
    r("PV2?", 0xFE20_A000, 0x1000, &[]),
    r("gpc?", 0xFE21_1000, 0x1000, &[]),
    r("slow?", 0xFE21_2000, 0x1000, &[]),
    r("AVSP?", 0xFE21_3000, 0x1000, &[]),
    r("PV4?", 0xFE21_6000, 0x1000, &[]),
    r("fe800000?", 0xFE80_0000, 0x1000, &[]),
    r("imc?", 0xFE80_2000, 0x1000, &[]),
    r("crba?", 0xFE80_3000, 0x1000, &[]),
    r("fe806000?", 0xFE80_6000, 0x1000, &[]),
    r("fe808000?", 0xFE80_8000, 0x1000, &[]),
];

/// Possibly clock- or power-gated: read last, after the census.
const GATED: &[Region] = &[
    r("GENET", 0xFD58_0000, 0x1000, &[]),
    // PCIe is left out: its registers stall the bus until the bridge reset
    // is released (`pcie::Pcie::new`).
    // Read after powering the domain (see main). GRXSTSP (0x20) pops.
    r("USB", 0xFE98_0000, 0x1000, &[(0x20, 0x20)]),
];

/// Page census windows: the first words of every 4 KiB page that no region
/// covers.
const CENSUS: &[(usize, usize)] = &[
    (0xFE00_0000, 0xFE40_0000),
    (0xFE60_0000, 0xFE61_0000),
    (0xFE80_0000, 0xFE81_0000),
];
const CENSUS_WORDS: usize = 8;
/// The census results are in the module docs; off by default.
const RUN_CENSUS: bool = false;

/// Read right before each census word: an undecoded address returns the
/// last bus data, which is then this tag ("time" from the system timer).
const SENTINEL_ADDR: usize = 0xFE00_301C;
const SENTINEL: u32 = 0x7469_6d65;

// ---------------------------------------------------------------------------
// Write probe

/// Registers whose implemented bits are probed: each is written with all
/// ones, then all zeros, then restored. Only configuration registers of
/// idle controllers: no control/enable, status (write-1-to-clear), FIFO,
/// GPIO function, PM, clock or PLL register, nothing the firmware or the
/// console (UART0) uses. Undocumented registers come last.
struct WriteSet {
    name: &'static str,
    base: usize,
    offsets: &'static [usize],
}

const fn w(name: &'static str, base: usize, offsets: &'static [usize]) -> WriteSet {
    WriteSet {
        name,
        base,
        offsets,
    }
}

// DLEN, A, DIV, DEL, CLKT
const BSC_W: &[usize] = &[0x08, 0x0c, 0x14, 0x18, 0x1c];
// CLK, DLEN, LTOH, DC
const SPI_W: &[usize] = &[0x08, 0x0c, 0x10, 0x14];
// IBRD, FBRD, LCRH, IFLS, IMSC, DMACR, ITCR, ITOP
const PL011_W: &[usize] = &[0x24, 0x28, 0x2c, 0x34, 0x38, 0x48, 0x80, 0x88];

const WRITES: &[WriteSet] = &[
    w("I2C1", 0xFE80_4000, BSC_W),
    w("I2C3", 0xFE20_5600, BSC_W),
    w("I2C4", 0xFE20_5800, BSC_W),
    w("I2C5", 0xFE20_5A00, BSC_W),
    w("I2C6", 0xFE20_5C00, BSC_W),
    w("SPI3", 0xFE20_4600, SPI_W),
    w("SPI4", 0xFE20_4800, SPI_W),
    w("SPI5", 0xFE20_4A00, SPI_W),
    w("SPI6", 0xFE20_4C00, SPI_W),
    w("UART2", 0xFE20_1400, PL011_W),
    w("UART3", 0xFE20_1600, PL011_W),
    w("UART4", 0xFE20_1800, PL011_W),
    w("UART5", 0xFE20_1A00, PL011_W),
    // DMAC, RNG1, DAT1, RNG2, DAT2 (CTL stays 0: channels off)
    w("PWM0", 0xFE20_C000, &[0x08, 0x10, 0x14, 0x20, 0x24]),
    w("PWM1", 0xFE20_C800, &[0x08, 0x10, 0x14, 0x20, 0x24]),
    // MODE, RXC, TXC, DREQ, INTEN (CS.EN stays 0)
    w("PCM", 0xFE20_3000, &[0x08, 0x0c, 0x10, 0x14, 0x18]),
    // L, A, DSR0-3, DSW0-3, DC, DA (CS, DCS untouched)
    w(
        "SMI",
        0xFE60_0000,
        &[
            0x04, 0x08, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38,
        ],
    ),
    // SLV, IFLS, IMSC (CR untouched: slave stays off)
    w("BSC_SLAVE", 0xFE21_4000, &[0x08, 0x14, 0x18]),
    // Channel 5 (idle, free for the ARM): CONBLK_AD does not start it.
    w("DMA5", 0xFE00_7500, &[0x04]),
    // GICD_IPRIORITYR / ITARGETSR of SPIs 128-131 (IRQ 160-163, unused).
    w("GICD", 0xFF84_1000, &[0x4a0, 0x8a0]),
];

/// Undocumented registers found by the read census, riskiest last.
const WRITES_UNKNOWN: &[WriteSet] = &[
    w("GPIO?", 0xFE20_0000, &[0xa4, 0xa8, 0xd0, 0xf4]),
    w("arba?", 0xFE20_4E00, &[0x00, 0x04]),
    w("0x7e205200?", 0xFE20_5200, &[0x00, 0x04, 0x08, 0x0c]),
    // ARMC +0x000 is not probed: writing all ones there stalls the ARM's
    // bus access until a power cycle.
];

fn probe_writes(o: &mut Out, set: &WriteSet) {
    let _ = writeln!(o, "@W {} {:08x}", set.name, set.base);
    for &off in set.offsets {
        let addr = set.base + off;
        let old = match read_word(addr) {
            Ok(v) => v,
            Err(e) => {
                let _ = writeln!(o, "  +{off:03x} read F esr={e:08x}, not written");
                continue;
            }
        };
        // Printed before writing, so a hang leaves the register on screen.
        let _ = write!(o, "  +{off:03x} was {old:08x}:");
        let ones = write_word(addr, 0xFFFF_FFFF).and_then(|()| read_word(addr));
        let zeros = write_word(addr, 0).and_then(|()| read_word(addr));
        let restored = write_word(addr, old).and_then(|()| read_word(addr));
        match (ones, zeros) {
            (Ok(a), Ok(b)) => {
                let _ = write!(
                    o,
                    " ones {a:08x} zeros {b:08x} -> rw {:08x} fixed1 {:08x}",
                    a & !b,
                    a & b
                );
            }
            (a, b) => {
                let _ = write!(o, " ones {a:x?} zeros {b:x?}");
            }
        }
        let _ = match restored {
            Ok(v) if v == old => writeln!(o),
            Ok(v) => writeln!(o, " RESTORE MISMATCH {v:08x}"),
            Err(e) => writeln!(o, " RESTORE F esr={e:08x}"),
        };
    }
}

// ---------------------------------------------------------------------------
// Output

type Uart0 = Uart<
    pac::UART0,
    (
        hal::gpio::Pin<hal::gpio::Gpio14, hal::gpio::FunctionAlt0, hal::gpio::PullUnknown>,
        NoPin,
    ),
>;

struct Out {
    uart: Uart0,
}

impl Write for Out {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.uart.write_str(s)
    }
}

const MAX_WORDS: usize = 1024;

#[derive(Clone, Copy, PartialEq)]
enum Word {
    Skipped,
    Fault(u64), // ESR
    Value(u32),
    Live(u32, u32),
}

fn write_word(addr: usize, value: u32) -> Result<(), u64> {
    // SAFETY: a write to a register listed in WRITES; faults are caught.
    if unsafe { probe_write32(addr, value) } >> 32 != 0 {
        // SAFETY: written by the exception handler on this core.
        Err(unsafe { (*(&raw const LAST_FAULT))[1] })
    } else {
        Ok(())
    }
}

fn read_word(addr: usize) -> Result<u32, u64> {
    // SAFETY: a read of a peripheral address; faults are caught.
    let v = unsafe { probe_read32(addr) };
    if v >> 32 != 0 {
        // SAFETY: written by the exception handler on this core.
        Err(unsafe { (*(&raw const LAST_FAULT))[1] })
    } else {
        Ok(v as u32)
    }
}

fn scan(region: &Region, words: &mut [Word; MAX_WORDS]) -> usize {
    let n = (region.len / 4).min(MAX_WORDS);
    let skipped = |off: usize| region.skip.iter().any(|&(a, b)| (a..=b).contains(&off));
    for (i, w) in words[..n].iter_mut().enumerate() {
        let off = i * 4;
        *w = if skipped(off) {
            Word::Skipped
        } else {
            match read_word(region.base + off) {
                Ok(v) => Word::Value(v),
                Err(esr) => Word::Fault(esr),
            }
        };
    }
    // Second pass: what changes on its own.
    for (i, w) in words[..n].iter_mut().enumerate() {
        if let Word::Value(a) = *w
            && let Ok(b) = read_word(region.base + i * 4)
            && a != b
        {
            *w = Word::Live(a, b);
        }
    }
    n
}

/// Smallest power-of-two period (bytes) with which the stable words repeat,
/// if shorter than the window and the block is not all zero.
fn mirror_period(words: &[Word]) -> Option<usize> {
    let n = words.len();
    if !words.iter().any(|w| matches!(w, Word::Value(v) if *v != 0)) {
        return None;
    }
    let mut p = 4; // words
    while p < n {
        let ok = (0..n - p).all(|i| match (words[i], words[i + p]) {
            (Word::Value(a), Word::Value(b)) => a == b,
            (Word::Live(..), _) | (_, Word::Live(..)) => true,
            (Word::Skipped, _) | (_, Word::Skipped) => true,
            (a, b) => a == b,
        });
        if ok {
            return Some(p * 4);
        }
        p *= 2;
    }
    None
}

fn dump(o: &mut Out, words: &[Word]) {
    let mut i = 0;
    while i < words.len() {
        let w = words[i];
        // Collapse runs of identical non-live words.
        let mut j = i + 1;
        while j < words.len() && words[j] == w && !matches!(w, Word::Live(..)) {
            j += 1;
        }
        let range = |o: &mut Out| {
            if j - i > 1 {
                write!(o, "  +{:03x}..+{:03x}", i * 4, (j - 1) * 4)
            } else {
                write!(o, "  +{:03x}", i * 4)
            }
        };
        match w {
            Word::Value(0) | Word::Skipped => {}
            Word::Value(v) => {
                let _ = range(o);
                let _ = writeln!(o, " {v:08x}");
            }
            Word::Live(a, b) => {
                let _ = range(o);
                let _ = writeln!(o, " {a:08x} L {b:08x}");
            }
            Word::Fault(esr) => {
                let _ = range(o);
                let _ = writeln!(o, " F esr={esr:08x}");
            }
        }
        i = j;
    }
}

fn scan_region(o: &mut Out, region: &Region, words: &mut [Word; MAX_WORDS]) {
    let _ = writeln!(
        o,
        "@ {} {:08x} +{:#x} ...",
        region.name, region.base, region.len
    );
    let n = scan(region, words);
    let words = &words[..n];
    let faults = words.iter().filter(|w| matches!(w, Word::Fault(_))).count();
    let live = words.iter().filter(|w| matches!(w, Word::Live(..))).count();
    let nonzero = words
        .iter()
        .filter(|w| matches!(w, Word::Value(v) if *v != 0))
        .count();
    let period = mirror_period(words);
    let _ = write!(o, "  {nonzero} non-zero, {live} live, {faults} faulted");
    let shown = match period {
        Some(per) => {
            let _ = writeln!(o, ", mirrors every {per:#x}");
            &words[..per / 4]
        }
        None => {
            let _ = writeln!(o);
            words
        }
    };
    dump(o, shown);
}

/// One census word: `None` if nothing answered (the stale sentinel came
/// back), `Some(Err)` on a fault.
fn census_word(addr: usize) -> Option<Result<u32, u64>> {
    let _ = read_word(SENTINEL_ADDR);
    let v = read_word(addr);
    if v == Ok(SENTINEL) {
        // Either undecoded, or a register that really holds "time": check
        // with a different sentinel (the GPIO tag).
        let _ = read_word(0xFE20_00FC);
        if read_word(addr) != Ok(SENTINEL) {
            return None;
        }
    }
    Some(v)
}

/// Skip the parts whose results are in the module docs (read census,
/// found blocks, write probe of documented registers, GENET).
const SKIP_DONE: bool = true;

/// Like `scan_region`, but prints each offset before reading it (overwritten
/// by the next one), so a stalling register stays on screen. A read in
/// the USB block can hang even with its power domain on.
fn scan_region_traced(o: &mut Out, region: &Region, words: &mut [Word; MAX_WORDS]) {
    let _ = writeln!(
        o,
        "@ {} {:08x} +{:#x} (traced) ...",
        region.name, region.base, region.len
    );
    let n = (region.len / 4).min(MAX_WORDS);
    for (i, w) in words[..n].iter_mut().enumerate() {
        let off = i * 4;
        if region.skip.iter().any(|&(a, b)| (a..=b).contains(&off)) {
            *w = Word::Skipped;
            continue;
        }
        let _ = write!(o, "  reading +{off:03x}\r");
        *w = match read_word(region.base + off) {
            Ok(v) => Word::Value(v),
            Err(e) => Word::Fault(e),
        };
    }
    let _ = writeln!(o, "  read complete       ");
    dump(o, &words[..n]);
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart = Uart::new(
        p.UART0,
        (pins.gpio14.into_alt0(), NoPin),
        UartConfig::default(),
        48.MHz(),
    )
    .unwrap();
    let mut o = Out { uart };
    let _ = writeln!(o, "\nbcm2711-hal reg_probe 2: read-only register census");

    let mut words = [Word::Skipped; MAX_WORDS];
    for region in REGIONS.iter().filter(|_| !SKIP_DONE) {
        scan_region(&mut o, region, &mut words);
    }

    // --- Page census -------------------------------------------------------
    let _ = writeln!(
        o,
        "=== page census: first {CENSUS_WORDS} words of every uncovered 4 KiB page \
         (- = nothing answered, F = fault) ==="
    );
    let covered = |a: usize| {
        REGIONS
            .iter()
            .chain(GATED)
            .chain(FOUND)
            .any(|r| (r.base & !0xFFF..r.base + r.len).contains(&a))
    };
    for &(from, to) in if RUN_CENSUS { CENSUS } else { &[] } {
        let mut silent_from: Option<usize> = None;
        let mut page = from;
        while page < to {
            if covered(page) {
                page += 0x1000;
                continue;
            }
            // Overwritten by the next line; left standing if a read hangs.
            let _ = write!(o, "  reading {page:08x}\r");
            let mut vals = [None; CENSUS_WORDS];
            for (k, v) in vals.iter_mut().enumerate() {
                *v = census_word(page + 4 * k);
            }
            if vals.iter().all(Option::is_none) {
                silent_from.get_or_insert(page);
            } else {
                if let Some(s) = silent_from.take() {
                    let _ = writeln!(o, "  {s:08x}..{:08x}: nothing", page - 1);
                }
                let _ = write!(o, "  {page:08x}:");
                for v in vals {
                    let _ = match v {
                        None => write!(o, " --------"),
                        Some(Ok(x)) => write!(o, " {x:08x}"),
                        Some(Err(_)) => write!(o, " F       "),
                    };
                }
                let _ = writeln!(o);
            }
            page += 0x1000;
        }
        if let Some(s) = silent_from {
            let _ = writeln!(o, "  {s:08x}..{:08x}: nothing", to - 1);
        }
    }

    // --- Undocumented blocks found by the census --------------------------------
    let _ = writeln!(o, "=== blocks found by the census, read in full ===");
    for region in FOUND.iter().filter(|_| !SKIP_DONE) {
        scan_region(&mut o, region, &mut words);
    }

    // --- Write probe -----------------------------------------------------------
    let _ = writeln!(
        o,
        "=== write probe: rw = bits that take a written value, fixed1 = bits stuck at 1 ==="
    );
    for set in WRITES.iter().filter(|_| !SKIP_DONE) {
        probe_writes(&mut o, set);
    }

    // --- Writes to undocumented registers, before the gated blocks -------
    let _ = writeln!(o, "--- write probe of undocumented registers ---");
    for set in WRITES_UNKNOWN.iter().filter(|_| !SKIP_DONE) {
        probe_writes(&mut o, set);
    }

    // --- Possibly gated blocks, last -----------------------------------------
    let _ = writeln!(
        o,
        "--- possibly gated blocks: a hang here names the block above ---"
    );
    for region in GATED {
        if region.name == "USB" {
            match mailbox::set_power_state(mailbox::Device::Usb, true) {
                Ok(true) => {}
                r => {
                    let _ = writeln!(o, "@ USB: power domain not on ({r:?}), skipped");
                    continue;
                }
            }
        }
        if SKIP_DONE && region.name == "GENET" {
            continue;
        }
        if region.name == "USB" {
            scan_region_traced(&mut o, region, &mut words);
        } else {
            scan_region(&mut o, region, &mut words);
        }
    }

    let _ = writeln!(o, "DONE");
    loop {
        arch::wfe();
    }
}
