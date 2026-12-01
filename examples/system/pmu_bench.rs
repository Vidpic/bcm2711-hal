//! Cortex-A72 performance counters: cycles, instructions and cache misses
//! of a small loop, and memcpy bandwidth from cached RAM versus the
//! non-cacheable `.dma` section. Results on UART0 (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::mailbox::{self, Clock};
use bcm2711_hal::pmu::{Event, Pmu};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

const LEN: usize = 64 * 1024;

static mut CACHED_SRC: [u8; LEN] = [1; LEN];
static mut CACHED_DST: [u8; LEN] = [0; LEN];
#[unsafe(link_section = ".dma")]
static mut UNCACHED_SRC: [u8; LEN] = [0; LEN];
#[unsafe(link_section = ".dma")]
static mut UNCACHED_DST: [u8; LEN] = [0; LEN];

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let arm_hz = mailbox::clock_rate(Clock::Arm).unwrap_or(1_500_000_000);
    let mut pmu = Pmu::new();
    writeln!(
        uart,
        "\nPMU: {} event counters, ARM clock {arm_hz} Hz",
        pmu.num_counters()
    )
    .unwrap();

    let events = [
        Event::InstructionsRetired,
        Event::L1dCacheAccess,
        Event::L1dCacheRefill,
        Event::BranchMispredicted,
    ];
    match pmu.measure(&events, || {
        let mut x = 0u64;
        for i in 0..100_000u64 {
            x = x.wrapping_mul(6364136223846793005).wrapping_add(i);
        }
        core::hint::black_box(x)
    }) {
        Ok((_, m)) => writeln!(
            uart,
            "loop: {} cycles, {} instructions (IPC {}.{:02}), L1D {} accesses / {} refills, {} mispredicts",
            m.cycles,
            m.counts[0],
            m.counts[0] as u64 / m.cycles.max(1),
            m.counts[0] as u64 * 100 / m.cycles.max(1) % 100,
            m.counts[1],
            m.counts[2],
            m.counts[3]
        )
        .unwrap(),
        Err(e) => writeln!(uart, "measure failed: {e:?}").unwrap(),
    }

    // SAFETY: main is the only user of the buffers. (The raw-pointer
    // detour avoids references to `static mut`.)
    #[allow(clippy::deref_addrof)]
    let (cs, cd, us, ud) = unsafe {
        (
            &*(&raw const CACHED_SRC),
            &mut *(&raw mut CACHED_DST),
            &*(&raw const UNCACHED_SRC),
            &mut *(&raw mut UNCACHED_DST),
        )
    };
    for (name, src, dst) in [("cached", cs, cd), ("uncached", us, ud)] {
        let r = pmu.measure(&[Event::BusAccess], || {
            dst.copy_from_slice(src);
            core::hint::black_box(&dst[0]);
        });
        if let Ok((_, m)) = r {
            let mb_s = LEN as u64 * arm_hz as u64 / m.cycles.max(1) / 1_000_000;
            writeln!(
                uart,
                "memcpy {LEN} B {name}: {} cycles, {mb_s} MB/s, {} bus accesses",
                m.cycles, m.counts[0]
            )
            .unwrap();
        }
    }
    loop {
        hal::arch::wfe();
    }
}
