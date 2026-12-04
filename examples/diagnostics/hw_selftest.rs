//! Hardware self-test for the first run on a board: non-invasive checks of
//! most modules, printed as `PASS|FAIL|INFO <name>: <detail>` lines.
//!
//! Output goes to UART0 (GPIO14 TX, 115200 8N1) and to an HDMI text
//! console at the same time; on a board without either, the activity LED
//! (GPIO42) tells the result afterwards: a slow steady blink means every
//! check passed, otherwise it repeats bursts of N short blinks for N
//! failures.
//!
//! Checks run from safest to riskiest, each with a timeout. Nothing writes
//! OTP, the EEPROM or the SD card, and nothing resets the chip. `INFO`
//! lines answer the open questions listed in docs/hardware-testing.md:
//! copy the whole log back.
//!
//! With `--features usb` the USB OTG controller's hardware configuration
//! is read; with `--features ethernet` the GENET MAC and PHY are brought up
//! and the link is reported.
//!
//! The pin checks run only with `IO_BOARD = true` and assume the CM4 IO
//! board (nothing wired to GPIO4, 5, 6, 16, 26 on the 40-pin header):
//! pull-up/pull-down readback and edge events on the free pins, GPCLK0
//! driven on GPIO4 and counted back via GPLEV, and an I2C scan of BSC0 on
//! GPIO44/45 (the IO board's RTC at 0x51 and fan controller at 0x2f).

#![no_std]
#![no_main]

use bcm2711_hal::arm_local::ArmLocal;
use bcm2711_hal::arm_timer::ArmTimer;
use bcm2711_hal::clocks::{
    self, ClockManager, ClockSource, CmClock, GpClockOutput, Mash, Pll, PllChannel,
};
use bcm2711_hal::dma::{Channels, Dma};
use bcm2711_hal::framebuffer::{Console, Depth, Framebuffer, FramebufferConfig};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::gpio::{self as gpio, FunctionAlt0, Gpio14, Pin, PullUnknown};
use bcm2711_hal::interrupt::{self, Interrupt, IrqId, SgiTarget};
use bcm2711_hal::mailbox::{self, Clock};
use bcm2711_hal::multicore::{self, Core};
use bcm2711_hal::pac::{self, Mmio};
use bcm2711_hal::pmu::{Event, Pmu};
use bcm2711_hal::timer::{Alarm, Timer};
use bcm2711_hal::uart::{NoPin, Uart, UartConfig};
use bcm2711_hal::{self as hal, arch, arch_timer, eeprom, entry, rt, time, update};
use core::fmt::{self, Write};
use core::sync::atomic::{AtomicU32, Ordering};
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::InputPin;
use embedded_hal::i2c::I2c as _;
use panic_halt as _;

entry!(main);

type Uart0 = Uart<pac::UART0, (Pin<Gpio14, FunctionAlt0, PullUnknown>, NoPin)>;

/// Every output at once, plus the result counters.
struct Out {
    uart: Uart0,
    console: Option<Console<'static>>,
    pass: u32,
    fail: u32,
    info: u32,
}

#[derive(Clone, Copy, PartialEq)]
enum Level {
    Pass,
    Fail,
    Info,
}

impl Write for Out {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let _ = self.uart.write_str(s);
        if let Some(c) = self.console.as_mut() {
            let _ = c.write_str(s);
        }
        Ok(())
    }
}

impl Out {
    fn line(&mut self, level: Level, name: &str, args: fmt::Arguments) {
        let tag = match level {
            Level::Pass => {
                self.pass += 1;
                "PASS"
            }
            Level::Fail => {
                self.fail += 1;
                "FAIL"
            }
            Level::Info => {
                self.info += 1;
                "INFO"
            }
        };
        let _ = writeln!(self, "{tag} {name}: {args}");
    }
}

macro_rules! pass { ($o:expr, $n:expr, $($a:tt)*) => { $o.line(Level::Pass, $n, format_args!($($a)*)) }; }
macro_rules! fail { ($o:expr, $n:expr, $($a:tt)*) => { $o.line(Level::Fail, $n, format_args!($($a)*)) }; }
macro_rules! info { ($o:expr, $n:expr, $($a:tt)*) => { $o.line(Level::Info, $n, format_args!($($a)*)) }; }
macro_rules! check {
    ($o:expr, $ok:expr, $n:expr, $($a:tt)*) => {
        $o.line(if $ok { Level::Pass } else { Level::Fail }, $n, format_args!($($a)*))
    };
}

/// Waits until `done()` or `ms` milliseconds passed; returns `done()`.
fn wait_for(ms: u64, mut done: impl FnMut() -> bool) -> bool {
    let end = arch_timer::now() + arch_timer::Duration::millis(ms);
    while arch_timer::now() < end {
        if done() {
            return true;
        }
        core::hint::spin_loop();
    }
    done()
}

fn mhz(hz: u32) -> f32 {
    hz as f32 / 1e6
}

const LEN: usize = 4096;

#[repr(C, align(64))]
struct Buf([u32; LEN]);

static mut SRC: Buf = Buf([0; LEN]);
static mut DST_NORMAL: Buf = Buf([0; LEN]);
static mut DST_LITE: Buf = Buf([0; LEN]);
static mut DST_DMA4: Buf = Buf([0; LEN]);
static mut FB: Option<Framebuffer> = None;

static SGI_COUNT: AtomicU32 = AtomicU32::new(0);
static ALARM_COUNT: AtomicU32 = AtomicU32::new(0);
static PTIMER_COUNT: AtomicU32 = AtomicU32::new(0);
static CORES: AtomicU32 = AtomicU32::new(0);
static IDLE_CALLS: AtomicU32 = AtomicU32::new(0);

fn on_sgi() {
    SGI_COUNT.fetch_add(1, Ordering::Relaxed);
}

fn on_alarm() {
    // Clear the system timer match 1 (CS is write-1-to-clear).
    Mmio::new(pac::SYSTIMER::BASE).write(0x00, 1 << 1);
    ALARM_COUNT.fetch_add(1, Ordering::Relaxed);
}

fn on_idle() {
    IDLE_CALLS.fetch_add(1, Ordering::Relaxed);
}

/// The activity LED, driven raw: GPIO42 is also the EEPROM's SPI0 clock,
/// so the typed pin goes to the EEPROM check.
const LED: u8 = 42;

/// Whether the board is the CM4 IO board. The pin checks drive GPIO4, 5,
/// 6, 16, 26 and 44/45, which are free there; on the custom carrier GPIO6 is
/// LOAD_DISABLE, GPIO16 ADC_DRDY_N and GPIO26 FAN, so leave this false.
const IO_BOARD: bool = true;

fn led(on: bool) {
    gpio::raw::write(LED, on);
}

fn on_physical_timer() {
    arch::set_cntp_ctl(0);
    PTIMER_COUNT.fetch_add(1, Ordering::Relaxed);
}

#[allow(clippy::deref_addrof)]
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

    // HDMI console first, so everything below also appears on screen.
    let (console, fb_error) =
        match Framebuffer::new(FramebufferConfig::new(1280, 720, Depth::Bpp32)) {
            Ok(fb) => {
                // SAFETY: FB is set once here and only used by the console.
                let fb = unsafe { (*(&raw mut FB)).insert(fb) };
                (Some(Console::new(fb, 2)), None)
            }
            Err(e) => (None, Some(e)),
        };
    let mut o = Out {
        uart,
        console,
        pass: 0,
        fail: 0,
        info: 0,
    };
    let _ = writeln!(o, "\nbcm2711-hal hw_selftest {}", env!("CARGO_PKG_VERSION"));
    match fb_error {
        None => pass!(o, "framebuffer", "1280x720x32 console up"),
        Some(e) => info!(o, "framebuffer", "no framebuffer ({e:?}), UART only"),
    }

    // --- Runtime -------------------------------------------------------
    let el = arch::current_el();
    check!(o, el == 1, "rt.el", "running at EL{el}");
    check!(o, rt::mmu::enabled(), "rt.mmu", "MMU and caches on");
    let rc = rt::boot_reset_config();
    info!(
        o,
        "rt.pm_rstc",
        "{:#010x} at entry: D={:?} W={:?} S={:?} QRCFG={} FRCFG={} HRCFG={}",
        rt::boot_pm_rstc(),
        rc.d(),
        rc.watchdog(),
        rc.s(),
        rc.qrcfg(),
        rc.frcfg(),
        rc.hrcfg()
    );
    let mut wd = hal::watchdog::Watchdog::new(p.PM);
    let rr = wd.reset_reason();
    info!(
        o,
        "rt.pm_rsts",
        "{:#010x}: {} (partition {}), flags {:?}",
        rr.0,
        rr.as_str(),
        rr.partition(),
        rr.flags()
    );
    match rt::boot_dtb() {
        Some(dtb) => pass!(o, "rt.dtb", "device tree at {:p}", dtb),
        None => info!(o, "rt.dtb", "no device tree passed in x0"),
    }
    match update::boot_state() {
        Some(b) => info!(
            o,
            "rt.boot_state",
            "partition {:?}, tryboot {:?}, boot mode {:?}, last reset {}",
            b.partition,
            b.tryboot,
            b.boot_mode,
            match b.reset_reason() {
                Some(r) => r.as_str(),
                None => "not in the device tree",
            }
        ),
        None => info!(o, "rt.boot_state", "no /chosen/bootloader (no DTB)"),
    }
    let (heap, heap_len) = rt::heap_region();
    let (dma, dma_len) = rt::dma_region();
    info!(
        o,
        "rt.layout",
        "heap {:p} +{} KiB, .dma {:p} +{} KiB, stack {} KiB/core",
        heap,
        heap_len / 1024,
        dma,
        dma_len / 1024,
        rt::stack_size() / 1024
    );

    // --- Mailbox -------------------------------------------------------
    match mailbox::firmware_revision() {
        Ok(r) => pass!(o, "mbox.firmware", "revision {r} ({r:#x})"),
        Err(e) => fail!(o, "mbox.firmware", "{e:?}"),
    }
    let revision = mailbox::board_revision();
    match revision {
        Ok(r) => pass!(
            o,
            "mbox.revision",
            "{:#08x}: {}, {:?} MiB, processor {}, pcb rev {}",
            r.0,
            r.board_name(),
            r.memory_mib(),
            r.processor(),
            r.pcb_revision()
        ),
        Err(e) => fail!(o, "mbox.revision", "{e:?}"),
    }
    // The runtime maps RAM above 1 GiB from the revision's RAM size. Write
    // a distinct word at test addresses inside that RAM, push it out of
    // the cache, then read all back: an unmapped range faults (the run
    // stops here), a missing or aliased one reads back wrong.
    if let Some(mib) = revision.ok().and_then(|r| r.memory_mib()) {
        const GIB: usize = 1 << 30;
        let probes = [GIB, 2 * GIB, 3 * GIB - 4096, 4 * GIB, 8 * GIB - 4096];
        let ram = mib as usize * (1 << 20);
        let mut saved = [(0usize, 0u64); 5];
        let mut n = 0;
        for &a in probes
            .iter()
            .filter(|&&a| a + 8 <= ram && !(3 * GIB..4 * GIB).contains(&a))
        {
            let p = a as *mut u64;
            // SAFETY: RAM mapped normal by the runtime, unused by this
            // program; the old value is put back below.
            unsafe {
                saved[n] = (a, p.read_volatile());
                p.write_volatile(0x5A5A_0000_0000_0000 | a as u64);
            }
            hal::cache::clean_invalidate(p as *const u8, 8);
            n += 1;
        }
        let bad = saved[..n]
            .iter()
            .filter(|&&(a, _)| unsafe { (a as *const u64).read_volatile() } != 0x5A5A_0000_0000_0000 | a as u64)
            .count();
        for &(a, v) in &saved[..n] {
            unsafe { (a as *mut u64).write_volatile(v) };
            hal::cache::clean_invalidate(a as *const u8, 8);
        }
        check!(
            o,
            n > 0 && bad == 0 || mib <= 1024,
            "rt.ram_map",
            "{mib} MiB: {n} addresses above 1 GiB written and read back, {bad} wrong"
        );
    }
    let serial = mailbox::board_serial();
    match serial {
        Ok(s) => pass!(o, "mbox.serial", "{s:016x}"),
        Err(e) => fail!(o, "mbox.serial", "{e:?}"),
    }
    let mac = mailbox::board_mac();
    match mac {
        Ok(m) => pass!(o, "mbox.mac", "{m}"),
        Err(e) => fail!(o, "mbox.mac", "{e:?}"),
    }
    match (mailbox::arm_memory(), mailbox::vc_memory()) {
        (Ok((ab, asz)), Ok((vb, vsz))) => pass!(
            o,
            "mbox.memory",
            "ARM {ab:#x} +{} MiB, VC {vb:#x} +{} MiB",
            asz >> 20,
            vsz >> 20
        ),
        (a, v) => fail!(o, "mbox.memory", "{a:?} {v:?}"),
    }
    let fw_temp = mailbox::temperature();
    match fw_temp {
        Ok(t) => check!(o, t < 85_000, "mbox.temperature", "{} m°C", t),
        Err(e) => fail!(o, "mbox.temperature", "{e:?}"),
    }
    match mailbox::throttled() {
        Ok(t) => check!(
            o,
            !t.under_voltage(),
            "mbox.throttled",
            "{:#x} (under-voltage now: {}, since boot: {})",
            t.0,
            t.under_voltage(),
            t.under_voltage_occurred()
        ),
        Err(e) => fail!(o, "mbox.throttled", "{e:?}"),
    }
    let dma_mask = mailbox::dma_channels();
    match dma_mask {
        Ok(m) => info!(o, "mbox.dma_channels", "{m:#06x} free for the ARM"),
        Err(e) => fail!(o, "mbox.dma_channels", "{e:?}"),
    }

    // --- Bootloader EEPROM (read only) -------------------------------------
    {
        let core = clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
        let mut ee = eeprom::open(
            p.SPI0,
            pins.gpio40,
            pins.gpio41,
            pins.gpio42,
            pins.gpio43,
            4.MHz(),
            core.Hz(),
        );
        match ee.jedec_id() {
            Ok(id) => check!(
                o,
                matches!(id.size_bytes(), Some(s) if s >= eeprom::IMAGE_SIZE),
                "eeprom.jedec",
                "{:02x} {:02x} {:02x}, {:?} bytes",
                id.manufacturer,
                id.memory_type,
                id.capacity,
                id.size_bytes()
            ),
            Err(e) => fail!(o, "eeprom.jedec", "{e:?}"),
        }
        let mut sections = 0u32;
        match ee.for_each_section(|_| sections += 1) {
            Ok(()) => check!(o, sections > 0, "eeprom.sections", "{sections} sections"),
            Err(e) => fail!(o, "eeprom.sections", "{e:?} after {sections} sections"),
        }
        let mut vbuf = [0u8; 128];
        match ee.version_info(&mut vbuf) {
            Ok(v) => pass!(o, "eeprom.version", "{}", v.lines().next().unwrap_or("")),
            Err(e) => info!(o, "eeprom.version", "no versioninfo: {e:?}"),
        }
        info!(o, "eeprom.update_time", "{:?}", ee.update_time());
        let mut cbuf = [0u8; 4096];
        match ee.config(&mut cbuf) {
            Ok(c) => {
                pass!(o, "eeprom.bootconf", "{} bytes:", c.len());
                for l in c.lines().filter(|l| !l.trim().is_empty()) {
                    let _ = writeln!(o, "    {l}");
                }
            }
            Err(e) => fail!(o, "eeprom.bootconf", "{e:?}"),
        }
        drop(ee);
        eeprom::release_pins();
    }
    gpio::raw::set_function(LED, gpio::Function::Output);
    // GPLEV must follow the driven level: `Pin::toggle` relies on it.
    let mut levels = [false; 4];
    for (i, high) in [true, false, true, false].into_iter().enumerate() {
        led(high);
        arch_timer::wait(arch_timer::Duration::micros(10));
        levels[i] = gpio::raw::read(LED);
    }
    check!(
        o,
        levels == [true, false, true, false],
        "gpio.led_readback",
        "GPIO{LED} driven H/L/H/L, GPLEV read {levels:?}"
    );
    led(true);

    // --- Clocks --------------------------------------------------------
    for pll in [Pll::A, Pll::B, Pll::C, Pll::D] {
        match clocks::pll_rate(pll) {
            Some(r) => info!(o, "clk.pll", "{pll:?}: {:.3} MHz", mhz(r.raw())),
            None => info!(o, "clk.pll", "{pll:?}: off/unreadable"),
        }
    }
    for ch in [
        PllChannel::APer,
        PllChannel::CPer,
        PllChannel::CCore0,
        PllChannel::DPer,
        PllChannel::BArm,
    ] {
        match clocks::pll_channel_rate(ch) {
            Some(r) => info!(o, "clk.pll_channel", "{ch:?}: {:.3} MHz", mhz(r.raw())),
            None => info!(o, "clk.pll_channel", "{ch:?}: off"),
        }
    }
    match clocks::pll_channel_rate(PllChannel::DPer) {
        Some(r) if r.raw().abs_diff(750_000_000) < 1_000_000 => {
            pass!(o, "clk.plld_per", "750 MHz as assumed")
        }
        Some(r) => info!(
            o,
            "clk.plld_per",
            "{:.3} MHz, not the assumed 750",
            mhz(r.raw())
        ),
        None => fail!(o, "clk.plld_per", "unreadable"),
    }
    let mut cm = ClockManager::new(p.CM);
    for &c in CmClock::ALL {
        if let Some(r) = cm.cm_clock_rate(c) {
            info!(o, "clk.cm", "{:10} {:9.3} MHz", c.info().name, mhz(r.raw()));
        }
    }
    for (c, fw) in [
        (CmClock::Vpu, Clock::Core),
        (CmClock::Uart, Clock::Uart),
        (CmClock::Emmc2, Clock::Emmc2),
        (CmClock::Emmc, Clock::Emmc),
    ] {
        let ours = cm.cm_clock_rate(c).map(|h| h.raw());
        match (ours, mailbox::clock_rate(fw)) {
            (Some(a), Ok(b)) if b > 0 => check!(
                o,
                a.abs_diff(b) <= b / 100,
                "clk.vs_firmware",
                "{c:?}: registers {:.3} MHz, firmware {:.3} MHz",
                mhz(a),
                mhz(b)
            ),
            (a, b) => info!(
                o,
                "clk.vs_firmware", "{c:?}: registers {a:?}, firmware {b:?}"
            ),
        }
    }

    // --- Timers --------------------------------------------------------
    let cntfrq = arch_timer::programmed_frequency();
    check!(
        o,
        cntfrq == 54_000_000,
        "timer.cntfrq",
        "CNTFRQ_EL0 = {cntfrq}"
    );
    let (timer, mut alarm1, _alarm3) = Timer::new(p.SYSTIMER);
    {
        let s0 = timer.get_counter();
        let a0 = arch_timer::now();
        while (timer.get_counter() - s0).to_micros() < 100_000 {}
        let us = (timer.get_counter() - s0).to_micros();
        let ticks = (arch_timer::now() - a0).ticks();
        let rate = ticks * 1_000_000 / us.max(1);
        check!(
            o,
            rate.abs_diff(54_000_000) < 54_000,
            "timer.generic_vs_system",
            "generic timer counts {:.3} MHz against the 1 MHz system timer",
            rate as f32 / 1e6
        );
    }
    let mut arm_timer = ArmTimer::new(p.ARMC);
    let apb = arm_timer.measure_clock(&timer);
    info!(
        o,
        "timer.arm_timer_clock",
        "ARM timer (APB) clock {:.3} MHz",
        mhz(apb)
    );
    let (_mailboxes, mut local) = ArmLocal::new(p.ARM_LOCAL).split();
    {
        const TICKS: u32 = 10_800_000; // 100 ms at the documented 108 MHz
        // With the interrupt request enabled, so the flag is surely latched;
        // IRQs are still masked on the CPU and the GIC is not set up yet.
        local.start_ticks(TICKS, true);
        let s0 = timer.get_counter();
        let fired = wait_for(1000, || local.is_pending());
        let us = (timer.get_counter() - s0).to_micros();
        local.stop();
        local.clear_interrupt();
        if fired {
            let rate = TICKS as u64 * 1_000_000 / us.max(1);
            info!(
                o,
                "timer.local_timer_rate",
                "{:.1} MHz (documented 108 = both crystal edges)",
                rate as f32 / 1e6
            );
        } else {
            fail!(o, "timer.local_timer_rate", "did not reach zero within 1 s");
        }
    }

    // --- time (core::time on the generic timer, idle hook) ------------------
    {
        let s0 = timer.get_counter();
        let t0 = time::Instant::now();
        time::sleep(core::time::Duration::from_millis(50));
        let sys_us = (timer.get_counter() - s0).to_micros();
        let el_us = t0.elapsed().as_micros() as u64;
        check!(
            o,
            (50_000..51_000).contains(&sys_us) && el_us.abs_diff(sys_us) < 200,
            "time.sleep",
            "sleep(50 ms): system timer {sys_us} us, Instant {el_us} us"
        );
        time::set_idle_hook(Some(on_idle));
        let mut d = time::Delay::new();
        d.delay_ms(5);
        time::set_idle_hook(None);
        let calls = IDLE_CALLS.load(Ordering::Relaxed);
        d.delay_ms(5);
        check!(
            o,
            calls > 0 && IDLE_CALLS.load(Ordering::Relaxed) == calls,
            "time.idle_hook",
            "{calls} calls in a 5 ms Delay, none after removal"
        );
    }

    // --- OTP / AVS / RNG ---------------------------------------------------
    match hal::otp::Otp::new(p.OTP).info() {
        Ok(otp) => {
            if let Ok(s) = serial {
                // Only the low word (row 28) is shared: on a CM4 the
                // firmware reported high word 0x10000000, row 35 something
                // else.
                check!(
                    o,
                    otp.serial as u32 == s as u32 && otp.serial_valid,
                    "otp.serial",
                    "row 28 {:08x} (row 29 inverse: {}), mailbox low {:08x}",
                    otp.serial as u32,
                    otp.serial_valid,
                    s as u32
                );
                info!(
                    o,
                    "otp.serial_hi",
                    "row 35 {:08x}, mailbox high {:08x}",
                    otp.serial >> 32,
                    s >> 32
                );
            }
            if let Ok(r) = revision {
                check!(
                    o,
                    otp.revision == r.0,
                    "otp.revision",
                    "OTP {:#x}, mailbox {:#x}",
                    otp.revision,
                    r.0
                );
            }
            match mailbox::customer_otp() {
                Ok(c) => check!(
                    o,
                    c == otp.customer,
                    "otp.customer",
                    "{:08x?}",
                    otp.customer
                ),
                Err(e) => info!(o, "otp.customer", "mailbox: {e:?}"),
            }
            info!(
                o,
                "otp.rows",
                "bootmode {:#x}, ext revision {:#x}, MAC rows {:08x?}",
                otp.bootmode,
                otp.revision_ext,
                otp.mac_rows
            );
        }
        Err(e) => fail!(o, "otp.read", "{e:?}"),
    }
    match (
        hal::avs::Avs::new(p.AVS).temperature_millicelsius(),
        fw_temp,
    ) {
        (Some(a), Ok(f)) => check!(
            o,
            a.abs_diff(f as i32) < 5_000,
            "avs.temperature",
            "AVS {a} m°C, firmware {f} m°C"
        ),
        (a, f) => fail!(o, "avs.temperature", "AVS {a:?}, firmware {f:?}"),
    }
    {
        let mut rng = hal::rng::Rng::new(p.RNG);
        let mut words = [0u32; 64];
        let mut err = None;
        for w in words.iter_mut() {
            match rng.next_u32() {
                Ok(v) => *w = v,
                Err(e) => {
                    err = Some(e);
                    break;
                }
            }
        }
        match err {
            Some(e) => fail!(o, "rng", "{e:?}"),
            None => {
                let ones: u32 = words.iter().map(|w| w.count_ones()).sum();
                let all_same = words.iter().all(|&w| w == words[0]);
                check!(
                    o,
                    !all_same && (900..1150).contains(&ones),
                    "rng",
                    "64 words, {ones}/2048 bits set, first {:08x} {:08x}",
                    words[0],
                    words[1]
                );
            }
        }
    }

    // --- PMU -------------------------------------------------------------
    {
        let mut pmu = Pmu::new();
        pmu.set_cycles_enabled(true);
        let ok = pmu.configure(0, Event::InstructionsRetired).is_ok();
        let c0 = pmu.cycles();
        let i0 = pmu.read(0).unwrap_or(0);
        let mut x = 0u64;
        for i in 0..100_000u64 {
            x = core::hint::black_box(x.wrapping_add(i));
        }
        let cycles = pmu.cycles() - c0;
        let instr = pmu.read(0).unwrap_or(0).wrapping_sub(i0);
        check!(
            o,
            ok && cycles > 0 && instr > 0,
            "pmu",
            "{} counters, loop: {cycles} cycles, {instr} instructions",
            pmu.num_counters()
        );
    }

    // --- DMA (also checks cache maintenance) ------------------------------
    {
        let channels = Dma::new(p.DMA);
        let mask = dma_mask.unwrap_or(0);
        // SAFETY: the buffers are used only here.
        let (src, d_n, d_l, d_4): (&'static [u32; LEN], _, _, _) = unsafe {
            let src = &mut *(&raw mut SRC.0);
            for (i, w) in src.iter_mut().enumerate() {
                *w = (i as u32).wrapping_mul(0x9E37_79B9) ^ 0xA5A5_5A5A;
            }
            (
                src,
                &mut *(&raw mut DST_NORMAL.0),
                &mut *(&raw mut DST_LITE.0),
                &mut *(&raw mut DST_DMA4.0),
            )
        };
        macro_rules! dma_check {
            ($ch:expr, $n:expr, $dst:expr, $name:expr) => {
                if Channels::is_free(mask, $n) {
                    match $ch.memcpy(src, $dst) {
                        Ok(mut t) => {
                            if wait_for(100, || t.is_done()) {
                                let (r, (_c, _s, d)) = t.wait();
                                check!(
                                    o,
                                    r == Ok(()) && d[..] == src[..],
                                    $name,
                                    "channel {}: {:?}, data {}",
                                    $n,
                                    r,
                                    if d[..] == src[..] { "ok" } else { "MISMATCH" }
                                );
                            } else {
                                let _ = t.abort();
                                fail!(o, $name, "channel {} timed out (aborted)", $n);
                            }
                        }
                        Err((e, _)) => fail!(o, $name, "channel {}: {e:?}", $n),
                    }
                } else {
                    info!(o, $name, "channel {} reserved by the firmware, skipped", $n);
                }
            };
        }
        info!(
            o,
            "dma.lite_detect",
            "ch5 lite={} ch7 lite={} (expect false/true)",
            channels.ch5.hw_is_lite(),
            channels.ch7.hw_is_lite()
        );
        dma_check!(channels.ch5, 5, d_n, "dma.normal");
        dma_check!(channels.ch7, 7, d_l, "dma.lite");
        dma_check!(channels.ch12, 12, d_4, "dma.dma4");
    }

    // --- Interrupts --------------------------------------------------------
    interrupt::init();
    interrupt::register(IrqId::sgi(2), on_sgi);
    interrupt::enable(IrqId::sgi(2));
    interrupt::register(Interrupt::SystemTimer1, on_alarm);
    interrupt::enable(Interrupt::SystemTimer1);
    interrupt::register(Interrupt::PhysicalTimer, on_physical_timer);
    interrupt::enable(Interrupt::PhysicalTimer);
    interrupt::enable_irqs();
    interrupt::send_sgi(2, SgiTarget::Myself);
    check!(
        o,
        wait_for(50, || SGI_COUNT.load(Ordering::Relaxed) > 0),
        "gic.sgi",
        "SGI 2 to self handled"
    );
    let _ = alarm1.schedule(hal::timer::Duration::millis(10));
    check!(
        o,
        wait_for(100, || ALARM_COUNT.load(Ordering::Relaxed) > 0),
        "gic.system_timer",
        "Alarm1 interrupt (GIC SPI 97)"
    );
    {
        // SAFETY: the only physical timer handle on core 0.
        let mut pt = unsafe { arch_timer::PhysicalTimer::new() };
        pt.schedule(arch_timer::Duration::millis(10));
        check!(
            o,
            wait_for(100, || PTIMER_COUNT.load(Ordering::Relaxed) > 0),
            "gic.physical_timer",
            "EL1 physical timer interrupt (PPI 30)"
        );
        pt.cancel();
    }
    info!(
        o,
        "gic.unhandled",
        "{} unhandled interrupts",
        interrupt::unhandled_count()
    );
    interrupt::disable_irqs();

    // --- Multicore ---------------------------------------------------------
    for core in [Core::Core1, Core::Core2, Core::Core3] {
        match multicore::spawn(core, || {
            CORES.fetch_add(1, Ordering::AcqRel);
        }) {
            Ok(()) => {}
            Err(e) => fail!(o, "multicore.spawn", "{core:?}: {e:?}"),
        }
    }
    let n = wait_for(100, || CORES.load(Ordering::Acquire) == 3);
    check!(
        o,
        n,
        "multicore",
        "{} of 3 secondary cores ran",
        CORES.load(Ordering::Acquire)
    );

    // --- UART loopback (no pins) -------------------------------------------
    macro_rules! uart_loop {
        ($dev:expr, $name:expr) => {{
            match Uart::new($dev, (NoPin, NoPin), UartConfig::default(), 48.MHz()) {
                Ok(mut u) => {
                    u.set_loopback(true);
                    let msg = *b"\x55\xAA\x00\xFFbcm";
                    u.write_full_blocking(&msg);
                    let mut back = [0u8; 7];
                    let mut n = 0;
                    let ok = wait_for(20, || {
                        while n < back.len() {
                            match u.read_byte() {
                                Ok(b) => {
                                    back[n] = b;
                                    n += 1;
                                }
                                Err(_) => break,
                            }
                        }
                        n == back.len()
                    });
                    check!(
                        o,
                        ok && back == msg,
                        $name,
                        "internal loopback {:02x?}",
                        &back[..n]
                    );
                    u.set_loopback(false);
                }
                Err(e) => fail!(o, $name, "{e:?}"),
            }
        }};
    }
    uart_loop!(p.UART2, "uart2.loopback");
    uart_loop!(p.UART3, "uart3.loopback");
    uart_loop!(p.UART4, "uart4.loopback");
    uart_loop!(p.UART5, "uart5.loopback");

    // --- I2C5 base address question ---------------------------------------
    {
        // BSC5 is disabled after boot; DIV (+0x14) is a harmless config
        // register. Write a marker at one base, read it at the other.
        const DIV: usize = 0x14;
        let a = Mmio::new(0xFE20_5A00);
        let b = Mmio::new(0xFE20_5A80);
        let (a0, b0) = (a.read(DIV), b.read(DIV));
        a.write(DIV, 0x05DC);
        let (a1, b1) = (a.read(DIV), b.read(DIV));
        b.write(DIV, 0x0BB8);
        let (a2, b2) = (a.read(DIV), b.read(DIV));
        a.write(DIV, a0);
        if b2 != a0 {
            b.write(DIV, b0);
        }
        let verdict = match (a1 == 0x05DC, b2 == 0x0BB8, b1 == 0x05DC || a2 == 0x0BB8) {
            (true, true, true) => "same block (0xA80 mirrors 0xA00)",
            (true, true, false) => "two different register blocks",
            (true, false, _) => "only 0x7E205A00 responds (Linux/Zephyr right)",
            (false, true, _) => "only 0x7E205A80 responds (datasheet/Circle right)",
            (false, false, _) => "neither responds",
        };
        info!(
            o,
            "i2c5.address", "{verdict}; DIV a={a0:#x}/{a1:#x}/{a2:#x} b={b0:#x}/{b1:#x}/{b2:#x}"
        );
    }

    // --- SHA-256 (update module) ------------------------------------------
    {
        let d = update::Sha256::digest(b"abc");
        let h = update::hex(&d);
        let h = core::str::from_utf8(&h).unwrap_or("?");
        check!(
            o,
            h == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            "update.sha256",
            "sha256(abc) = {}...",
            &h[..16]
        );
    }

    // --- Pin checks (CM4 IO board only, see IO_BOARD) -----------------------
    if IO_BOARD {
        // --- GPIO pulls and edge events (free IO-board header pins) ------------
        {
            let mut free = [
                pins.gpio5.into_pull_down_input().into_dyn(),
                pins.gpio6.into_pull_down_input().into_dyn(),
                pins.gpio16.into_pull_down_input().into_dyn(),
                pins.gpio26.into_pull_down_input().into_dyn(),
            ];
            let mut delay = arch_timer::Delay::new();
            for pin in free.iter_mut() {
                let n = pin.id();
                delay.delay_us(100);
                let low = pin.is_low().unwrap_or(false);
                gpio::raw::clear_event(n);
                gpio::raw::set_event(n, gpio::Event::RisingEdge, true);
                pin.set_pull(gpio::Pull::Up);
                delay.delay_us(100);
                let high = pin.is_high().unwrap_or(false);
                let edge = gpio::raw::event_pending(n);
                gpio::raw::set_event(n, gpio::Event::RisingEdge, false);
                gpio::raw::clear_event(n);
                pin.set_pull(gpio::Pull::Down);
                check!(
                    o,
                    low && high && edge,
                    "gpio.pull",
                    "GPIO{n}: pull-down low={low}, pull-up high={high}, rising edge latched={edge}"
                );
            }
        }

        // --- GPCLK0 on GPIO4, counted back through GPLEV -------------------------
        match GpClockOutput::new(
            &mut cm,
            pins.gpio4.into_alt0(),
            ClockSource::Oscillator,
            20.kHz(),
            Mash::Integer,
        ) {
            Ok(gp) => {
                let f = gp.frequency().raw();
                let mut edges = 0u32;
                let mut last = gpio::raw::read(4);
                let end = arch_timer::now() + arch_timer::Duration::millis(100);
                while arch_timer::now() < end {
                    let l = gpio::raw::read(4);
                    if l && !last {
                        edges += 1;
                    }
                    last = l;
                }
                let measured = edges * 10;
                check!(
                    o,
                    measured.abs_diff(f) <= f / 50,
                    "clk.gpclk0",
                    "set {f} Hz, counted {measured} Hz on GPIO4"
                );
                let pin = gp.free(&mut cm);
                let _ = pin.into_pull_down_input();
            }
            Err(e) => fail!(o, "clk.gpclk0", "{e:?}"),
        }

        // --- I2C0 on GPIO44/45 (IO board: RTC 0x51, fan controller 0x2f) ---------
        {
            let core = clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
            let sda = pins.gpio44.into_pull_up_input().into_alt1();
            let scl = pins.gpio45.into_pull_up_input().into_alt1();
            let mut i2c = hal::i2c::I2c::new(p.I2C0, (sda, scl), 100.kHz(), core.Hz());
            let mut found = [0u8; 16];
            let mut n = 0;
            for addr in 0x08u8..0x78 {
                let mut b = [0u8];
                if i2c.read(addr, &mut b).is_ok() && n < found.len() {
                    found[n] = addr;
                    n += 1;
                }
            }
            let rtc = found[..n].contains(&0x51);
            check!(
                o,
                rtc,
                "i2c0.scan",
                "devices {:02x?} (RTC 0x51 expected)",
                &found[..n]
            );
            if rtc {
                // PCF85063A: seconds register 0x04, BCD, bit 7 = oscillator stopped.
                let mut sec = [0u8; 1];
                match i2c.write_read(0x51u8, &[0x04], &mut sec) {
                    Ok(()) => info!(
                        o,
                        "i2c0.rtc",
                        "seconds register {:#04x}{}",
                        sec[0],
                        if sec[0] & 0x80 != 0 {
                            " (OS flag: clock not set)"
                        } else {
                            ""
                        }
                    ),
                    Err(e) => fail!(o, "i2c0.rtc", "{e:?}"),
                }
            }
        }
    } else {
        info!(
            o,
            "pins", "GPIO pull, GPCLK0 and I2C0 checks skipped (IO_BOARD = false)"
        );
    }

    // --- USB controller configuration ------------------------------------
    #[cfg(feature = "usb")]
    match hal::usb::Usb::new(p.USB) {
        Ok(usb) => info!(
            o,
            "usb.hwcfg",
            "{} device endpoints (incl. EP0), FIFO {} words (crate uses {} / {})",
            usb.hardware_endpoints(),
            usb.fifo_depth_words(),
            hal::usb::ENDPOINT_COUNT,
            hal::usb::FIFO_DEPTH_WORDS
        ),
        Err(e) => fail!(o, "usb.power", "{e:?}"),
    }
    #[cfg(not(feature = "usb"))]
    info!(o, "usb.hwcfg", "skipped (build with --features usb)");

    // --- SD card / eMMC (read only) ----------------------------------------
    match hal::sdhci::Sdhci::new(p.EMMC2, hal::sdhci::Config::default()) {
        Ok(mut sd) => match sd.init_card() {
            Ok(card) => {
                pass!(
                    o,
                    "sd.init",
                    "{:?} '{}' {} MiB, {}-bit, {:.1} MHz{}",
                    card.kind,
                    card.cid.name_str(),
                    card.capacity_bytes() >> 20,
                    card.bus_width.lines(),
                    mhz(card.frequency.raw()),
                    if card.high_speed { ", high speed" } else { "" }
                );
                let mut block = [[0u8; hal::sdhci::BLOCK_LEN]; 1];
                match sd.read_blocks(0, &mut block) {
                    Ok(()) => check!(
                        o,
                        block[0][510] == 0x55 && block[0][511] == 0xAA,
                        "sd.read",
                        "block 0 signature {:02x}{:02x} (MBR = 55aa)",
                        block[0][510],
                        block[0][511]
                    ),
                    Err(e) => fail!(o, "sd.read", "{e:?}"),
                }
            }
            Err(e) => fail!(o, "sd.init", "{e:?}"),
        },
        Err(e) => fail!(o, "sd.host", "{e:?}"),
    }

    // --- PCIe ----------------------------------------------------------------
    match hal::pcie::Pcie::new(p.PCIE, hal::pcie::Config::default()) {
        Ok(mut pcie) => {
            let link = pcie.link();
            pass!(
                o,
                "pcie.link",
                "rev {:#06x}, {} x{}{}",
                pcie.revision(),
                link.speed.as_str(),
                link.width,
                if link.ssc { " SSC" } else { "" }
            );
            let mut devices = [None; 8];
            match pcie.enumerate(&mut devices) {
                Ok(n) => {
                    for d in devices.iter().flatten().take(n) {
                        info!(
                            o,
                            "pcie.device",
                            "{:?} {:04x}:{:04x} class {:06x}{}",
                            d.bdf,
                            d.vendor,
                            d.device,
                            d.class,
                            if d.is_vl805() { " (VL805)" } else { "" }
                        );
                    }
                }
                Err(e) => fail!(o, "pcie.enumerate", "{e:?}"),
            }
        }
        // On a CM4 the link depends on the carrier board.
        Err(e) => info!(o, "pcie.link", "no link: {e:?}"),
    }

    // --- Ethernet ------------------------------------------------------------
    #[cfg(feature = "ethernet")]
    {
        let mac = mac.unwrap_or(mailbox::MacAddr([0x02, 0, 0, 0, 0, 1]));
        let (dma, len) = rt::dma_region();
        if len >= hal::ethernet::DMA_BYTES {
            // SAFETY: the .dma section is used by nothing else here.
            match unsafe { hal::ethernet::Genet::new(p.GENET, mac, dma) } {
                Ok(mut eth) => {
                    let rev = eth.revision();
                    check!(
                        o,
                        rev >> 24 == 6,
                        "eth.revision",
                        "GENET {rev:#010x}, PHY at MDIO {}",
                        eth.phy_address()
                    );
                    match eth.phy_id() {
                        Ok((id1, id2)) => check!(
                            o,
                            id1 == 0x600d && id2 & 0xfff0 == 0x84a0,
                            "eth.phy_id",
                            "{id1:04x}:{id2:04x} (BCM54213PE = 600d:84a2)"
                        ),
                        Err(e) => fail!(o, "eth.phy_id", "{e:?}"),
                    }
                    let link = {
                        let mut l = None;
                        wait_for(5000, || {
                            l = eth.poll_link();
                            l.is_some()
                        });
                        l
                    };
                    match link {
                        Some(l) => pass!(
                            o,
                            "eth.link",
                            "{} Mbit/s, full duplex {}",
                            l.mbps,
                            l.full_duplex
                        ),
                        None => info!(o, "eth.link", "MAC/PHY up, no link within 5 s (cable?)"),
                    }
                }
                Err(e) => fail!(o, "eth.init", "{e:?}"),
            }
        }
    }
    #[cfg(not(feature = "ethernet"))]
    info!(o, "eth", "skipped (build with --features ethernet)");

    // --- Watchdog (started, fed and stopped again; no reset) ---------------
    {
        let mut delay = arch_timer::Delay::new();
        match wd.start(hal::fugit::MillisDurationU32::millis(10_000)) {
            Ok(()) => {
                let t0 = wd.time_left().to_millis();
                delay.delay_ms(200);
                let t1 = wd.time_left().to_millis();
                wd.feed();
                let t2 = wd.time_left().to_millis();
                let running = wd.is_running();
                wd.stop();
                delay.delay_ms(50);
                let stopped = !wd.is_running();
                check!(
                    o,
                    running && stopped && t1 < t0 && t2 > t1 && t0.abs_diff(10_000) < 50,
                    "watchdog",
                    "left {t0} ms, after 200 ms {t1} ms, fed {t2} ms; running {running}, stopped {stopped}"
                );
            }
            Err(e) => fail!(o, "watchdog", "{e:?}"),
        }
    }

    // --- Summary -------------------------------------------------------------
    let (passed, fails, infos) = (o.pass, o.fail, o.info);
    let _ = writeln!(o, "SUMMARY: {passed} passed, {fails} failed, {infos} info");
    let mut delay = arch_timer::Delay::new();
    loop {
        if fails == 0 {
            led(true);
            delay.delay_ms(1000);
            led(false);
            delay.delay_ms(1000);
        } else {
            for _ in 0..fails.min(20) {
                led(true);
                delay.delay_ms(150);
                led(false);
                delay.delay_ms(250);
            }
            delay.delay_ms(1500);
        }
    }
}
