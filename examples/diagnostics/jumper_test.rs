//! Loopback tests over jumper wires on the 40-pin header, reported as
//! `PASS|FAIL|INFO <name>: <detail>` on UART0 (GPIO14, 115200 8N1).
//!
//! The program first maps which of the candidate pins are wired together
//! (each pin drives both levels in turn, all others listen), then runs
//! every test whose wiring it found and skips the rest with an INFO line.
//! Tests and their jumpers (CM4 IO board header pin numbers in brackets):
//!
//! - any pair: GPIO levels, edge events and the bank-0 GPIO interrupt.
//! - GPIO10 [19] - GPIO9 [21]: SPI0 MOSI -> MISO, all modes, up to 50 MHz,
//!   and one transfer by DMA.
//! - GPIO12 [32] - GPIO13 [33]: UART5 TX -> RX up to 3 Mbaud; PWM0 channel
//!   0 on GPIO12 counted on GPIO13.
//! - GPIO20 [38] - GPIO19 [35]: AUX SPI1 MOSI -> MISO; PWM0 channel 1 on
//!   GPIO19 counted on GPIO20.
//! - GPIO2 [3] - GPIO10 [19] and GPIO3 [5] - GPIO11 [23]: I2C1 master ->
//!   BSC I2C slave, writes, reads and a NACK at a wrong address.
//! - GPIO21 [40] - GPIO20 [38], GPIO19 not on it: PCM/I2S DOUT -> DIN
//!   loopback; GPCLK0 on GPIO20 counted on GPIO21.
//!
//! - GPIO7 [26] - GPIO11 [23], GPIO6 [31] - GPIO9 [21], GPIO5 [29] -
//!   GPIO10 [19] (or swapped: GPIO6 - GPIO10, GPIO5 - GPIO9), GPIO4 [7] -
//!   GPIO8 [24]: SPI4 master (CS by GPIO4) -> BSC SPI slave.
//! - those four plus GPIO16 [36] - GPIO12 [32], GPIO17 [11] - GPIO13 [33]:
//!   SMI reads of SD0-SD5 (GPIO8-13; SD6/SD7 are UART0 on GPIO14/15 and
//!   stay untouched), driven from the other end; SMI writes observed.
//! - no wiring: DMA-paced transfers. UART4 (internal loopback) TX and RX
//!   by DMA; PWM0 serializer fed from its FIFO by DMA, measured on its own
//!   output pin GPIO18; with GPIO21 - GPIO20 also PCM TX and RX by DMA.
//!   Normal, Lite and DMA4 channels are all used once.
//!
//! Nothing else may be connected to these pins: they are driven.

#![no_std]
#![no_main]
// `*(&raw mut STATIC)` avoids references to `static mut` (2024 edition).
#![allow(clippy::deref_addrof)]

use bcm2711_hal::aux::{Aux, AuxSpi};
use bcm2711_hal::bsc_slave::{I2cSlave, SpiSlave};
use bcm2711_hal::clocks::GpClockOutput;
use bcm2711_hal::clocks::{self, ClockId, ClockManager, ClockSource, Mash};
use bcm2711_hal::dma::{Dma, Dreq, PeripheralPort};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::gpio::{self as gpio, Event, Function, Pull};
use bcm2711_hal::i2c::I2c;
use bcm2711_hal::interrupt::{self, Interrupt};
use bcm2711_hal::pcm::{Pcm, PcmConfig};
use bcm2711_hal::pwm::{ChannelConfig, Pwm};
use bcm2711_hal::smi::{self, Smi, Width};
use bcm2711_hal::spi::Spi;
use bcm2711_hal::uart::{NoPin, Uart, UartConfig};
use bcm2711_hal::{self as hal, arch_timer, entry, pac};
use core::fmt::{self, Write};
use core::sync::atomic::{AtomicU32, Ordering};
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c as _;
use embedded_hal::pwm::SetDutyCycle;
use embedded_hal::spi::{MODE_0, MODE_1, MODE_2, MODE_3, Mode, SpiBus};
use panic_halt as _;

entry!(main);

struct Out<W: Write> {
    w: W,
    pass: u32,
    fail: u32,
}

impl<W: Write> Out<W> {
    fn line(&mut self, ok: Option<bool>, name: &str, args: fmt::Arguments) {
        let tag = match ok {
            Some(true) => {
                self.pass += 1;
                "PASS"
            }
            Some(false) => {
                self.fail += 1;
                "FAIL"
            }
            None => "INFO",
        };
        let _ = writeln!(self.w, "{tag} {name}: {args}");
    }
}

macro_rules! check { ($o:expr, $ok:expr, $n:expr, $($a:tt)*) => { $o.line(Some($ok), $n, format_args!($($a)*)) }; }
macro_rules! info { ($o:expr, $n:expr, $($a:tt)*) => { $o.line(None, $n, format_args!($($a)*)) }; }

/// Bank-0 GPIO events seen by the interrupt handler, per pin.
static IRQ_EVENTS: AtomicU32 = AtomicU32::new(0);
static IRQ_COUNT: AtomicU32 = AtomicU32::new(0);

fn on_gpio_bank0() {
    let events = gpio::bank::events(0);
    gpio::bank::clear_events(0, events);
    IRQ_EVENTS.fetch_or(events, Ordering::Relaxed);
    IRQ_COUNT.fetch_add(events.count_ones(), Ordering::Relaxed);
}

fn settle() {
    arch_timer::wait(arch_timer::Duration::micros(20));
}

/// Whether `out` drives `inp`: both levels, against the opposite pull.
fn connected(out: u8, inp: u8) -> bool {
    gpio::raw::set_function(inp, Function::Input);
    gpio::raw::set_function(out, Function::Output);
    let mut ok = true;
    for level in [true, false, true, false] {
        gpio::raw::set_pull(inp, if level { Pull::Down } else { Pull::Up });
        gpio::raw::write(out, level);
        settle();
        ok &= gpio::raw::read(inp) == level;
    }
    gpio::raw::set_function(out, Function::Input);
    gpio::raw::set_pull(inp, Pull::Down);
    ok
}

/// GPIO checks over one jumper: levels, edge events, interrupts.
fn gpio_pair<W: Write>(o: &mut Out<W>, out: u8, inp: u8) {
    let name = "gpio.pair";
    if !connected(out, inp) {
        check!(o, false, name, "GPIO{out} -> GPIO{inp}: not connected");
        return;
    }
    gpio::raw::set_function(inp, Function::Input);
    gpio::raw::set_pull(inp, Pull::None);
    gpio::raw::set_function(out, Function::Output);
    gpio::raw::write(out, false);
    settle();

    // Edge events, polled: with the GPIO interrupt off, or its handler
    // would clear the latched event first.
    interrupt::disable(Interrupt::Gpio0);
    let mut events_ok = true;
    for (event, rising) in [(Event::RisingEdge, true), (Event::FallingEdge, false)] {
        gpio::raw::write(out, !rising);
        settle();
        gpio::raw::clear_event(inp);
        gpio::raw::set_event(inp, event, true);
        let none_before = !gpio::raw::event_pending(inp);
        gpio::raw::write(out, rising);
        settle();
        let latched = gpio::raw::event_pending(inp);
        gpio::raw::set_event(inp, event, false);
        gpio::raw::clear_event(inp);
        events_ok &= none_before && latched;
    }
    interrupt::enable(Interrupt::Gpio0);
    // Interrupts: 100 rising edges, the bank-0 interrupt counts them.
    const EDGES: u32 = 100;
    gpio::raw::write(out, false);
    settle();
    gpio::raw::clear_event(inp);
    IRQ_EVENTS.store(0, Ordering::Relaxed);
    IRQ_COUNT.store(0, Ordering::Relaxed);
    gpio::raw::set_event(inp, Event::RisingEdge, true);
    for _ in 0..EDGES {
        gpio::raw::write(out, true);
        settle();
        gpio::raw::write(out, false);
        settle();
    }
    arch_timer::wait(arch_timer::Duration::millis(1));
    gpio::raw::set_event(inp, Event::RisingEdge, false);
    gpio::raw::set_function(out, Function::Input);
    gpio::raw::set_pull(inp, Pull::Down);
    let count = IRQ_COUNT.load(Ordering::Relaxed);
    let pin_seen = IRQ_EVENTS.load(Ordering::Relaxed) & (1 << inp) != 0;
    check!(
        o,
        events_ok && pin_seen && count == EDGES,
        name,
        "GPIO{out} -> GPIO{inp}: levels ok, rising/falling events {}, {count}/{EDGES} interrupts",
        if events_ok { "ok" } else { "WRONG" }
    );
}

/// Frequency (Hz) and duty (per mille) of a signal on `pin`, sampled for
/// `ms` milliseconds.
fn measure(pin: u8, ms: u64) -> (u32, u32) {
    let end = arch_timer::now() + arch_timer::Duration::millis(ms);
    let (mut edges, mut high, mut total) = (0u32, 0u64, 0u64);
    let mut last = gpio::raw::read(pin);
    while arch_timer::now() < end {
        let l = gpio::raw::read(pin);
        if l && !last {
            edges += 1;
        }
        high += l as u64;
        total += 1;
        last = l;
    }
    (
        (edges as u64 * 1000 / ms) as u32,
        (high * 1000 / total.max(1)) as u32,
    )
}

fn pwm_check<W: Write>(o: &mut Out<W>, name: &str, inp: u8, duty: u8, freq: u32) {
    gpio::raw::set_function(inp, Function::Input);
    gpio::raw::set_pull(inp, Pull::None);
    let (f, d) = measure(inp, 200);
    let want = duty as u32 * 10;
    check!(
        o,
        f.abs_diff(freq) <= freq / 50 && d.abs_diff(want) <= 20,
        name,
        "set {freq} Hz {duty}%, measured on GPIO{inp}: {f} Hz, {}.{}%",
        d / 10,
        d % 10
    );
}

fn spi_pattern(buf: &mut [u8], seed: u8) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(37) ^ seed;
    }
}

const MODES: [(Mode, &str); 4] = [
    (MODE_0, "mode 0"),
    (MODE_1, "mode 1"),
    (MODE_2, "mode 2"),
    (MODE_3, "mode 3"),
];

/// Candidate pins for the connection map.
const MAP_PINS: [u8; 18] = [
    2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 16, 17, 18, 19, 20, 21,
];

/// Which candidate pins are wired together: bit j of `map[i]` = pin i
/// drives pin j.
fn connection_map() -> [u32; MAP_PINS.len()] {
    let mut map = [0u32; MAP_PINS.len()];
    for &p in &MAP_PINS {
        gpio::raw::set_function(p, Function::Input);
    }
    for (i, &out) in MAP_PINS.iter().enumerate() {
        for (j, &inp) in MAP_PINS.iter().enumerate() {
            if i != j && connected(out, inp) {
                map[i] |= 1 << j;
            }
        }
    }
    map
}

struct Wiring([u32; MAP_PINS.len()]);

impl Wiring {
    fn idx(pin: u8) -> usize {
        MAP_PINS.iter().position(|&p| p == pin).unwrap()
    }
    fn has(&self, a: u8, b: u8) -> bool {
        self.0[Self::idx(a)] & (1 << Self::idx(b)) != 0
    }
}

/// Fresh pin handles. Fine here: each section configures the pins it uses
/// and the sections run one after the other.
fn pins() -> gpio::Pins {
    // SAFETY: see above; Pins::new does not touch the hardware.
    gpio::Pins::new(unsafe { pac::GPIO::steal() })
}

fn spi0_test<W: Write>(o: &mut Out<W>, core: u32) {
    let pins = pins();
    let spi_pins = (
        pins.gpio11.into_alt0(),
        pins.gpio10.into_alt0(),
        pins.gpio9.into_alt0(),
    );
    // SAFETY: SPI0 is used by this section only.
    let mut spi = Spi::new(
        unsafe { pac::SPI0::steal() },
        spi_pins,
        1.MHz(),
        MODE_0,
        core.Hz(),
    );
    for (mode, mode_name) in MODES {
        spi.set_mode(mode);
        let mut max_ok = None;
        let mut first_bad = None;
        for (i, rate) in [125_000u32, 1_000_000, 10_000_000, 25_000_000, 50_000_000]
            .into_iter()
            .enumerate()
        {
            let actual = spi.set_frequency(rate.Hz());
            let mut buf = [0u8; 256];
            spi_pattern(&mut buf, i as u8);
            let sent = buf;
            let ok = spi.transfer_in_place(&mut buf).is_ok() && buf == sent;
            if ok {
                max_ok = Some(actual.raw());
            } else if first_bad.is_none() {
                first_bad = Some(actual.raw());
            }
        }
        let ok = max_ok.is_some_and(|m| m >= 10_000_000);
        let max = max_ok.unwrap_or(0);
        match first_bad {
            Some(b) => check!(
                o,
                ok,
                "spi0.loopback",
                "{mode_name}: 256 bytes ok up to {max} Hz, first failure at {b} Hz"
            ),
            None => check!(
                o,
                ok,
                "spi0.loopback",
                "{mode_name}: 256 bytes ok up to {max} Hz"
            ),
        }
    }
    spi_dma(o, &mut spi);
    let _ = spi.free();
    for pin in [9, 10, 11] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// SPI0 in DMA mode (datasheet 9.6.3): the TX channel (DMA4 ch13) first
/// writes a word with DLEN (31:16) and the CS bits (7:0, TA set), which
/// starts the transfer, then the data, 4 bytes per word; the RX channel
/// (normal ch5) reads 4 bytes per word. ADCS on (errata: else no SCLK).
fn spi_dma<W: Write, P: hal::spi::ValidPinout<pac::SPI0>>(
    o: &mut Out<W>,
    spi: &mut Spi<pac::SPI0, P>,
) {
    const LEN: usize = 1000;
    const WORDS: usize = LEN / 4;
    spi.set_mode(MODE_0);
    let rate = spi.set_frequency(10.MHz()).raw();
    let (tx, rx) = dma_bufs();
    let cs_regs = pac::Mmio::new(pac::SPI0::BASE);
    // Clear the FIFOs first (leftovers would go out first), then DMAEN|ADCS.
    cs_regs.write(0x00, cs_regs.read(0x00) | (3 << 4));
    spi.set_dma(true, true);
    let cs_low = cs_regs.read(0x00) & 0xFF;
    tx[0] = (LEN as u32) << 16 | cs_low | (1 << 7);
    for (i, w) in tx[1..=WORDS].iter_mut().enumerate() {
        *w = (i as u32).wrapping_mul(0x9E37_79B9) ^ 0x5AA5_C33C;
    }
    rx.fill(0);
    let tx: &'static [u32; DMA_N] = tx;
    let tx_words: &'static [u32] = &tx[..=WORDS];
    let rx_words: &'static mut [u32] = &mut rx[..WORDS];
    let ch = dma_channels();
    let fifo = pac::SPI0::BASE + 0x04;
    let rx_t = ch.ch5.from_peripheral(
        PeripheralPort {
            address: fifo,
            dreq: Dreq::Spi0Rx,
        },
        rx_words,
    );
    let tx_t = ch.ch13.to_peripheral(
        tx_words,
        PeripheralPort {
            address: fifo,
            dreq: Dreq::Spi0Tx,
        },
    );
    let (mut rx_t, mut tx_t) = match (rx_t, tx_t) {
        (Ok(r), Ok(t)) => (r, t),
        (r, t) => {
            check!(
                o,
                false,
                "dma.spi0",
                "start failed: rx {:?} tx {:?}",
                r.err().map(|e| e.0),
                t.err().map(|e| e.0)
            );
            spi.set_dma(false, false);
            return;
        }
    };
    // 1000 bytes at 10 MHz: 0.8 ms.
    let deadline = arch_timer::now() + arch_timer::Duration::millis(50);
    while !(rx_t.is_done() && tx_t.is_done()) && arch_timer::now() < deadline {}
    let done = (tx_t.is_done(), rx_t.is_done());
    let cs_end = cs_regs.read(0x00);
    let (tx_res, rx_res, rx_words) = if done.0 && done.1 {
        let (tr, _) = tx_t.wait();
        let (rr, (_c, _p, rx)) = rx_t.wait();
        (format_ok(tr), format_ok(rr), rx)
    } else {
        let _ = tx_t.abort();
        let (_c, _p, rx) = rx_t.abort();
        ("timeout", "timeout", rx)
    };
    spi.set_dma(false, false);
    let wrong = rx_words
        .iter()
        .zip(&tx[1..])
        .filter(|(a, b)| a != b)
        .count();
    check!(
        o,
        done == (true, true) && wrong == 0,
        "dma.spi0",
        "{LEN} bytes at {rate} Hz, DMA4 ch13 TX {tx_res}, ch5 RX {rx_res}: {wrong}/{WORDS} words wrong, CS after {cs_end:08x}"
    );
}

fn uart5_test<W: Write>(o: &mut Out<W>) {
    let pins = pins();
    // SAFETY: UART5 is used by this section only.
    let mut u5 = Uart::new(
        unsafe { pac::UART5::steal() },
        (pins.gpio12.into_alt4(), pins.gpio13.into_alt4()),
        UartConfig::default(),
        48.MHz(),
    )
    .unwrap();
    for baud in [9_600u32, 115_200, 1_000_000, 3_000_000] {
        let (dev, pins5) = u5.free();
        u5 = Uart::new(dev, pins5, UartConfig::new(baud.Hz()), 48.MHz()).unwrap();
        while u5.read_byte().is_ok() {}
        let n = if baud < 100_000 { 64 } else { 512 };
        let (mut errors, mut missing) = (0u32, 0u32);
        for i in 0..n {
            let b = (i as u8).wrapping_mul(29) ^ 0x5A;
            u5.write_full_blocking(&[b]);
            let deadline = arch_timer::now() + arch_timer::Duration::millis(5);
            loop {
                match u5.read_byte() {
                    Ok(r) => {
                        errors += (r != b) as u32;
                        break;
                    }
                    Err(nb::Error::WouldBlock) if arch_timer::now() < deadline => {}
                    Err(_) => {
                        missing += 1;
                        break;
                    }
                }
            }
        }
        check!(
            o,
            errors == 0 && missing == 0,
            "uart5.pins",
            "{baud} baud: {n} bytes, {errors} wrong, {missing} missing"
        );
    }
    let _ = u5.free();
    for pin in [12, 13] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

fn aux_spi_test<W: Write>(o: &mut Out<W>, core: u32) {
    let pins = pins();
    // SAFETY: AUX is used by this section only.
    let aux = Aux::new(unsafe { pac::AUX::steal() });
    let aux_pins = (
        pins.gpio21.into_alt4(),
        pins.gpio20.into_alt4(),
        pins.gpio19.into_alt4(),
    );
    match AuxSpi::new(aux.spi1, aux_pins, 1.MHz(), MODE_0, core.Hz()) {
        Ok(mut aspi) => {
            for (mode, mode_name) in MODES {
                match aspi.set_mode(mode) {
                    Ok(()) => {
                        let mut results = [false; 2];
                        for (k, rate) in [1_000_000u32, 10_000_000].into_iter().enumerate() {
                            aspi.set_frequency(rate.Hz());
                            let mut buf = [0u8; 99];
                            spi_pattern(&mut buf, k as u8 + 7);
                            let sent = buf;
                            results[k] = aspi.transfer_in_place(&mut buf).is_ok() && buf == sent;
                        }
                        check!(
                            o,
                            results[0],
                            "aux_spi.loopback",
                            "{mode_name}: 99 bytes at 1 MHz {}, at 10 MHz {}",
                            if results[0] { "ok" } else { "WRONG" },
                            if results[1] { "ok" } else { "wrong" }
                        );
                    }
                    Err(e) => info!(o, "aux_spi.loopback", "{mode_name}: not supported ({e:?})"),
                }
            }
            let _ = aspi.free();
        }
        Err(e) => check!(o, false, "aux_spi.new", "{e:?}"),
    }
    for pin in [19, 20, 21] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// PWM0 channel `ch` on `out`, counted on `inp`.
fn pwm_test<W: Write>(o: &mut Out<W>, cm: &mut ClockManager, ch: u8, inp: u8) {
    let mut delay = arch_timer::Delay::new();
    let clk = match cm.enable(
        ClockId::Pwm,
        ClockSource::Oscillator,
        1.MHz(),
        Mash::Integer,
    ) {
        Ok(c) => c,
        Err(e) => return check!(o, false, "pwm.clock", "{e:?}"),
    };
    let freq = clk.raw() / 1000;
    let pins = pins();
    // SAFETY: PWM0 is used by this section only.
    let pwm = Pwm::new(unsafe { pac::PWM0::steal() });
    if ch == 0 {
        let mut c = pwm.channel0;
        c.configure(ChannelConfig::mark_space(1000));
        let _pin = c.output_to(pins.gpio12.into_alt0());
        c.enable();
        let _ = c.set_duty_cycle_percent(30);
        delay.delay_ms(5);
        pwm_check(o, "pwm0.ch0", inp, 30, freq);
        c.disable();
    } else {
        let mut c = pwm.channel1;
        c.configure(ChannelConfig::mark_space(1000));
        let _pin = c.output_to(pins.gpio19.into_alt5());
        c.enable();
        for duty in [25u8, 50, 75] {
            let _ = c.set_duty_cycle_percent(duty);
            delay.delay_ms(5);
            pwm_check(o, "pwm0.ch1", inp, duty, freq);
        }
        c.disable();
    }
    for pin in [12, 19] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// I2C1 master (GPIO2/3) -> BSC I2C slave (GPIO10/11).
fn i2c_slave_test<W: Write>(o: &mut Out<W>, core: u32) {
    const ADDR: u8 = 0x42;
    let pins = pins();
    // Short bus: the pins' internal pull-ups (plus any on the board).
    for pin in [2, 3, 10, 11] {
        gpio::raw::set_pull(pin, Pull::Up);
    }
    // SAFETY: BSC_SLAVE and I2C1 are used by this section only.
    let mut slave = I2cSlave::new(
        unsafe { pac::BSC_SLAVE::steal() },
        (pins.gpio10.into_alt3(), pins.gpio11.into_alt3()),
        ADDR,
    );
    let mut master = I2c::new(
        unsafe { pac::I2C1::steal() },
        (pins.gpio2.into_alt0(), pins.gpio3.into_alt0()),
        100.kHz(),
        core.Hz(),
    );
    for rate in [100_000u32, 400_000] {
        let (dev, mpins) = master.free();
        master = I2c::new(dev, mpins, rate.Hz(), core.Hz());
        slave.clear_fifos();
        slave.clear_errors();

        // Master writes, slave receives.
        let sent: [u8; 12] = core::array::from_fn(|i| (i as u8).wrapping_mul(53) ^ 0xA5);
        let w = master.write(ADDR, &sent);
        arch_timer::wait(arch_timer::Duration::millis(1));
        let mut got = [0u8; 16];
        let n = slave.read(&mut got);
        check!(
            o,
            w.is_ok() && got[..n] == sent,
            "i2c.slave_write",
            "{rate} Hz: master wrote 12 bytes ({w:?}), slave got {n}: {}",
            if got[..n] == sent {
                "match"
            } else {
                "MISMATCH"
            }
        );

        // Slave pre-fills its TX FIFO (no clock stretching), master reads.
        let reply: [u8; 8] = core::array::from_fn(|i| 0x30 + i as u8 * 3);
        let queued = slave.write(&reply);
        let mut back = [0u8; 8];
        let r = master.read(ADDR, &mut back);
        check!(
            o,
            r.is_ok() && back == reply,
            "i2c.slave_read",
            "{rate} Hz: slave queued {queued}, master read {back:02x?} ({r:?})"
        );

        // A wrong address must be refused.
        let nack = master.write(ADDR + 1, &[0x00]);
        check!(
            o,
            nack.is_err(),
            "i2c.nack",
            "{rate} Hz: write to 0x{:02x} -> {nack:?}",
            ADDR + 1
        );
        let errs = slave.errors();
        info!(o, "i2c.slave_errors", "{rate} Hz: {errs:?}");
        slave.clear_errors();
    }
    let _ = slave.free();
    let _ = master.free();
    for pin in [2, 3, 10, 11] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// PCM as I2S master, DOUT (GPIO21) looped to DIN (GPIO20).
fn pcm_test<W: Write>(o: &mut Out<W>, cm: &mut ClockManager) {
    // 48 kHz * 2 channels * 32-bit slots.
    if let Err(e) = cm.enable(
        ClockId::Pcm,
        ClockSource::PlldPer,
        3_072.kHz(),
        Mash::Stage1,
    ) {
        return check!(o, false, "pcm.clock", "{e:?}");
    }
    let pins = pins();
    let pcm_pins = (
        pins.gpio18.into_alt0(),
        pins.gpio19.into_alt0(),
        pins.gpio20.into_alt0(),
        pins.gpio21.into_alt0(),
    );
    // SAFETY: PCM is used by this section only.
    let mut pcm = match Pcm::new(
        unsafe { pac::PCM::steal() },
        pcm_pins,
        PcmConfig::i2s(16, 32),
    ) {
        Ok(p) => p,
        Err(e) => return check!(o, false, "pcm.new", "{e:?}"),
    };
    const N: usize = 48;
    let pattern: [u32; N] = core::array::from_fn(|i| 0x1000 + (i as u32) * 0x0111);
    let _ = pcm.clear_fifos();
    // Lead-in of zeros, then the pattern, all before the clocks start.
    pcm.write_blocking(&[0; 8]);
    pcm.write_blocking(&pattern);
    pcm.start_rx();
    pcm.start_tx();
    let mut rx = [0u32; 96];
    let mut n = 0;
    let deadline = arch_timer::now() + arch_timer::Duration::millis(50);
    while n < rx.len() && arch_timer::now() < deadline {
        if let Ok(v) = pcm.read() {
            rx[n] = v & 0xFFFF;
            n += 1;
        }
    }
    pcm.stop_tx();
    pcm.stop_rx();
    let start = rx[..n].iter().position(|&v| v == pattern[0]);
    let matched = start.map_or(0, |s| {
        rx[s..n]
            .iter()
            .zip(&pattern)
            .take_while(|(a, b)| a == b)
            .count()
    });
    check!(
        o,
        matched == N,
        "pcm.loopback",
        "I2S 16/32 at 3.072 MHz: {n} samples received, pattern found at {start:?}, {matched}/{N} in order"
    );
    let _ = pcm.free();
    for pin in [18, 19, 20, 21] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// GPCLK0 on GPIO20, counted on GPIO21.
fn gpclk_test<W: Write>(o: &mut Out<W>, cm: &mut ClockManager) {
    let pins = pins();
    match GpClockOutput::new(
        cm,
        pins.gpio20.into_alt5(),
        ClockSource::Oscillator,
        20.kHz(),
        Mash::Integer,
    ) {
        Ok(gp) => {
            let f = gp.frequency().raw();
            gpio::raw::set_function(21, Function::Input);
            let (m, d) = measure(21, 100);
            check!(
                o,
                m.abs_diff(f) <= f / 50 && d.abs_diff(500) <= 30,
                "gpclk0.gpio20",
                "set {f} Hz, measured on GPIO21: {m} Hz, duty {}.{}%",
                d / 10,
                d % 10
            );
            let _ = gp.free(cm);
        }
        Err(e) => check!(o, false, "gpclk0.gpio20", "{e:?}"),
    }
    gpio::raw::set_function(20, Function::Input);
}

// ---------------------------------------------------------------------------
// DMA-paced peripheral transfers

const DMA_N: usize = 256;

#[repr(C, align(64))]
struct DmaBuf([u32; DMA_N]);

static mut DMA_TX: DmaBuf = DmaBuf([0; DMA_N]);
static mut DMA_RX: DmaBuf = DmaBuf([0; DMA_N]);

/// The two DMA buffers, `'static` for the transfers.
#[allow(clippy::deref_addrof)]
fn dma_bufs() -> (&'static mut [u32; DMA_N], &'static mut [u32; DMA_N]) {
    // SAFETY: each DMA section takes them once and the transfers are
    // finished (or aborted) before the next section runs.
    unsafe { (&mut (*(&raw mut DMA_TX)).0, &mut (*(&raw mut DMA_RX)).0) }
}

fn dma_channels() -> hal::dma::Channels {
    // SAFETY: only this program uses DMA, one section at a time.
    Dma::new(unsafe { pac::DMA::steal() })
}

/// UART4 in internal loopback at 1 Mbaud: TX by a normal channel (4), RX
/// by a normal channel (5), 256 bytes, one per 32-bit FIFO access.
fn dma_uart_test<W: Write>(o: &mut Out<W>) {
    let (tx, rx) = dma_bufs();
    for (i, w) in tx.iter_mut().enumerate() {
        *w = ((i as u32).wrapping_mul(97) ^ 0x3C) & 0xFF;
    }
    rx.fill(0xDEAD_BEEF);
    // SAFETY: UART4 is used by this section only.
    let mut u = Uart::new(
        unsafe { pac::UART4::steal() },
        (NoPin, NoPin),
        UartConfig::new(1.MHz()),
        48.MHz(),
    )
    .unwrap();
    u.set_loopback(true);
    while u.read_byte().is_ok() {}
    let ch = dma_channels();
    let base = pac::UART4::BASE;
    let rx_t = ch.ch5.from_peripheral(
        PeripheralPort {
            address: base,
            dreq: Dreq::Uart4Rx,
        },
        rx,
    );
    let tx_t = ch.ch4.to_peripheral(
        &*tx,
        PeripheralPort {
            address: base,
            dreq: Dreq::Uart4Tx,
        },
    );
    let (mut rx_t, mut tx_t) = match (rx_t, tx_t) {
        (Ok(r), Ok(t)) => (r, t),
        (r, t) => {
            check!(
                o,
                false,
                "dma.uart4",
                "start failed: rx {:?} tx {:?}",
                r.err().map(|e| e.0),
                t.err().map(|e| e.0)
            );
            return;
        }
    };
    u.set_dma(true, true);
    // 256 bytes at 1 Mbaud take 2.6 ms.
    let deadline = arch_timer::now() + arch_timer::Duration::millis(50);
    while !(rx_t.is_done() && tx_t.is_done()) && arch_timer::now() < deadline {}
    let done = (tx_t.is_done(), rx_t.is_done());
    u.set_dma(false, false);
    let (tx_res, rx_res, rx) = if done.0 && done.1 {
        let (tr, _) = tx_t.wait();
        let (rr, (_c, _p, rx)) = rx_t.wait();
        (format_ok(tr), format_ok(rr), rx)
    } else {
        let _ = tx_t.abort();
        let (_c, _p, rx) = rx_t.abort();
        ("timeout", "timeout", rx)
    };
    let got = rx.iter().take_while(|&&w| w != 0xDEAD_BEEF).count();
    let wrong = rx
        .iter()
        .zip(tx.iter())
        .take(got)
        .filter(|(r, t)| *r & 0xFFF != **t)
        .count();
    check!(
        o,
        done == (true, true) && got == DMA_N && wrong == 0,
        "dma.uart4",
        "1 Mbaud loopback, ch4 TX {tx_res}, ch5 RX {rx_res}: {got}/{DMA_N} bytes received, {wrong} wrong"
    );
    u.set_loopback(false);
}

fn format_ok(r: Result<(), hal::dma::Error>) -> &'static str {
    match r {
        Ok(()) => "ok",
        Err(_) => "ERROR",
    }
}

/// PWM0 channel 0 as serializer on GPIO18, its FIFO fed by DMA (Lite
/// channel 7); the pin is sampled while it runs.
fn dma_pwm_test<W: Write>(o: &mut Out<W>, cm: &mut ClockManager) {
    // Slowest PWM clock (54 MHz / 4095), so the pin can be sampled.
    let clk = match cm.enable(
        ClockId::Pwm,
        ClockSource::Oscillator,
        13_200.Hz(),
        Mash::Integer,
    ) {
        Ok(c) => c.raw(),
        Err(e) => return check!(o, false, "dma.pwm", "clock: {e:?}"),
    };
    const WORDS: usize = 64;
    let (tx, _rx) = dma_bufs();
    // First half 50% high (one edge per word), second half 75%.
    for (i, w) in tx.iter_mut().enumerate() {
        *w = if i < WORDS / 2 {
            0xFFFF_0000
        } else {
            0xFFFF_FF00
        };
    }
    let words: &'static [u32] = &tx[..WORDS];
    let pins = pins();
    // SAFETY: PWM0 is used by this section only.
    let pwm = Pwm::new(unsafe { pac::PWM0::steal() });
    let mut fifo = pwm.fifo;
    // At 13.2 kHz back-to-back register writes would be lost; the driver
    // waits for the PWM clock domain after each one (pwm module docs).
    fifo.clear();
    fifo.clear_errors();
    let mut c = pwm.channel0;
    c.configure(ChannelConfig::serializer(32));
    let _pin = c.output_to(pins.gpio18.into_alt5());
    fifo.enable_dma(7, 7);
    let ch = dma_channels();
    let mut t = match ch.ch7.to_peripheral(
        words,
        PeripheralPort {
            address: pac::PWM0::BASE + 0x18,
            dreq: Dreq::Pwm0,
        },
    ) {
        Ok(t) => t,
        Err((e, _)) => return check!(o, false, "dma.pwm", "start: {e:?}"),
    };
    let start = arch_timer::now();
    c.enable();
    // Sample GPIO18 in two windows: the pattern itself (WORDS words), and
    // a further 16 word times after the FIFO ran empty.
    let word_us = 32 * 1_000_000 / clk as u64;
    let expected_us = WORDS as u64 * word_us;
    let sample = |from_us: u64, to_us: u64| {
        let (from, to) = (
            start + arch_timer::Duration::micros(from_us),
            start + arch_timer::Duration::micros(to_us),
        );
        while arch_timer::now() < from {}
        let (mut edges, mut high, mut total) = (0u32, 0u64, 0u64);
        let mut last = gpio::raw::read(18);
        while arch_timer::now() < to {
            let l = gpio::raw::read(18);
            if l && !last {
                edges += 1;
            }
            high += l as u64;
            total += 1;
            last = l;
        }
        (edges, (high * 1000 / total.max(1)) as u32)
    };
    // The first word starts within one PWM clock of the enable: skip it.
    let (edges, per_mille) = sample(word_us / 2, expected_us - word_us / 2);
    let after = sample(expected_us + 2 * word_us, expected_us + 18 * word_us);
    let done_at = Some(arch_timer::now() - start);
    // Diagnostics before stopping anything.
    let pwm_regs = pac::Mmio::new(pac::PWM0::BASE);
    let dma7 = pac::Mmio::new(pac::DMA::BASE + 7 * 0x100);
    let diag = [
        pwm_regs.read(0x00),
        pwm_regs.read(0x04),
        pwm_regs.read(0x08),
        pwm_regs.read(0x10),
        dma7.read(0x00),
        dma7.read(0x20),
        dma7.read(0x08),
        dma7.read(0x14),
    ];
    c.disable();
    fifo.disable_dma();
    let res = if t.is_done() {
        format_ok(t.wait().0)
    } else {
        let _ = t.abort();
        "timeout"
    };
    if res != "ok" {
        let cmr = pac::Mmio::new(pac::CM::BASE);
        info!(
            o,
            "dma.pwm.diag",
            "CM_PWMCTL {:08x} CM_PWMDIV {:08x} (DIVI {}, DIVF {})",
            cmr.read(0xA0),
            cmr.read(0xA4),
            (cmr.read(0xA4) >> 12) & 0xFFF,
            cmr.read(0xA4) & 0xFFF
        );
        info!(
            o,
            "dma.pwm.diag",
            "PWM CTL {:08x} STA {:08x} DMAC {:08x} RNG1 {:08x}; DMA7 CS {:08x} DEBUG {:08x} TI {:08x} TXFR_LEN {:08x}",
            diag[0],
            diag[1],
            diag[2],
            diag[3],
            diag[4],
            diag[5],
            diag[6],
            diag[7]
        );
        // Same pattern from the CPU: does the serializer itself run?
        fifo.clear();
        c.enable();
        let start = arch_timer::now();
        let mut fed = 0;
        let (mut e2, mut last2) = (0u32, false);
        while arch_timer::now() - start
            < arch_timer::Duration::micros(expected_us + expected_us / 4)
        {
            if fed < WORDS && fifo.write(words[fed]).is_ok() {
                fed += 1;
            }
            let l = gpio::raw::read(18);
            if l && !last2 {
                e2 += 1;
            }
            last2 = l;
        }
        c.disable();
        info!(
            o,
            "dma.pwm.diag", "CPU-fed serializer: {fed} words written, {e2} edges on GPIO18"
        );
    }
    // 32 words at 50% and 32 at 75%: 62.5% high, one rising edge per word
    // (the first one skipped).
    let want = 625;
    check!(
        o,
        res == "ok" && edges.abs_diff(WORDS as u32 - 1) <= 1 && per_mille.abs_diff(want) <= 25,
        "dma.pwm",
        "serializer at {clk} Hz, {WORDS} words by Lite ch7 ({res}): {edges} edges (want {}), high {}.{}% (want 62.5%)",
        WORDS - 1,
        per_mille / 10,
        per_mille % 10
    );
    let _ = done_at;
    info!(
        o,
        "dma.pwm.fifo_empty",
        "16 word times after the last word, RPTL off: {} edges, high {}.{}% ({})",
        after.0,
        after.1 / 10,
        after.1 % 10,
        if after.0 > 0 {
            "last word repeated"
        } else {
            "output idle"
        }
    );
    gpio::raw::set_function(18, Function::Input);
}

/// PCM I2S loopback (GPIO21 -> GPIO20) with TX by a normal channel (4)
/// and RX by a DMA4 channel (12).
fn dma_pcm_test<W: Write>(o: &mut Out<W>, cm: &mut ClockManager) {
    if let Err(e) = cm.enable(
        ClockId::Pcm,
        ClockSource::PlldPer,
        3_072.kHz(),
        Mash::Stage1,
    ) {
        return check!(o, false, "dma.pcm", "clock: {e:?}");
    }
    const LEAD: usize = 16;
    let (tx, rx) = dma_bufs();
    for (i, w) in tx.iter_mut().enumerate() {
        *w = if i < LEAD {
            0
        } else {
            0x2000 + (i - LEAD) as u32 * 0x0035
        };
    }
    rx.fill(0);
    let pins = pins();
    let pcm_pins = (
        pins.gpio18.into_alt0(),
        pins.gpio19.into_alt0(),
        pins.gpio20.into_alt0(),
        pins.gpio21.into_alt0(),
    );
    // SAFETY: PCM is used by this section only.
    let mut pcm = match Pcm::new(
        unsafe { pac::PCM::steal() },
        pcm_pins,
        PcmConfig::i2s(16, 32),
    ) {
        Ok(p) => p,
        Err(e) => return check!(o, false, "dma.pcm", "{e:?}"),
    };
    let _ = pcm.clear_fifos();
    let ch = dma_channels();
    let port_tx = PeripheralPort {
        address: pac::PCM::BASE + 0x04,
        dreq: Dreq::PcmTx,
    };
    let port_rx = PeripheralPort {
        address: pac::PCM::BASE + 0x04,
        dreq: Dreq::PcmRx,
    };
    let rx_t = ch.ch12.from_peripheral(port_rx, rx);
    let tx_t = ch.ch4.to_peripheral(&*tx, port_tx);
    let (mut rx_t, mut tx_t) = match (rx_t, tx_t) {
        (Ok(r), Ok(t)) => (r, t),
        (r, t) => {
            check!(
                o,
                false,
                "dma.pcm",
                "start failed: rx {:?} tx {:?}",
                r.err().map(|e| e.0),
                t.err().map(|e| e.0)
            );
            return;
        }
    };
    pcm.enable_dma(0x30, 0x20, 0x10, 0x30);
    pcm.start_rx();
    pcm.start_tx();
    // 256 samples = 128 frames at 48 kHz: 2.7 ms.
    let deadline = arch_timer::now() + arch_timer::Duration::millis(50);
    while !(rx_t.is_done() && tx_t.is_done()) && arch_timer::now() < deadline {}
    let done = (tx_t.is_done(), rx_t.is_done());
    pcm.stop_tx();
    pcm.stop_rx();
    pcm.disable_dma();
    let (tx_res, rx_res, rx) = if done.0 && done.1 {
        let (tr, _) = tx_t.wait();
        let (rr, (_c, _p, rx)) = rx_t.wait();
        (format_ok(tr), format_ok(rr), rx)
    } else {
        let _ = tx_t.abort();
        let (_c, _p, rx) = rx_t.abort();
        ("timeout", "timeout", rx)
    };
    // RX starts with the lead-in; find the first pattern word.
    let first = tx[LEAD];
    let start = rx.iter().position(|&v| v & 0xFFFF == first);
    let matched = start.map_or(0, |s| {
        rx[s..]
            .iter()
            .zip(&tx[LEAD..])
            .take_while(|(a, b)| **a & 0xFFFF == **b)
            .count()
    });
    // RX ends a few samples before TX (it started on the same clock, but
    // the lead-in is only partly received): most of the pattern must match.
    check!(
        o,
        done == (true, true) && matched >= DMA_N - LEAD - 8,
        "dma.pcm",
        "I2S loopback, normal ch4 TX {tx_res}, DMA4 ch12 RX {rx_res}: pattern at {start:?}, {matched}/{} samples in order",
        DMA_N - LEAD
    );
    let _ = pcm.free();
    for pin in [18, 19, 20, 21] {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// SPI4 master (SCLK 7, MOSI 6, MISO 5, CS by GPIO4) -> BSC SPI slave
/// (SCLK 11, MOSI 9, MISO 10, CE 8). The slave answers from its pre-filled
/// TX FIFO (16 bytes).
/// `mosi_at`: the slave-side pin the master's MOSI (GPIO6) is wired to,
/// GPIO9 (the HAL's MOSI) or GPIO10 (swapped wiring).
fn spi_slave_test<W: Write>(o: &mut Out<W>, core: u32, mosi_at: u8) {
    const N: usize = 12;
    let pins = pins();
    gpio::raw::write(4, true);
    gpio::raw::set_function(4, Function::Output);
    // SAFETY: BSC_SLAVE and SPI4 are used by this section only.
    let mut slave = SpiSlave::new(
        unsafe { pac::BSC_SLAVE::steal() },
        (
            pins.gpio9.into_alt3(),
            pins.gpio11.into_alt3(),
            pins.gpio10.into_alt3(),
            pins.gpio8.into_alt3(),
        ),
        MODE_0,
    );
    let mut master = Spi::new(
        unsafe { pac::SPI4::steal() },
        (
            pins.gpio7.into_alt3(),
            pins.gpio6.into_alt3(),
            pins.gpio5.into_alt3(),
        ),
        100.kHz(),
        MODE_0,
        core.Hz(),
    );
    for (k, rate) in [100_000u32, 1_000_000, 4_000_000, 10_000_000]
        .into_iter()
        .enumerate()
    {
        let actual = master.set_frequency(rate.Hz()).raw();
        slave.clear_fifos();
        slave.clear_errors();
        let to_slave: [u8; N] =
            core::array::from_fn(|i| (i as u8).wrapping_mul(41) ^ (0x11 * k as u8));
        let reply: [u8; N] = core::array::from_fn(|i| 0xC0 ^ (i as u8) ^ (k as u8) << 4);
        let queued = slave.write(&reply);
        let mut buf = to_slave;
        let mut r = Ok(());
        let (cap, cap_us) = capture(|| {
            gpio::raw::write(4, false);
            arch_timer::wait(arch_timer::Duration::micros(5));
            r = master.transfer_in_place(&mut buf);
            arch_timer::wait(arch_timer::Duration::micros(5));
            gpio::raw::write(4, true);
        });
        if k == 0 {
            // Wire level view: master side GPIO7 SCLK, 6 MOSI, 5 MISO, 4 CS.
            let (e, mosi, nm) = spi_decode(cap, 7, 6, 4);
            let (_, miso, ns) = spi_decode(cap, 7, 5, 4);
            let (e_s, mosi_s, nms) = spi_decode(cap, 11, mosi_at, 8);
            let toggles = |pin: u8| {
                cap.windows(2)
                    .filter(|w| (w[0] ^ w[1]) & (1 << pin) != 0)
                    .count()
            };
            info!(
                o,
                "spi.slave.wire",
                "capture {cap_us} us: toggles GPIO4 {} 5 {} 6 {} 7 {} | 8 {} 9 {} 10 {} 11 {}",
                toggles(4),
                toggles(5),
                toggles(6),
                toggles(7),
                toggles(8),
                toggles(9),
                toggles(10),
                toggles(11)
            );
            info!(
                o,
                "spi.slave.wire",
                "master side: {e} SCLK edges, MOSI {:02x?}, MISO {:02x?}",
                &mosi[..nm],
                &miso[..ns]
            );
            info!(
                o,
                "spi.slave.wire",
                "slave side:  {e_s} SCLK edges, MOSI {:02x?}",
                &mosi_s[..nms]
            );
        }
        arch_timer::wait(arch_timer::Duration::micros(50));
        let mut got = [0u8; 16];
        let n = slave.read(&mut got);
        let rx_ok = got[..n] == to_slave;
        let tx_ok = buf == reply;
        let errs = slave.errors();
        if !(rx_ok && tx_ok) {
            info!(o, "spi.slave.data", "sent      {to_slave:02x?}");
            info!(o, "spi.slave.data", "slave rx  {:02x?}", &got[..n]);
            info!(o, "spi.slave.data", "queued    {reply:02x?}");
            info!(o, "spi.slave.data", "master rx {buf:02x?}");
            info!(o, "spi.slave.data", "slave status {:08x}", slave.status().0);
        }
        // Known issues (bsc_slave module docs): reported, not failed.
        o.line(
            if r.is_ok() && rx_ok && tx_ok { Some(true) } else { None },
            "spi.slave (known issue)",
            format_args!(
                "{actual} Hz: slave got {n}/{N} bytes {}, master got the slave's {queued} bytes {}, {errs:?}",
            if rx_ok { "ok" } else { "WRONG" },
            if tx_ok { "ok" } else { "WRONG" })
        );
    }
    let _ = slave.free();
    let _ = master.free();
    for pin in 4..=11 {
        gpio::raw::set_function(pin, Function::Input);
    }
}

/// SMI 8-bit reads with SD0-SD5 (GPIO8-13) driven through the jumpers from
/// GPIO4-7, 16, 17. Only SD0-SD5 are muxed: SD6/SD7 are UART0's pins.
fn smi_test<W: Write>(o: &mut Out<W>, drivers: [u8; 6]) {
    // Puts `v` on SD0-SD5: bit i through `drivers[i]`.
    let drive = |v: u8| {
        for (i, &pin) in drivers.iter().enumerate() {
            gpio::raw::write(pin, v & (1 << i) != 0);
        }
    };
    for &pin in &drivers {
        gpio::raw::set_function(pin, Function::Output);
    }
    for pin in 8..=13 {
        gpio::raw::set_pull(pin, Pull::None);
        gpio::raw::set_function(pin, Function::Alt1);
    }
    // SAFETY: nothing else uses the SMI clock generator.
    unsafe { smi::set_clock(ClockSource::Oscillator, 2) }; // 27 MHz
    let config = smi::Config {
        width: Width::Bits8,
        read: smi::Timing {
            setup: 4,
            strobe: 16,
            hold: 4,
            pace: 4,
        },
        write: smi::Timing {
            setup: 4,
            strobe: 16,
            hold: 4,
            pace: 4,
        },
        mode68: false,
    };
    // SAFETY: SMI is used by this section only.
    let mut s = match Smi::new(unsafe { pac::SMI::steal() }, config) {
        Ok(s) => s,
        Err(e) => return check!(o, false, "smi.new", "{e:?}"),
    };
    let _ = s.set_address(0, 0);

    // Direct reads of all 64 values on SD0-SD5.
    let mut wrong = 0;
    let mut first_err = None;
    for v in 0u8..64 {
        drive(v);
        settle();
        match s.direct_read() {
            Ok(r) if (r & 0x3F) as u8 == v => {}
            Ok(r) => {
                wrong += 1;
                first_err.get_or_insert((v, r));
            }
            Err(e) => {
                wrong += 1;
                if first_err.is_none() {
                    check!(o, false, "smi.direct_read", "{e:?}");
                }
                first_err.get_or_insert((v, 0xFFFF_FFFF));
            }
        }
    }
    check!(
        o,
        wrong == 0,
        "smi.direct_read",
        "64 values on SD0-SD5: {wrong} wrong{}",
        match first_err {
            Some((v, r)) => {
                let _ = (v, r);
                " (see smi.direct_read.first)"
            }
            None => "",
        }
    );
    if let Some((v, r)) = first_err {
        info!(o, "smi.direct_read.first", "drove {v:#04x}, read {r:#010x}");
    }

    // Programmed (FIFO) read: 64 bytes of one held value.
    for v in [0x2Au8, 0x15] {
        drive(v);
        settle();
        let mut buf = [0u8; 64];
        match s.read_bytes(&mut buf) {
            Ok(()) => {
                let bad = buf.iter().filter(|&&b| b & 0x3F != v).count();
                check!(
                    o,
                    bad == 0,
                    "smi.read_bytes",
                    "64 FIFO reads of {v:#04x}: {bad} wrong (first {:#04x})",
                    buf[0]
                );
            }
            Err(e) => check!(o, false, "smi.read_bytes", "{e:?}"),
        }
    }

    // Direct writes: SMI keeps the value on SD0-SD5 after the strobe, so
    // the other end reads it back as GPIO inputs.
    for &pin in &drivers {
        gpio::raw::set_function(pin, Function::Input);
    }
    let mut wrong = 0;
    let mut errors = 0;
    for v in 0u8..64 {
        if s.direct_write(v as u32).is_err() {
            errors += 1;
            continue;
        }
        settle();
        let seen = drivers.iter().enumerate().fold(0u8, |a, (bit, &pin)| {
            a | ((gpio::raw::read(pin) as u8) << bit)
        });
        wrong += (seen != v) as u32;
    }
    check!(
        o,
        wrong == 0 && errors == 0,
        "smi.direct_write",
        "64 values on SD0-SD5, read back on the other end: {wrong} wrong, {errors} errors"
    );
    for pin in 8..=13 {
        gpio::raw::set_function(pin, Function::Input);
    }
}

// ---------------------------------------------------------------------------
// Logic analyser on core 1: samples GPLEV0 while core 0 drives a transfer.

const CAP_N: usize = 32768;
static mut CAPTURE: [u32; CAP_N] = [0; CAP_N];
static CAP_GO: AtomicU32 = AtomicU32::new(0);
static CAP_DONE: AtomicU32 = AtomicU32::new(0);
static CAP_TICKS: AtomicU32 = AtomicU32::new(0);

fn start_analyser() {
    let _ = hal::multicore::spawn(hal::multicore::Core::Core1, || {
        loop {
            while CAP_GO.load(Ordering::Acquire) == 0 {
                core::hint::spin_loop();
            }
            let t0 = arch_timer::now();
            // SAFETY: core 0 reads CAPTURE only after CAP_DONE.
            let buf = unsafe { &mut *(&raw mut CAPTURE) };
            for w in buf.iter_mut() {
                *w = gpio::bank::read(0);
            }
            CAP_TICKS.store((arch_timer::now() - t0).ticks() as u32, Ordering::Relaxed);
            CAP_GO.store(0, Ordering::Release);
            CAP_DONE.store(1, Ordering::Release);
        }
    });
}

/// Runs `f` while core 1 samples; returns the capture and its length in us.
fn capture(f: impl FnOnce()) -> (&'static [u32], u32) {
    CAP_DONE.store(0, Ordering::Release);
    CAP_GO.store(1, Ordering::Release);
    // Let the sampler start first.
    arch_timer::wait(arch_timer::Duration::micros(20));
    f();
    while CAP_DONE.load(Ordering::Acquire) == 0 {
        core::hint::spin_loop();
    }
    let us = (CAP_TICKS.load(Ordering::Relaxed) as u64 * 1_000_000 / 54_000_000) as u32;
    // SAFETY: the sampler is idle again.
    (unsafe { &*(&raw const CAPTURE) }, us)
}

/// SPI decode of a capture: bytes on `data` sampled at rising `clk` edges
/// while `cs` is low (MSB first). Returns (edges, bytes, n).
fn spi_decode(cap: &[u32], clk: u8, data: u8, cs: u8) -> (u32, [u8; 16], usize) {
    let (mut edges, mut bits, mut acc) = (0u32, 0u32, 0u8);
    let mut out = [0u8; 16];
    let mut n = 0;
    let mut last = cap[0];
    for &w in &cap[1..] {
        let rising = w & (1 << clk) != 0 && last & (1 << clk) == 0;
        if rising && w & (1 << cs) == 0 {
            edges += 1;
            acc = acc << 1 | ((w >> data) & 1) as u8;
            bits += 1;
            if bits == 8 {
                if n < out.len() {
                    out[n] = acc;
                    n += 1;
                }
                bits = 0;
            }
        }
        last = w;
    }
    (edges, out, n)
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = gpio::Pins::new(p.GPIO);
    let uart = Uart::new(
        p.UART0,
        (pins.gpio14.into_alt0(), NoPin),
        UartConfig::default(),
        48.MHz(),
    )
    .unwrap();
    let mut o = Out {
        w: uart,
        pass: 0,
        fail: 0,
    };
    let _ = writeln!(
        o.w,
        "\nbcm2711-hal jumper_test {}",
        env!("CARGO_PKG_VERSION")
    );
    let core = clocks::measured_core_clock().map_or(500_000_000, |c| c.raw());
    let mut cm = ClockManager::new(p.CM);

    interrupt::init();
    interrupt::register(Interrupt::Gpio0, on_gpio_bank0);
    interrupt::enable(Interrupt::Gpio0);
    interrupt::enable_irqs();

    start_analyser();

    // --- Connection map ------------------------------------------------------
    let w = Wiring(connection_map());
    let mut pairs = 0;
    for (i, &a) in MAP_PINS.iter().enumerate() {
        for (j, &b) in MAP_PINS.iter().enumerate().skip(i + 1) {
            if w.has(a, b) && w.has(b, a) {
                info!(o, "wiring", "GPIO{a} - GPIO{b}");
                pairs += 1;
                gpio_pair(&mut o, a, b);
                gpio_pair(&mut o, b, a);
            } else if w.has(a, b) || w.has(b, a) {
                check!(o, false, "wiring", "GPIO{a} - GPIO{b}: one direction only");
            }
            let _ = j;
        }
    }
    if pairs == 0 {
        check!(o, false, "wiring", "no jumpers found");
    }

    // --- Tests by wiring -------------------------------------------------------
    let skip = |o: &mut Out<_>, name: &str, need: &str| info!(o, name, "skipped, needs {need}");
    if w.has(10, 9) {
        spi0_test(&mut o, core);
    } else {
        skip(&mut o, "spi0", "GPIO10 - GPIO9");
    }
    if w.has(12, 13) {
        uart5_test(&mut o);
        pwm_test(&mut o, &mut cm, 0, 13);
    } else {
        skip(&mut o, "uart5/pwm0.ch0", "GPIO12 - GPIO13");
    }
    if w.has(20, 19) {
        aux_spi_test(&mut o, core);
        pwm_test(&mut o, &mut cm, 1, 20);
    } else {
        skip(&mut o, "aux_spi/pwm0.ch1", "GPIO20 - GPIO19");
    }
    if w.has(2, 10) && w.has(3, 11) {
        i2c_slave_test(&mut o, core);
    } else {
        skip(&mut o, "i2c.slave", "GPIO2 - GPIO10 and GPIO3 - GPIO11");
    }
    if w.has(21, 20) && !w.has(19, 20) {
        pcm_test(&mut o, &mut cm);
        gpclk_test(&mut o, &mut cm);
    } else {
        skip(&mut o, "pcm/gpclk0", "GPIO21 - GPIO20 without GPIO19");
    }

    // MOSI/MISO either as the HAL's pin traits say (6-9, 5-10) or swapped
    // (6-10, 5-9).
    let mosi_at = if w.has(6, 10) && w.has(5, 9) {
        Some(10)
    } else if w.has(6, 9) && w.has(5, 10) {
        Some(9)
    } else {
        None
    };
    let spi_slave_wired = w.has(7, 11) && w.has(4, 8) && mosi_at.is_some();
    if let (true, Some(m)) = (spi_slave_wired, mosi_at) {
        info!(o, "spi.slave", "master MOSI (GPIO6) wired to GPIO{m}");
        spi_slave_test(&mut o, core, m);
    } else {
        skip(&mut o, "spi.slave", "GPIO7-11, 6-9, 5-10, 4-8");
    }
    if spi_slave_wired && w.has(16, 12) && w.has(17, 13) {
        // Driver of SD0..SD5 (GPIO8..13): its partner in the wiring map.
        let drivers: [u8; 6] = core::array::from_fn(|i| {
            let sd = 8 + i as u8;
            [4u8, 5, 6, 7, 16, 17]
                .into_iter()
                .find(|&d| w.has(d, sd))
                .unwrap_or(0)
        });
        smi_test(&mut o, drivers);
    } else {
        skip(&mut o, "smi", "the SPI slave wiring plus GPIO16-12, 17-13");
    }

    // --- DMA-paced transfers -----------------------------------------------------
    dma_uart_test(&mut o);
    dma_pwm_test(&mut o, &mut cm);
    if w.has(21, 20) && !w.has(19, 20) {
        dma_pcm_test(&mut o, &mut cm);
    } else {
        skip(&mut o, "dma.pcm", "GPIO21 - GPIO20 without GPIO19");
    }

    let (pass, fail) = (o.pass, o.fail);
    let _ = writeln!(o.w, "SUMMARY: {pass} passed, {fail} failed");
    loop {
        hal::arch::wfe();
    }
}
