//! Prints what the VideoCore firmware reports about the board over UART0
//! (GPIO14/15, 115200 8N1): firmware (revision, variant, hash), revision,
//! serial, MAC, memory, clocks (incl. the firmware's clock list), turbo,
//! temperature, throttling, the DMA channels left to the ARM, customer OTP,
//! the command line and whether a display answers EDID.

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::mailbox::{self, Clock};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();
    let u = &mut uart;

    writeln!(u, "firmware revision: {:?}", mailbox::firmware_revision()).ok();
    match mailbox::firmware_variant() {
        Ok(v) => writeln!(u, "firmware variant: {}", v.name()),
        Err(e) => writeln!(u, "firmware variant: {e:?}"),
    }
    .ok();
    if let Ok(h) = mailbox::firmware_hash() {
        writeln!(
            u,
            "firmware hash: {:08x}{:08x}{:08x}{:08x}{:08x}",
            h[0], h[1], h[2], h[3], h[4]
        )
        .ok();
    }
    match mailbox::board_revision() {
        Ok(rev) => writeln!(
            u,
            "board: {} (revision {:#x}, PCB rev {}, {} MiB)",
            rev.board_name(),
            rev.0,
            rev.pcb_revision(),
            rev.memory_mib().unwrap_or(0)
        ),
        Err(e) => writeln!(u, "board revision: {e:?}"),
    }
    .ok();
    match mailbox::board_serial() {
        Ok(s) => writeln!(u, "serial: {s:016x}"),
        Err(e) => writeln!(u, "serial: {e:?}"),
    }
    .ok();
    match mailbox::board_mac() {
        Ok(m) => writeln!(
            u,
            "MAC: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            m[0], m[1], m[2], m[3], m[4], m[5]
        ),
        Err(e) => writeln!(u, "MAC: {e:?}"),
    }
    .ok();
    if let Ok((base, size)) = mailbox::arm_memory() {
        writeln!(u, "ARM memory: {base:#x} + {} MiB", size >> 20).ok();
    }
    if let Ok((base, size)) = mailbox::vc_memory() {
        writeln!(u, "VC memory: {base:#x} + {} MiB", size >> 20).ok();
    }
    for (name, clock) in [
        ("core", Clock::Core),
        ("ARM", Clock::Arm),
        ("UART", Clock::Uart),
        ("EMMC2", Clock::Emmc2),
    ] {
        match mailbox::clock_rate(clock) {
            Ok(hz) => writeln!(u, "{name} clock: {} kHz", hz / 1000),
            Err(e) => writeln!(u, "{name} clock: {e:?}"),
        }
        .ok();
    }
    let mut list = [mailbox::ClockEntry::default(); 24];
    if let Ok(n) = mailbox::clocks(&mut list) {
        write!(u, "firmware clocks:").ok();
        for e in &list[..n] {
            match Clock::from_id(e.id).and_then(|c| mailbox::clock_rate(c).ok()) {
                Some(hz) => write!(u, " {}={}kHz", e.id, hz / 1000),
                None => write!(u, " {}", e.id),
            }
            .ok();
        }
        writeln!(u).ok();
    }
    writeln!(u, "turbo: {:?}", mailbox::turbo()).ok();
    if let (Ok(t), Ok(max)) = (mailbox::temperature(), mailbox::max_temperature()) {
        writeln!(
            u,
            "temperature: {}.{:03} C (limit {} C)",
            t / 1000,
            t % 1000,
            max / 1000
        )
        .ok();
    }
    match mailbox::throttled() {
        Ok(t) => writeln!(
            u,
            "throttled: {:#x} (under-voltage now {}, throttled now {}, since boot {})",
            t.0,
            t.under_voltage(),
            t.throttled(),
            t.throttling_occurred()
        ),
        Err(e) => writeln!(u, "throttled: {e:?}"),
    }
    .ok();
    match mailbox::dma_channels() {
        Ok(mask) => writeln!(u, "DMA channels for the ARM: {mask:#06x}"),
        Err(e) => writeln!(u, "DMA channels: {e:?}"),
    }
    .ok();

    match mailbox::customer_otp() {
        Ok(otp) => writeln!(u, "customer OTP: {otp:08x?}"),
        Err(e) => writeln!(u, "customer OTP: {e:?}"),
    }
    .ok();
    let mut buf = [0u8; 1024];
    match mailbox::command_line(&mut buf) {
        Ok(line) => writeln!(u, "command line: {line}"),
        Err(e) => writeln!(u, "command line: {e:?}"),
    }
    .ok();
    match mailbox::edid_block(0) {
        Ok(edid) => {
            // Manufacturer id: three 5-bit letters in bytes 8-9.
            let id = u16::from_be_bytes([edid[8], edid[9]]);
            let letter = |shift: u16| (b'A' - 1 + ((id >> shift) & 0x1F) as u8) as char;
            writeln!(
                u,
                "display: EDID present, manufacturer {}{}{}",
                letter(10),
                letter(5),
                letter(0)
            )
        }
        Err(e) => writeln!(u, "display: no EDID ({e:?})"),
    }
    .ok();

    // PLLs and firmware clocks, read from the clock manager registers.
    use hal::clocks::{self, CmClock, Pll, PllChannel};
    for pll in [Pll::A, Pll::B, Pll::C, Pll::D] {
        writeln!(
            u,
            "PLL{pll:?}: {:?}",
            clocks::pll_rate(pll).map(|h| h.raw())
        )
        .ok();
    }
    for ch in [
        PllChannel::APer,
        PllChannel::BArm,
        PllChannel::CCore0,
        PllChannel::CPer,
        PllChannel::DPer,
    ] {
        writeln!(
            u,
            "  {ch:?}: {:?}",
            clocks::pll_channel_rate(ch).map(|h| h.raw())
        )
        .ok();
    }
    let cm = clocks::ClockManager::new(p.CM);
    // Every running clock generator (read only).
    for &c in CmClock::ALL {
        if let Some(rate) = cm.cm_clock_rate(c) {
            let info = c.info();
            writeln!(
                u,
                "CM {:9} (CM+{:#05x}): {} Hz (max {} Hz)",
                info.name,
                info.ctl,
                rate.raw(),
                info.max_output_hz
            )
            .ok();
        }
    }

    loop {
        hal::arch::wfe();
    }
}
