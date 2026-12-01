//! Dumps all 67 OTP rows directly from the OTP controller (read only) and
//! decodes the documented ones; compares the customer rows with what the
//! firmware reports through the mailbox. Output on UART0 (GPIO14,
//! 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::otp::{self, Otp, OtpInfo};
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, mailbox, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let mut otp = Otp::new(p.OTP);
    let mut rows = [0u32; otp::ROWS];
    match otp.dump(&mut rows) {
        Ok(()) => {
            writeln!(uart, "\nOTP dump (direct):").unwrap();
            for (i, v) in rows.iter().enumerate() {
                writeln!(uart, "{i:02}:{v:08x}").unwrap();
            }
        }
        Err(e) => {
            writeln!(uart, "OTP read failed: {e:?}").unwrap();
            loop {
                hal::arch::wfe();
            }
        }
    }

    let info = OtpInfo::from_rows(&rows);
    writeln!(
        uart,
        "serial: {:016x} (check row ok: {})",
        info.serial, info.serial_valid
    )
    .unwrap();
    let rev = mailbox::BoardRevision(info.revision);
    writeln!(
        uart,
        "revision: {:08x} ({})",
        info.revision,
        rev.board_name()
    )
    .unwrap();
    writeln!(uart, "revision ext: {:08x}", info.revision_ext).unwrap();
    if rev.board() == mailbox::Board::Cm4 {
        writeln!(
            uart,
            "  CM4: Wi-Fi {}, eMMC {}",
            info.cm4_has_wifi(),
            info.cm4_has_emmc()
        )
        .unwrap();
    }
    writeln!(uart, "customer rows: {:08x?}", info.customer).unwrap();
    writeln!(
        uart,
        "MAC override rows: {:08x?} (set: {})",
        info.mac_rows,
        info.has_mac_override()
    )
    .unwrap();

    match mailbox::customer_otp() {
        Ok(fw) => writeln!(
            uart,
            "mailbox customer rows: {:08x?} (match: {})",
            fw,
            fw == info.customer
        ),
        Err(e) => writeln!(uart, "mailbox customer rows: {e:?}"),
    }
    .unwrap();

    loop {
        hal::arch::wfe();
    }
}
