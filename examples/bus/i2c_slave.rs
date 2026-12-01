//! I2C slave at address 0x42 with a 32-byte register file, on the BSC
//! slave (GPIO10 SDA, GPIO11 SCL, ALT3; external pull-ups on the bus).
//!
//! A master write `[reg, data...]` sets the register pointer and stores the
//! data; a master read returns registers from the pointer on. The BSC
//! slave cannot stretch the clock, so the TX FIFO is kept filled with the
//! next 16 registers ahead of time.
//!
//! From a Linux host: `i2cset -y 1 0x42 0x05 0xab`, `i2cget -y 1 0x42 0x05`.
//! Events go to UART0 (GPIO14/15, 115200 8N1).

#![no_std]
#![no_main]

use bcm2711_hal::bsc_slave::{Event, FIFO_SIZE, I2cSlave};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, entry, pac};
use core::fmt::Write;
use panic_halt as _;

entry!(main);

const ADDRESS: u8 = 0x42;

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let sda = pins.gpio10.into_floating_input().into_alt3();
    let scl = pins.gpio11.into_floating_input().into_alt3();
    let mut slave = I2cSlave::new(p.BSC_SLAVE, (sda, scl), ADDRESS);
    writeln!(uart, "\nI2C slave at {ADDRESS:#04x}").unwrap();

    let mut regs = [0u8; 32];
    for (i, r) in regs.iter_mut().enumerate() {
        *r = i as u8;
    }
    let mut pointer = 0usize;
    // Bytes queued in the TX FIFO, starting at `pointer`.
    let mut queued = refill(&mut slave, &regs, pointer);

    loop {
        match slave.poll() {
            Some(Event::DataReceived) => {
                let mut buf = [0u8; FIFO_SIZE];
                let n = slave.read(&mut buf);
                if n > 0 {
                    pointer = buf[0] as usize % regs.len();
                    for &b in &buf[1..n] {
                        regs[pointer] = b;
                        pointer = (pointer + 1) % regs.len();
                    }
                    writeln!(uart, "write: {:02x?} -> pointer {pointer:#04x}", &buf[..n]).unwrap();
                    slave.clear_fifos();
                    queued = refill(&mut slave, &regs, pointer);
                }
            }
            Some(Event::ReadStarted) => {}
            Some(Event::Idle) => {
                // Advance by what the master read, then top the FIFO up.
                let left = slave.status().tx_level() as usize;
                let read = queued.saturating_sub(left);
                if read > 0 {
                    writeln!(uart, "read {read} bytes from {pointer:#04x}").unwrap();
                    pointer = (pointer + read) % regs.len();
                    slave.clear_fifos();
                    queued = refill(&mut slave, &regs, pointer);
                }
            }
            None => {}
        }
        let e = slave.errors();
        if e.overrun || e.underrun {
            writeln!(uart, "errors: {e:?}").unwrap();
            slave.clear_errors();
        }
    }
}

/// Queues the registers from `pointer` on; returns how many fit.
fn refill<SDA, SCL>(slave: &mut I2cSlave<SDA, SCL>, regs: &[u8; 32], pointer: usize) -> usize
where
    SDA: hal::bsc_slave::SdaMosiPin,
    SCL: hal::bsc_slave::SclSclkPin,
{
    let mut bytes = [0u8; FIFO_SIZE];
    for (i, b) in bytes.iter_mut().enumerate() {
        *b = regs[(pointer + i) % regs.len()];
    }
    slave.write(&bytes)
}
