//! USB CDC-ACM echo on `embassy-usb`, with the HAL's DWC2 driver
//! (`usb::embassy`), interrupt-driven: the core sleeps in WFE until the
//! controller needs it. Open the port on the PC (`picocom /dev/ttyACM0`);
//! everything typed comes back, upper-cased. The activity LED blinks once
//! per second from a second task.
//!
//! CM4: the micro-USB (rpiboot) port with the rpiboot jumper off; Pi 4B:
//! the USB-C port. Keep `otg_mode=0` in config.txt. Build with
//! `--features embassy-executor,embassy-usb`.

#![no_std]
#![no_main]

use bcm2711_hal::embassy::Executor;
use bcm2711_hal::gpio::raw as gpio;
use bcm2711_hal::usb::{Usb, embassy::Driver};
use bcm2711_hal::{entry, interrupt, pac};
use embassy_time::Timer;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config, UsbDevice};
use panic_halt as _;
use static_cell::StaticCell;

entry!(main);

const LED: u8 = 42;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();
static EP_MEMORY: StaticCell<[u32; 1024]> = StaticCell::new();
static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
static CDC_STATE: StaticCell<State> = StaticCell::new();

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, Driver>) -> ! {
    device.run().await
}

#[embassy_executor::task]
async fn echo_task(mut class: CdcAcmClass<'static, Driver>) -> ! {
    let mut buf = [0u8; 64];
    loop {
        class.wait_connection().await;
        loop {
            let n = match class.read_packet(&mut buf).await {
                Ok(n) => n,
                Err(EndpointError::Disabled) => break,
                Err(EndpointError::BufferOverflow) => continue,
            };
            buf[..n].make_ascii_uppercase();
            if class.write_packet(&buf[..n]).await.is_err() {
                break;
            }
            // A full packet does not end a bulk transfer: the host (Linux
            // cdc_acm reads more than one packet per URB) holds it until a
            // short one follows. End it with a zero-length packet.
            if n == class.max_packet_size() as usize && class.write_packet(&[]).await.is_err() {
                break;
            }
        }
    }
}

#[embassy_executor::task]
async fn blink_task() -> ! {
    gpio::set_output(LED, false);
    loop {
        gpio::write(LED, true);
        Timer::after_millis(50).await;
        gpio::write(LED, false);
        Timer::after_millis(950).await;
    }
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let usb = match Usb::new(p.USB) {
        Ok(usb) => usb,
        Err(_) => bcm2711_hal::multicore::park(),
    };
    let driver = Driver::new(usb, EP_MEMORY.init([0; 1024]));

    let mut config = Config::new(0x1209, 0x0001); // pid.codes test ID
    config.manufacturer = Some("bcm2711-hal");
    config.product = Some("embassy-usb serial");
    config.serial_number = Some("0");
    config.max_packet_size_0 = 64;

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let class = CdcAcmClass::new(&mut builder, CDC_STATE.init(State::new()), 64);
    let device = builder.build();

    interrupt::init();
    bcm2711_hal::usb::embassy::enable_interrupts();
    interrupt::enable_irqs();

    EXECUTOR.init(Executor::new()).run(|spawner| {
        spawner.spawn(usb_task(device).unwrap());
        spawner.spawn(echo_task(class).unwrap());
        spawner.spawn(blink_task().unwrap());
    })
}
