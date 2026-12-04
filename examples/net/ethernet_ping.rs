//! Brings up Ethernet with a static address and answers pings.
//! Link state goes to UART0 (GPIO14, 115200).
//!
//! Build with `--features smoltcp`; change `ADDRESS` to suit your network,
//! then `ping 192.168.178.20`.

#![no_std]
#![no_main]

use bcm2711_hal::ethernet::{DMA_BYTES, Genet, MacAddr};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::uart::{Uart, UartConfig};
use bcm2711_hal::{self as hal, arch_timer, entry, mailbox, pac, rt};
use core::fmt::Write;
use panic_halt as _;
use smoltcp::iface::{Config, Interface, SocketSet, SocketStorage};
use smoltcp::time::Instant;
use smoltcp::wire::{EthernetAddress, IpCidr, Ipv4Address};

entry!(main);

const ADDRESS: Ipv4Address = Ipv4Address::new(192, 168, 178, 20);
const PREFIX: u8 = 24;

fn now() -> Instant {
    Instant::from_micros(arch_timer::now().duration_since_epoch().to_micros() as i64)
}

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let uart_pins = (pins.gpio14.into_alt0(), pins.gpio15.into_alt0());
    let mut uart = Uart::new(p.UART0, uart_pins, UartConfig::default(), 48.MHz()).unwrap();

    let mac = mailbox::board_mac().unwrap_or(MacAddr([0x02, 0, 0, 0, 0, 1]));
    let (dma, dma_len) = rt::dma_region();
    assert!(dma_len >= DMA_BYTES);
    // SAFETY: the .dma section is non-cacheable and used only by GENET here.
    let mut eth = match unsafe { Genet::new(p.GENET, mac, dma) } {
        Ok(eth) => eth,
        Err(e) => {
            writeln!(uart, "ethernet init failed: {e:?}").unwrap();
            loop {
                hal::arch::wfe();
            }
        }
    };
    writeln!(uart, "MAC {mac}, waiting for link").unwrap();
    let link = loop {
        if let Some(link) = eth.poll_link() {
            break link;
        }
    };
    writeln!(
        uart,
        "link up: {} Mbit/s, full duplex {}",
        link.mbps, link.full_duplex
    )
    .unwrap();

    let config = Config::new(EthernetAddress(mac.0).into());
    let mut iface = Interface::new(config, &mut eth, now());
    iface.update_ip_addrs(|addrs| {
        addrs.push(IpCidr::new(ADDRESS.into(), PREFIX)).unwrap();
    });
    let mut storage = [SocketStorage::EMPTY; 1];
    let mut sockets = SocketSet::new(&mut storage[..]);
    writeln!(uart, "answering pings at {ADDRESS}").unwrap();

    let mut last = eth.link();
    loop {
        let link = eth.poll_link();
        if link != last {
            writeln!(uart, "link: {link:?}").unwrap();
            last = link;
        }
        iface.poll(now(), &mut eth, &mut sockets);
    }
}
