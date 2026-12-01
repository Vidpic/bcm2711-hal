<h1 align="center">bcm2711-hal</h1>

<p align="center">
  Bare-metal Rust HAL for the Broadcom <b>BCM2711</b>:<br>
  Raspberry Pi 4, Pi 400 and Compute Module 4
</p>

<p align="center">
  <a href="https://crates.io/crates/bcm2711-hal"><img alt="crates.io" src="https://img.shields.io/crates/v/bcm2711-hal?style=flat-square&logo=rust&logoColor=white&color=e43716"></a>
  <a href="https://docs.rs/bcm2711-hal"><img alt="docs.rs" src="https://img.shields.io/docsrs/bcm2711-hal?style=flat-square&logo=docsdotrs&logoColor=white"></a>
  <a href="https://github.com/Vidpic/bcm2711-hal/actions/workflows/ci.yml"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/Vidpic/bcm2711-hal/ci.yml?branch=main&style=flat-square&logo=github&label=CI"></a>
  <a href="#license"><img alt="License: MIT OR Apache-2.0" src="https://img.shields.io/badge/license-MIT%20%7C%20Apache--2.0-8b5cf6?style=flat-square"></a>
  <br>
  <a href="Cargo.toml"><img alt="MSRV 1.91" src="https://img.shields.io/badge/MSRV-1.91-dea584?style=flat-square&logo=rust&logoColor=white"></a>
  <a href="docs/building.md"><img alt="target: aarch64-unknown-none" src="https://img.shields.io/badge/target-aarch64--unknown--none-0091bd?style=flat-square&logo=arm&logoColor=white"></a>
  <a href="src/lib.rs"><img alt="no_std" src="https://img.shields.io/badge/no__std-yes-22c55e?style=flat-square"></a>
  <a href="https://docs.rs/embedded-hal/1"><img alt="embedded-hal 1.0" src="https://img.shields.io/badge/embedded--hal-1.0-0ea5e9?style=flat-square"></a>
</p>

<p align="center">
  <a href="#quick-start">Quick start</a> ·
  <a href="docs/peripherals.md">Peripherals</a> ·
  <a href="docs/features.md">Features</a> ·
  <a href="docs/examples.md">Examples</a> ·
  <a href="CHANGELOG.md">Changelog</a>
</p>

- [`embedded-hal`] 1.0, [`embedded-hal-nb`] and [`embedded-io`] traits, plus
  `embedded-hal-async` / `embedded-io-async` with the `async` feature
- boot runtime included (`_start`, EL2 → EL1, MMU, vectors, linker script):
  a program is just a `fn main() -> !`
- typestate GPIO and compile-time pin checks, structured after [rp-hal]
- GPIO, UARTs, SPI, I2C, PWM, PCM, DMA, GIC, timers, mailbox, SD/eMMC,
  PCIe, USB device/host/xHCI, Ethernet, framebuffer, Embassy support

```rust
#![no_std]
#![no_main]

use bcm2711_hal::{self as hal, entry, pac};
use embedded_hal::delay::DelayNs;
use panic_halt as _;

entry!(main);

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);
    let mut led = pins.gpio42.into_push_pull_output(); // activity LED
    let mut delay = hal::arch_timer::Delay::new();
    loop {
        led.toggle();
        delay.delay_ms(500);
    }
}
```

## Quick start

```sh
rustup target add aarch64-unknown-none
cargo install just
just img blinky        # build/blinky/{kernel8.img,config.txt}
```

Copy `kernel8.img` and `config.txt` together with the firmware's
`start4.elf` and `fixup4.dat` onto the boot partition. Details in
[docs/building.md](docs/building.md).

## Documentation

| | |
|---|---|
| [Peripherals](docs/peripherals.md) | what each module covers |
| [Cargo features](docs/features.md) | optional drivers and integrations |
| [Building and booting](docs/building.md) | toolchain, `just` recipes, boot files, USB boot |
| [Runtime and memory](docs/runtime.md) | boot sequence, memory map, linker script, interrupts |
| [Examples](docs/examples.md) | every example and the hardware it needs |
| [Hardware testing](docs/hardware-testing.md) | self-test, test order, open questions |
| [Sources](docs/sources.md) | references, derived code |
| [Contributing](CONTRIBUTING.md) | checks, tests, commit style |
| [Changelog](CHANGELOG.md) | |

API docs: `just doc --open`.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or
  <http://opensource.org/licenses/MIT>)

at your option.

Unless you explicitly state otherwise, any contribution intentionally
submitted for inclusion in the work by you, as defined in the Apache-2.0
license, shall be dual licensed as above, without any additional terms or
conditions.

[`embedded-hal`]: https://docs.rs/embedded-hal
[`embedded-hal-nb`]: https://docs.rs/embedded-hal-nb
[`embedded-io`]: https://docs.rs/embedded-io
[rp-hal]: https://github.com/rp-rs/rp-hal
