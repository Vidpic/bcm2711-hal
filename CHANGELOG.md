# Changelog

All notable changes to this crate are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the crate
uses [Semantic Versioning](https://semver.org/spec/v2.0.0.html) (pre-1.0:
minor versions may break the API).

## [0.1.0] - 2026-12-01

First release, for the Raspberry Pi 4B, Pi 400 and CM4: one image and
one `config.txt` run on all three.

### Runtime

- `rt` feature: `_start`, EL2 to EL1, stacks, `.bss`, MMU and caches,
  exception vectors, the `entry!` macro, a `PreInit` hook and the
  `link.x` linker script with overridable stack, heap and `.dma` sizes.
- The MMU maps RAM above 1 GiB as far as the board has it, from the RAM
  size in the board revision code.
- Cores 1-3 (`multicore`), with an Embassy executor per core.
- `critical-section` implementations for all four cores or for one core.

### Peripherals

- GPIO with events, pads and async waits; firmware-owned expander GPIOs
  with per-board line names (`firmware_gpio`).
- PL011 UARTs, mini UART, SPI masters (SPI0, 3-6 and SPI1/2), I2C
  masters, I2C/SPI slave, PWM, PCM/I2S, SMI.
- DMA (normal, lite and DMA4 channels), GIC-400 and legacy interrupt
  controller, system timer, ARM timer, generic timer, PM watchdog.
- Clock manager (GPCLK, PWM, PCM, SMI, UART, EMMC clocks) and firmware
  clocks.
- VideoCore mailbox: board info (`mailbox::board`), clocks, power,
  temperature, GPU memory.
- SD cards and eMMC (EMMC2, Arasan EMMC) with an `embedded-sdmmc` block
  device.
- PCIe root complex with enumeration, MSI and MSI-X.
- Firmware framebuffer with a text console and `embedded-graphics`
  support.
- OTP, AVS temperature sensor, RNG200, CPU performance counters.
- Power: WFE waits, event stream, CPU load, ARM clock, frequency governor.
- Reboot, power-off, tryboot, A/B updates and bootloader update files;
  read-only access to the bootloader SPI EEPROM.

### Optional features

- `usb`: DWC2 USB device mode for `usb-device`; `embassy-usb` driver.
- `usb-host`: DWC2 USB host mode, one device on the root port.
- `xhci`: USB 3 host on a PCIe xHCI controller (the VL805 of the Pi 4B
  and Pi 400, or a card on a CM4 carrier), with hubs and mass storage.
  `Xhci::from_pcie` loads the VL805 firmware where needed.
- `ethernet`: GENET MAC and BCM54213PE PHY, with `smoltcp` and
  `embassy-net` drivers.
- `embassy-time` and `embassy-executor`: time driver on the generic timer
  and an executor that sleeps in WFE.
- `async`: `embedded-hal-async` and `embedded-io-async` implementations,
  polled or interrupt-driven.
- `defmt`: `defmt::Format` for errors and configuration types.

`usb-host`, `xhci` and `otp` have not been run on hardware yet.

[0.1.0]: https://github.com/Vidpic/bcm2711-hal/releases/tag/v0.1.0
