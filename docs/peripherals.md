# Peripherals

What each module covers and its closest [rp-hal] counterpart. The
module docs (`just doc --open`) have the details, register-level notes
and the open questions.

| Module | Covers | rp-hal counterpart |
|---|---|---|
| `gpio` | 58 pins: typestate `Pin<Id, Function, Pull>`, `DynPin`, ALT0-5, pulls, edge/level/async events, pad drive/slew/hysteresis, whole-bank I/O | `gpio` |
| `uart` | PL011 UART0, 2, 3, 4, 5: 5-8 bit, parity, stop bits, RTS/CTS, FIFO levels, interrupts, DMA hooks | `uart` |
| `aux` | mini UART (UART1), SPI1 (SPI2 has no pins on the BCM2711) | – |
| `spi` | SPI0, 3, 4, 5, 6 masters: `SpiBus`, hardware-CS `SpiDevice`, DMA hooks; async polled or interrupt-driven (`spi::async_irq`) | `spi` |
| `i2c` | BSC masters 0, 1, 3, 4, 5, 6 (7/10-bit, up to 1 MHz); async polled or interrupt-driven (`i2c::async_irq`) | `i2c` (controller) |
| `pwm` | PWM0/PWM1, two channels each: mark-space, balanced, serializer, FIFO + DMA, `SetDutyCycle` | `pwm` |
| `pcm` | PCM / I2S, master or slave, FIFO + DMA | – |
| `dma` | 15 channels: normal (0-6), lite (7-10), DMA4 (11-14, 35-bit addresses); memcpy, 2D, DREQ-paced peripheral transfers, chained control blocks; `Transfer::wait_async`, interrupt-driven with `dma::async_irq` | `dma` |
| `clocks` | clock manager: GPCLK0-2, PWM, PCM, SMI, PL011 and EMMC clocks (integer/MASH dividers), PLL readout, firmware clock rates and setters (core clock with `set_core_clock` on the bus drivers) | `clocks`, `pll`, `xosc` |
| `timer` | system timer: 64-bit 1 MHz counter, `Alarm1`/`Alarm3`, `CountDown`, delay | `timer` |
| `arch_timer` | ARM generic timer: 54 MHz `Instant`, `Delay`, per-core physical timer | – |
| `time` | `core::time::Duration` based `Instant`, `sleep`, `Delay` on the generic timer, with an idle hook for polled background work | – |
| `arm_timer` | SP804-style ARM timer and free-running counter | – |
| `watchdog` | PM watchdog, reset, reset reason, boot partition, halt | `watchdog` |
| `rng` | RNG200 TRNG, `rand_core::RngCore` | `rosc` (random bits) |
| `interrupt` | GIC-400: all interrupt ids, enable/priority/target/trigger, SGIs, handler table | `pac::interrupt`, NVIC |
| `arm_local` | core mailboxes, local timer, interrupt routing | `sio` FIFO |
| `multicore` | start cores 1-3 with a closure (spin table), reuse a core once its closure returns, an embassy executor per core | `multicore` |
| `mailbox` | VideoCore property interface: board/firmware info, MAC, memory split, clocks, turbo, power domains, temperature, voltages, throttling, OTP, EDID, command line, xHCI reset, reboot flags, PoE HAT, GPU memory; batched multi-tag messages | `rom_data` (roughly) |
| `cache` | clean/invalidate for DMA and VideoCore buffers | – |
| `sdhci` | SD cards and eMMC on EMMC2 (SD slot / CM4 eMMC) and the Arasan EMMC: SDSC/SDHC/SDXC, MMC/eMMC, 4/8-bit, high speed, `embedded-sdmmc` (feature) | – |
| `pcie` | PCIe 2.0 x1 root complex: link bring-up, config space, capability walk, enumeration and BAR assignment, MSI and MSI-X (`pcie::msi`, 32 vectors), VL805 firmware load | – |
| `xhci` (feature) | USB 3 host on the PCIe xHCI (Pi 4B VL805, CM4 PCIe cards): root ports and USB 2/3 hubs, control/bulk/interrupt, mass storage (READ/WRITE(10)); polled, interrupt via INTx/MSI. Untested on hardware | – |
| `framebuffer` | firmware framebuffer (HDMI): double buffering, palette, vsync, text `Console`, `embedded-graphics` `DrawTarget` (feature) | – |
| `firmware_gpio` | GPIO expander lines owned by the firmware (Pi 4B power LED, SD power, WiFi/BT enable, …) as `embedded-hal` pins | – |
| `avs` | SoC temperature from the AVS monitor | `adc` temperature sensor |
| `bsc_slave` | I2C slave and SPI slave (GPIO 8-11) | `i2c` (peripheral mode) |
| `smi` | secondary memory interface: 8/9/16/18-bit parallel bus, FIFO + DMA | – |
| `legacy_irq` | ARMC legacy interrupt controller (via GIC PPI 31 or `enable_gic=0`) | – |
| `pmu` | Cortex-A72 performance counters: cycles, instructions, cache events | – |
| `power` | WFE/WFI waits with idle accounting, generic timer event stream, low-power `sleep`, CPU load, ARM clock via the firmware, on-demand governor with thermal cap | `sleep`/dormant (roughly) |
| `otp` | read-only direct OTP access (all 67 rows: serial, revision, boot mode, customer rows, MAC) | `otp` |
| `system` | reboot, reboot into a partition, tryboot, power-off (firmware notified first), shutdown hooks | `reset` |
| `update` | A/B OS updates via `autoboot.txt` + tryboot, bootloader EEPROM update files (`pieeprom.upd`/`.sig`), SHA-256, boot state from the device tree | – |
| `eeprom` | read-only access to the bootloader SPI EEPROM: JEDEC id, version, `bootconf.txt` | – |
| `usb_host` (feature `usb-host`) | USB 2.0 host on the DWC2: one device on the root port, interrupt-driven or polled, all channels concurrently, port events, control/bulk/interrupt, mass-storage helper | – |
| `usb` (feature) | USB 2.0 device on the DWC2 controller: own `usb-device` bus driver, polled or interrupt-driven | `usb` |
| `usb::embassy` (feature `embassy-usb`) | `embassy-usb-driver` for the same controller: the USB stack runs as an async task, polled or interrupt-driven (WFE between events) | embassy-rp `usb` |
| `ethernet` (feature) | GENET v5 + BCM54213PE PHY; `smoltcp` device with the `smoltcp` feature, `embassy-net` driver with the `embassy-net` feature | – |
| `embassy` (`embassy-time` / `embassy-executor` features) | `embassy-time` driver on the generic timer, an executor per core that sleeps in WFE (SEV pender, event stream for timers) and runs the timer queue and the `time` idle hook | – |
| `asynch` (`async` feature) | async GPIO `Wait`, PL011 and mini UART `embedded-io-async`, I2C, SPI bus/device, DMA transfers, delay; GPIO, PL011, I2C, SPI and DMA optionally interrupt-driven (`*::async_irq`), the rest polled | async drivers |
| `rt` (feature) | boot, MMU, exception vectors, `link.x`, `entry!` | `cortex-m-rt` |
| `critical-section-impl` (feature) | multi-core `critical-section` | `critical-section-impl` |
| `critical-section-single-core` (feature) | single-core `critical-section`: masks IRQ/FIQ only, no spinlock; instead of `critical-section-impl` | `cortex-m`'s `critical-section-single-core` |

Not applicable to the BCM2711 (no such hardware): ADC, PIO, RTC, ROSC/XOSC
and PLL programming (the VideoCore firmware owns the PLLs), SIO divider and
interpolator, VREG, boot ROM functions.

Not covered: isochronous USB and USB Attached SCSI (streams) on the
xHCI, SDIO (WiFi/Bluetooth chip), UHS-I 1.8 V SD modes, the legacy SDHOST
controller, HDMI/DSI/CSI/V3D beyond the firmware framebuffer, interrupt-
driven async mini UART/SPI1, PLL programming (the firmware owns the PLLs
and re-programs them itself), CPU power-down (no PSCI).

[rp-hal]: https://github.com/rp-rs/rp-hal
