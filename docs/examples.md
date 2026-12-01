# Examples

Grouped by subsystem under `examples/<group>/`. Build one with
`just img <name>` (the name without the folder), all with `just build`.
Examples that need optional features name them; `just build` enables all
of them. Most report over UART0 (GPIO14 TX, 115200 8N1).

| Folder | Examples |
|---|---|
| [`gpio/`](#gpio) | `blinky`, `gpio_interrupt`, `firmware_gpio`, `gpclk`, `pwm_fade` |
| [`serial/`](#serial) | `uart_echo`, `mini_uart` |
| [`bus/`](#bus) | `i2c_scan`, `i2c_slave`, `spi_loopback`, `aux_spi`, `pcm_tone`, `smi` |
| [`dma/`](#dma) | `dma_memcpy` |
| [`system/`](#system) | `interrupts`, `legacy_irq`, `multicore`, `watchdog`, `watchdog_reset`, `reboot`, `rng`, `temperature`, `board_info`, `otp_dump`, `eeprom_info`, `pmu_bench` |
| [`async/`](#async) | `embassy_async`, `async_irq`, `power_governor` |
| [`storage/`](#storage) | `sd_card`, `sd_fat`, `ab_update` |
| [`display/`](#display) | `framebuffer` |
| [`pcie/`](#pcie) | `pcie_scan`, `xhci_scan` |
| [`usb/`](#usb) | `usb_serial`, `usb_serial_irq`, `usb_serial_dual`, `usb_serial_embassy`, `usb_host_enum`, `usb_host_irq` |
| [`net/`](#net) | `ethernet_ping`, `embassy_net` |
| [`diagnostics/`](#diagnostics) | `hw_selftest`, `jumper_test`, `reg_probe` |

<a id="gpio"></a>
## GPIO, clocks and PWM

| Example | Shows | Hardware |
|---|---|---|
| `blinky` | GPIO output, delay | activity LED (GPIO42) |
| `gpio_interrupt` | GPIO edge interrupt | button GPIO17 → GND |
| `firmware_gpio` | expander lines, power LED | Pi 4B |
| `gpclk` | GPCLK0 at 1 MHz | scope on GPIO4 |
| `pwm_fade` | PWM + PWM clock | LED on GPIO18 |

<a id="serial"></a>
## UARTs

| Example | Shows | Hardware |
|---|---|---|
| `uart_echo` | PL011 UART0 | USB-serial adapter on GPIO14/15 |
| `mini_uart` | mini UART | GPIO14/15 (ALT5) |

<a id="bus"></a>
## I2C, SPI, PCM and SMI

| Example | Shows | Hardware |
|---|---|---|
| `i2c_scan` | I2C1, `i2cdetect`-style scan | devices on GPIO2/3 |
| `i2c_slave` | register file at I2C address 0x42 | I2C master on GPIO10/11 |
| `spi_loopback` | SPI0 | jumper GPIO10 ↔ GPIO9 |
| `aux_spi` | SPI1 | jumper GPIO20 ↔ GPIO19 |
| `pcm_tone` | I2S master, 48 kHz | I2S DAC on GPIO18, 19, 21 |
| `smi` | 8-bit parallel bus pattern | logic analyser |

<a id="dma"></a>
## DMA

| Example | Shows | Hardware |
|---|---|---|
| `dma_memcpy` | DMA normal + DMA4 channel | – |

<a id="system"></a>
## System: interrupts, cores, watchdog, firmware

| Example | Shows | Hardware |
|---|---|---|
| `interrupts` | GIC, system timer alarm, physical timer | – |
| `legacy_irq` | timer alarm through the legacy controller | – |
| `multicore` | second core, mailboxes, SGI | – |
| `watchdog` | watchdog, reset reason | – |
| `watchdog_reset` | real watchdog reset over two boots, PASS/FAIL for `just hwtest` | UART0, USB boot or SD/eMMC |
| `reboot` | reset reason, reboot / partition / tryboot / power-off menu | UART0 |
| `rng` | hardware RNG | – |
| `temperature` | AVS sensor vs. firmware | – |
| `board_info` | mailbox: revision, serial, MAC, clocks, temperature | – |
| `otp_dump` | all OTP rows, decoded | – |
| `eeprom_info` | bootloader EEPROM version and config | – |
| `pmu_bench` | IPC, cache events, memcpy bandwidth | – |

<a id="async"></a>
## Async and Embassy

| Example | Shows | Hardware |
|---|---|---|
| `embassy_async` | async UART echo and GPIO wait (interrupt-driven), second executor on core 1 (`--features embassy-executor,async`) | UART0, button GPIO17 → GND |
| `async_irq` | interrupt-driven async I2C0 (IO board RTC bus), SPI0 and DMA, PASS/FAIL (`--features embassy-executor,async`) | CM4 IO board |
| `power_governor` | CPU load, on-demand governor, ARM clock changes (`--features embassy-executor`) | UART0 |

<a id="storage"></a>
## Storage and updates

| Example | Shows | Hardware |
|---|---|---|
| `sd_card` | SD card info, MBR, read speed | SD card (Pi 4B) / eMMC (CM4) |
| `sd_fat` | FAT directory listing (`--features embedded-sdmmc`) | SD card |
| `ab_update` | `autoboot.txt` A/B state, confirm flow (`--features embedded-sdmmc`) | SD card / eMMC |

<a id="display"></a>
## Display

| Example | Shows | Hardware |
|---|---|---|
| `framebuffer` | colour bars and text on HDMI | HDMI display |

<a id="pcie"></a>
## PCIe and USB 3

| Example | Shows | Hardware |
|---|---|---|
| `pcie_scan` | PCIe link, device list, VL805 bring-up | Pi 4B, or CM4 with a PCIe device |
| `xhci_scan` | xHCI over PCIe with MSI: USB devices on root ports and hubs, mass-storage capacity (`--features xhci`) | Pi 4B, or CM4 with an xHCI card |

<a id="usb"></a>
## USB

| Example | Shows | Hardware |
|---|---|---|
| `usb_serial` | USB CDC-ACM (`--features usb`) | USB device port |
| `usb_serial_irq` | the same, interrupt-driven, main loop in WFI (`--features usb`) | USB device port |
| `usb_serial_dual` | two CDC-ACM ports in one composite device (`--features usb`) | USB device port |
| `usb_serial_embassy` | USB CDC-ACM echo on `embassy-usb`, interrupt-driven (`--features embassy-executor,embassy-usb`) | USB device port |
| `usb_host_enum` | enumerate a USB device, keyboard / flash drive demo (`--features usb-host`) | device on the OTG port, `otg_mode=0`, 5 V VBUS |
| `usb_host_irq` | interrupt-driven host: hot-plug, keyboard reports, flash drive capacity (`--features usb-host`) | device on the OTG port, `otg_mode=0`, 5 V VBUS |

<a id="net"></a>
## Networking

| Example | Shows | Hardware |
|---|---|---|
| `ethernet_ping` | GENET + smoltcp (`--features smoltcp`) | Ethernet |
| `embassy_net` | embassy executor + `embassy-net`: ping, TCP echo on port 7, LED blink task (`--features embassy-executor,embassy-net`) | Ethernet |

<a id="diagnostics"></a>
## Diagnostics

| Example | Shows | Hardware |
|---|---|---|
| `hw_selftest` | all non-invasive checks, PASS/FAIL (see [hardware-testing.md](hardware-testing.md)) | UART0 and/or HDMI |
| `jumper_test` | loopback tests over jumper wires: GPIO, SPI, UART, PWM, I2C/SPI slave, PCM, SMI, DMA-paced transfers; finds the wiring itself | jumpers on the 40-pin header |
| `reg_probe` | read-only census of the peripheral register blocks | UART0 |
