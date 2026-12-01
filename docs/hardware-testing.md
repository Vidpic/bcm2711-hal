# Hardware testing

How to run the examples and the self-test on a CM4 (or Pi 4B), in an order
that finds boot problems first, and which open questions from the module
docs each run answers. Host-side tests are in
[CONTRIBUTING.md](../CONTRIBUTING.md).

## Prepare

**Board.** A CM4 on the official **CM4 IO board** is best: UART0 on the
40-pin header, HDMI, a PCIe x1 slot, the USB device port. On a carrier
without UART0 or HDMI only the LED, USB serial and Ethernet report (see
"On a carrier without UART0")

**Cables.**

- 3.3 V USB-serial adapter on the 40-pin header: pin 8 = GPIO14 (TX of
  the board, to the adapter's RX), pin 10 = GPIO15 (RX), pin 6 = GND.
  `picocom -b 115200 --logfile selftest.log /dev/ttyUSB0`
- HDMI display on HDMI0, plugged in **before** power-on (the firmware only
  sets up a display it detects at boot).
- Micro-USB cable to the IO board's USB device port ("USB slave", J11):
  needed for rpiboot (eMMC CM4) and for `usb_serial`.
- Ethernet cable for `ethernet_ping` / the self-test's link check.

**Boot files.** On the FAT boot partition (SD card on a CM4 Lite; on an
eMMC CM4 fit the "disable eMMC boot" jumper J2, connect the USB device port
and run `rpiboot` from the `usbboot` repository, the eMMC then appears as a
USB drive; remove J2 again afterwards):

- `start4.elf`, `fixup4.dat` from the Raspberry Pi firmware repository
  (`boot/`),
- `config.txt` from `boot/config.txt` (same for every image),
- `kernel8.img` from `build/<example>/`.

Build everything on the PC first:

```sh
just selftest                       # build/hw_selftest/
for e in blinky uart_echo board_info otp_dump interrupts multicore \
         dma_memcpy sd_card framebuffer pcie_scan watchdog usb_serial usb_serial_irq \
         ethernet_ping temperature spi_loopback aux_spi; do
    just img $e
done
```

To avoid re-flashing for every run on an eMMC CM4, boot over USB instead:
leave the "disable eMMC boot" jumper J2 fitted and the USB device port
connected, and let rpiboot serve the boot files on every power-up:

```sh
just usbboot-serve                 # terminal 1, keep running (may need RPIBOOT="sudo rpiboot")
just usbboot hw_selftest           # terminal 2, then power-cycle the board
```

`just usbboot` swaps the image in `build/usbboot/`; rpiboot picks it up on
the next boot. Nothing is written to the eMMC. A watchdog reset boots over
USB again as well, as long as rpiboot runs.

`just hwtest` builds and stages a test program, asks for a power cycle and
judges the UART output:

```sh
just hwtest hw_selftest                              # reads /dev/ttyUSB0
just hwtest jumper_test port=/dev/ttyUSB1
just hwtest hw_selftest log=tio.log                  # while tio holds the port
```

It prints the program's output and exits 0 (passed), 1 (a `FAIL` line or
failures in `SUMMARY`) or 2 (no `SUMMARY`/`DONE` within `timeout`,
default 60 s).

Without USB boot (CM4 Lite, or no USB device port on the carrier): copy
several images onto the boot partition under their own names (e.g.
`selftest.img`, `blinky.img`) and only change the `kernel=` line in
`config.txt` between runs.

## Order

| # | Image | Expect | If it fails |
|---|---|---|---|
| 1 | `blinky` | activity LED toggles at 1 Hz | boot problem: check `arm_64bit=1`, `kernel_address=0x80000`, files on the partition. Nothing else will work. |
| 2 | `hw_selftest` | `PASS/FAIL/INFO` lines on UART and HDMI, `SUMMARY` at the end; LED: slow steady blink = all passed, bursts of N blinks = N failures | send the log; the first `FAIL` line usually names the broken layer |
| 3 | `uart_echo` | typed characters come back in upper case | PL011 RX path |
| 4 | `board_info` | firmware/board facts, PLL and clock rates, EDID | mailbox |
| 5 | `otp_dump` | 67 OTP rows, decoded serial/revision match the mailbox | OTP sequence (read only) |
| 6 | `interrupts` | counters of alarm (2/s) and physical timer (10/s) grow | GIC |
| 7 | `multicore` | `core 1: n^2 = ...` once a second, LED blinks from core 1 | spin table / secondary entry |
| 8 | `dma_memcpy` | `PASS`, slow LED | DMA / cache maintenance |
| 9 | `sd_card` | card CID, capacity, bus width, MBR partitions, read speed (writes nothing) | SDHCI |
| 10 | `framebuffer` | colour bars, grey ramp, text on HDMI | mailbox framebuffer |
| 11 | `pcie_scan` | link speed or "no link" (depends on what is in the IO board's slot) | PCIe |
| 12 | `usb_serial` | `/dev/ttyACM0` on the PC echoes in upper case | USB device |
| 12b | optional, needs `otg_mode=0`, USB_OTG_ID grounded and 5 V on VBUS (not possible on every carrier): `usb_host_irq` (`--features usb-host`) | plug a keyboard: `Connected`, descriptors, key reports; unplug/re-plug works | DWC2 host mode |
| 12a | `usb_serial_irq` | same echo, LED toggles every 500 ms while idle; type fast / paste a long text: no lost or stuck input | USB device, interrupt-driven (RXFLVL drained in the handler) |
| 13 | `ethernet_ping` | link up message; set `ADDRESS` in the example to a free address of your LAN first, then `ping` it | GENET |
| 14 | `watchdog` | prints the reset reason, feeds 5 times, then the board **resets** after 2 s; the next boot's `watchdog`/`hw_selftest` log should show a watchdog reset (the firmware may clear PM_RSTS, which is itself an answer) | PM watchdog |
| 15 | optional: `temperature`, `spi_loopback` (jumper GPIO10-GPIO9), `aux_spi` (jumper GPIO20-GPIO19) | | |

## Open questions and where the answer shows up

| Question (module) | Answered by | What to look at |
|---|---|---|
| I2C5 at 0x7E205A00 (Linux, Zephyr) or 0x7E205A80 (datasheet, Circle)? (`pac`) | `hw_selftest` | `INFO i2c5.address` |
| Local timer rate: 108 MHz (both crystal edges)? (`arm_local`) | `hw_selftest` | `INFO timer.local_timer_rate` |
| ARM timer / APB clock (`arm_timer`) | `hw_selftest` | `INFO timer.arm_timer_clock` |
| PLLD_PER really 750 MHz? (`clocks`) | `hw_selftest`, `board_info` | `clk.plld_per`, `clk.pll_channel` |
| PLL/CM readout vs. firmware (`clocks`) | `hw_selftest` | `clk.vs_firmware` |
| GENET125 generator at CM+0x210 or +0x1E0? (`clocks`) | `hw_selftest` | `clk.cm` line `GENET125`: a plausible 125 MHz supports 0x210 |
| DWC2 device endpoints and FIFO size, can `ENDPOINT_COUNT` go above 4? (`usb`) | `hw_selftest` built with `usb` (`just selftest` does) | `INFO usb.hwcfg` |
| PM_RSTC at entry, which field causes the early reset (`watchdog`) | `hw_selftest` | `INFO rt.pm_rstc` / `rt.pm_rsts`. Optional experiment (not prepared as an example): in `_start`, write `0x5a003102` (keeps QRCFG=3, sets SRCFG=1) or `0x5a000202` (clears QRCFG, keeps SRCFG=2) instead of `0x5a000102` and see which one still resets after ~1 s |
| Reset reason decoding after a watchdog reset (`watchdog`) | `watchdog`, then `hw_selftest` | `rt.pm_rsts` on the boot after the reset (the firmware may clear the flags) |
| RNG200 init as Linux (`rng`) | `hw_selftest` | `rng` |
| DMA lite channel detection, DMA4 (`dma`) | `hw_selftest`, `dma_memcpy` | `dma.lite_detect`, `dma.dma4` |
| eMMC 8-bit / high speed, multi-block reads (`sdhci`) | `hw_selftest`, `sd_card` | `sd.init` bus width and clock, `sd_card` read speed |
| DTB passed in x0 (`rt`) | `hw_selftest` | `rt.dtb` |
| AVS temperature formula (`avs`) | `hw_selftest`, `temperature` | `avs.temperature` |
| VL805 firmware load (`pcie`) | `pcie_scan` on a Pi 4B only | firmware revision lines |
| SPI1 modes 0/2, 3-byte FIFO entries (`aux`) | `aux_spi` with jumper | loopback result |
| Executor sleeps in WFE and wakes on SEV / event stream / IRQ; executor on core 1; core reuse (`embassy`, `multicore`) | `embassy_async` | LED blinks 1 Hz from core 1, flashes per button press; UART echo answers at once |
| Async GPIO and PL011 interrupt paths (`gpio::async_irq`, `uart::async_irq`) | `embassy_async` | button count goes up once per press (bounce aside); typed lines come back with the count |
| ARM clock changes through the mailbox, load metering (`power`) | `power_governor` | clock jumps to `arm_freq` in the busy phase, steps down to `arm_freq_min` when idle |
| `embassy-usb` driver: enumeration, CDC bulk both ways, interrupt waking (`usb::embassy`) | `usb_serial_embassy` | `/dev/ttyACM*` appears; typed text comes back upper-cased; LED keeps blinking 1 Hz |
| Not covered | | mini UART interrupt bits (needs an IRQ test), SMI 9/18-bit widths (logic analyser), DMA4 abort path, PCM/PWM output (scope or DAC), I2C 10-bit reads (device needed) |

## On a carrier without UART0

No UART0 and no HDMI: run `blinky`, then `hw_selftest` and count the LED
blinks (failures), then `usb_serial` (the USB device port) and
`ethernet_ping`. For a readable self-test log there, use the CM4 IO board.

## Reporting results

- the complete UART logs (`--logfile`), one file per image, named after it,
- for `hw_selftest`: the whole log including `SUMMARY`,
- photos of the HDMI output where there is no UART,
- which board (IO board / other carrier), CM4 variant (RAM, eMMC/Lite,
  WiFi), and the bootloader EEPROM date (`vcgencmd bootloader_version` under Linux),
  if known.

The `INFO` lines turn into code changes and doc corrections; `FAIL` lines
into bug fixes.
