# Sources

References cited in the module docs, and code this crate derives from.

## References

- *BCM2711 ARM Peripherals* (Raspberry Pi Ltd): register maps, alternate
  functions, interrupt and DREQ tables.
- *BCM2835 ARM Peripherals*, for blocks unchanged since the BCM2835 and
  missing from the BCM2711 document: BSC/SPI slave, Arasan EMMC.
- Linux (Raspberry Pi kernel, `rpi-6.6.y`): device trees (`bcm2711.dtsi`,
  CM4 and Pi 4B `.dts`) for addresses, interrupts and expander lines;
  drivers for blocks without public docs: `bcm2835_wdt`, `clk-bcm2835`,
  `iproc-rng200`, `sdhci-iproc`, `pcie-brcmstb`, `bcm2711_thermal`,
  `bcm2835_smi`, `raspberrypi-firmware.h`, `gpio-raspberrypi-exp`.
- U-Boot: `pcie_brcmstb`, `sdhci`/`bcm2835_sdhci`, `mmc`, `bcmgenet`,
  the mailbox/video code.

- ARM: PL011 UART TRM, SP804 timer TRM, GIC-400 TRM, GICv2 architecture
  spec, Cortex-A72 TRM (vectors, MMU, PMU events, timers).
- SD Association: Physical Layer and Host Controller simplified specs.
- Raspberry Pi: firmware mailbox wiki, config.txt and revision-code docs,
  CM4 / CM4 IO datasheets, Pi 4B schematics.
- BCM2835 datasheet errata (elinux.org), which still apply to the blocks
  the BCM2711 inherited (mini UART, SPI, BSC, DMA, PCM).
- Circle (bare-metal C++ for the Pi 4) as a hardware-tested cross-check,
  for facts only (it is GPL; no code is taken from it).
- Broadcom's generated BCM2708 register headers (BSD-3-Clause, shipped
  with rpi-open-firmware): register names and bit fields of the blocks the
  BCM2711 inherited (PM, clock manager, PLLs, OTP, PCM, BSC slave, …).
- Permissively licensed code that runs on the Pi 4: EDK2 (UEFI, BSD),
  Trusted Firmware-A (BSD), FreeBSD and NetBSD (BSD/ISC), Zephyr's
  `bcm2711.dtsi` (Apache), Raspberry Pi's `armstub8.S` (BSD).
- The Raspberry Pi firmware itself (`start4.elf`, its debug build
  `start4db.elf` with the clock-manager table, the EEPROM bootloader),
  disassembled only to recover interoperability facts that no document
  gives: the PM_RSTC/PM_WDOG sequences, the OTP read sequence, register
  values left at hand-over. No firmware code is included.

Where the sources disagree, the code follows what runs on real hardware
and the module docs say so. Example: I2C5 is at 0x7E20_5A00 in Linux and
at 0x7E20_5A80 in the datasheet and Circle; both appear to work, the
crate uses Linux' address.

## Derived code

The `usb` device driver is a BCM2711-only rewrite of `synopsys-usb-otg`
0.5.0 (MIT, Copyright (c) 2018-2020 Matti Virkkunen, Vadim Kaushan): same
register sequences as its STM32F429 path, UTMI+ PHY setup from Linux'
`dwc2`, bounded busy-waits. No external USB driver crate is needed.
