# Building and booting

## Building

Requirements: Rust 1.91+ with `rustup target add aarch64-unknown-none`,
and an `objcopy` (`aarch64-linux-gnu-objcopy`, `llvm-objcopy` or
`cargo-binutils`).

Tasks run through [just](https://just.systems) (`cargo install just`);
`just` alone lists them.

```sh
just build                    # all examples, all features
just img uart_echo            # build/uart_echo/{kernel8.img,config.txt}
just test                     # host unit tests and doctests
just ci                       # everything CI checks
just selftest                 # build/hw_selftest/, see hardware-testing.md
just doc --open
```

Variables: `PROFILE` (default `release`), `OBJCOPY`, `FIRMWARE`,
`RPIBOOT`, `RPIBOOT_BOOTCODE`, e.g. `PROFILE=dev just img blinky`.

`.cargo/config.toml` sets the target and links with `-Tlink.x`, which the
`rt` feature puts on the linker path.

## Booting

Copy onto the FAT boot partition (SD card, or the CM4 eMMC via `rpiboot`):

- `start4.elf` and `fixup4.dat` from the [Raspberry Pi firmware](https://github.com/raspberrypi/firmware/tree/master/boot)
- `kernel8.img` and `config.txt` from `build/<example>/`

`boot/config.txt` sets `arm_64bit=1`, the load address 0x80000, a fixed
`core_freq=500` (the I2C, SPI and mini UART dividers are derived from the
core clock) and `init_uart_clock=48000000` (the PL011 reference clock).
`kernel_address` and `init_uart_clock` are no longer in the official
config.txt documentation but are still honoured by the firmware. For the
`usb` module keep `otg_mode` at its default 0 (`otg_mode=1` puts an XHCI
host controller on the USB 2.0 port instead of the DWC2) and, on a CM4,
leave `USB_OTG_ID` unconnected (grounded selects host mode).

On a CM4 Lite (no eMMC) the same files go onto the SD card of the carrier
board, or are served by TFTP for network boot.

## USB boot (eMMC CM4)

With the "disable eMMC boot" jumper (J2 on the IO board) fitted and the
USB device port on the PC, rpiboot serves every boot and nothing is
written to the eMMC:

```sh
just usbboot-serve            # terminal 1, keep running
just usbboot hw_selftest      # terminal 2, then power-cycle the board
```

`just usbboot <example> log=1` makes the firmware log to UART0 too.
