# Task runner for bcm2711-hal (https://just.systems). `just` lists the recipes.
#
# Examples build for aarch64-unknown-none (.cargo/config.toml); the
# VideoCore firmware boots a raw image, so `just img blinky` converts one and
# puts it next to config.txt in build/<example>/.

set shell := ["bash", "-euo", "pipefail", "-c"]

host := `rustc -vV | sed -n 's/^host: //p'`
objcopy := env("OBJCOPY", `command -v aarch64-linux-gnu-objcopy || command -v llvm-objcopy || echo rust-objcopy`)
profile := env("PROFILE", "release")
# cargo puts the `dev` profile into target/<triple>/debug.
profile_dir := if profile == "dev" { "debug" } else { profile }

# Every optional feature that combines with the defaults. CI builds this set.
features := "usb,usb-host,xhci,smoltcp,embassy-executor,embassy-net,embedded-graphics,embedded-sdmmc,async,embassy-usb,defmt,heap"

firmware_dir := env("FIRMWARE", "build/firmware")
firmware_url := env("FIRMWARE_URL", "https://github.com/raspberrypi/firmware/raw/master/boot")
rpiboot := env("RPIBOOT", "rpiboot")
rpiboot_bootcode := env("RPIBOOT_BOOTCODE", "/usr/share/rpiboot/firmware/2711/bootcode4.bin")
usbboot_dir := "build/usbboot"

# List the recipes.
default:
    @just --list --unsorted

# ---- checks (what CI runs) -------------------------------------------------

# Everything CI checks, in CI's order.
ci: fmt-check clippy build test doc

# Check formatting.
fmt-check:
    cargo fmt --all --check

# Format the sources.
fmt:
    cargo fmt --all

# Clippy on the library and all examples, warnings are errors.
clippy:
    cargo clippy --examples --features {{features}} -- -D warnings
    cargo clippy --lib --no-default-features --features rt,critical-section-single-core -- -D warnings

# Build all examples.
build:
    cargo build --profile {{profile}} --examples --features {{features}}

# Host unit tests and doctests of the hardware-independent logic.
test:
    cargo test --lib --target {{host}} --no-default-features --features {{features}}
    cargo test --doc --target {{host}} --no-default-features --features {{features}}

# API docs, warnings are errors. `just doc --open` opens them.
doc *args:
    RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --features {{features}} {{args}}

# The docs as docs.rs renders them (nightly, feature badges).
doc-nightly:
    RUSTDOCFLAGS="--cfg docsrs -D warnings" cargo +nightly doc --no-deps --features {{features}}

# Each feature on its own, code and docs (needs cargo-hack).
check-features:
    cargo hack check --lib --each-feature --exclude-features critical-section-single-core --no-dev-deps --features rt,critical-section-impl
    RUSTDOCFLAGS="-D warnings" cargo hack doc --no-deps --each-feature --exclude-features critical-section-single-core --no-dev-deps --features rt,critical-section-impl

# Build with the minimum supported Rust version from Cargo.toml.
msrv:
    cargo +$(sed -n 's/^rust-version = "\(.*\)"/\1/p' Cargo.toml) build --lib --features {{features}}

# Remove build output.
clean:
    cargo clean
    rm -rf build

# ---- boot images -----------------------------------------------------------

# Raw image of an example: build/<example>/{kernel8.img,config.txt}.
img example="blinky": build
    mkdir -p build/{{example}}
    {{objcopy}} -O binary target/aarch64-unknown-none/{{profile_dir}}/examples/{{example}} build/{{example}}/kernel8.img
    cp boot/config.txt build/{{example}}/
    @echo "build/{{example}}/: copy kernel8.img and config.txt onto the boot partition"

# The hardware self-test image (docs/hardware-testing.md).
selftest: (img "hw_selftest")

# start4.elf, fixup4.dat and the CM4 device tree from the firmware repository.
firmware:
    mkdir -p {{firmware_dir}}
    for f in start4.elf fixup4.dat bcm2711-rpi-cm4.dtb; do \
        [ -f {{firmware_dir}}/$f ] || curl -fsSL -o {{firmware_dir}}/$f {{firmware_url}}/$f; \
    done

# Stage an example for USB boot (boot.img served by `just usbboot-serve`).
usbboot example="blinky" log="0": (img example) firmware
    #!/usr/bin/env bash
    # On the BCM2711 rpiboot only serves the bootloader stage: with
    # boot_ramdisk=1 the bootloader then loads boot.img, an MBR + FAT16 disk
    # image with the firmware, config.txt and kernel8.img. log=1 adds
    # uart_2ndstage=1 (the firmware logs to UART0 too; it reprograms the
    # PL011 right before the kernel starts).
    set -euo pipefail
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    mkdir -p {{usbboot_dir}}
    cp {{rpiboot_bootcode}} {{usbboot_dir}}/bootcode4.bin
    printf 'boot_ramdisk=1\n' > {{usbboot_dir}}/config.txt
    truncate -s 16M "$tmp/fat.img"
    mkfs.vfat -F 16 -n BOOT "$tmp/fat.img" >/dev/null
    cp build/{{example}}/config.txt "$tmp/config.txt"
    if [ "{{log}}" = 1 ]; then printf '\n# just usbboot log=1\nuart_2ndstage=1\n' >> "$tmp/config.txt"; fi
    mcopy -i "$tmp/fat.img" {{firmware_dir}}/start4.elf {{firmware_dir}}/fixup4.dat \
        {{firmware_dir}}/bcm2711-rpi-cm4.dtb "$tmp/config.txt" build/{{example}}/kernel8.img ::
    truncate -s 1M "$tmp/boot.img"
    cat "$tmp/fat.img" >> "$tmp/boot.img"
    echo 'start=2048, size=32768, type=e, bootable' | sfdisk -q "$tmp/boot.img"
    mv "$tmp/boot.img" {{usbboot_dir}}/boot.img
    echo "{{usbboot_dir}}/boot.img: {{example}} ready, power-cycle the board"

# Serve the staged image to every boot (Ctrl-C to stop). Needs USB access
# to the boot ROM (0a5c:2711): root or a udev rule.
usbboot-serve:
    test -f {{usbboot_dir}}/boot.img || { echo "run just usbboot <example> first"; exit 1; }
    {{rpiboot}} -l -d {{usbboot_dir}}

# Stage an example, wait for a power cycle and judge its UART output.
# `port` is the serial device, or `log=FILE` reads a terminal program's log.
hwtest example="hw_selftest" port="/dev/ttyUSB0" timeout="60" log="": (usbboot example)
    tools/hwtest.py --timeout {{timeout}} {{ if log != "" { "--log " + log } else { "--port " + port } }}
