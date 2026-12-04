# Cargo features

Default: `rt`, `critical-section-impl`.

| Feature | Enables | Implies |
|---|---|---|
| `rt` | boot code (`_start`, EL2 → EL1, stack, BSS, MMU, vectors), the `entry!` macro, `link.x`, `multicore` | |
| `critical-section-impl` | `critical-section` implementation that masks IRQs and takes a spinlock: safe across all four cores | |
| `critical-section-single-core` | `critical-section` for single-core programs: masks IRQ/FIQ on the calling core, no spinlock. Use instead of `critical-section-impl` (disable default features) | |
| `usb` | `usb-device` bus driver for the DWC2 controller (device mode) | |
| `embassy-usb` | `embassy-usb-driver` for the same controller, polled or interrupt-driven | `usb` |
| `usb-host` | USB 2.0 host on the DWC2: one device on the root port, no hubs | |
| `xhci` | USB 3 host on a PCIe xHCI controller (Pi 4B VL805, CM4 PCIe cards): root ports, hubs, control/bulk/interrupt, mass storage | `usb-host` |
| `ethernet` | GENET MAC + BCM54213PE PHY: raw frames, link, statistics | |
| `smoltcp` | `smoltcp::phy::Device` for the GENET (smoltcp 0.14) | `ethernet` |
| `embassy-net` | `embassy_net_driver::Driver` for the GENET | `ethernet` |
| `embassy-time` | `embassy-time` driver on the generic timer | |
| `embassy-executor` | an executor per core that sleeps in WFE and runs the timer queue | `embassy-time` |
| `async` | `embedded-hal-async` (GPIO wait, delay, I2C, SPI) and `embedded-io-async` (PL011, mini UART); interrupt-driven variants in `*::async_irq` | |
| `embedded-graphics` | `DrawTarget` for the framebuffer | |
| `embedded-sdmmc` | `BlockDevice` for SD cards / eMMC | |
| `heap` | a `#[global_allocator]` on the `rt` heap region (`linked_list_allocator`, first fit); use `alloc` as usual. Needs `rt` | |
| `defmt` | `defmt::Format` for errors and configuration types; link `defmt.x` as defmt requires (without it `link.x` stops with "_start is not at 0x80000") | |

`xhci` and `usb-host` are untested on hardware so far.

CI checks every feature on its own (`just check-features`, needs
`cargo-hack`) and all of them together (`just ci`).
