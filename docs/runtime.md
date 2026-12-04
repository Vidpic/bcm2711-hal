# Runtime and memory

What the `rt` feature sets up before `main`, the memory map and the
linker script.

`_start` (core 0, EL2) stops the PM watchdog, drops to EL1, sets up the
stack, zeroes `.bss`, installs the vectors, enables the MMU and caches,
maps the RAM above 1 GiB as far as the board has it (RAM size from the
board revision code, through the mailbox) and calls the `entry!` function
with IRQs masked.

| Range | Mapping |
|---|---|
| 0 - 1 GiB | normal write-back, except the `.dma` section (non-cacheable) |
| 1 - 2 GiB | normal write-back on 2-8 GiB boards, unmapped on 1 GiB boards |
| 2 - 3 GiB | normal write-back on 4-8 GiB boards, unmapped otherwise |
| 3 - 4 GiB | device (peripherals 0xFC00_0000-, GENET 0xFD58_0000, ARM-local/GIC 0xFF80_0000-) |
| 4 - 8 GiB | normal write-back on 8 GiB boards, unmapped otherwise |

`link.x` reserves four stacks (`__stack_size`, default 256 KiB each), a
heap region (`rt::heap_region()`, `__heap_size`, default 16 MiB) for
the allocator of the `heap` feature or one of your choice, and the
non-cacheable `.dma` section (`__dma_size`, default 2 MiB). To change them, assign them in a linker
script of your own passed before `link.x`, e.g. `sizes.x` containing
`__heap_size = 64M;` and `-C link-arg=-Tsizes.x -C link-arg=-Tlink.x`
(`--defsym` does not work: lld applies it after the section layout).

Interrupts: `interrupt::init()`, register handlers with
`interrupt::register(irq, handler)`, enable the source in the GIC and the
peripheral, then `interrupt::enable_irqs()`. The IRQ vector saves all
caller-saved registers (incl. SIMD) and runs `interrupt::dispatch`.
`ExceptionHandler`, `IrqHandler` and `FiqHandler` can be overridden by
defining the symbol.

Addresses assume the default *low peripheral* mode (no `arm_peri_high`).
