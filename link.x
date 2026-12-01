/*
 * Memory layout for a BCM2711 kernel8.img (`rt` feature of bcm2711-hal).
 *
 * The VideoCore firmware loads the raw image at 0x80000 (kernel_address in
 * config.txt) and starts core 0 there in EL2; cores 1-3 wait in the
 * firmware's spin table until `multicore` releases them.
 *
 * The sizes below are defaults for symbols not defined yet. To change
 * them, put the assignments in a linker script of your own and pass it
 * before this one, e.g. `sizes.x` with `__heap_size = 32M;` and
 *   -C link-arg=-Tsizes.x -C link-arg=-Tlink.x
 * (--defsym does not work: lld applies it after laying out the sections,
 * so the symbol changes but the section sizes do not).
 */
ENTRY(_start)

__stack_size = DEFINED(__stack_size) ? __stack_size : 256K;   /* per core, four cores */
__heap_size = DEFINED(__heap_size) ? __heap_size : 16M;
__dma_size = DEFINED(__dma_size) ? __dma_size : 2M;       /* non-cacheable, multiple of 2 MiB */

/* Handlers the application may override with #[unsafe(no_mangle)]. */
PROVIDE(ExceptionHandler = DefaultExceptionHandler);
PROVIDE(IrqHandler = DefaultIrqHandler);
PROVIDE(FiqHandler = DefaultFiqHandler);
/* Board code at the very start of _start, no stack (see rt module docs). */
PROVIDE(PreInit = DefaultPreInit);

SECTIONS
{
    . = 0x80000;
    __image_start = .;

    .text : {
        KEEP(*(.text.boot))
        *(.text .text.*)
    }

    .rodata : ALIGN(16) {
        *(.rodata .rodata.*)
    }

    .data : ALIGN(16) {
        *(.data .data.*)
        *(.got .got.*)
    }

    .bss (NOLOAD) : ALIGN(16) {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    }

    .stack (NOLOAD) : ALIGN(16) {
        __stacks_start = .;
        . += 4 * __stack_size;
        __stacks_end = .;
    }

    .heap (NOLOAD) : ALIGN(4096) {
        __heap_start = .;
        . += __heap_size;
        __heap_end = .;
    }

    /* Mapped normal non-cacheable by `rt::mmu`: DMA buffers and control
     * blocks go here (#[unsafe(link_section = ".dma")]). */
    .dma (NOLOAD) : ALIGN(2M) {
        __dma_start = .;
        *(.dma .dma.*)
        . = __dma_start + __dma_size;
        __dma_end = .;
    }

    __image_end = .;

    /DISCARD/ : {
        *(.comment)
        *(.note .note.*)
        *(.eh_frame .eh_frame_hdr)
    }
}

/* The firmware jumps to 0x80000. A section the script has no rule for can
 * end up in front of _start, e.g. defmt's `.defmt.end` when a program
 * links defmt without its defmt.x. */
ASSERT(_start == 0x80000, "_start is not at 0x80000, where the firmware jumps: a section without a rule in link.x was placed in front of it (with defmt, link defmt.x)");
ASSERT(__dma_size % 0x200000 == 0, "__dma_size must be a multiple of 2 MiB");
/* ARM RAM below the VideoCore carve-out with the default gpu_mem=76. */
ASSERT(__image_end <= 0x3B400000, "image overlaps VideoCore memory");
