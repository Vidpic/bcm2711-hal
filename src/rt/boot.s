// Boot code, exception vectors and their entry stubs for the `rt` feature.
// Included by src/rt/mod.rs with global_asm!; the Rust side documents the
// boot sequence and the symbols used here.

.section .text.boot, "ax"
.global _start
_start:
    mrs     x1, mpidr_el1
    and     x1, x1, #0xff
    cbnz    x1, .Lpark
    // x0 holds the device tree address the armstub passes (from 0xF8).
    mov     x21, x0

    // Stop the PM watchdog before anything else, keep the old PM_RSTC.
    ldr     x5, =0xFE100000
    ldr     w20, [x5, #0x1c]
    ldr     w6, =0x5a000102
    str     w6, [x5, #0x1c]

    // Everything below uses absolute addresses (link.x places the image at
    // 0x80000): park if the firmware loaded it elsewhere.
    adr     x1, _start
    ldr     x2, =_start
    cmp     x1, x2
    b.ne    .Lpark

    // Board hook (no stack yet), see "Early hook" in the module docs.
    bl      PreInit

    bl      __bcm2711_el1

    ldr     x1, =__stacks_start
    ldr     x2, =__stack_size
    add     x1, x1, x2
    mov     sp, x1

    ldr     x1, =__bss_start
    ldr     x2, =__bss_end
1:
    cmp     x1, x2
    b.hs    2f
    stp     xzr, xzr, [x1], #16
    b       1b
2:
    mov     x0, x20
    mov     x1, x21
    bl      __bcm2711_rt_main
.Lpark:
    wfe
    b       .Lpark

// Default early hook: nothing to do.
.global DefaultPreInit
DefaultPreInit:
    ret

// Drops from EL2 to EL1h with DAIF masked, returning to the caller (x30).
// Also used by secondary cores. Clobbers x1.
.global __bcm2711_el1
__bcm2711_el1:
    mrs     x1, CurrentEL
    lsr     x1, x1, #2
    cmp     x1, #2
    b.ne    3f
    mov     x1, #(1 << 31)          // HCR_EL2.RW: EL1 is AArch64
    msr     hcr_el2, x1
    mov     x1, #3                  // EL1 may use the physical counter/timer
    msr     cnthctl_el2, x1
    msr     cntvoff_el2, xzr
    mov     x1, #0x33ff             // no FP/SIMD traps to EL2
    msr     cptr_el2, x1
    msr     hstr_el2, xzr
    mov     x1, #6                  // MDCR_EL2: HPMN = 6 counters, no PMU/debug traps
    msr     mdcr_el2, x1
    ldr     x1, =0x30d00800         // SCTLR_EL1: MMU and caches off
    msr     sctlr_el1, x1
    mov     x1, #0x3c5              // EL1h, DAIF masked
    msr     spsr_el2, x1
    adr     x1, 3f                  // continue below in EL1, x30 intact
    msr     elr_el2, x1
    eret
3:
    mov     x1, #(3 << 20)          // CPACR_EL1.FPEN: no FP/SIMD traps
    msr     cpacr_el1, x1
    isb
    ret

// Secondary core entry, released through the spin table. Reads its stack
// from __bcm2711_core_stack[core].
.global __bcm2711_secondary_start
__bcm2711_secondary_start:
    bl      __bcm2711_el1
    mrs     x0, mpidr_el1
    and     x0, x0, #0xff
    ldr     x1, =__bcm2711_core_stack
    ldr     x1, [x1, x0, lsl #3]
    mov     sp, x1
    bl      __bcm2711_secondary_main
    b       .Lpark

// --- Exception vectors -----------------------------------------------------

// Saves x0-x18, x29, x30, ELR, SPSR and q0-q31 (all a Rust callee may
// clobber), calls \handler, restores and returns.
.macro IRQ_ENTRY handler
    sub     sp, sp, #(23 * 8 + 8 + 32 * 16 + 16)
    stp     x0, x1, [sp, #0]
    stp     x2, x3, [sp, #16]
    stp     x4, x5, [sp, #32]
    stp     x6, x7, [sp, #48]
    stp     x8, x9, [sp, #64]
    stp     x10, x11, [sp, #80]
    stp     x12, x13, [sp, #96]
    stp     x14, x15, [sp, #112]
    stp     x16, x17, [sp, #128]
    stp     x18, x29, [sp, #144]
    mrs     x0, elr_el1
    mrs     x1, spsr_el1
    stp     x30, x0, [sp, #160]
    str     x1, [sp, #176]
    mrs     x0, fpcr
    mrs     x1, fpsr
    stp     x0, x1, [sp, #192]
    add     x0, sp, #208
    stp     q0, q1, [x0, #0]
    stp     q2, q3, [x0, #32]
    stp     q4, q5, [x0, #64]
    stp     q6, q7, [x0, #96]
    stp     q8, q9, [x0, #128]
    stp     q10, q11, [x0, #160]
    stp     q12, q13, [x0, #192]
    stp     q14, q15, [x0, #224]
    stp     q16, q17, [x0, #256]
    stp     q18, q19, [x0, #288]
    stp     q20, q21, [x0, #320]
    stp     q22, q23, [x0, #352]
    stp     q24, q25, [x0, #384]
    stp     q26, q27, [x0, #416]
    stp     q28, q29, [x0, #448]
    stp     q30, q31, [x0, #480]
    bl      \handler
    add     x0, sp, #208
    ldp     q0, q1, [x0, #0]
    ldp     q2, q3, [x0, #32]
    ldp     q4, q5, [x0, #64]
    ldp     q6, q7, [x0, #96]
    ldp     q8, q9, [x0, #128]
    ldp     q10, q11, [x0, #160]
    ldp     q12, q13, [x0, #192]
    ldp     q14, q15, [x0, #224]
    ldp     q16, q17, [x0, #256]
    ldp     q18, q19, [x0, #288]
    ldp     q20, q21, [x0, #320]
    ldp     q22, q23, [x0, #352]
    ldp     q24, q25, [x0, #384]
    ldp     q26, q27, [x0, #416]
    ldp     q28, q29, [x0, #448]
    ldp     q30, q31, [x0, #480]
    ldp     x0, x1, [sp, #192]
    msr     fpcr, x0
    msr     fpsr, x1
    ldp     x30, x0, [sp, #160]
    ldr     x1, [sp, #176]
    msr     elr_el1, x0
    msr     spsr_el1, x1
    ldp     x0, x1, [sp, #0]
    ldp     x2, x3, [sp, #16]
    ldp     x4, x5, [sp, #32]
    ldp     x6, x7, [sp, #48]
    ldp     x8, x9, [sp, #64]
    ldp     x10, x11, [sp, #80]
    ldp     x12, x13, [sp, #96]
    ldp     x14, x15, [sp, #112]
    ldp     x16, x17, [sp, #128]
    ldp     x18, x29, [sp, #144]
    add     sp, sp, #(23 * 8 + 8 + 32 * 16 + 16)
    eret
.endm

// Fills an ExceptionInfo on the stack and calls ExceptionHandler (-> !).
.macro FAULT_ENTRY kind
    sub     sp, sp, #48
    mov     x0, #\kind
    mrs     x1, esr_el1
    mrs     x2, elr_el1
    mrs     x3, far_el1
    mrs     x4, spsr_el1
    stp     x0, x1, [sp, #0]
    stp     x2, x3, [sp, #16]
    str     x4, [sp, #32]
    mov     x0, sp
    bl      ExceptionHandler
    b       .
.endm

.macro VECTOR target
    .balign 128
    b       \target
.endm

.section .text.vectors, "ax"
.balign 2048
.global __bcm2711_vectors
__bcm2711_vectors:
    // Current EL with SP_EL0
    VECTOR .Lsync
    VECTOR .Lirq
    VECTOR .Lfiq
    VECTOR .Lserror
    // Current EL with SP_ELx (the normal case)
    VECTOR .Lsync
    VECTOR .Lirq
    VECTOR .Lfiq
    VECTOR .Lserror
    // Lower EL, AArch64 / AArch32: not used
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower
    VECTOR .Lsync_lower

.Lsync:
    FAULT_ENTRY 0
.Lserror:
    FAULT_ENTRY 3
.Lsync_lower:
    FAULT_ENTRY 4
.Lirq:
    IRQ_ENTRY IrqHandler
.Lfiq:
    IRQ_ENTRY FiqHandler
