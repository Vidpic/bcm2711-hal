// Fault-tolerant register access for reg_probe.rs: probe_read32 and
// probe_write32 save the callee-saved state first, so a faulting access
// resumes in probe_fault_resume instead of hanging the core.

// Saves the callee-saved state and arms the fault handler (clobbers x9, x10).
.macro PROBE_ENTER
    adrp    x9, PROBE_CTX
    add     x9, x9, :lo12:PROBE_CTX
    stp     x19, x20, [x9, #0]
    stp     x21, x22, [x9, #16]
    stp     x23, x24, [x9, #32]
    stp     x25, x26, [x9, #48]
    stp     x27, x28, [x9, #64]
    stp     x29, x30, [x9, #80]
    mov     x10, sp
    str     x10, [x9, #96]
    stp     d8, d9, [x9, #104]
    stp     d10, d11, [x9, #120]
    stp     d12, d13, [x9, #136]
    stp     d14, d15, [x9, #152]
    mov     x10, #1
    str     x10, [x9, #168]
    dsb     sy
    msr     daifclr, #4             // take SErrors inside the window
.endm

.macro PROBE_LEAVE
    dsb     sy
    isb
    msr     daifset, #4
    str     xzr, [x9, #168]
    ret
.endm

.section .text.probe_read32, "ax"
.global probe_read32
.global probe_write32
.global probe_fault_resume
probe_read32:
    PROBE_ENTER
    ldr     w0, [x0]
    PROBE_LEAVE
probe_write32:
    PROBE_ENTER
    str     w1, [x0]
    mov     x0, #0
    PROBE_LEAVE
probe_fault_resume:
    adrp    x9, PROBE_CTX
    add     x9, x9, :lo12:PROBE_CTX
    ldp     x19, x20, [x9, #0]
    ldp     x21, x22, [x9, #16]
    ldp     x23, x24, [x9, #32]
    ldp     x25, x26, [x9, #48]
    ldp     x27, x28, [x9, #64]
    ldp     x29, x30, [x9, #80]
    ldr     x10, [x9, #96]
    mov     sp, x10
    ldp     d8, d9, [x9, #104]
    ldp     d10, d11, [x9, #120]
    ldp     d12, d13, [x9, #136]
    ldp     d14, d15, [x9, #152]
    str     xzr, [x9, #168]
    mov     x0, #1
    lsl     x0, x0, #32
    ret
