//! Thin wrappers around the AArch64 instructions the HAL needs.
//!
//! On other architectures (host unit tests) they are no-ops returning zero,
//! so the pure logic of the drivers can be tested on the PC.

#[cfg(target_arch = "aarch64")]
mod imp {
    use core::arch::asm;

    /// Data synchronisation barrier (full system).
    #[inline(always)]
    pub fn dsb() {
        unsafe { asm!("dsb sy", options(nostack, preserves_flags)) }
    }

    /// Data memory barrier (full system).
    #[inline(always)]
    pub fn dmb() {
        unsafe { asm!("dmb sy", options(nostack, preserves_flags)) }
    }

    /// Instruction synchronisation barrier.
    #[inline(always)]
    pub fn isb() {
        unsafe { asm!("isb", options(nostack, preserves_flags)) }
    }

    /// Sends an event to all cores.
    #[inline(always)]
    pub fn sev() {
        unsafe { asm!("sev", options(nomem, nostack, preserves_flags)) }
    }

    /// Waits for an event.
    #[inline(always)]
    pub fn wfe() {
        unsafe { asm!("wfe", options(nomem, nostack, preserves_flags)) }
    }

    /// Waits for an interrupt.
    #[inline(always)]
    pub fn wfi() {
        unsafe { asm!("wfi", options(nomem, nostack, preserves_flags)) }
    }

    /// No operation.
    #[inline(always)]
    pub fn nop() {
        unsafe { asm!("nop", options(nomem, nostack, preserves_flags)) }
    }

    /// Generic timer frequency (CNTFRQ_EL0), 54 MHz on the BCM2711.
    #[inline(always)]
    pub fn cntfrq() -> u64 {
        let v: u64;
        unsafe { asm!("mrs {}, cntfrq_el0", out(reg) v, options(nomem, nostack)) };
        v
    }

    /// Physical counter (CNTPCT_EL0).
    #[inline(always)]
    pub fn cntpct() -> u64 {
        let v: u64;
        unsafe { asm!("isb", "mrs {}, cntpct_el0", out(reg) v, options(nostack)) };
        v
    }

    /// Writes CNTP_CVAL_EL0 (physical timer compare value).
    #[inline(always)]
    pub fn set_cntp_cval(v: u64) {
        unsafe { asm!("msr cntp_cval_el0, {}", "isb", in(reg) v, options(nostack)) }
    }

    /// Writes CNTP_CTL_EL0 (bit 0 enable, bit 1 mask).
    #[inline(always)]
    pub fn set_cntp_ctl(v: u64) {
        unsafe { asm!("msr cntp_ctl_el0, {}", "isb", in(reg) v, options(nostack)) }
    }

    /// Reads CNTP_CTL_EL0 (bit 2 ISTATUS).
    #[inline(always)]
    pub fn cntp_ctl() -> u64 {
        let v: u64;
        unsafe { asm!("mrs {}, cntp_ctl_el0", out(reg) v, options(nomem, nostack)) };
        v
    }

    /// Reads CNTKCTL_EL1 (event stream, EL0 timer access).
    #[inline(always)]
    pub fn cntkctl() -> u64 {
        let v: u64;
        unsafe { asm!("mrs {}, cntkctl_el1", out(reg) v, options(nomem, nostack)) };
        v
    }

    /// Writes CNTKCTL_EL1.
    #[inline(always)]
    pub fn set_cntkctl(v: u64) {
        unsafe { asm!("msr cntkctl_el1, {}", "isb", in(reg) v, options(nostack)) }
    }

    /// Index of the executing core (MPIDR_EL1.Aff0).
    #[inline(always)]
    pub fn core_id() -> usize {
        let v: u64;
        unsafe { asm!("mrs {}, mpidr_el1", out(reg) v, options(nomem, nostack)) };
        (v & 0xff) as usize
    }

    /// Current exception level.
    #[inline(always)]
    pub fn current_el() -> u8 {
        let v: u64;
        unsafe { asm!("mrs {}, CurrentEL", out(reg) v, options(nomem, nostack)) };
        ((v >> 2) & 3) as u8
    }

    /// Reads DAIF and masks IRQ and FIQ. Returns the old DAIF.
    #[inline(always)]
    pub fn irq_save() -> u64 {
        let v: u64;
        unsafe {
            asm!("mrs {}, daif", "msr daifset, #3", out(reg) v, options(nomem, nostack));
        }
        v
    }

    /// Restores DAIF as returned by [`irq_save`].
    #[inline(always)]
    pub fn irq_restore(daif: u64) {
        unsafe { asm!("msr daif, {}", in(reg) daif, options(nomem, nostack)) }
    }

    /// Unmasks IRQs (clears DAIF.I).
    #[inline(always)]
    pub fn irq_enable() {
        unsafe { asm!("msr daifclr, #2", options(nomem, nostack)) }
    }

    /// Masks IRQs (sets DAIF.I).
    #[inline(always)]
    pub fn irq_disable() {
        unsafe { asm!("msr daifset, #2", options(nomem, nostack)) }
    }

    /// Cleans the data cache line at `addr` to the point of coherency.
    #[inline(always)]
    pub fn dc_cvac(addr: usize) {
        unsafe { asm!("dc cvac, {}", in(reg) addr, options(nostack)) }
    }

    /// Invalidates the data cache line at `addr`.
    #[inline(always)]
    pub fn dc_ivac(addr: usize) {
        unsafe { asm!("dc ivac, {}", in(reg) addr, options(nostack)) }
    }

    /// Cleans and invalidates the data cache line at `addr`.
    #[inline(always)]
    pub fn dc_civac(addr: usize) {
        unsafe { asm!("dc civac, {}", in(reg) addr, options(nostack)) }
    }
}

#[cfg(not(target_arch = "aarch64"))]
#[allow(missing_docs)]
mod imp {
    pub fn dsb() {}
    pub fn dmb() {}
    pub fn isb() {}
    pub fn sev() {}
    pub fn wfe() {}
    pub fn wfi() {}
    pub fn nop() {}
    pub fn cntfrq() -> u64 {
        54_000_000
    }
    pub fn cntpct() -> u64 {
        0
    }
    pub fn set_cntp_cval(_: u64) {}
    pub fn set_cntp_ctl(_: u64) {}
    pub fn cntp_ctl() -> u64 {
        0
    }
    pub fn cntkctl() -> u64 {
        0
    }
    pub fn set_cntkctl(_: u64) {}
    pub fn core_id() -> usize {
        0
    }
    pub fn current_el() -> u8 {
        1
    }
    pub fn irq_save() -> u64 {
        0
    }
    pub fn irq_restore(_: u64) {}
    pub fn irq_enable() {}
    pub fn irq_disable() {}
    pub fn dc_cvac(_: usize) {}
    pub fn dc_ivac(_: usize) {}
    pub fn dc_civac(_: usize) {}
}

pub use imp::*;

/// Whether exclusive load/store pairs (and so atomic read-modify-write
/// operations) succeed. They need the MMU on with the memory mapped
/// cacheable; before that a compare-exchange loop never ends. Gives up
/// after a bounded number of tries instead of spinning forever.
pub fn exclusives_work() -> bool {
    use core::sync::atomic::{AtomicU32, Ordering};
    static PROBE: AtomicU32 = AtomicU32::new(0);
    for _ in 0..1000 {
        if PROBE
            .compare_exchange_weak(0, 1, Ordering::AcqRel, Ordering::Relaxed)
            .is_ok()
        {
            PROBE.store(0, Ordering::Release);
            return true;
        }
    }
    false
}
