//! `critical-section` implementation for single-core programs
//! (`critical-section-single-core` feature): masks IRQ and FIQ on the
//! calling core and restores the previous mask on release. No lock, so no
//! exclusive loads/stores: it also works before the MMU is on.
//!
//! Only sound while no other core touches the same data: do not use it
//! together with `multicore`.

use crate::arch;

struct SingleCore;
critical_section::set_impl!(SingleCore);

unsafe impl critical_section::Impl for SingleCore {
    unsafe fn acquire() -> u64 {
        arch::irq_save()
    }

    unsafe fn release(daif: u64) {
        arch::irq_restore(daif);
    }
}
