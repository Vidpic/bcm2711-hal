//! `critical-section` implementation for all four cores
//! (`critical-section-impl` feature): masks IRQ/FIQ on the calling core and
//! takes a global spinlock. Nested sections on the same core do not
//! deadlock.
//!
//! The spinlock uses exclusive loads/stores, which only work once the MMU
//! and data cache are on; the `rt` runtime enables them before `main`.

use crate::arch;
use core::sync::atomic::{AtomicUsize, Ordering};

/// 0 = free, n = held by core n - 1.
static LOCK: AtomicUsize = AtomicUsize::new(0);
/// Marks a nested acquire in the restore state (DAIF uses bits 6-9).
const NESTED: u64 = 1 << 63;

struct MultiCore;
critical_section::set_impl!(MultiCore);

unsafe impl critical_section::Impl for MultiCore {
    unsafe fn acquire() -> u64 {
        let daif = arch::irq_save();
        let me = arch::core_id() + 1;
        if LOCK.load(Ordering::Relaxed) == me {
            return daif | NESTED;
        }
        while LOCK
            .compare_exchange_weak(0, me, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            core::hint::spin_loop();
        }
        daif
    }

    unsafe fn release(state: u64) {
        if state & NESTED == 0 {
            LOCK.store(0, Ordering::Release);
        }
        arch::irq_restore(state & !NESTED);
    }
}
