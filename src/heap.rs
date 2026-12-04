//! A global allocator on the heap region of `link.x` (`heap` feature;
//! [`rt::heap_region`](crate::rt::heap_region), `__heap_size`): first fit
//! (`linked_list_allocator`), set up on the first allocation, each
//! allocation and release in a critical section. With
//! `critical-section-single-core` that only masks IRQs, so the allocator
//! takes no lock and needs no exclusive loads/stores; with
//! `critical-section-impl` it is safe across cores too.
//!
//! Enabling the feature makes it the program's `#[global_allocator]`; use
//! `alloc` as usual.

use core::alloc::{GlobalAlloc, Layout};
use core::cell::RefCell;
use core::ptr::NonNull;
use critical_section::Mutex;
use linked_list_allocator::Heap;

struct Allocator(Mutex<RefCell<Heap>>);

// SAFETY: `Heap` returns blocks that fit `layout` and do not overlap; the
// critical section keeps allocations from overlapping.
unsafe impl GlobalAlloc for Allocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        critical_section::with(|cs| {
            let mut heap = self.0.borrow_ref_mut(cs);
            if heap.bottom().is_null() {
                let (start, len) = crate::rt::heap_region();
                // SAFETY: the heap region of `link.x`, used by nothing
                // else; set up once, while the heap is still empty.
                unsafe { heap.init(start, len) };
            }
            heap.allocate_first_fit(layout)
                .map_or(core::ptr::null_mut(), NonNull::as_ptr)
        })
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        if let Some(p) = NonNull::new(ptr) {
            critical_section::with(|cs| {
                // SAFETY: `ptr` came from `alloc` with `layout`.
                unsafe { self.0.borrow_ref_mut(cs).deallocate(p, layout) };
            });
        }
    }
}

#[global_allocator]
static ALLOCATOR: Allocator = Allocator(Mutex::new(RefCell::new(Heap::empty())));
