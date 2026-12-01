//! The controller's DMA memory block in the non-cacheable `.dma` section.

use super::trb::Trb;
use super::{BOUNCE_LEN, EVENT_TRBS, MAX_SCRATCHPADS, MAX_SLOTS, NUM_RINGS, RING_TRBS};
use core::sync::atomic::AtomicBool;

// ---------------------------------------------------------------------------
// Memory

#[repr(C, align(64))]
pub(super) struct Ctx(pub(super) [u32; 33 * 16]); // 33 contexts of up to 64 bytes

#[repr(C, align(1024))]
pub(super) struct RingMem(pub(super) [Trb; RING_TRBS]);

#[repr(C, align(4096))]
pub(super) struct Page(pub(super) [u8; 4096]);

#[repr(C, align(64))]
pub(super) struct Aligned64<T>(pub(super) T);

#[repr(C, align(65536))]
pub(super) struct Mem {
    pub(super) bounce: [u8; BOUNCE_LEN],
    pub(super) scratch_pages: [Page; MAX_SCRATCHPADS],
    pub(super) event: [Page; EVENT_TRBS * 16 / 4096],
    pub(super) rings: [RingMem; NUM_RINGS],
    pub(super) cmd: RingMem,
    pub(super) dev_ctx: [Ctx; MAX_SLOTS],
    pub(super) input: Ctx,
    pub(super) dcbaa: Aligned64<[u64; MAX_SLOTS + 1]>,
    pub(super) scratch_array: Aligned64<[u64; MAX_SCRATCHPADS]>,
    pub(super) erst: Aligned64<[u64; 2]>,
}

#[unsafe(link_section = ".dma")]
pub(super) static mut MEM: core::mem::MaybeUninit<Mem> = core::mem::MaybeUninit::uninit();
pub(super) static MEM_TAKEN: AtomicBool = AtomicBool::new(false);

pub(super) fn dma_addr<T>(p: *const T) -> u64 {
    // Identity map (rt) and identity inbound window: PCI = physical. The
    // `.dma` section is in the first GiB; checked once in `Xhci::new`.
    p as usize as u64
}
