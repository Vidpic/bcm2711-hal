use crate::interrupt::{self, Interrupt};
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// PCI address MSI writes go to.
pub const TARGET_ADDRESS: u64 = 0xF_FFFF_FFFC;
/// Message data of vector 0; vector n sends this + n.
pub const DATA_BASE: u16 = 0x6540;
/// Highest number of vectors (32).
pub const MAX_VECTORS: usize = 32;

static HANDLERS: [AtomicUsize; MAX_VECTORS] = [const { AtomicUsize::new(0) }; MAX_VECTORS];
static BLOCK: AtomicUsize = AtomicUsize::new(0);
static LEGACY: AtomicBool = AtomicBool::new(false);

/// Message data that delivers `vector`.
pub const fn message_data(vector: u8) -> u16 {
    DATA_BASE | (vector as u16 & 0x1F)
}

pub(super) fn set_block(addr: usize, legacy: bool) {
    LEGACY.store(legacy, Ordering::Relaxed);
    BLOCK.store(addr, Ordering::Release);
}

/// Installs `handler` for `vector` (0-31), replacing any previous one.
pub fn register(vector: u8, handler: fn()) {
    if let Some(h) = HANDLERS.get(vector as usize) {
        h.store(handler as usize, Ordering::Release);
    }
}

/// Removes the handler of `vector`; its MSIs are then only cleared.
pub fn unregister(vector: u8) {
    if let Some(h) = HANDLERS.get(vector as usize) {
        h.store(0, Ordering::Release);
    }
}

/// Installs [`on_interrupt`] for GIC SPI 180 and enables it. Call
/// `interrupt::init()` and [`Pcie::enable_msi`](super::Pcie::enable_msi)
/// first.
pub fn enable() {
    interrupt::register(Interrupt::PcieMsi, on_interrupt);
    interrupt::enable(Interrupt::PcieMsi);
}

/// Disables GIC SPI 180 and removes the dispatcher.
pub fn disable() {
    interrupt::disable(Interrupt::PcieMsi);
    interrupt::unregister(Interrupt::PcieMsi);
}

/// Bitmask of latched, unmasked vectors (bit n = vector n).
pub fn pending() -> u32 {
    let base = BLOCK.load(Ordering::Acquire);
    if base == 0 {
        return 0;
    }
    // SAFETY: INTR2 status register of the controller, set by
    // `enable_msi`.
    let st = unsafe { core::ptr::read_volatile((base + super::regs::INTR2_STATUS) as *const u32) };
    if LEGACY.load(Ordering::Relaxed) {
        st >> 24
    } else {
        st
    }
}

/// Clears latched `vectors` (bit n = vector n).
pub fn clear(vectors: u32) {
    let base = BLOCK.load(Ordering::Acquire);
    if base == 0 {
        return;
    }
    let bits = if LEGACY.load(Ordering::Relaxed) {
        vectors << 24
    } else {
        vectors
    };
    // SAFETY: write-1-to-clear register of the controller.
    unsafe { core::ptr::write_volatile((base + super::regs::INTR2_CLR) as *mut u32, bits) };
}

/// Dispatcher for GIC SPI 180: clears every latched vector, then runs
/// its handler.
pub fn on_interrupt() {
    let pending = pending();
    clear(pending);
    for (v, h) in HANDLERS.iter().enumerate() {
        if pending & (1 << v) == 0 {
            continue;
        }
        let f = h.load(Ordering::Acquire);
        if f != 0 {
            // SAFETY: stored by `register` from a `fn()`.
            let f: fn() = unsafe { core::mem::transmute::<usize, fn()>(f) };
            f();
        }
    }
}
