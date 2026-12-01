use super::channel::legacy_vc_irq;
use super::pending_interrupts;
use super::regs::{CS, CS_INT, CS_KEEP, channel_regs};
use crate::asynch::WakerSlot;
use crate::interrupt::{self, IrqId};
use core::sync::atomic::{AtomicU16, Ordering};

/// Channels the handler owns (bit n = channel n).
static OWNED: AtomicU16 = AtomicU16::new(0);
pub(super) static WAKERS: [WakerSlot; 15] = [const { WakerSlot::new() }; 15];

/// Whether `channel` is covered by the interrupt handler.
pub fn owns(channel: u8) -> bool {
    OWNED.load(Ordering::Acquire) & (1 << channel) != 0
}

/// GIC id of the interrupt line of `channel` (0-14).
pub const fn irq_of(channel: u8) -> IrqId {
    let vc = if channel >= 11 {
        14 + channel
    } else {
        legacy_vc_irq(channel)
    };
    IrqId::videocore(vc)
}

/// Installs [`on_interrupt`] for the lines of the channels in `mask`
/// (bit n = channel n, 0-14) and makes their `wait_async` interrupt
/// driven. Adds to the channels enabled before.
pub fn enable(mask: u16) {
    let mask = mask & 0x7FFF;
    OWNED.fetch_or(mask, Ordering::AcqRel);
    for ch in 0..15u8 {
        if mask & (1 << ch) != 0 {
            let irq = irq_of(ch);
            interrupt::register(irq, on_interrupt);
            interrupt::enable(irq);
        }
    }
}

/// Back to polled waits for the channels in `mask`; disables a line
/// once no owned channel uses it, and wakes their futures.
pub fn disable(mask: u16) {
    let left = OWNED.fetch_and(!mask, Ordering::AcqRel) & !mask;
    for ch in 0..15u8 {
        if mask & (1 << ch) == 0 {
            continue;
        }
        let irq = irq_of(ch);
        let shared = (0..15u8).any(|o| left & (1 << o) != 0 && irq_of(o) == irq);
        if !shared {
            interrupt::disable(irq);
            interrupt::unregister(irq);
        }
        WAKERS[ch as usize].wake();
    }
}

/// Acknowledges CS.INT of every owned channel that has it set (read
/// from INT_STATUS) and wakes its future. One handler for all lines.
pub fn on_interrupt() {
    let pending = pending_interrupts() & OWNED.load(Ordering::Acquire);
    for ch in 0..15u8 {
        if pending & (1 << ch) == 0 {
            continue;
        }
        let r = channel_regs(ch);
        critical_section::with(|_| {
            let cs = r.read(CS);
            r.write(CS, (cs & CS_KEEP) | CS_INT);
        });
        WAKERS[ch as usize].wake();
    }
}
