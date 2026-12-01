//! ARM-local block (ARM_LOCAL at 0xFF80_0000): core mailboxes, the local
//! timer and the routing of per-core interrupt sources.
//!
//! # Mailboxes
//!
//! 16 mailboxes of 32 bits, four per core. Writing to a mailbox *sets* bits
//! (write-1-to-set), the owning core clears them (write-1-to-clear). A
//! non-zero mailbox `m` of core `c` raises GIC SPI `32 + 4c + m`
//! (`interrupt::Interrupt::core_mailbox(c, m)`). [`Mailboxes::enable_interrupt`]
//! additionally routes it to the core's legacy IRQ line (MAILBOX_CNTRLn),
//! which is only needed when the GIC is not used.
//!
//! # Local timer
//!
//! A 28-bit down-counter that reloads itself and raises
//! `interrupt::Interrupt::LocalTimer` (SPI 53) each time it crosses zero.
//! Per the datasheet it decrements on both edges of the 54 MHz crystal, so
//! it counts at [`LOCAL_TIMER_HZ`] (108 MHz).

use crate::pac::{ARM_LOCAL, Mmio, Peripheral};
use fugit::MicrosDurationU32;

const ARM_CONTROL: usize = 0x00;
const CORE_IRQ_CONTROL: usize = 0x0C;
const PMU_CONTROL_SET: usize = 0x10;
const PMU_CONTROL_CLR: usize = 0x14;
const PERI_IRQ_ROUTE0: usize = 0x24;
const AXI_QUIET_TIME: usize = 0x30;
const LOCAL_TIMER_CONTROL: usize = 0x34;
const LOCAL_TIMER_IRQ: usize = 0x38;
const TIMER_CNTRL0: usize = 0x40;
const MAILBOX_CNTRL0: usize = 0x50;
const IRQ_SOURCE0: usize = 0x60;
const FIQ_SOURCE0: usize = 0x70;
const MBOX_SET0: usize = 0x80;
const MBOX_CLR0: usize = 0xC0;

const TIMER_IRQ_FLAG: u32 = 1 << 31;
const TIMER_IRQ_EN: u32 = 1 << 29;
const TIMER_EN: u32 = 1 << 28;
const TIMER_MAX: u32 = 0x0FFF_FFFF;
const IRQ_CLEAR: u32 = 1 << 31;
const RELOAD: u32 = 1 << 30;

/// Counting rate of the local timer (both edges of the 54 MHz crystal).
/// (BCM2711 datasheet, table 111: decremented on each edge of the 54 MHz
/// crystal.)
pub const LOCAL_TIMER_HZ: u32 = 108_000_000;

fn regs() -> Mmio {
    ARM_LOCAL::regs()
}

/// Offset of the register for mailbox `mailbox` of `core` in a SET/CLR bank.
const fn mbox_offset(base: usize, core: usize, mailbox: usize) -> usize {
    base + 4 * (4 * (core & 3) + (mailbox & 3))
}

/// Where a per-core source is signalled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Route {
    /// IRQ of the given core (0-3).
    Irq(u8),
    /// FIQ of the given core (0-3).
    Fiq(u8),
}

impl Route {
    const fn bits(self) -> u32 {
        match self {
            Route::Irq(c) => (c & 3) as u32,
            Route::Fiq(c) => 4 + (c & 3) as u32,
        }
    }
}

/// Pending sources of a core (IRQ_SOURCEn / FIQ_SOURCEn).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sources(pub u32);

impl Sources {
    /// Secure physical timer.
    pub const fn secure_physical_timer(self) -> bool {
        self.0 & (1 << 0) != 0
    }
    /// Non-secure physical timer.
    pub const fn physical_timer(self) -> bool {
        self.0 & (1 << 1) != 0
    }
    /// Hypervisor timer.
    pub const fn hypervisor_timer(self) -> bool {
        self.0 & (1 << 2) != 0
    }
    /// Virtual timer.
    pub const fn virtual_timer(self) -> bool {
        self.0 & (1 << 3) != 0
    }
    /// Mailbox `m` (0-3) of this core.
    pub const fn mailbox(self, m: u8) -> bool {
        m < 4 && self.0 & (1 << (4 + m)) != 0
    }
    /// VideoCore interrupt (legacy controller).
    pub const fn videocore(self) -> bool {
        self.0 & (1 << 8) != 0
    }
    /// PMU.
    pub const fn pmu(self) -> bool {
        self.0 & (1 << 9) != 0
    }
    /// AXI quiet timer.
    pub const fn axi_quiet(self) -> bool {
        self.0 & (1 << 10) != 0
    }
    /// Local timer.
    pub const fn local_timer(self) -> bool {
        self.0 & (1 << 11) != 0
    }
    /// AXI error.
    pub const fn axi_error(self) -> bool {
        self.0 & (1 << 30) != 0
    }
}

/// Pending IRQ sources of `core` (legacy routing view).
pub fn irq_sources(core: usize) -> Sources {
    Sources(regs().read(IRQ_SOURCE0 + 4 * (core & 3)))
}

/// Pending FIQ sources of `core`.
pub fn fiq_sources(core: usize) -> Sources {
    Sources(regs().read(FIQ_SOURCE0 + 4 * (core & 3)))
}

/// Handle on the ARM-local block. Splits into [`Mailboxes`] and
/// [`LocalTimer`].
#[derive(Debug)]
pub struct ArmLocal {
    _p: ARM_LOCAL,
}

impl ArmLocal {
    /// Takes the block.
    pub fn new(p: ARM_LOCAL) -> Self {
        Self { _p: p }
    }

    /// Splits into the mailboxes and the local timer.
    pub fn split(self) -> (Mailboxes, LocalTimer) {
        (Mailboxes { _private: () }, LocalTimer { _private: () })
    }

    /// Routes the AXI error interrupt of the L2 cache (ARM_CONTROL /
    /// CORE_IRQ_CONTROL), or masks it with `None`.
    pub fn set_axi_error_route(&mut self, route: Option<Route>) {
        match route {
            Some(r) => {
                regs().write(CORE_IRQ_CONTROL, r.bits() << 4);
                regs().clear_bits(ARM_CONTROL, 1 << 6);
            }
            None => regs().set_bits(ARM_CONTROL, 1 << 6),
        }
    }

    /// Routes the PMU interrupt of `core` to its IRQ (`fiq = false`) or FIQ.
    pub fn set_pmu_route(&mut self, core: usize, fiq: bool) {
        let bit = 1 << (core & 3);
        if fiq {
            regs().write(PMU_CONTROL_SET, bit << 4);
            regs().write(PMU_CONTROL_CLR, bit);
        } else {
            regs().write(PMU_CONTROL_SET, bit);
            regs().write(PMU_CONTROL_CLR, bit << 4);
        }
    }

    /// Routes the generic timer interrupts of `core` to its legacy IRQ/FIQ
    /// lines (TIMER_CNTRLn bits: 0 secure physical, 1 non-secure physical,
    /// 2 hypervisor, 3 virtual; +4 for FIQ). Not needed with the GIC, which
    /// gets them as PPIs.
    pub fn set_core_timer_routing(&mut self, core: usize, bits: u8) {
        regs().write(TIMER_CNTRL0 + 4 * (core & 3), bits as u32);
    }

    /// Arms the AXI quiet timer: core 0 gets an IRQ after no AXI request
    /// was outstanding for `time` × 16 APB cycles (20 bits). `None` stops it.
    pub fn set_axi_quiet(&mut self, time: Option<u32>) {
        let v = match time {
            Some(t) => (1 << 20) | (t & 0xF_FFFF),
            None => 0,
        };
        regs().write(AXI_QUIET_TIME, v);
    }
}

/// The 16 ARM-local mailboxes. `Copy`: they are meant to be used from all
/// cores at once (set and clear are single writes).
#[derive(Clone, Copy, Debug)]
pub struct Mailboxes {
    _private: (),
}

impl Mailboxes {
    /// Creates a handle without the [`ArmLocal`] token.
    ///
    /// # Safety
    /// Harmless for the mailboxes themselves, but other code may rely on
    /// owning them.
    pub const unsafe fn steal() -> Self {
        Self { _private: () }
    }

    /// Sets the bits `value` in mailbox `mailbox` (0-3) of `core` (0-3).
    pub fn send(&self, core: usize, mailbox: usize, value: u32) {
        crate::arch::dsb();
        regs().write(mbox_offset(MBOX_SET0, core, mailbox), value);
    }

    /// Current value of mailbox `mailbox` of `core`.
    pub fn read(&self, core: usize, mailbox: usize) -> u32 {
        regs().read(mbox_offset(MBOX_CLR0, core, mailbox))
    }

    /// Clears the bits `value` of mailbox `mailbox` of `core`.
    pub fn clear(&self, core: usize, mailbox: usize, value: u32) {
        regs().write(mbox_offset(MBOX_CLR0, core, mailbox), value);
    }

    /// Reads and clears mailbox `mailbox` of the calling core. Returns
    /// `None` if it was empty.
    pub fn take(&self, mailbox: usize) -> Option<u32> {
        let core = crate::arch::core_id();
        let v = self.read(core, mailbox);
        if v == 0 {
            None
        } else {
            self.clear(core, mailbox, v);
            Some(v)
        }
    }

    /// Routes mailbox `mailbox` of `core` to the core's legacy IRQ or FIQ
    /// (`None` disables). With the GIC, enable
    /// `Interrupt::core_mailbox(core, mailbox)` there as well.
    pub fn enable_interrupt(&self, core: usize, mailbox: usize, route: Option<bool>) {
        let off = MAILBOX_CNTRL0 + 4 * (core & 3);
        let irq = 1 << (mailbox & 3);
        let fiq = irq << 4;
        let v = match route {
            None => 0,
            Some(false) => irq,
            Some(true) => fiq,
        };
        critical_section::with(|_| regs().modify(off, irq | fiq, v));
    }
}

/// The ARM-local timer.
#[derive(Debug)]
pub struct LocalTimer {
    _private: (),
}

impl LocalTimer {
    /// Starts the timer with a period of `ticks` (1..2^28) at
    /// [`LOCAL_TIMER_HZ`], with or without interrupt.
    pub fn start_ticks(&mut self, ticks: u32, interrupt: bool) {
        let t = ticks.clamp(1, TIMER_MAX);
        let irq = if interrupt { TIMER_IRQ_EN } else { 0 };
        regs().write(LOCAL_TIMER_CONTROL, t | TIMER_EN | irq);
        regs().write(LOCAL_TIMER_IRQ, IRQ_CLEAR | RELOAD);
    }

    /// Starts the timer with a period of `period` (at most ~2.48 s).
    pub fn start(&mut self, period: MicrosDurationU32, interrupt: bool) {
        let ticks = period.ticks() as u64 * (LOCAL_TIMER_HZ / 1_000_000) as u64;
        self.start_ticks(ticks.min(TIMER_MAX as u64) as u32, interrupt);
    }

    /// Stops the timer.
    pub fn stop(&mut self) {
        regs().write(LOCAL_TIMER_CONTROL, 0);
        regs().write(LOCAL_TIMER_IRQ, IRQ_CLEAR);
    }

    /// Whether the timer crossed zero since the last [`Self::clear_interrupt`].
    pub fn is_pending(&self) -> bool {
        regs().read(LOCAL_TIMER_CONTROL) & TIMER_IRQ_FLAG != 0
    }

    /// Clears the interrupt flag.
    pub fn clear_interrupt(&mut self) {
        regs().write(LOCAL_TIMER_IRQ, IRQ_CLEAR);
    }

    /// Restarts the current period from the full reload value.
    pub fn reload(&mut self) {
        regs().write(LOCAL_TIMER_IRQ, RELOAD);
    }

    /// `Ok` once a period has elapsed (and clears the flag).
    pub fn wait(&mut self) -> nb::Result<(), core::convert::Infallible> {
        if self.is_pending() {
            self.clear_interrupt();
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }

    /// Routes the timer's legacy interrupt (PERI_IRQ_ROUTE0). With the GIC
    /// it is SPI 53 in any case. WRITE_MASKS (bits 31:24) must be written
    /// as 0x01 or the routing change is ignored (BCM2711 datasheet,
    /// table 109).
    pub fn set_route(&mut self, route: Route) {
        regs().write(PERI_IRQ_ROUTE0, (1 << 24) | route.bits());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mailbox_offsets() {
        assert_eq!(mbox_offset(MBOX_SET0, 0, 0), 0x80);
        assert_eq!(mbox_offset(MBOX_SET0, 3, 3), 0xBC);
        assert_eq!(mbox_offset(MBOX_CLR0, 1, 2), 0xD8);
    }

    #[test]
    fn routes() {
        assert_eq!(Route::Irq(2).bits(), 2);
        assert_eq!(Route::Fiq(1).bits(), 5);
    }

    #[test]
    fn sources() {
        let s = Sources(1 << 5 | 1 << 11);
        assert!(s.mailbox(1) && !s.mailbox(0) && s.local_timer());
    }
}
