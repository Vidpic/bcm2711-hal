//! Producer (command/transfer) and consumer (event) rings.

use super::mem::dma_addr;
use super::trb::{TRB_CHAIN, TRB_CYCLE, TRB_TC, Trb, trb_type, with_type};
use crate::arch;

// ---------------------------------------------------------------------------
// Rings

/// Producer side of a command or transfer ring (one segment closed by a
/// link TRB back to its start).
#[derive(Debug)]
pub(super) struct Ring {
    pub(super) base: *mut Trb,
    pub(super) len: usize,
    pub(super) idx: usize,
    pub(super) cycle: bool,
}

impl Ring {
    pub(super) const fn empty() -> Self {
        Self {
            base: core::ptr::null_mut(),
            len: 0,
            idx: 0,
            cycle: true,
        }
    }

    /// Zeroes the segment at `base` (`len` TRBs) and closes it with a link
    /// TRB (toggle cycle).
    ///
    /// # Safety
    /// `base` must be valid for `len` TRBs and owned by this ring.
    pub(super) unsafe fn init(&mut self, base: *mut Trb, len: usize) {
        self.base = base;
        self.len = len;
        self.idx = 0;
        self.cycle = true;
        for i in 0..len {
            unsafe { base.add(i).write_volatile(Trb::default()) };
        }
        let link = Trb {
            param: dma_addr(base),
            status: 0,
            control: with_type(trb_type::LINK) | TRB_TC,
        };
        unsafe { base.add(len - 1).write_volatile(link) };
    }

    /// Address of the next TRB to be written, with the producer cycle
    /// state in bit 0 (for the dequeue pointer of an endpoint context or
    /// Set TR Dequeue Pointer).
    pub(super) fn enqueue_pointer(&self) -> u64 {
        dma_addr(unsafe { self.base.add(self.idx) }) | self.cycle as u64
    }

    /// Hands the link TRB to the controller and wraps.
    fn wrap(&mut self, chain: bool) {
        let link = unsafe { self.base.add(self.len - 1) };
        let mut c = with_type(trb_type::LINK) | TRB_TC;
        if chain {
            c |= TRB_CHAIN;
        }
        if self.cycle {
            c |= TRB_CYCLE;
        }
        arch::dmb();
        unsafe { core::ptr::addr_of_mut!((*link).control).write_volatile(c) };
        self.cycle = !self.cycle;
        self.idx = 0;
    }

    /// Makes room for a TD of `n` TRBs before the link TRB, filling the
    /// rest of the segment with no-ops if needed (`noop` = the no-op TRB
    /// type of this ring).
    pub(super) fn reserve(&mut self, n: usize, noop: u32) {
        if self.idx + n < self.len {
            return;
        }
        // `push` wraps after the last one, so count instead of watching idx.
        for _ in self.idx..self.len - 1 {
            self.push(Trb {
                param: 0,
                status: 0,
                control: with_type(noop),
            });
        }
    }

    /// Writes `trb` with the producer cycle bit (control word last) and
    /// returns its address.
    pub(super) fn push(&mut self, trb: Trb) -> u64 {
        let p = unsafe { self.base.add(self.idx) };
        unsafe {
            core::ptr::addr_of_mut!((*p).param).write_volatile(trb.param);
            core::ptr::addr_of_mut!((*p).status).write_volatile(trb.status);
        }
        arch::dmb();
        let mut c = trb.control & !TRB_CYCLE;
        if self.cycle {
            c |= TRB_CYCLE;
        }
        unsafe { core::ptr::addr_of_mut!((*p).control).write_volatile(c) };
        let addr = dma_addr(p);
        self.idx += 1;
        if self.idx == self.len - 1 {
            self.wrap(trb.control & TRB_CHAIN != 0);
        }
        addr
    }
}

/// Consumer side of the event ring.
#[derive(Debug)]
pub(super) struct EventRing {
    pub(super) base: *mut Trb,
    pub(super) len: usize,
    pub(super) idx: usize,
    pub(super) cycle: bool,
}

impl EventRing {
    pub(super) fn peek(&self) -> Option<Trb> {
        let t = unsafe { self.base.add(self.idx).read_volatile() };
        (((t.control & TRB_CYCLE) != 0) == self.cycle).then_some(t)
    }

    pub(super) fn advance(&mut self) {
        self.idx += 1;
        if self.idx == self.len {
            self.idx = 0;
            self.cycle = !self.cycle;
        }
    }

    pub(super) fn dequeue_pointer(&self) -> u64 {
        dma_addr(unsafe { self.base.add(self.idx) })
    }
}
