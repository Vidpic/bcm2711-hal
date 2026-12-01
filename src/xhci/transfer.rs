//! Control, bulk and interrupt transfers and endpoint recovery.

use super::BOUNCE_LEN;
use super::controller::{CONTROL_TIMEOUT, NO_RING, Pending, Xhci};
use super::device::Device;
use super::error::{Error, transfer_error};
use super::mem::dma_addr;
use super::trb::{Trb, cc, dci, trb_type};
use crate::arch_timer::{self, Duration, Instant};
use crate::usb_host::{EndpointDescriptor, SetupPacket};

impl Xhci {
    // --- Transfers ----------------------------------------------------------

    fn ring_of(&self, slot: u8, dci: u8) -> Result<usize, Error> {
        let s = self.slots.get(slot as usize).ok_or(Error::NoDevice)?;
        if !s.in_use {
            return Err(Error::NoDevice);
        }
        match s.rings[dci as usize] {
            NO_RING => Err(Error::NoEndpoint),
            r => Ok(r as usize),
        }
    }

    /// Queues `trbs` as one TD on (slot, dci), rings the doorbell and waits.
    /// `data_index` is the TRB whose length is the data length. Returns the
    /// bytes transferred.
    fn run_td(
        &mut self,
        slot: u8,
        dci: u8,
        trbs: &[Trb],
        data_index: Option<usize>,
        len: u32,
        timeout: Duration,
    ) -> Result<u32, Error> {
        self.check_health()?;
        let ring = self.ring_of(slot, dci)?;
        self.rings[ring].reserve(trbs.len(), trb_type::NOOP);
        let mut first = 0;
        let mut last = 0;
        let mut data_trb = u64::MAX;
        for (i, t) in trbs.iter().enumerate() {
            let a = self.rings[ring].push(*t);
            if i == 0 {
                first = a;
            }
            if Some(i) == data_index {
                data_trb = a;
            }
            last = a;
        }
        self.pending = Some(Pending {
            slot,
            dci,
            first,
            last,
            data_trb,
            len,
            actual: None,
            done: None,
        });
        self.ring_doorbell(slot, dci);
        let start: Instant = arch_timer::now();
        loop {
            self.poll();
            let p = self.pending.unwrap();
            if let Some(code) = p.done {
                self.pending = None;
                return match code {
                    cc::SUCCESS | cc::SHORT_PACKET => Ok(p.actual.unwrap_or(len)),
                    code => {
                        self.recover_endpoint(slot, dci, code);
                        Err(transfer_error(code))
                    }
                };
            }
            if arch_timer::now() - start > timeout {
                self.pending = None;
                self.abandon_td(slot, dci);
                return Err(Error::Timeout);
            }
        }
    }

    /// Moves the endpoint's dequeue pointer to the ring's enqueue pointer
    /// (skipping everything queued); the endpoint must be stopped or
    /// halted.
    fn skip_queued(&mut self, slot: u8, dci: u8) {
        if let Ok(r) = self.ring_of(slot, dci) {
            let deq = self.rings[r].enqueue_pointer();
            let _ = self.command(Trb::endpoint_command(
                trb_type::SET_TR_DEQUEUE,
                slot,
                dci,
                deq,
            ));
        }
    }

    fn abandon_td(&mut self, slot: u8, dci: u8) {
        // Context state error = already stopped/halted: fine either way.
        let _ = self.command(Trb::endpoint_command(trb_type::STOP_ENDPOINT, slot, dci, 0));
        self.skip_queued(slot, dci);
    }

    fn recover_endpoint(&mut self, slot: u8, dci: u8, code: u8) {
        if matches!(
            code,
            cc::STALL | cc::BABBLE | cc::TRANSACTION | cc::TRB | cc::DATA_BUFFER
        ) {
            let _ = self.command(Trb::endpoint_command(
                trb_type::RESET_ENDPOINT,
                slot,
                dci,
                0,
            ));
            self.skip_queued(slot, dci);
        }
    }

    /// A control transfer on EP0; data (≤ [`BOUNCE_LEN`]) in or out
    /// through the bounce buffer.
    pub(super) fn control(
        &mut self,
        slot: u8,
        setup: SetupPacket,
        out: Option<&[u8]>,
        inp: Option<&mut [u8]>,
        timeout: Duration,
    ) -> Result<usize, Error> {
        let len = setup.length as usize;
        if len > BOUNCE_LEN {
            return Err(Error::BufferTooSmall);
        }
        let bounce = self.bounce();
        if let Some(d) = out {
            if d.len() < len {
                return Err(Error::BufferTooSmall);
            }
            unsafe { core::ptr::copy_nonoverlapping(d.as_ptr(), bounce, len) };
        }
        let is_in = setup.is_in();
        let mut trbs = [Trb::setup(setup); 3];
        let n = if len > 0 {
            trbs[1] = Trb::data(dma_addr(bounce), len as u32, is_in);
            trbs[2] = Trb::status(is_in, true);
            3
        } else {
            trbs[1] = Trb::status(is_in, false);
            2
        };
        let data_index = (len > 0).then_some(1);
        let got = self.run_td(slot, 1, &trbs[..n], data_index, len as u32, timeout)? as usize;
        if let Some(buf) = inp {
            let n = got.min(buf.len());
            unsafe { core::ptr::copy_nonoverlapping(bounce, buf.as_mut_ptr(), n) };
            return Ok(n);
        }
        Ok(got)
    }

    /// Control transfer with an IN data stage (`setup.length` bytes at
    /// most, into `buf`). Returns the bytes received.
    pub fn control_in(
        &mut self,
        dev: &Device,
        setup: SetupPacket,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        if (setup.length as usize) > buf.len() {
            return Err(Error::BufferTooSmall);
        }
        self.control(dev.slot, setup, None, Some(buf), timeout)
    }

    /// Control transfer with an OUT data stage (`setup.length` bytes from
    /// `data`) or none.
    pub fn control_out(
        &mut self,
        dev: &Device,
        setup: SetupPacket,
        data: &[u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        self.control(dev.slot, setup, Some(data), None, timeout)
    }

    /// Bulk or interrupt transfer on `endpoint_address`, in pieces of at
    /// most [`BOUNCE_LEN`]. IN stops at the first short piece.
    fn stream(
        &mut self,
        slot: u8,
        endpoint_address: u8,
        out: Option<&[u8]>,
        mut inp: Option<&mut [u8]>,
        timeout: Duration,
    ) -> Result<usize, Error> {
        let dci = dci(endpoint_address);
        let total = out
            .map(|d| d.len())
            .or(inp.as_ref().map(|b| b.len()))
            .unwrap_or(0);
        let bounce = self.bounce();
        let mut done = 0;
        loop {
            let n = (total - done).min(BOUNCE_LEN);
            if let Some(d) = out {
                unsafe { core::ptr::copy_nonoverlapping(d[done..].as_ptr(), bounce, n) };
            }
            let trb = Trb::normal(dma_addr(bounce), n as u32);
            let got = self.run_td(slot, dci, &[trb], Some(0), n as u32, timeout)? as usize;
            if let Some(b) = inp.as_deref_mut() {
                unsafe { core::ptr::copy_nonoverlapping(bounce, b[done..].as_mut_ptr(), got) };
            }
            done += got;
            if got < n || done >= total {
                return Ok(done);
            }
        }
    }

    /// Bulk IN on `ep` into `buf`; returns the bytes received.
    pub fn bulk_in(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        self.stream(dev.slot, ep.address, None, Some(buf), timeout)
    }

    /// Bulk OUT of `data` on `ep`.
    pub fn bulk_out(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        data: &[u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        self.stream(dev.slot, ep.address, Some(data), None, timeout)
    }

    /// One interrupt IN transfer of up to `buf.len()` bytes (at most
    /// [`BOUNCE_LEN`]); `Timeout` when the device has nothing to send
    /// within `timeout` (the request is then withdrawn).
    pub fn interrupt_in(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        let n = buf.len().min(BOUNCE_LEN);
        self.stream(dev.slot, ep.address, None, Some(&mut buf[..n]), timeout)
    }

    /// Interrupt OUT of `data` on `ep`.
    pub fn interrupt_out(
        &mut self,
        dev: &Device,
        ep: &EndpointDescriptor,
        data: &[u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        self.stream(dev.slot, ep.address, Some(data), None, timeout)
    }

    /// CLEAR_FEATURE(ENDPOINT_HALT) on the device for `endpoint_address`,
    /// after a [`Error::Stall`] on a bulk/interrupt endpoint (the host
    /// side was already reset).
    pub fn clear_halt(&mut self, dev: &Device, endpoint_address: u8) -> Result<(), Error> {
        let setup = SetupPacket {
            request_type: 0x02,
            request: 1,
            value: 0,
            index: endpoint_address as u16,
            length: 0,
        };
        self.control(dev.slot, setup, None, None, CONTROL_TIMEOUT)
            .map(|_| ())
    }
}
