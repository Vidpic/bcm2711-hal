//! OUT endpoint buffers, FIFO RAM allocation and endpoint numbering.

use super::{ENDPOINT_COUNT, FIFO_DEPTH_WORDS, RX_FIFO_EXTRA_WORDS, TX_FIFO_MIN_WORDS, reg};
use crate::pac::Mmio;
use usb_device::{Result as UsbResult, UsbError};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum BufferState {
    Empty,
    DataOut,
    DataSetup,
}

/// Software buffer of an OUT endpoint: `poll` moves a packet here from the
/// shared RX FIFO, `read` hands it out.
pub(super) struct OutBuffer {
    pub(super) ptr: *mut u32,
    pub(super) words: usize,
    pub(super) size: u16,
    pub(super) state: BufferState,
}

// SAFETY: the buffer is a disjoint slice of the `'static` endpoint memory
// owned by the bus, only accessed through its critical-section mutex.
unsafe impl Send for OutBuffer {}

impl OutBuffer {
    pub(super) fn words_mut(&mut self) -> &mut [u32] {
        // SAFETY: see the `Send` impl; `FifoAllocator::alloc_rx` keeps the
        // slice inside the endpoint memory.
        unsafe { core::slice::from_raw_parts_mut(self.ptr, self.words) }
    }

    pub(super) fn read_packet(&mut self, buf: &mut [u8]) -> UsbResult<usize> {
        if self.state == BufferState::Empty {
            return Err(UsbError::WouldBlock);
        }
        let size = self.size as usize;
        if buf.len() < size {
            return Err(UsbError::BufferOverflow);
        }
        let words = self.words_mut();
        for (chunk, word) in buf[..size].chunks_mut(4).zip(words.iter()) {
            chunk.copy_from_slice(&word.to_ne_bytes()[..chunk.len()]);
        }
        self.state = BufferState::Empty;
        Ok(size)
    }

    /// Moves a `size`-byte packet out of the RX FIFO. A packet larger than
    /// the buffer is read and dropped, so the FIFO cannot jam.
    pub(super) fn fill_from_fifo(&mut self, r: Mmio, size: u16, setup: bool) {
        let words = (size as usize).div_ceil(4);
        if words > self.words {
            discard_fifo_words(r, words);
            return;
        }
        for w in &mut self.words_mut()[..words] {
            *w = r.read(reg::fifo(0));
        }
        self.size = size;
        self.state = if setup {
            BufferState::DataSetup
        } else {
            BufferState::DataOut
        };
    }
}

pub(super) fn discard_fifo_words(r: Mmio, words: usize) {
    for _ in 0..words {
        let _ = r.read(reg::fifo(0));
    }
}

/// Splits the endpoint memory into OUT buffers and sizes the FIFOs. Pure
/// bookkeeping, unit-tested on the host.
#[derive(Debug)]
pub(super) struct FifoAllocator {
    /// Words of endpoint memory handed out as OUT buffers.
    rx_words: usize,
    memory_words: usize,
    tx_words: [usize; ENDPOINT_COUNT],
}

impl FifoAllocator {
    pub(super) const fn new(memory_words: usize) -> Self {
        Self {
            rx_words: 0,
            memory_words,
            tx_words: [0; ENDPOINT_COUNT],
        }
    }

    /// Reserves an OUT buffer; returns its offset and size in words.
    pub(super) fn alloc_rx(&mut self, max_packet_size: u16) -> UsbResult<(usize, usize)> {
        let words = (max_packet_size as usize).div_ceil(4);
        let offset = self.rx_words;
        if offset + words > self.memory_words {
            return Err(UsbError::EndpointMemoryOverflow);
        }
        self.rx_words += words;
        Ok((offset, words))
    }

    /// Sizes the TX FIFO of IN endpoint `index`.
    pub(super) fn alloc_tx(&mut self, index: usize, max_packet_size: u16) -> UsbResult<()> {
        if self.tx_words[index] != 0 {
            return Err(UsbError::InvalidEndpoint);
        }
        let used = self.rx_fifo_words() + self.tx_words.iter().sum::<usize>();
        let words = (max_packet_size as usize)
            .div_ceil(4)
            .max(TX_FIFO_MIN_WORDS);
        if used + words > FIFO_DEPTH_WORDS {
            return Err(UsbError::EndpointMemoryOverflow);
        }
        self.tx_words[index] = words;
        Ok(())
    }

    /// RX FIFO size: all OUT buffers plus the reserve.
    fn rx_fifo_words(&self) -> usize {
        self.rx_words + RX_FIFO_EXTRA_WORDS
    }

    /// FIFO RAM layout: the RX FIFO size, then (start, size) in words of
    /// each TX FIFO, packed behind it.
    pub(super) fn layout(&self) -> (usize, [(usize, usize); ENDPOINT_COUNT]) {
        let rx = self.rx_fifo_words();
        let mut top = rx;
        let mut tx = [(0, 0); ENDPOINT_COUNT];
        for (slot, &words) in tx.iter_mut().zip(self.tx_words.iter()) {
            *slot = (top, words);
            top += words;
        }
        (rx, tx)
    }
}

/// Picks an endpoint number from `bitmap`: the requested one, or the
/// lowest free one above EP0.
pub(super) fn alloc_number(bitmap: &mut u8, number: Option<usize>) -> UsbResult<usize> {
    let n = match number {
        Some(n) if n >= ENDPOINT_COUNT || *bitmap & (1 << n) != 0 => {
            return Err(UsbError::InvalidEndpoint);
        }
        Some(n) => n,
        None => (1..ENDPOINT_COUNT)
            .find(|&n| *bitmap & (1 << n) == 0)
            .ok_or(UsbError::EndpointOverflow)?,
    };
    *bitmap |= 1 << n;
    Ok(n)
}
