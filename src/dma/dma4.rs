//! DMA4 channels: raw starts, polling and the safe transfers.

#[cfg(doc)]
use super::Channel;
use super::channel::{check_peripheral_len, enable_engine, prepare};
use super::regs::*;
use super::{
    Dma4Channel, Dma4ControlBlock, DmaChannel, Error, PeripheralPort, ReadBuffer, StartResult,
    Transfer, WriteBuffer, dma4_address,
};
use crate::cache;

static mut DMA4_CB: [Dma4ControlBlock; 4] = [Dma4ControlBlock {
    ti: 0,
    src: 0,
    srci: 0,
    dest: 0,
    desti: 0,
    len: 0,
    next_cb: 0,
    reserved: 0,
}; 4];

impl<const N: u8> Dma4Channel<N> {
    /// Remaining bytes of the current control block (LEN).
    pub fn remaining(&self) -> u32 {
        self.regs().read(D4_LEN)
    }

    /// Starts the chain beginning at `cb`.
    ///
    /// # Safety
    /// As [`Channel::start_raw`].
    pub unsafe fn start_raw(&mut self, cb: &Dma4ControlBlock) -> Result<(), Error> {
        let addr = cb.address()?;
        if addr & 0x1F != 0 {
            return Err(Error::Misaligned);
        }
        enable_engine(N);
        let r = self.regs();
        if r.read(D4_CS) & CS_ACTIVE != 0 {
            self.abort();
        }
        let _ = r.read(D4_DEBUG); // clear latched errors
        r.write(D4_CS, CS_END | CS_INT);
        r.write(D4_CB, (addr >> 5) as u32);
        crate::arch::dsb();
        r.write(
            D4_CS,
            CS_ACTIVE | D4_CS_QOS | CS_WAIT_FOR_OUTSTANDING_WRITES,
        );
        Ok(())
    }

    /// Whether the channel has finished: `Ok(true)` when done, `Ok(false)`
    /// while running, `Err` on a bus error.
    pub fn poll(&mut self) -> Result<bool, Error> {
        if let Some(e) = self.take_errors() {
            self.abort();
            return Err(Error::Bus(e));
        }
        Ok(self.regs().read(D4_CS) & CS_ACTIVE == 0)
    }

    fn start_cb(&mut self, cb: Dma4ControlBlock) -> Result<(), Error> {
        // SAFETY: the slot belongs to this (singleton) channel.
        let slot = unsafe {
            &mut *(&raw mut DMA4_CB)
                .cast::<Dma4ControlBlock>()
                .add(N as usize - 11)
        };
        *slot = cb.with_interrupt();
        cache::clean_obj(slot);
        // SAFETY: as in `Channel::start_cb`.
        unsafe { self.start_raw(slot) }
    }

    /// Copies `src` into `dst` (the shorter length, in bytes; a multiple of
    /// 4, with 4-byte aligned buffers). Reaches all of RAM.
    pub fn memcpy<S, D>(self, src: S, mut dst: D) -> StartResult<Self, S, D>
    where
        S: ReadBuffer,
        D: WriteBuffer,
    {
        let (sp, sl) = src.read_buffer();
        let (dp, dl) = dst.write_buffer();
        let len = (sl * size_of::<S::Word>()).min(dl * size_of::<D::Word>());
        let mut ch = self;
        let r = (|| {
            if len == 0 {
                return Err(Error::Empty);
            }
            if (sp as usize | dp as usize | len) & 3 != 0 {
                return Err(Error::Misaligned);
            }
            if len > MAX_LEN_DMA4 {
                return Err(Error::TooLong);
            }
            let cb = Dma4ControlBlock::memcpy(d4(sp as usize)?, d4(dp as usize)?, len as u32);
            prepare(sp as *const u8, len, dp as *mut u8, len);
            ch.start_cb(cb)
        })();
        match r {
            Ok(()) => Ok(Transfer::new(ch, src, dst, Some((dp as *mut u8, len)))),
            Err(e) => Err((e, (ch, src, dst))),
        }
    }

    /// Writes `src` to a peripheral FIFO, 32 bits at a time, paced by the
    /// port's DREQ.
    pub fn to_peripheral<S>(
        self,
        src: S,
        port: PeripheralPort,
    ) -> StartResult<Self, S, PeripheralPort>
    where
        S: ReadBuffer,
    {
        let (sp, sl) = src.read_buffer();
        let len = sl * size_of::<S::Word>();
        let mut ch = self;
        let r = (|| {
            check_peripheral_len(sp as usize, len)?;
            if len > MAX_LEN_DMA4 {
                return Err(Error::TooLong);
            }
            let cb = Dma4ControlBlock::to_peripheral(
                d4(sp as usize)?,
                d4(port.address)?,
                len as u32,
                port.dreq,
            );
            prepare(sp as *const u8, len, core::ptr::null_mut(), 0);
            ch.start_cb(cb)
        })();
        match r {
            Ok(()) => Ok(Transfer::new(ch, src, port, None)),
            Err(e) => Err((e, (ch, src, port))),
        }
    }

    /// Reads a peripheral FIFO into `dst`, 32 bits at a time, paced by the
    /// port's DREQ.
    pub fn from_peripheral<D>(
        self,
        port: PeripheralPort,
        mut dst: D,
    ) -> StartResult<Self, PeripheralPort, D>
    where
        D: WriteBuffer,
    {
        let (dp, dl) = dst.write_buffer();
        let len = dl * size_of::<D::Word>();
        let mut ch = self;
        let r = (|| {
            check_peripheral_len(dp as usize, len)?;
            if len > MAX_LEN_DMA4 {
                return Err(Error::TooLong);
            }
            let cb = Dma4ControlBlock::from_peripheral(
                d4(port.address)?,
                d4(dp as usize)?,
                len as u32,
                port.dreq,
            );
            prepare(core::ptr::null(), 0, dp as *mut u8, len);
            ch.start_cb(cb)
        })();
        match r {
            Ok(()) => Ok(Transfer::new(ch, port, dst, Some((dp as *mut u8, len)))),
            Err(e) => Err((e, (ch, port, dst))),
        }
    }
}

fn d4(phys: usize) -> Result<u64, Error> {
    dma4_address(phys as u64).ok_or(Error::AddressNotReachable)
}
