//! Normal and Lite channels: raw starts, polling and the safe transfers.

use super::channel::{check_peripheral_len, enable_engine, prepare};
use super::regs::*;
use super::types::legacy_address;
use super::{
    Channel, ControlBlock, DmaChannel, Error, PeripheralPort, ReadBuffer, StartResult, Transfer,
    TransferInfo, WriteBuffer,
};
use crate::cache;

/// Control blocks used by the safe transfer functions, one per channel
/// (the channel handles are singletons, so each slot has one user).
static mut LEGACY_CB: [ControlBlock; 11] =
    [ControlBlock::new(TransferInfo::const_default(), 0, 0, 0); 11];

impl<const N: u8> Channel<N> {
    /// Whether this is a Lite channel (7-10): 16-bit length, no 2D, no
    /// ignore modes, half the bandwidth.
    pub const IS_LITE: bool = N >= 7;

    /// Whether the hardware reports this channel as Lite (DEBUG bit 28,
    /// `DMAC_DEBUG_LITE` in NetBSD's `bcm2835_dmac.h`, which detects Lite
    /// channels this way). Should agree with [`Self::IS_LITE`].
    pub fn hw_is_lite(&self) -> bool {
        self.regs().read(DEBUG) & (1 << 28) != 0
    }

    /// Remaining bytes of the current control block (TXFR_LEN).
    pub fn remaining(&self) -> u32 {
        self.regs().read(TXFR_LEN)
    }

    pub(super) fn check(&self, cb: &ControlBlock) -> Result<(), Error> {
        let two_d = cb.ti & (1 << 1) != 0;
        if Self::IS_LITE {
            if two_d || cb.ti & ((1 << 7) | (1 << 11)) != 0 {
                return Err(Error::NotSupported);
            }
            if cb.length as usize > MAX_LEN_LITE {
                return Err(Error::TooLong);
            }
        } else if !two_d && cb.length as usize > MAX_LEN {
            return Err(Error::TooLong);
        }
        Ok(())
    }

    /// Starts the chain beginning at `cb`.
    ///
    /// # Safety
    /// `cb`, every block chained from it, and the memory they address must
    /// stay valid and visible to the engine (cleaned from the cache or in
    /// `.dma`) until the channel stops; the buffers must not be accessed
    /// meanwhile. Lite limits are checked only for the first block.
    pub unsafe fn start_raw(&mut self, cb: &ControlBlock) -> Result<(), Error> {
        self.check(cb)?;
        let addr = cb.bus_address()?;
        enable_engine(N);
        let r = self.regs();
        if r.read(CS) & CS_ACTIVE != 0 {
            self.abort();
        }
        r.write(CS, CS_RESET);
        r.write(DEBUG, DEBUG_ERRORS);
        r.write(CS, CS_END | CS_INT);
        r.write(CONBLK_AD, addr);
        crate::arch::dsb();
        r.write(
            CS,
            CS_ACTIVE | CS_PRIORITIES | CS_WAIT_FOR_OUTSTANDING_WRITES,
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
        Ok(self.regs().read(CS) & CS_ACTIVE == 0)
    }

    fn start_cb(&mut self, cb: ControlBlock) -> Result<(), Error> {
        self.check(&cb)?;
        // SAFETY: the slot belongs to this (singleton) channel.
        let slot = unsafe { &mut *(&raw mut LEGACY_CB).cast::<ControlBlock>().add(N as usize) };
        // INTEN: latches CS.INT at the end, which `async_irq` waits for.
        // Without an enabled GIC line it has no other effect.
        *slot = cb.with_interrupt();
        cache::clean_obj(slot);
        // SAFETY: the slot is static and cleaned; the caller's buffers are
        // owned by the Transfer.
        unsafe { self.start_raw(slot) }
    }

    /// Copies `src` into `dst` (the shorter length of the two, in bytes).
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
            let cb = ControlBlock::memcpy(
                legacy_address(sp as usize)?,
                legacy_address(dp as usize)?,
                u32::try_from(len).map_err(|_| Error::TooLong)?,
            );
            prepare(sp as *const u8, len, dp as *mut u8, len);
            ch.start_cb(cb)
        })();
        match r {
            Ok(()) => Ok(Transfer::new(ch, src, dst, Some((dp as *mut u8, len)))),
            Err(e) => Err((e, (ch, src, dst))),
        }
    }

    /// Writes `src` to a peripheral FIFO, one 32-bit access at a time,
    /// paced by the port's DREQ (the peripheral's DMA requests must be
    /// enabled). The length must be a multiple of 4 bytes.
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
            let cb = ControlBlock::to_peripheral(
                legacy_address(sp as usize)?,
                legacy_address(port.address)?,
                u32::try_from(len).map_err(|_| Error::TooLong)?,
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

    /// Reads a peripheral FIFO into `dst`, one 32-bit access at a time,
    /// paced by the port's DREQ. The length must be a multiple of 4 bytes.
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
            let cb = ControlBlock::from_peripheral(
                legacy_address(port.address)?,
                legacy_address(dp as usize)?,
                u32::try_from(len).map_err(|_| Error::TooLong)?,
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

    /// Copies `rows` rows of `row_len` bytes from `src` to `dst`, where
    /// consecutive rows start `src_pitch` / `dst_pitch` bytes apart (normal
    /// channels only). Both buffers must hold `(rows - 1) * pitch +
    /// row_len` bytes.
    pub fn copy_2d<S, D>(
        self,
        src: S,
        dst: D,
        row_len: u16,
        rows: u16,
        src_pitch: u16,
        dst_pitch: u16,
    ) -> StartResult<Self, S, D>
    where
        S: ReadBuffer,
        D: WriteBuffer,
    {
        let mut ch = self;
        let mut dst = dst;
        let (sp, sl) = src.read_buffer();
        let (dp, dl) = dst.write_buffer();
        let r = (|| {
            if Self::IS_LITE {
                return Err(Error::NotSupported);
            }
            let (sneed, dneed) = two_d_extent(row_len, rows, src_pitch, dst_pitch)?;
            if sl * size_of::<S::Word>() < sneed || dl * size_of::<D::Word>() < dneed {
                return Err(Error::TooLong);
            }
            let sstride =
                i16::try_from(src_pitch as i32 - row_len as i32).map_err(|_| Error::TooLong)?;
            let dstride =
                i16::try_from(dst_pitch as i32 - row_len as i32).map_err(|_| Error::TooLong)?;
            let cb = ControlBlock::memcpy(
                legacy_address(sp as usize)?,
                legacy_address(dp as usize)?,
                0,
            )
            .with_2d(row_len, rows, sstride, dstride);
            // 2D rows: use 32-bit accesses unless everything is 16-aligned.
            let mut cb = cb;
            if (sp as usize
                | dp as usize
                | row_len as usize
                | src_pitch as usize
                | dst_pitch as usize)
                & 0xF
                != 0
            {
                cb.ti &= !((1 << 5) | (1 << 9));
            }
            prepare(sp as *const u8, sneed, dp as *mut u8, dneed);
            ch.start_cb(cb)?;
            Ok(dneed)
        })();
        match r {
            Ok(dneed) => Ok(Transfer::new(ch, src, dst, Some((dp as *mut u8, dneed)))),
            Err(e) => Err((e, (ch, src, dst))),
        }
    }
}

/// Bytes of source and destination a 2D transfer touches.
pub(super) fn two_d_extent(
    row_len: u16,
    rows: u16,
    src_pitch: u16,
    dst_pitch: u16,
) -> Result<(usize, usize), Error> {
    if row_len == 0 || rows == 0 {
        return Err(Error::Empty);
    }
    if rows > 0x4000 || src_pitch < row_len || dst_pitch < row_len {
        return Err(Error::NotSupported);
    }
    let extent = |pitch: u16| (rows as usize - 1) * pitch as usize + row_len as usize;
    Ok((extent(src_pitch), extent(dst_pitch)))
}
