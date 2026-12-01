//! Single- and multi-block reads and writes.

use super::regs::*;
use super::{Error, Sdhci, SdhciInstance};

impl<I: SdhciInstance> Sdhci<I> {
    // --- block I/O ---

    fn address(&self, block: u64, count: usize) -> Result<u32, Error> {
        let card = self.card.ok_or(Error::NoCardInitialized)?;
        if block + count as u64 > card.num_blocks {
            return Err(Error::OutOfRange);
        }
        let addr = if card.kind.block_addressed() {
            block
        } else {
            block * BLOCK_LEN as u64
        };
        u32::try_from(addr).map_err(|_| Error::OutOfRange)
    }

    pub(super) fn read_with(
        &mut self,
        start: u64,
        count: usize,
        mut sink: impl FnMut(usize, &[u8]),
    ) -> Result<(), Error> {
        let mut done = 0;
        while done < count {
            let n = (count - done).min(0xFFFF);
            let addr = self.address(start + done as u64, n)?;
            let cmd = if n == 1 { 17 } else { 18 };
            self.command(
                cmd,
                addr,
                Resp::R1,
                Some(DataSetup {
                    block_size: 512,
                    blocks: n as u32,
                    read: true,
                }),
            )?;
            let base = done;
            self.read_pio(cmd, BLOCK_LEN, n, |i, d| sink(base + i, d))?;
            done += n;
        }
        Ok(())
    }

    pub(super) fn write_with(
        &mut self,
        start: u64,
        count: usize,
        mut source: impl FnMut(usize, &mut [u8; BLOCK_LEN]),
    ) -> Result<(), Error> {
        let sd = self.card.ok_or(Error::NoCardInitialized)?.kind.is_sd();
        if sd && !self.write_enabled() {
            return Err(Error::WriteProtected);
        }
        let mut done = 0;
        while done < count {
            let n = (count - done).min(0xFFFF);
            let addr = self.address(start + done as u64, n)?;
            let cmd = if n == 1 { 24 } else { 25 };
            let r = self.command(
                cmd,
                addr,
                Resp::R1,
                Some(DataSetup {
                    block_size: 512,
                    blocks: n as u32,
                    read: false,
                }),
            )?;
            if r[0] & R1_ERRORS != 0 {
                return Err(Error::CardStatus(r[0]));
            }
            let base = done;
            self.write_pio(cmd, n, |i, b| source(base + i, b))?;
            self.wait_ready()?;
            done += n;
        }
        Ok(())
    }

    /// Reads `blocks.len()` blocks starting at block `start`.
    pub fn read_blocks(&mut self, start: u64, blocks: &mut [[u8; BLOCK_LEN]]) -> Result<(), Error> {
        let n = blocks.len();
        self.read_with(start, n, |i, d| blocks[i].copy_from_slice(d))
    }

    /// Writes `blocks.len()` blocks starting at block `start`, then waits
    /// until the card has programmed them.
    pub fn write_blocks(&mut self, start: u64, blocks: &[[u8; BLOCK_LEN]]) -> Result<(), Error> {
        self.write_with(start, blocks.len(), |i, b| b.copy_from_slice(&blocks[i]))
    }
}
