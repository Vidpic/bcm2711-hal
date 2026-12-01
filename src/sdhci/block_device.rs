//! `embedded_sdmmc::BlockDevice` adapter.

use super::{Error, Sdhci, SdhciInstance};

/// [`Sdhci`] as an `embedded_sdmmc::BlockDevice` (feature `embedded-sdmmc`).
/// Wraps the host in a `RefCell`, because the trait takes `&self`.
#[cfg(feature = "embedded-sdmmc")]
#[derive(Debug)]
pub struct SdhciBlockDevice<I: SdhciInstance> {
    host: core::cell::RefCell<Sdhci<I>>,
}

#[cfg(feature = "embedded-sdmmc")]
impl<I: SdhciInstance> SdhciBlockDevice<I> {
    /// Wraps a host whose card is initialised.
    pub fn new(host: Sdhci<I>) -> Self {
        Self {
            host: core::cell::RefCell::new(host),
        }
    }

    /// Returns the host.
    pub fn into_inner(self) -> Sdhci<I> {
        self.host.into_inner()
    }
}

#[cfg(feature = "embedded-sdmmc")]
impl<I: SdhciInstance> embedded_sdmmc::BlockDevice for SdhciBlockDevice<I> {
    type Error = Error;

    fn read(
        &self,
        blocks: &mut [embedded_sdmmc::Block],
        start_block_idx: embedded_sdmmc::BlockIdx,
    ) -> Result<(), Error> {
        let n = blocks.len();
        self.host
            .borrow_mut()
            .read_with(start_block_idx.0 as u64, n, |i, d| {
                blocks[i].contents.copy_from_slice(d)
            })
    }

    fn write(
        &self,
        blocks: &[embedded_sdmmc::Block],
        start_block_idx: embedded_sdmmc::BlockIdx,
    ) -> Result<(), Error> {
        self.host
            .borrow_mut()
            .write_with(start_block_idx.0 as u64, blocks.len(), |i, b| {
                b.copy_from_slice(&blocks[i].contents)
            })
    }

    fn num_blocks(&self) -> Result<embedded_sdmmc::BlockCount, Error> {
        let n = self.host.borrow().num_blocks();
        Ok(embedded_sdmmc::BlockCount(n.min(u32::MAX as u64) as u32))
    }
}
