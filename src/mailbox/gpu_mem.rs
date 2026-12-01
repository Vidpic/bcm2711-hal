//! VideoCore GPU memory allocation and bus address conversion.

use super::{Error, get1, tag};

/// Flags of [`gpu_alloc`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GpuMemFlags(pub u32);

impl GpuMemFlags {
    /// Can be resized to 0 at any time; use for cached data.
    pub const DISCARDABLE: Self = Self(1 << 0);
    /// Normal allocating alias (L1/L2 cached by the VPU).
    pub const NORMAL: Self = Self(0);
    /// 0xC alias: uncached (what the ARM and DMA should use).
    pub const DIRECT: Self = Self(1 << 2);
    /// 0x8 alias: L2 non-allocating coherent.
    pub const COHERENT: Self = Self(2 << 2);
    /// Zero the buffer on allocation.
    pub const ZERO: Self = Self(1 << 4);
    /// Do not initialise (default is fill with 0xFF... in debug firmware).
    pub const NO_INIT: Self = Self(1 << 5);
    /// Likely to be locked for long periods.
    pub const HINT_PERMALOCK: Self = Self(1 << 6);

    /// Union.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

/// Allocates `size` bytes of VideoCore (GPU) memory with `align`. Returns a
/// handle for [`gpu_lock`] / [`gpu_release`]; a 0 handle from the firmware
/// becomes `Error::Failed(0)`.
pub fn gpu_alloc(size: u32, align: u32, flags: GpuMemFlags) -> Result<u32, Error> {
    let h = get1(tag::ALLOCATE_MEMORY, &[size, align, flags.0])?;
    if h == 0 { Err(Error::Failed(0)) } else { Ok(h) }
}

/// Locks a GPU allocation in place and returns its bus address (`& 0x3FFF_FFFF`
/// gives the ARM physical address).
pub fn gpu_lock(handle: u32) -> Result<u32, Error> {
    get1(tag::LOCK_MEMORY, &[handle])
}

/// Unlocks a GPU allocation (it may move afterwards).
pub fn gpu_unlock(handle: u32) -> Result<(), Error> {
    match get1(tag::UNLOCK_MEMORY, &[handle])? {
        0 => Ok(()),
        e => Err(Error::Failed(e)),
    }
}

/// Frees a GPU allocation.
pub fn gpu_release(handle: u32) -> Result<(), Error> {
    match get1(tag::RELEASE_MEMORY, &[handle])? {
        0 => Ok(()),
        e => Err(Error::Failed(e)),
    }
}

/// Converts a VideoCore bus address (any of the 0x0/0x4/0x8/0xC aliases) to
/// the ARM physical address.
pub const fn bus_to_phys(bus: u32) -> usize {
    (bus & 0x3FFF_FFFF) as usize
}
