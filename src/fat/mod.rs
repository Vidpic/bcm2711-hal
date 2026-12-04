//! Finds where a file's data lies on a FAT boot partition, reading only, so
//! that the file can be rewritten in place.
//!
//! The VideoCore firmware boots from the first partition of an MBR disk,
//! FAT16 or FAT32. A program that keeps data on that partition (settings,
//! calibration, update images) must not risk the boot files: a write of
//! the FAT or a directory entry that a power loss cuts short can leave the
//! partition unbootable, and those sectors are shared with the boot files.
//! A file system library such as `embedded-sdmmc` (`SdhciBlockDevice`)
//! writes them on every file write.
//!
//! This module does not write. It reads the MBR, the boot sector, the root
//! directory and the FAT, and returns the absolute sectors of a file that
//! already exists in its full length (made on the PC). The program then
//! writes only those sectors, e.g. with
//! [`Sdhci::write_blocks`](crate::sdhci::Sdhci::write_blocks); the file
//! system stays exactly as the PC left it, and the PC reads the new
//! content through it.
//!
//! - [`locate`]: the first `N` sectors of a small file, as an array.
//! - [`map_file`]: all of a file, as runs of consecutive sectors
//!   ([`FileMap`]); [`FileMap::read`] and [`FileMap::write`] access the
//!   file's sectors through it, [`FileMap::runs`] splits an access at the
//!   runs for other kinds of access.
//!
//! Both find the file by its long name (as Windows and Linux show it) or
//! its 8.3 name, ignoring ASCII case. They take a closure that reads one
//! 512-byte sector by absolute number, so they work on any block device
//! (and on a disk image in tests).
//!
//! ```no_run
//! # use bcm2711_hal::{fat, pac::Peripherals, sdhci::{Sdhci, Config}};
//! let p = Peripherals::take().unwrap();
//! let mut sd = Sdhci::new(p.EMMC2, Config::default()).unwrap();
//! sd.init_card().unwrap();
//! let mut read = |lba, buf: &mut [u8; fat::SECTOR]| {
//!     sd.read_blocks(lba, core::slice::from_mut(buf))
//! };
//! // The first two sectors of `settings.toml`.
//! let sectors: [u64; 2] = fat::locate(&mut read, "settings.toml").unwrap();
//! let block = [[b' '; fat::SECTOR]; 1];
//! sd.write_blocks(sectors[0], &block).unwrap();
//! ```
//!
//! Supported: MBR with a FAT16 or FAT32 first partition (types 0x04, 0x06,
//! 0x0B, 0x0C, 0x0E), 512-byte sectors, files in the root directory by
//! their long (VFAT) or 8.3 name. Not supported: GPT, FAT12,
//! subdirectories, case folding beyond ASCII.

use core::fmt;

/// Sector size; the only one supported.
pub const SECTOR: usize = 512;

/// Why [`locate`] or [`map_file`] failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// Reading a sector failed.
    Read(E),
    /// No MBR, or its first partition is not FAT.
    NoFatPartition,
    /// The boot sector is not one this reader handles (sector size, FAT12).
    Unsupported,
    /// No such file in the root directory.
    NotFound,
    /// The file is shorter than the sectors asked for; holds its length in
    /// bytes.
    TooShort(u32),
    /// The cluster chain ends or loops before the file's end.
    BadChain,
    /// The file has more runs of consecutive sectors than the map holds.
    TooFragmented,
}

impl<E: fmt::Debug> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Read(e) => write!(f, "read failed: {e:?}"),
            Error::NoFatPartition => f.write_str("no FAT partition"),
            Error::Unsupported => f.write_str("unsupported FAT layout"),
            Error::NotFound => f.write_str("file not found"),
            Error::TooShort(len) => write!(f, "file too short ({len} bytes)"),
            Error::BadChain => f.write_str("broken cluster chain"),
            Error::TooFragmented => f.write_str("file too fragmented"),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Fat16,
    Fat32,
}

struct Volume {
    /// First sector of the partition.
    base: u64,
    kind: Kind,
    sectors_per_cluster: u64,
    /// First sector of the first FAT, from `base`.
    fat: u64,
    /// First sector of cluster 2, from `base`.
    data: u64,
    /// FAT16: the fixed root directory (first sector, sector count).
    root: (u64, u64),
    /// FAT32: the root directory's first cluster.
    root_cluster: u32,
}

fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Absolute sector numbers of the first `N` sectors of the file `name`
/// (long or 8.3 name, ASCII case ignored) in the root directory of the
/// first MBR partition. `read` reads one sector. Fails
/// with [`Error::TooShort`] if the file has fewer than `N` sectors.
pub fn locate<E, const N: usize>(
    read: &mut impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), E>,
    name: &str,
) -> Result<[u64; N], Error<E>> {
    let map = map_file::<E, N>(read, name)?;
    if (map.len as usize) < N * SECTOR {
        return Err(Error::TooShort(map.len));
    }
    let mut sectors = [0u64; N];
    for (i, sector) in sectors.iter_mut().enumerate() {
        *sector = map.sector(i as u64).ok_or(Error::BadChain)?;
    }
    Ok(sectors)
}

/// A run of consecutive sectors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Extent {
    /// Absolute first sector.
    pub first: u64,
    /// Number of sectors.
    pub count: u64,
}

/// Where a file's data lies: at most `N` runs of sectors, which together
/// cover its length rounded up to whole clusters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FileMap<const N: usize> {
    /// The file's length in bytes, from its directory entry.
    pub len: u32,
    extents: [Extent; N],
    used: usize,
}

impl<const N: usize> FileMap<N> {
    /// The runs, in file order.
    pub fn extents(&self) -> &[Extent] {
        &self.extents[..self.used]
    }

    /// Sectors mapped (at least the length in whole sectors).
    pub fn sectors(&self) -> u64 {
        self.extents().iter().map(|e| e.count).sum()
    }

    /// Absolute sector of the file's sector `index`, if mapped.
    pub fn sector(&self, mut index: u64) -> Option<u64> {
        for e in self.extents() {
            if index < e.count {
                return Some(e.first + index);
            }
            index -= e.count;
        }
        None
    }

    /// The runs that `count` of the file's sectors from `index` on lie in,
    /// for reading or writing them a run at a time: each [`Run`] gives its
    /// absolute first sector and which of the `count` blocks go there.
    /// `None` if they reach past the mapped sectors.
    ///
    /// ```
    /// # fn demo<const N: usize>(map: &bcm2711_hal::fat::FileMap<N>, blocks: &[[u8; 512]]) -> Option<()> {
    /// for run in map.runs(8, blocks.len())? {
    ///     let _data = &blocks[run.blocks.clone()];
    ///     // write `_data` from sector `run.first` on
    /// }
    /// # Some(())
    /// # }
    /// ```
    pub fn runs(&self, index: u64, count: usize) -> Option<Runs<'_>> {
        let end = index.checked_add(count as u64)?;
        (end <= self.sectors()).then_some(Runs {
            extents: self.extents(),
            skip: index,
            done: 0,
            count,
        })
    }

    /// Reads the file's sectors from `index` on into `blocks`, a run at a
    /// time; `read` reads consecutive sectors from an absolute one (e.g.
    /// [`Sdhci::read_blocks`](crate::sdhci::Sdhci::read_blocks)). Fails
    /// without reading if they reach past the mapped sectors.
    pub fn read<E>(
        &self,
        index: u64,
        blocks: &mut [[u8; SECTOR]],
        mut read: impl FnMut(u64, &mut [[u8; SECTOR]]) -> Result<(), E>,
    ) -> Result<(), AccessError<E>> {
        let runs = self.runs(index, blocks.len());
        for run in runs.ok_or(AccessError::OutOfRange)? {
            read(run.first, &mut blocks[run.blocks]).map_err(AccessError::Device)?;
        }
        Ok(())
    }

    /// Writes `blocks` to the file's sectors from `index` on, a run at a
    /// time; `write` writes consecutive sectors from an absolute one (e.g.
    /// [`Sdhci::write_blocks`](crate::sdhci::Sdhci::write_blocks)). Fails
    /// without writing if they reach past the mapped sectors. Writes only
    /// the file's data sectors, never the FAT or a directory entry.
    pub fn write<E>(
        &self,
        index: u64,
        blocks: &[[u8; SECTOR]],
        mut write: impl FnMut(u64, &[[u8; SECTOR]]) -> Result<(), E>,
    ) -> Result<(), AccessError<E>> {
        let runs = self.runs(index, blocks.len());
        for run in runs.ok_or(AccessError::OutOfRange)? {
            write(run.first, &blocks[run.blocks]).map_err(AccessError::Device)?;
        }
        Ok(())
    }
}

/// Why [`FileMap::read`] or [`FileMap::write`] failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccessError<E> {
    /// The block device failed.
    Device(E),
    /// The access reaches past the file's mapped sectors.
    OutOfRange,
}

impl<E: fmt::Debug> fmt::Display for AccessError<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AccessError::Device(e) => write!(f, "device error: {e:?}"),
            AccessError::OutOfRange => f.write_str("past the end of the file"),
        }
    }
}

/// A piece of an access that [`FileMap::runs`] splits up.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Run {
    /// Absolute first sector.
    pub first: u64,
    /// The blocks of the access that go to `first` and the sectors after.
    pub blocks: core::ops::Range<usize>,
}

/// Iterator returned by [`FileMap::runs`].
#[derive(Clone, Debug)]
pub struct Runs<'a> {
    extents: &'a [Extent],
    /// Sectors still to skip before the access starts.
    skip: u64,
    /// Blocks handed out so far.
    done: usize,
    count: usize,
}

impl Iterator for Runs<'_> {
    type Item = Run;

    fn next(&mut self) -> Option<Run> {
        while self.done < self.count {
            let (extent, rest) = self.extents.split_first()?;
            self.extents = rest;
            if self.skip >= extent.count {
                self.skip -= extent.count;
                continue;
            }
            let n = usize::try_from(extent.count - self.skip)
                .unwrap_or(usize::MAX)
                .min(self.count - self.done);
            let run = Run {
                first: extent.first + self.skip,
                blocks: self.done..self.done + n,
            };
            self.done += n;
            self.skip = 0;
            return Some(run);
        }
        None
    }
}

/// Maps the file `name` (long or 8.3 name, ASCII case ignored) in the root
/// directory of the first MBR partition.
///
/// Follows the file's whole cluster chain and merges consecutive clusters
/// into runs; `N` is the most runs the map holds. A file the PC wrote in
/// one go usually needs one. Fails with [`Error::TooFragmented`] if it has
/// more than `N`.
///
/// ```no_run
/// # use bcm2711_hal::{fat, pac::Peripherals, sdhci::{Sdhci, Config}};
/// # let p = Peripherals::take().unwrap();
/// # let mut sd = Sdhci::new(p.EMMC2, Config::default()).unwrap();
/// # sd.init_card().unwrap();
/// let map: fat::FileMap<4> = fat::map_file(
///     &mut |lba, buf: &mut [u8; fat::SECTOR]| sd.read_blocks(lba, core::slice::from_mut(buf)),
///     "app_b.img",
/// )
/// .unwrap();
/// // Overwrite the file's first 8 sectors in place.
/// let blocks = [[0u8; fat::SECTOR]; 8];
/// map.write(0, &blocks, |lba, b| sd.write_blocks(lba, b)).unwrap();
/// ```
pub fn map_file<E, const N: usize>(
    read: &mut impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), E>,
    name: &str,
) -> Result<FileMap<N>, Error<E>> {
    let mut buf = [0u8; SECTOR];
    let volume = volume(read, &mut buf)?;
    let (mut cluster, len) = find_entry(read, &mut buf, &volume, name)?;
    let mut map = FileMap {
        len,
        extents: [Extent::default(); N],
        used: 0,
    };
    let cluster_bytes = volume.sectors_per_cluster * SECTOR as u64;
    let clusters = u64::from(len).div_ceil(cluster_bytes);
    let mut fat = FatCache::new();
    for i in 0..clusters {
        if i > 0 {
            cluster = fat.next(read, &volume, cluster)?.ok_or(Error::BadChain)?;
        }
        let first = volume.cluster_sector(cluster).ok_or(Error::BadChain)?;
        let count = volume.sectors_per_cluster;
        match map.extents[..map.used].last_mut() {
            Some(last) if last.first + last.count == first => last.count += count,
            _ => {
                let slot = map.extents.get_mut(map.used).ok_or(Error::TooFragmented)?;
                *slot = Extent { first, count };
                map.used += 1;
            }
        }
    }
    Ok(map)
}

/// One FAT sector, kept while walking a chain (most links of a file sit in
/// the same FAT sector).
struct FatCache {
    sector: Option<u64>,
    buf: [u8; SECTOR],
}

impl FatCache {
    fn new() -> Self {
        Self {
            sector: None,
            buf: [0; SECTOR],
        }
    }

    /// The cluster after `cluster`, `None` at the end of the chain.
    fn next<E>(
        &mut self,
        read: &mut impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), E>,
        v: &Volume,
        cluster: u32,
    ) -> Result<Option<u32>, Error<E>> {
        let (sector, at) = v.fat_position(cluster);
        if self.sector != Some(sector) {
            self.sector = None;
            read(sector, &mut self.buf).map_err(Error::Read)?;
            self.sector = Some(sector);
        }
        v.link(&self.buf, at)
    }
}

fn volume<E>(
    read: &mut impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), E>,
    buf: &mut [u8; SECTOR],
) -> Result<Volume, Error<E>> {
    read(0, buf).map_err(Error::Read)?;
    if buf[510..512] != [0x55, 0xAA] {
        return Err(Error::NoFatPartition);
    }
    // First partition entry: type at +4, first sector at +8.
    let entry = &buf[446..462];
    if !matches!(entry[4], 0x04 | 0x06 | 0x0B | 0x0C | 0x0E) {
        return Err(Error::NoFatPartition);
    }
    let base = u64::from(u32_at(entry, 8));
    read(base, buf).map_err(Error::Read)?;
    if buf[510..512] != [0x55, 0xAA] || usize::from(u16_at(buf, 11)) != SECTOR {
        return Err(Error::Unsupported);
    }
    let sectors_per_cluster = u64::from(buf[13]);
    let reserved = u64::from(u16_at(buf, 14));
    let fats = u64::from(buf[16]);
    let root_entries = u64::from(u16_at(buf, 17));
    let total = match u16_at(buf, 19) {
        0 => u64::from(u32_at(buf, 32)),
        n => u64::from(n),
    };
    let fat_size16 = u16_at(buf, 22);
    let fat_size = match fat_size16 {
        0 => u64::from(u32_at(buf, 36)),
        n => u64::from(n),
    };
    if sectors_per_cluster == 0 || fats == 0 || fat_size == 0 {
        return Err(Error::Unsupported);
    }
    let root_sectors = (root_entries * 32).div_ceil(SECTOR as u64);
    let data = reserved + fats * fat_size + root_sectors;
    let clusters = total.saturating_sub(data) / sectors_per_cluster;
    // FAT32 has its FAT size only in the 32-bit field, as Linux decides it:
    // `mkfs.fat -F 32` also makes FAT32 volumes with fewer clusters than the
    // Microsoft spec's 65525, which the cluster count would call FAT16.
    let kind = if fat_size16 == 0 {
        Kind::Fat32
    } else if clusters < 4085 {
        return Err(Error::Unsupported);
    } else {
        Kind::Fat16
    };
    Ok(Volume {
        base,
        kind,
        sectors_per_cluster,
        fat: reserved,
        data,
        root: (reserved + fats * fat_size, root_sectors),
        root_cluster: u32_at(buf, 44),
    })
}

impl Volume {
    /// Absolute first sector of `cluster`; `None` for the reserved ones.
    fn cluster_sector(&self, cluster: u32) -> Option<u64> {
        let n = u64::from(cluster).checked_sub(2)?;
        Some(self.base + self.data + n * self.sectors_per_cluster)
    }
}

impl Volume {
    /// The FAT sector holding `cluster`'s link, and the link's offset in it.
    fn fat_position(&self, cluster: u32) -> (u64, usize) {
        let width = if self.kind == Kind::Fat32 { 4 } else { 2 };
        let offset = u64::from(cluster) * width;
        (
            self.base + self.fat + offset / SECTOR as u64,
            (offset % SECTOR as u64) as usize,
        )
    }

    /// The link at `at` in a FAT sector: the next cluster, `None` at the
    /// end of the chain.
    fn link<E>(&self, buf: &[u8; SECTOR], at: usize) -> Result<Option<u32>, Error<E>> {
        let (next, end) = match self.kind {
            Kind::Fat32 => (u32_at(buf, at) & 0x0FFF_FFFF, 0x0FFF_FFF8),
            Kind::Fat16 => (u32::from(u16_at(buf, at)), 0xFFF8),
        };
        Ok(match next {
            0 | 1 => return Err(Error::BadChain),
            n if n >= end => None,
            n => Some(n),
        })
    }
}

/// The cluster after `cluster`, `None` at the end of the chain.
fn next_cluster<E>(
    read: &mut impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), E>,
    buf: &mut [u8; SECTOR],
    v: &Volume,
    cluster: u32,
) -> Result<Option<u32>, Error<E>> {
    let (sector, at) = v.fat_position(cluster);
    read(sector, buf).map_err(Error::Read)?;
    v.link(buf, at)
}

/// Most long-name entries before one short entry (255 characters).
const MAX_LONG_ENTRIES: usize = 20;
/// Characters per long-name entry, and where they lie in it.
const LONG_CHARS: [usize; 13] = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];

/// The long name collected from the entries before a short entry. They come
/// last part first, numbered down to 1, each with the checksum of the
/// short name they belong to.
struct LongName {
    units: [u16; MAX_LONG_ENTRIES * LONG_CHARS.len()],
    /// Entries in this name; 0 if none is being collected.
    entries: usize,
    /// Number of the entry expected next; 0 once all have come.
    next: usize,
    checksum: u8,
}

impl LongName {
    fn new() -> Self {
        Self {
            units: [0; MAX_LONG_ENTRIES * LONG_CHARS.len()],
            entries: 0,
            next: 0,
            checksum: 0,
        }
    }

    fn reset(&mut self) {
        self.entries = 0;
        self.next = 0;
    }

    /// Takes one long-name entry; one out of order drops the name.
    fn push(&mut self, entry: &[u8; 32]) {
        let number = usize::from(entry[0] & 0x1F);
        if entry[0] & 0x40 != 0 {
            if !(1..=MAX_LONG_ENTRIES).contains(&number) {
                self.reset();
                return;
            }
            self.entries = number;
            self.next = number;
            self.checksum = entry[13];
        }
        if self.next == 0 || number != self.next || entry[13] != self.checksum {
            self.reset();
            return;
        }
        let at = (number - 1) * LONG_CHARS.len();
        for (i, &offset) in LONG_CHARS.iter().enumerate() {
            self.units[at + i] = u16_at(entry, offset);
        }
        self.next -= 1;
    }

    /// The complete name for the short name `short`, up to its terminator.
    fn get(&self, short: &[u8]) -> Option<&[u16]> {
        if self.entries == 0 || self.next != 0 || checksum(short) != self.checksum {
            return None;
        }
        let units = &self.units[..self.entries * LONG_CHARS.len()];
        let end = units.iter().position(|&u| u == 0).unwrap_or(units.len());
        Some(&units[..end])
    }
}

/// The checksum of a short name that its long-name entries carry.
fn checksum(short: &[u8]) -> u8 {
    short
        .iter()
        .fold(0u8, |sum, &b| sum.rotate_right(1).wrapping_add(b))
}

fn fold(u: u16) -> u16 {
    if (u16::from(b'A')..=u16::from(b'Z')).contains(&u) {
        u + 32
    } else {
        u
    }
}

/// Whether `name` is the long name `long` or the 8.3 name `short` (as in
/// the directory entry, padded with spaces), ignoring ASCII case.
fn name_matches(name: &str, long: Option<&[u16]>, short: &[u8]) -> bool {
    if let Some(long) = long
        && name
            .encode_utf16()
            .map(fold)
            .eq(long.iter().copied().map(fold))
    {
        return true;
    }
    let (base, ext) = (short[..8].trim_ascii_end(), short[8..11].trim_ascii_end());
    let (want_base, want_ext) = name.split_once('.').unwrap_or((name, ""));
    !base.is_empty()
        && want_base.as_bytes().eq_ignore_ascii_case(base)
        && want_ext.as_bytes().eq_ignore_ascii_case(ext)
}

/// The first cluster and the size of the root directory entry `name`.
fn find_entry<E>(
    read: &mut impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), E>,
    buf: &mut [u8; SECTOR],
    v: &Volume,
    name: &str,
) -> Result<(u32, u32), Error<E>> {
    // Long names may continue across sectors and clusters.
    let mut long = LongName::new();
    // Looks through one directory sector: `Ok(Some)` found, `Ok(None)`
    // read on, `Err(NotFound)` at the end marker.
    let mut scan = |buf: &[u8; SECTOR]| -> Result<Option<(u32, u32)>, Error<E>> {
        for entry in buf.as_chunks::<32>().0 {
            match entry[0] {
                0x00 => return Err(Error::NotFound),
                0xE5 => {
                    long.reset();
                    continue;
                }
                _ => {}
            }
            let attributes = entry[11];
            if attributes & 0x3F == 0x0F {
                long.push(entry);
                continue;
            }
            let long_name = long.get(&entry[..11]);
            // Volume label, directories.
            let skip = attributes & 0x18 != 0;
            let found = !skip && name_matches(name, long_name, &entry[..11]);
            long.reset();
            if found {
                let high = if v.kind == Kind::Fat32 {
                    u32::from(u16_at(entry, 20)) << 16
                } else {
                    0
                };
                return Ok(Some((
                    high | u32::from(u16_at(entry, 26)),
                    u32_at(entry, 28),
                )));
            }
        }
        Ok(None)
    };
    match v.kind {
        Kind::Fat16 => {
            let (first, count) = v.root;
            for s in 0..count {
                read(v.base + first + s, buf).map_err(Error::Read)?;
                if let Some(found) = scan(buf)? {
                    return Ok(found);
                }
            }
        }
        Kind::Fat32 => {
            let mut cluster = v.root_cluster;
            // A chain longer than this is a loop.
            for _ in 0..65536 {
                let first = v.cluster_sector(cluster).ok_or(Error::BadChain)?;
                for s in 0..v.sectors_per_cluster {
                    read(first + s, buf).map_err(Error::Read)?;
                    if let Some(found) = scan(buf)? {
                        return Ok(found);
                    }
                }
                match next_cluster(read, buf, v, cluster)? {
                    Some(next) => cluster = next,
                    None => return Err(Error::NotFound),
                }
            }
            return Err(Error::BadChain);
        }
    }
    Err(Error::NotFound)
}

#[cfg(test)]
mod tests;
