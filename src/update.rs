//! Fail-safe updates: A/B OS updates with `autoboot.txt` + `tryboot`, and
//! bootloader (EEPROM) updates through the official update files.
//!
//! Everything here follows the Raspberry Pi documentation
//! (`config_txt/autoboot.adoc`, `raspberry-pi/bootflow-eeprom.adoc`,
//! `raspberry-pi/boot-eeprom.adoc`, `eeprom-bootloader.adoc`) and the
//! `.sig` format written by `rpi-eeprom-digest` (rpi-eeprom, BSD-3-Clause).
//! It only prepares files and reboots; the bootloader does the switching.
//!
//! # A/B OS update
//!
//! Partition layout (from `autoboot.adoc`): partition 1 is a small FAT
//! partition holding only `autoboot.txt`; partitions 2 and 3 are the boot
//! partitions of slot A and B. `autoboot.txt`:
//!
//! ```text
//! [all]
//! tryboot_a_b=1
//! boot_partition=2
//! [tryboot]
//! boot_partition=3
//! ```
//!
//! 1. Write the new image into the inactive slot (here partition 3).
//! 2. `system::tryboot(&mut wd, 0)`: the next boot (only) takes the
//!    `[tryboot]` partition.
//! 3. The new image checks itself ([`boot_state`] reports `tryboot` and the
//!    partition it was booted from). If healthy it commits by rewriting
//!    `autoboot.txt` with the slots swapped ([`AutobootConfig::committed`]).
//!    If not, it simply reboots (or crashes / is reset by the watchdog): the
//!    tryboot flag is gone, so the old slot boots again.
//!
//! # Bootloader update
//!
//! Put three files in the root of the FAT boot partition and reboot
//! ([`stage_eeprom_update`]):
//!
//! - `pieeprom.upd`: the new EEPROM image (512 KiB on the BCM2711),
//! - `pieeprom.sig`: its SHA-256 in hex on the first line, optionally
//!   `ts: <unix time>` on the second ([`write_sig`]),
//! - `recovery.bin`: the updater from the rpi-eeprom release (Pi 4B with SD
//!   boot; on a CM4 the ROM ignores it).
//!
//! With `ENABLE_SELF_UPDATE=1` (the default since 2022) the bootloader
//! applies `pieeprom.upd`/`.sig` itself when they differ from the current
//! image, also from USB and network boot; `FREEZE_VERSION=1` stops that.
//! Otherwise the ROM runs `recovery.bin`, which flashes and renames itself
//! to `recovery.000`. On a CM4 with eMMC only `rpiboot` over USB or
//! self-update work (`boot-eeprom.adoc`). The update files are not deleted
//! automatically on bare metal (Linux' `rpi-eeprom-update` service does
//! it); remove them after the update ([`cleanup_eeprom_update`]).

use core::fmt::Write as _;

// ---------------------------------------------------------------------------
// SHA-256 (FIPS 180-4), small and no_std

/// Incremental SHA-256.
#[derive(Clone, Debug)]
pub struct Sha256 {
    state: [u32; 8],
    buf: [u8; 64],
    len: usize,
    total: u64,
}

const K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

impl Default for Sha256 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha256 {
    /// A fresh hash.
    pub const fn new() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
                0x5be0cd19,
            ],
            buf: [0; 64],
            len: 0,
            total: 0,
        }
    }

    fn block(state: &mut [u32; 8], b: &[u8; 64]) {
        let mut w = [0u32; 64];
        for (i, c) in b.as_chunks::<4>().0.iter().enumerate() {
            w[i] = u32::from_be_bytes([c[0], c[1], c[2], c[3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b_, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ (!e & g);
            let t1 = h
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b_) ^ (a & c) ^ (b_ & c);
            let t2 = s0.wrapping_add(maj);
            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b_;
            b_ = a;
            a = t1.wrapping_add(t2);
        }
        for (s, v) in state.iter_mut().zip([a, b_, c, d, e, f, g, h]) {
            *s = s.wrapping_add(v);
        }
    }

    /// Adds `data`.
    pub fn update(&mut self, mut data: &[u8]) {
        self.total += data.len() as u64;
        if self.len > 0 {
            let n = (64 - self.len).min(data.len());
            self.buf[self.len..self.len + n].copy_from_slice(&data[..n]);
            self.len += n;
            data = &data[n..];
            if self.len == 64 {
                let b = self.buf;
                Self::block(&mut self.state, &b);
                self.len = 0;
            }
        }
        while data.len() >= 64 {
            let (b, rest) = data.split_at(64);
            Self::block(&mut self.state, b.try_into().unwrap());
            data = rest;
        }
        self.buf[..data.len()].copy_from_slice(data);
        self.len = data.len();
    }

    /// The digest.
    pub fn finalize(mut self) -> [u8; 32] {
        let bits = self.total.wrapping_mul(8);
        let mut pad = [0u8; 72];
        pad[0] = 0x80;
        let n = if self.len < 56 {
            56 - self.len
        } else {
            120 - self.len
        };
        pad[n..n + 8].copy_from_slice(&bits.to_be_bytes());
        let total = self.total;
        self.update(&pad[..n + 8]);
        self.total = total;
        let mut out = [0u8; 32];
        for (o, s) in out.as_chunks_mut::<4>().0.iter_mut().zip(self.state) {
            o.copy_from_slice(&s.to_be_bytes());
        }
        out
    }

    /// One-shot digest of `data`.
    pub fn digest(data: &[u8]) -> [u8; 32] {
        let mut h = Self::new();
        h.update(data);
        h.finalize()
    }
}

/// Lowercase hex of a digest.
pub fn hex(digest: &[u8; 32]) -> [u8; 64] {
    const H: &[u8; 16] = b"0123456789abcdef";
    let mut out = [0u8; 64];
    for (i, b) in digest.iter().enumerate() {
        out[2 * i] = H[(b >> 4) as usize];
        out[2 * i + 1] = H[(b & 15) as usize];
    }
    out
}

/// Writes a `.sig` file body as `rpi-eeprom-digest` does: the hex SHA-256
/// and a newline, then `ts: <timestamp>` and a newline if `timestamp` is
/// given. Returns the used part of `out` (at most 90 bytes).
pub fn write_sig<'a>(digest: &[u8; 32], timestamp: Option<u64>, out: &'a mut [u8; 96]) -> &'a [u8] {
    let mut w = SliceWriter {
        buf: &mut out[..],
        len: 0,
    };
    let _ = w.write_str(core::str::from_utf8(&hex(digest)).unwrap());
    let _ = w.write_str("\n");
    if let Some(ts) = timestamp {
        let _ = writeln!(w, "ts: {ts}");
    }
    let len = w.len;
    &out[..len]
}

struct SliceWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl core::fmt::Write for SliceWriter<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        if self.len + b.len() > self.buf.len() {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// autoboot.txt

/// The `autoboot.txt` settings used for A/B booting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AutobootConfig {
    /// `tryboot_a_b` in `[all]`: switch partitions (not config files) on
    /// tryboot.
    pub tryboot_a_b: bool,
    /// `boot_partition` in `[all]` (0 = first bootable FAT partition).
    pub boot_partition: u8,
    /// `boot_partition` in `[tryboot]`, if present.
    pub tryboot_partition: Option<u8>,
}

impl AutobootConfig {
    /// The usual A/B setup: boot `active`, try `inactive`.
    pub const fn ab(active: u8, inactive: u8) -> Self {
        Self {
            tryboot_a_b: true,
            boot_partition: active,
            tryboot_partition: Some(inactive),
        }
    }

    /// Parses the `[all]` and `[tryboot]` sections; other sections
    /// (`[none]`, filters) and unknown keys are ignored.
    pub fn parse(text: &str) -> Self {
        let mut cfg = Self {
            tryboot_a_b: false,
            boot_partition: 0,
            tryboot_partition: None,
        };
        #[derive(PartialEq)]
        enum Sec {
            All,
            Tryboot,
            Other,
        }
        let mut sec = Sec::All;
        for line in text.lines() {
            let line = line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if let Some(name) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
                sec = match name.trim() {
                    "all" => Sec::All,
                    "tryboot" => Sec::Tryboot,
                    _ => Sec::Other,
                };
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let (k, v) = (k.trim(), v.trim());
            match (&sec, k) {
                (Sec::All, "tryboot_a_b") => cfg.tryboot_a_b = v == "1",
                (Sec::All, "boot_partition") => cfg.boot_partition = v.parse().unwrap_or(0),
                (Sec::Tryboot, "boot_partition") => cfg.tryboot_partition = v.parse().ok(),
                _ => {}
            }
        }
        cfg
    }

    /// Renders the file into `out` and returns it.
    pub fn render<'a>(&self, out: &'a mut [u8; 128]) -> &'a str {
        let mut w = SliceWriter {
            buf: &mut out[..],
            len: 0,
        };
        let _ = writeln!(w, "[all]");
        if self.tryboot_a_b {
            let _ = writeln!(w, "tryboot_a_b=1");
        }
        let _ = writeln!(w, "boot_partition={}", self.boot_partition);
        if let Some(t) = self.tryboot_partition {
            let _ = writeln!(w, "[tryboot]");
            let _ = writeln!(w, "boot_partition={t}");
        }
        let len = w.len;
        core::str::from_utf8(&out[..len]).unwrap()
    }

    /// The configuration after committing a successful tryboot: the slots
    /// swap, so the new slot boots by default and the old one becomes the
    /// next try target.
    pub fn committed(self) -> Self {
        match self.tryboot_partition {
            Some(t) => Self {
                boot_partition: t,
                tryboot_partition: Some(self.boot_partition),
                ..self
            },
            None => self,
        }
    }
}

// ---------------------------------------------------------------------------
// Boot state from the device tree

/// What the bootloader reports in `/chosen/bootloader` of the device tree it
/// passes to the program (see `rt::boot_dtb`). Absent properties are `None`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BootState {
    /// The partition booted from (`partition`).
    pub partition: Option<u32>,
    /// Whether this is a tryboot (`tryboot`).
    pub tryboot: Option<bool>,
    /// The boot mode (`boot-mode`, the `BOOT_ORDER` nibble: 1 SD, 2 net,
    /// 4 USB MSD, 6 NVMe, …).
    pub boot_mode: Option<u32>,
    /// PM_RSTS as the bootloader found it (`rsts`). The firmware clears the
    /// register itself before the ARM starts, so this is the only record of
    /// a watchdog reset; see [`Self::reset_reason`].
    pub rsts: Option<u32>,
}

impl BootState {
    /// Reads the state from a flattened device tree.
    pub fn from_fdt(fdt: &[u8]) -> Self {
        let u32prop = |name| {
            fdt_property(fdt, "/chosen/bootloader", name)
                .filter(|v| v.len() >= 4)
                .map(|v| u32::from_be_bytes([v[0], v[1], v[2], v[3]]))
        };
        Self {
            partition: u32prop("partition"),
            tryboot: u32prop("tryboot").map(|v| v != 0),
            boot_mode: u32prop("boot-mode"),
            rsts: u32prop("rsts"),
        }
    }

    /// The reason for the last reset, from [`Self::rsts`]. After a
    /// watchdog reset PM_RSTS reads 0 while `rsts` holds e.g. 0x1020
    /// (HADWRF), which this decodes as a watchdog reset.
    pub fn reset_reason(&self) -> Option<crate::watchdog::ResetReason> {
        self.rsts.map(crate::watchdog::ResetReason)
    }

    /// Whether this boot is a tryboot of the configured `[tryboot]`
    /// partition, i.e. a new A/B slot that still has to confirm itself.
    pub fn is_trial_of(&self, cfg: &AutobootConfig) -> bool {
        self.tryboot == Some(true)
            && cfg.tryboot_partition.is_some()
            && self.partition == cfg.tryboot_partition.map(u32::from)
    }
}

/// The boot state from the device tree the armstub passed (`rt` feature).
/// `None` if there is no valid device tree.
#[cfg(feature = "rt")]
pub fn boot_state() -> Option<BootState> {
    let p = crate::rt::boot_dtb()?;
    // SAFETY: boot_dtb checked the magic; totalsize is at offset 4.
    let size = u32::from_be(unsafe { core::ptr::read_volatile(p.add(4) as *const u32) }) as usize;
    if !(40..=0x0100_0000).contains(&size) {
        return None;
    }
    let fdt = unsafe { core::slice::from_raw_parts(p, size) };
    Some(BootState::from_fdt(fdt))
}

/// Looks up property `name` of the node at `path` (e.g. "/chosen") in a
/// flattened device tree (format v17). Minimal read-only walker: no
/// aliases, no unit-address matching beyond exact names.
pub fn fdt_property<'a>(fdt: &'a [u8], path: &str, name: &str) -> Option<&'a [u8]> {
    let be32 = |o: usize| -> Option<u32> {
        fdt.get(o..o + 4)
            .map(|b| u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    };
    if be32(0)? != 0xD00D_FEED {
        return None;
    }
    let off_struct = be32(8)? as usize;
    let off_strings = be32(12)? as usize;
    let want: heapless_path::Parts = heapless_path::split(path);
    let mut depth = 0usize; // current node depth (root = 1 after its BEGIN)
    let mut matched = 0usize; // number of leading path parts matched
    let mut o = off_struct;
    loop {
        let tok = be32(o)?;
        o += 4;
        match tok {
            1 => {
                // FDT_BEGIN_NODE: name, NUL, padded to 4
                let start = o;
                let end = start + fdt.get(start..)?.iter().position(|&c| c == 0)?;
                let node = core::str::from_utf8(&fdt[start..end]).ok()?;
                o = (end + 1 + 3) & !3;
                depth += 1;
                // depth 1 is the root (empty name); part k is at depth k+1
                if depth >= 2 && matched == depth - 2 && want.get(depth - 2) == Some(node) {
                    matched += 1;
                }
            }
            2 => {
                // FDT_END_NODE
                if matched == depth.saturating_sub(1) && matched > 0 {
                    matched -= 1;
                }
                depth = depth.checked_sub(1)?;
            }
            3 => {
                // FDT_PROP: len, nameoff, value
                let len = be32(o)? as usize;
                let nameoff = be32(o + 4)? as usize;
                let val = fdt.get(o + 8..o + 8 + len)?;
                o = (o + 8 + len + 3) & !3;
                if depth == want.len() + 1 && matched == want.len() {
                    let s = fdt.get(off_strings + nameoff..)?;
                    let e = s.iter().position(|&c| c == 0)?;
                    if &s[..e] == name.as_bytes() {
                        return Some(val);
                    }
                }
            }
            4 => {}
            _ => return None, // 9 = FDT_END, anything else is invalid
        }
    }
}

/// Splitting a device tree path into at most 8 parts without allocation.
mod heapless_path {
    pub struct Parts<'a> {
        parts: [&'a str; 8],
        n: usize,
    }

    impl<'a> Parts<'a> {
        pub fn len(&self) -> usize {
            self.n
        }

        pub fn get(&self, i: usize) -> Option<&'a str> {
            (i < self.n).then(|| self.parts[i])
        }
    }

    pub fn split(path: &str) -> Parts<'_> {
        let mut p = Parts {
            parts: [""; 8],
            n: 0,
        };
        for part in path.split('/').filter(|s| !s.is_empty()).take(8) {
            p.parts[p.n] = part;
            p.n += 1;
        }
        p
    }
}

// ---------------------------------------------------------------------------
// File access

/// The file operations the update helpers need on the FAT partition that
/// holds `autoboot.txt` / the update files. Implemented for an
/// `embedded-sdmmc` directory with the `embedded-sdmmc` feature; implement
/// it yourself for other file systems.
pub trait BootFs {
    /// File system error.
    type Error: core::fmt::Debug;

    /// Reads `name` into `buf`; returns the length read.
    fn read_file(&mut self, name: &str, buf: &mut [u8]) -> Result<usize, Self::Error>;

    /// Creates or replaces `name` with `data`, flushed to the medium.
    fn write_file(&mut self, name: &str, data: &[u8]) -> Result<(), Self::Error>;

    /// Deletes `name` if it exists.
    fn remove_file(&mut self, name: &str) -> Result<(), Self::Error>;
}

/// Errors of the update helpers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// The file system failed.
    Fs(E),
    /// `autoboot.txt` is not valid UTF-8 or too long.
    BadAutoboot,
    /// The EEPROM image does not have the BCM2711 size (512 KiB).
    BadImageSize,
}

/// Reads and parses `autoboot.txt`.
pub fn read_autoboot<F: BootFs>(fs: &mut F) -> Result<AutobootConfig, Error<F::Error>> {
    let mut buf = [0u8; 512];
    let n = fs.read_file("AUTOBOOT.TXT", &mut buf).map_err(Error::Fs)?;
    let text = core::str::from_utf8(&buf[..n]).map_err(|_| Error::BadAutoboot)?;
    Ok(AutobootConfig::parse(text))
}

/// Writes `autoboot.txt`.
pub fn write_autoboot<F: BootFs>(fs: &mut F, cfg: &AutobootConfig) -> Result<(), Error<F::Error>> {
    let mut buf = [0u8; 128];
    let text = cfg.render(&mut buf);
    fs.write_file("AUTOBOOT.TXT", text.as_bytes())
        .map_err(Error::Fs)
}

/// Commits a successful A/B tryboot: swaps the slots in `autoboot.txt`.
/// Call it from the new slot after its health checks, only when
/// [`BootState::is_trial_of`] is true. Returns the new configuration.
pub fn confirm<F: BootFs>(fs: &mut F) -> Result<AutobootConfig, Error<F::Error>> {
    let cfg = read_autoboot(fs)?.committed();
    write_autoboot(fs, &cfg)?;
    Ok(cfg)
}

/// Size of a BCM2711 bootloader EEPROM image.
pub const EEPROM_IMAGE_SIZE: usize = 512 * 1024;

/// Stages a bootloader update: writes `pieeprom.upd`, `pieeprom.sig` (with
/// `timestamp`, Unix seconds, if given) and, if provided, `recovery.bin`.
/// Reboot afterwards (`system::reboot`) to apply it. Use images from the
/// official rpi-eeprom releases only; a wrong image can brick the board
/// until `rpiboot` recovery.
pub fn stage_eeprom_update<F: BootFs>(
    fs: &mut F,
    image: &[u8],
    recovery_bin: Option<&[u8]>,
    timestamp: Option<u64>,
) -> Result<(), Error<F::Error>> {
    if image.len() != EEPROM_IMAGE_SIZE {
        return Err(Error::BadImageSize);
    }
    let digest = Sha256::digest(image);
    let mut sig = [0u8; 96];
    let sig = write_sig(&digest, timestamp, &mut sig);
    fs.write_file("PIEEPROM.UPD", image).map_err(Error::Fs)?;
    fs.write_file("PIEEPROM.SIG", sig).map_err(Error::Fs)?;
    if let Some(r) = recovery_bin {
        fs.write_file("RECOVERY.BIN", r).map_err(Error::Fs)?;
    }
    Ok(())
}

/// Removes the update files after the bootloader applied them
/// (`recovery.000` is what `recovery.bin` renames itself to).
pub fn cleanup_eeprom_update<F: BootFs>(fs: &mut F) -> Result<(), Error<F::Error>> {
    for f in ["PIEEPROM.UPD", "PIEEPROM.SIG", "RECOVERY.000"] {
        fs.remove_file(f).map_err(Error::Fs)?;
    }
    Ok(())
}

#[cfg(feature = "embedded-sdmmc")]
mod sdmmc {
    use super::BootFs;
    use embedded_sdmmc::{BlockDevice, Directory, Error, Mode, TimeSource};

    impl<D, T, const MD: usize, const MF: usize, const MV: usize> BootFs
        for Directory<'_, D, T, MD, MF, MV>
    where
        D: BlockDevice,
        T: TimeSource,
    {
        type Error = Error<D::Error>;

        fn read_file(&mut self, name: &str, buf: &mut [u8]) -> Result<usize, Self::Error> {
            let f = self.open_file_in_dir(name, Mode::ReadOnly)?;
            let mut n = 0;
            while n < buf.len() {
                let r = f.read(&mut buf[n..])?;
                if r == 0 {
                    break;
                }
                n += r;
            }
            f.close()?;
            Ok(n)
        }

        fn write_file(&mut self, name: &str, data: &[u8]) -> Result<(), Self::Error> {
            let f = self.open_file_in_dir(name, Mode::ReadWriteCreateOrTruncate)?;
            f.write(data)?;
            f.flush()?;
            f.close()
        }

        fn remove_file(&mut self, name: &str) -> Result<(), Self::Error> {
            match self.delete_entry_in_dir(name) {
                Ok(()) | Err(Error::NotFound) => Ok(()),
                Err(e) => Err(e),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sha256_vectors() {
        assert_eq!(
            &hex(&Sha256::digest(b"")),
            b"e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            &hex(&Sha256::digest(b"abc")),
            b"ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        let msg = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        assert_eq!(
            &hex(&Sha256::digest(msg)),
            b"248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
        // Incremental, odd chunk sizes, one million 'a'.
        let mut h = Sha256::new();
        let chunk = [b'a'; 997];
        let mut left = 1_000_000usize;
        while left > 0 {
            let n = left.min(chunk.len());
            h.update(&chunk[..n]);
            left -= n;
        }
        assert_eq!(
            &hex(&h.finalize()),
            b"cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
        );
    }

    #[test]
    fn sig_format() {
        let d = Sha256::digest(b"abc");
        let mut b = [0u8; 96];
        let s = write_sig(&d, Some(1_700_000_000), &mut b);
        assert_eq!(
            s,
            b"ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad\nts: 1700000000\n"
        );
        let mut b = [0u8; 96];
        assert_eq!(write_sig(&d, None, &mut b).len(), 65);
    }

    #[test]
    fn autoboot_round_trip() {
        let text = "[all]\ntryboot_a_b=1\nboot_partition=2\n[tryboot]\nboot_partition=3\n";
        let cfg = AutobootConfig::parse(text);
        assert_eq!(cfg, AutobootConfig::ab(2, 3));
        let mut b = [0u8; 128];
        assert_eq!(cfg.render(&mut b), text);
        assert_eq!(cfg.committed(), AutobootConfig::ab(3, 2));
        let odd =
            AutobootConfig::parse("# c\n[none]\nboot_partition=9\n[all]\n boot_partition = 4 \n");
        assert_eq!(odd.boot_partition, 4);
        assert_eq!(odd.tryboot_partition, None);
    }

    /// Builds a tiny FDT: `/ { chosen { bootloader { partition = <3>;
    /// tryboot = <1>; }; }; other { partition = <7>; }; };`
    fn fdt() -> std::vec::Vec<u8> {
        let mut st = std::vec::Vec::new();
        let mut strings = std::vec::Vec::new();
        let push = |v: &mut std::vec::Vec<u8>, x: u32| v.extend_from_slice(&x.to_be_bytes());
        let node = |v: &mut std::vec::Vec<u8>, name: &str| {
            v.extend_from_slice(&1u32.to_be_bytes());
            v.extend_from_slice(name.as_bytes());
            v.push(0);
            while v.len() % 4 != 0 {
                v.push(0);
            }
        };
        let mut prop = |v: &mut std::vec::Vec<u8>, name: &str, val: u32| {
            let off = strings.len() as u32;
            strings.extend_from_slice(name.as_bytes());
            strings.push(0);
            push(v, 3);
            push(v, 4);
            push(v, off);
            push(v, val);
        };
        node(&mut st, "");
        node(&mut st, "chosen");
        node(&mut st, "bootloader");
        prop(&mut st, "partition", 3);
        prop(&mut st, "tryboot", 1);
        push(&mut st, 2);
        push(&mut st, 2);
        node(&mut st, "other");
        prop(&mut st, "partition", 7);
        push(&mut st, 2);
        push(&mut st, 2);
        push(&mut st, 9);
        let mut f = std::vec::Vec::new();
        let hdr = 40u32;
        for x in [
            0xD00D_FEED,
            0,
            hdr,
            hdr + st.len() as u32,
            0,
            17,
            16,
            0,
            strings.len() as u32,
            st.len() as u32,
        ] {
            push(&mut f, x);
        }
        f.extend_from_slice(&st);
        f.extend_from_slice(&strings);
        let total = f.len() as u32;
        f[4..8].copy_from_slice(&total.to_be_bytes());
        f
    }

    #[test]
    fn fdt_lookup() {
        let f = fdt();
        let s = BootState::from_fdt(&f);
        assert_eq!(s.partition, Some(3));
        assert_eq!(s.tryboot, Some(true));
        assert_eq!(s.boot_mode, None);
        assert!(s.is_trial_of(&AutobootConfig::ab(2, 3)));
        assert!(!s.is_trial_of(&AutobootConfig::ab(3, 2)));
        assert_eq!(
            fdt_property(&f, "/other", "partition"),
            Some(&7u32.to_be_bytes()[..])
        );
        assert_eq!(fdt_property(&f, "/chosen", "partition"), None);
    }
}
