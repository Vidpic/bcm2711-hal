//! Lookup against disk images made by mkfs.fat and mtools; tests that need
//! them are skipped (with a note) where they are missing.

use super::*;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::string::{String, ToString};
use std::vec::Vec;

/// The test file: four sectors.
const NAME: &str = "testfile.txt";
const FILE_SECTORS: usize = 4;
const FILE_LEN: usize = FILE_SECTORS * SECTOR;

struct Image {
    dir: PathBuf,
    path: PathBuf,
}

impl Drop for Image {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

const OFFSET_SECTORS: u64 = 2048;

fn tools_present() -> bool {
    ["mkfs.fat", "mcopy", "mdel"].iter().all(|t| {
        Command::new("sh")
            .args([
                "-c",
                &std::format!("command -v {t} || test -x /usr/sbin/{t}"),
            ])
            .output()
            .is_ok_and(|o| o.status.success())
    })
}

fn mkfs() -> &'static str {
    if Path::new("/usr/sbin/mkfs.fat").exists() {
        "/usr/sbin/mkfs.fat"
    } else {
        "mkfs.fat"
    }
}

/// An MBR disk image with one FAT partition at 1 MiB.
fn image(tag: &str, fat: &str, cluster_sectors: u32, size_mib: u64) -> Image {
    let dir =
        std::env::temp_dir().join(std::format!("bcm2711-hal-fat-{tag}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let path = dir.join("disk.img");
    let part_sectors = size_mib * 2048;
    let f = fs::File::create(&path).unwrap();
    f.set_len((OFFSET_SECTORS + part_sectors) * SECTOR as u64)
        .unwrap();
    drop(f);
    let status = Command::new(mkfs())
        .args(["-F", fat, "-s", &cluster_sectors.to_string(), "-S", "512"])
        .args(["--offset", &OFFSET_SECTORS.to_string()])
        .arg(&path)
        .arg((part_sectors / 2).to_string())
        .output()
        .unwrap();
    assert!(status.status.success(), "{status:?}");
    let mut disk = fs::read(&path).unwrap();
    let e = &mut disk[446..462];
    e[4] = if fat == "32" { 0x0C } else { 0x0E };
    e[8..12].copy_from_slice(&(OFFSET_SECTORS as u32).to_le_bytes());
    e[12..16].copy_from_slice(&(part_sectors as u32).to_le_bytes());
    disk[510] = 0x55;
    disk[511] = 0xAA;
    fs::write(&path, disk).unwrap();
    Image { dir, path }
}

impl Image {
    fn target(&self) -> String {
        std::format!(
            "{}@@{}",
            self.path.display(),
            OFFSET_SECTORS * SECTOR as u64
        )
    }

    fn mtools(&self, tool: &str, args: &[&str]) {
        let out = Command::new(tool)
            .env("MTOOLS_SKIP_CHECK", "1")
            .arg("-i")
            .arg(self.target())
            .args(args)
            .output()
            .unwrap();
        assert!(out.status.success(), "{tool} {args:?}: {out:?}");
    }

    fn put(&self, name: &str, data: &[u8]) {
        let src = self.dir.join("src");
        fs::write(&src, data).unwrap();
        self.mtools("mcopy", &[src.to_str().unwrap(), &std::format!("::{name}")]);
    }

    /// Frees one cluster ahead of the end, so the next file starts in it
    /// and continues after the last one. The FSInfo "next free" hint
    /// (FAT32: partition sector 1, offset 492) would make the allocator go
    /// on after the last cluster; unknown (all ones) makes it search from
    /// the start and find the hole.
    fn punch_hole(&self, hole: &str) {
        self.mtools("mdel", &[&std::format!("::{hole}")]);
        let mut disk = fs::read(&self.path).unwrap();
        let hint = (OFFSET_SECTORS as usize + 1) * SECTOR + 492;
        disk[hint..hint + 4].fill(0xFF);
        fs::write(&self.path, disk).unwrap();
    }

    fn reader(disk: &[u8]) -> impl FnMut(u64, &mut [u8; SECTOR]) -> Result<(), ()> + '_ {
        |lba, buf| {
            let at = lba as usize * SECTOR;
            buf.copy_from_slice(disk.get(at..at + SECTOR).ok_or(())?);
            Ok(())
        }
    }

    fn locate(&self) -> Result<[u64; FILE_SECTORS], Error<()>> {
        let disk = fs::read(&self.path).unwrap();
        locate(&mut Self::reader(&disk), NAME)
    }

    fn map<const N: usize>(&self, name: &str) -> Result<FileMap<N>, Error<()>> {
        let disk = fs::read(&self.path).unwrap();
        map_file::<(), N>(&mut Self::reader(&disk), name)
    }

    fn sectors(&self, lbas: &[u64]) -> Vec<u8> {
        let disk = fs::read(&self.path).unwrap();
        lbas.iter()
            .flat_map(|&l| disk[l as usize * SECTOR..(l as usize + 1) * SECTOR].to_vec())
            .collect()
    }

    /// The bytes of the mapped sectors, in file order.
    fn read_map<const N: usize>(&self, map: &FileMap<N>) -> Vec<u8> {
        let lbas: Vec<u64> = (0..map.sectors()).map(|i| map.sector(i).unwrap()).collect();
        self.sectors(&lbas)
    }
}

/// File content with a different byte in every sector.
fn content() -> Vec<u8> {
    (0..FILE_LEN).map(|i| b'a' + (i / SECTOR) as u8).collect()
}

/// A larger file: every sector starts with its own index.
fn big_content(len: usize) -> Vec<u8> {
    let mut data = std::vec![0u8; len];
    for (i, sector) in data.chunks_mut(SECTOR).enumerate() {
        sector[..8].copy_from_slice(&(i as u64).to_le_bytes());
        sector[8..].fill((i % 251) as u8);
    }
    data
}

macro_rules! need_tools {
    () => {
        if !tools_present() {
            std::eprintln!("skipped: mkfs.fat or mtools missing");
            return;
        }
    };
}

#[test]
fn finds_a_fragmented_file_on_fat32() {
    need_tools!();
    let img = image("fat32", "32", 1, 40);
    img.put("kernel8.img", &[0x11; 3000]);
    img.put("a long file name.txt", b"long name entries come first");
    img.put("hole.bin", &[0; SECTOR]);
    img.put("after.bin", &[0; SECTOR]);
    img.punch_hole("hole.bin");
    img.put("testfile.txt", &content());
    let lbas = img.locate().unwrap();
    assert_eq!(img.sectors(&lbas), content());
    assert!(
        lbas.windows(2).any(|w| w[1] != w[0] + 1),
        "not fragmented: {lbas:?}"
    );
}

#[test]
fn finds_the_file_on_fat16() {
    need_tools!();
    let img = image("fat16", "16", 4, 16);
    img.put("config.txt", b"arm_64bit=1\n");
    img.put("testfile.txt", &content());
    let lbas = img.locate().unwrap();
    assert_eq!(img.sectors(&lbas), content());
}

#[test]
fn reports_a_missing_or_short_file() {
    need_tools!();
    let img = image("missing", "32", 1, 40);
    img.put("config.txt", b"arm_64bit=1\n");
    assert_eq!(img.locate(), Err(Error::NotFound));
    img.put("testfile.txt", b"too short");
    assert_eq!(img.locate(), Err(Error::TooShort(9)));
}

#[test]
fn rejects_a_disk_without_partition_table() {
    let read = &mut |_: u64, buf: &mut [u8; SECTOR]| -> Result<(), ()> {
        buf.fill(0);
        Ok(())
    };
    assert_eq!(
        locate::<(), FILE_SECTORS>(read, NAME),
        Err(Error::NoFatPartition)
    );
}

#[test]
fn in_place_writes_leave_the_file_system_intact() {
    if !tools_present() || !Path::new("/usr/sbin/fsck.fat").exists() {
        std::eprintln!("skipped: mkfs.fat, mtools or fsck.fat missing");
        return;
    }
    let img = image("inplace", "32", 1, 40);
    img.put("kernel8.img", &[0x11; 3000]);
    img.put("testfile.txt", &[b' '; FILE_LEN]);
    img.put("config.txt", b"arm_64bit=1\n");
    let lbas = img.locate().unwrap();
    let before = fs::read(&img.path).unwrap();

    // New content straight into the file's data sectors.
    let new = content();
    let mut disk = before.clone();
    for (lba, chunk) in lbas.iter().zip(new.chunks(SECTOR)) {
        let at = *lba as usize * SECTOR;
        disk[at..at + SECTOR].copy_from_slice(chunk);
    }
    fs::write(&img.path, &disk).unwrap();

    // Only the file's sectors changed.
    let changed: Vec<u64> = (0..disk.len() / SECTOR)
        .filter(|&s| disk[s * SECTOR..(s + 1) * SECTOR] != before[s * SECTOR..(s + 1) * SECTOR])
        .map(|s| s as u64)
        .collect();
    assert!(
        changed.iter().all(|s| lbas.contains(s)),
        "{changed:?} vs {lbas:?}"
    );

    // The PC reads the new content through the file system, and fsck is
    // happy with the volume.
    let out = img.dir.join("out.txt");
    img.mtools("mcopy", &["::testfile.txt", out.to_str().unwrap()]);
    assert_eq!(fs::read(&out).unwrap(), new);
    let part = img.dir.join("part.img");
    fs::write(&part, &disk[OFFSET_SECTORS as usize * SECTOR..]).unwrap();
    let fsck = Command::new("/usr/sbin/fsck.fat")
        .arg("-n")
        .arg(&part)
        .output()
        .unwrap();
    assert!(fsck.status.success(), "{fsck:?}");
}

#[test]
fn maps_a_fragmented_file() {
    need_tools!();
    let img = image("frag", "32", 1, 40);
    img.put("hole.bin", &[0; 3 * SECTOR]);
    img.put("after.bin", &[0; SECTOR]);
    img.punch_hole("hole.bin");
    let data = big_content(4 << 20);
    img.put("big.img", &data);

    let map = img.map::<8>("big.img").unwrap();
    assert_eq!(map.len as usize, data.len());
    assert!(
        map.extents().len() >= 2,
        "not fragmented: {:?}",
        map.extents()
    );
    assert_eq!(map.sectors() as usize * SECTOR, data.len());
    assert_eq!(img.read_map(&map), data);
    assert_eq!(map.sector(map.sectors()), None);
    // One run fewer than the file has does not fit.
    let runs = map.extents().len();
    let too_small = img.map::<1>("big.img");
    assert_eq!(too_small.err(), (runs > 1).then_some(Error::TooFragmented));
}

#[test]
fn maps_a_contiguous_file_as_one_run() {
    need_tools!();
    let img = image("contig", "32", 8, 40);
    img.put("config.txt", b"arm_64bit=1\n");
    let data = big_content(1 << 20);
    img.put("big.img", &data);
    let map = img.map::<4>("big.img").unwrap();
    assert_eq!(map.extents().len(), 1);
    assert_eq!(img.read_map(&map), data);
}

fn map_of(extents: &[(u64, u64)]) -> FileMap<4> {
    let mut map = FileMap {
        len: 0,
        extents: [Extent::default(); 4],
        used: extents.len(),
    };
    for (slot, &(first, count)) in map.extents.iter_mut().zip(extents) {
        *slot = Extent { first, count };
    }
    map
}

#[test]
fn runs_split_an_access_at_the_extents() {
    // Sectors 0..4 at 100, 4..6 at 200, 6..14 at 300.
    let map = map_of(&[(100, 4), (200, 2), (300, 8)]);
    let runs = |index, count| map.runs(index, count).map(|r| r.collect::<Vec<_>>());
    assert_eq!(
        runs(0, 14).unwrap(),
        [
            Run {
                first: 100,
                blocks: 0..4
            },
            Run {
                first: 200,
                blocks: 4..6
            },
            Run {
                first: 300,
                blocks: 6..14
            },
        ]
    );
    assert_eq!(
        runs(3, 4).unwrap(),
        [
            Run {
                first: 103,
                blocks: 0..1
            },
            Run {
                first: 200,
                blocks: 1..3
            },
            Run {
                first: 300,
                blocks: 3..4
            },
        ]
    );
    assert_eq!(
        runs(5, 1).unwrap(),
        [Run {
            first: 201,
            blocks: 0..1
        }]
    );
    assert_eq!(
        runs(13, 1).unwrap(),
        [Run {
            first: 307,
            blocks: 0..1
        }]
    );
    assert_eq!(runs(14, 0).unwrap(), []);
    assert_eq!(runs(13, 2), None);
    assert_eq!(runs(u64::MAX, 2), None);
    // The runs agree with `sector`.
    for index in 0..14 {
        let run = &runs(index, 1).unwrap()[0];
        assert_eq!(Some(run.first), map.sector(index));
    }
}

#[test]
fn read_and_write_go_to_the_runs() {
    // Sectors 0..2 at 4, 2..3 at 10, on a disk of 16 sectors.
    let map = map_of(&[(4, 2), (10, 1)]);
    let mut disk = std::vec![[0u8; SECTOR]; 16];
    let blocks = [[1u8; SECTOR], [2; SECTOR], [3; SECTOR]];
    let mut write = |lba: u64, data: &[[u8; SECTOR]]| -> Result<(), ()> {
        let at = lba as usize;
        disk[at..at + data.len()].copy_from_slice(data);
        Ok(())
    };
    map.write(0, &blocks, &mut write).unwrap();
    assert_eq!(
        map.write(2, &blocks[..2], &mut write),
        Err(AccessError::OutOfRange)
    );
    assert_eq!(
        map.write(0, &blocks, |_, _| Err(7)),
        Err(AccessError::Device(7))
    );
    let filled: Vec<usize> = (0..16).filter(|&i| disk[i][0] != 0).collect();
    assert_eq!(filled, [4, 5, 10]);
    assert_eq!(disk[10], [3; SECTOR]);

    let mut back = [[0u8; SECTOR]; 2];
    let mut read = |lba: u64, out: &mut [[u8; SECTOR]]| -> Result<(), ()> {
        let at = lba as usize;
        out.copy_from_slice(&disk[at..at + out.len()]);
        Ok(())
    };
    map.read(1, &mut back, &mut read).unwrap();
    assert_eq!(back, [[2; SECTOR], [3; SECTOR]]);
    assert_eq!(
        map.read(2, &mut back, &mut read),
        Err(AccessError::OutOfRange)
    );
}

/// Content that tells files apart: `tag` repeated over one sector.
fn tagged(tag: &str) -> Vec<u8> {
    tag.bytes().cycle().take(SECTOR).collect()
}

#[test]
fn finds_files_by_long_name() {
    need_tools!();
    let img = image("long", "32", 1, 40);
    img.put("config.txt", b"arm_64bit=1\n");
    // Long names of two and three entries, so with their short entries
    // some of them cross a sector boundary of the root directory.
    let mut names = Vec::new();
    for i in 0..24 {
        let name = std::format!("calibration data number {i:02}.toml");
        img.put(&name, &tagged(&name));
        names.push(name);
    }
    // A long name whose 8.3 alias looks like another file's short name.
    img.put("cetcal.toml", &tagged("long"));
    img.put("cetcal.tom", &tagged("short"));
    img.put("Settings File.TOML", &tagged("mixed"));

    for name in &names {
        let map = img.map::<1>(name).unwrap();
        assert_eq!(img.read_map(&map), tagged(name), "{name}");
    }
    assert_eq!(
        img.read_map(&img.map::<1>("cetcal.toml").unwrap()),
        tagged("long")
    );
    assert_eq!(
        img.read_map(&img.map::<1>("cetcal.tom").unwrap()),
        tagged("short")
    );
    // ASCII case is ignored, for long and short names.
    assert_eq!(
        img.read_map(&img.map::<1>("settings file.toml").unwrap()),
        tagged("mixed")
    );
    assert!(img.map::<1>("CONFIG.TXT").is_ok());
    assert_eq!(img.map::<1>("cetcal").err(), Some(Error::NotFound));
    assert_eq!(img.map::<1>("settings").err(), Some(Error::NotFound));
}

#[test]
fn matches_long_and_short_names() {
    assert!(name_matches("config.txt", None, b"CONFIG  TXT"));
    assert!(name_matches("KERNEL8", None, b"KERNEL8    "));
    assert!(!name_matches("config.tx", None, b"CONFIG  TXT"));
    assert!(!name_matches("config", None, b"CONFIG  TXT"));
    assert!(!name_matches("", None, b"           "));
    let long: Vec<u16> = "Cal File.toml".encode_utf16().collect();
    assert!(name_matches("cal file.TOML", Some(&long), b"CALFIL~1TOM"));
    assert!(name_matches("calfil~1.tom", Some(&long), b"CALFIL~1TOM"));
    assert!(!name_matches("cal file.tom", Some(&long), b"CALFIL~1TOM"));
}
