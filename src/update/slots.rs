//! A/B kernel slots in one FAT partition, switched with `tryboot`.
//!
//! The alternative to the partition-based A/B update of the parent module
//! when the disk has a single boot partition (as a CM4's eMMC usually
//! has): the two images are files on the boot partition, and one
//! *selector file* of one sector names the image of a normal boot and,
//! in a `[tryboot]` section, the image of a trial boot. `config.txt`
//! includes it, and `autoboot.txt` sets `tryboot_a_b=1`, so that the
//! bootloader reads `config.txt` (not `tryboot.txt`) on a `tryboot` boot
//! too and applies the `[tryboot]` section there:
//!
//! ```text
//! autoboot.txt:  tryboot_a_b=1         slot.txt:  kernel=app_a.img
//!                boot_partition=1                 [tryboot]
//! config.txt:    include slot.txt                 kernel=app_b.img
//!                                                 [all]
//! ```
//!
//! (`system::tryboot(&mut wd, 0)` restarts with the `tryboot` flag.) The
//! images and the selector are made on the PC in their full length
//! (images padded to a fixed capacity), so that an update only rewrites
//! their data sectors in place (see [`fat`](crate::fat)); the FAT and the
//! directory entries, which the boot files share, are never written. Every
//! change of the selector is one sector write. An update:
//!
//! 1. writes the new image into the slot that does not run
//!    ([`Boot::target`]),
//! 2. makes sure the selector's trial line names it
//!    ([`Boot::tryboot_selector`]; after a confirm it already does) and
//!    restarts with `tryboot`,
//! 3. the new image sees `tryboot` in [`boot_state`](super::boot_state)
//!    and checks itself; to keep it, it rewrites the selector with the two
//!    slots swapped ([`Boot::confirm`]). Without that (a crash, the
//!    watchdog, a power cycle) the next boot is a normal one and starts
//!    the old slot.
//!
//! A damaged selector has no `kernel=` line, so the bootloader falls back
//! to its default `kernel8.img`, which can stay on the partition as a
//! factory image.
//!
//! The types here hold no hardware; they decide what to write. One update,
//! from slot A to slot B:
//!
//! ```
//! use bcm2711_hal::update::slots::{Boot, Selector, Slot, SlotFiles};
//!
//! const FILES: SlotFiles<'static> = SlotFiles::new("app_a.img", "app_b.img");
//!
//! // Normal boot of slot A: write the update into B, then tryboot.
//! let selector = Selector { active: Some(Slot::A), trial: Some(Slot::B) };
//! let boot = Boot::after_boot(false, selector);
//! assert_eq!(boot.target(), Slot::B);
//! let sector = FILES.selector(boot.tryboot_selector()); // write if it differs
//!
//! // The trial boot runs B; confirming swaps the slots.
//! let mut boot = Boot::after_boot(true, FILES.parse_selector(&sector));
//! assert!(boot.trial);
//! let confirmed = boot.confirm().unwrap();
//! assert_eq!(confirmed, Selector { active: Some(Slot::B), trial: Some(Slot::A) });
//! let _sector = FILES.selector(confirmed); // write this sector
//! ```

/// Length of a selector file: one sector, written in one piece.
pub const SELECTOR_LEN: usize = 512;

const NOTE: &[u8] = b"# A/B slot selector, rewritten in place; keep its length\n";
const TRYBOOT: &[u8] = b"[tryboot]\n";
const ALL: &[u8] = b"[all]\n";
/// What a selector holds besides the two names.
const OVERHEAD: usize =
    2 * "kernel=\n".len() + TRYBOOT.len() + ALL.len() + NOTE.len() + "#\n".len();

/// One of the two slots.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Slot {
    /// The first slot.
    A,
    /// The second slot.
    B,
}

impl Slot {
    /// The other slot.
    pub const fn other(self) -> Slot {
        match self {
            Slot::A => Slot::B,
            Slot::B => Slot::A,
        }
    }

    /// 0 for A, 1 for B.
    pub const fn index(self) -> usize {
        match self {
            Slot::A => 0,
            Slot::B => 1,
        }
    }

    /// `"a"` or `"b"`.
    pub const fn as_str(self) -> &'static str {
        match self {
            Slot::A => "a",
            Slot::B => "b",
        }
    }
}

/// What a selector makes the bootloader start: the slot of a normal boot
/// and of a `tryboot` boot. `None` where it starts no slot (no or a
/// foreign `kernel=` line, so `kernel8.img` or another file).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Selector {
    /// The slot of a normal boot.
    pub active: Option<Slot>,
    /// The slot of a `tryboot` boot.
    pub trial: Option<Slot>,
}

/// The image files of the two slots, by name on the boot partition
/// (`kernel=` takes it as written).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotFiles<'a> {
    names: [&'a str; 2],
}

impl<'a> SlotFiles<'a> {
    /// Slots in the files `a` and `b`.
    ///
    /// # Panics
    ///
    /// If a name is empty or contains a line break, `#` or NUL, or if the
    /// two together do not fit one selector ([`Self::selector`]). In a
    /// `const` this is a compile error.
    pub const fn new(a: &'a str, b: &'a str) -> Self {
        assert!(
            Self::valid(a) && Self::valid(b) && a.len() + b.len() <= SELECTOR_LEN - OVERHEAD,
            "invalid slot file name"
        );
        Self { names: [a, b] }
    }

    const fn valid(name: &str) -> bool {
        let b = name.as_bytes();
        if b.is_empty() {
            return false;
        }
        let mut i = 0;
        while i < b.len() {
            if matches!(b[i], b'\n' | b'\r' | b'#' | b'\0') {
                return false;
            }
            i += 1;
        }
        true
    }

    /// The file name of `slot`.
    pub fn name(&self, slot: Slot) -> &'a str {
        self.names[slot.index()]
    }

    /// The selector file for `selector`: the `kernel=` line of a normal
    /// boot, the `[tryboot]` section with its own, `[all]`, then comment
    /// lines up to exactly [`SELECTOR_LEN`] bytes. A `None` slot leaves
    /// its line out: a normal boot then starts `kernel8.img`, a `tryboot`
    /// boot the normal boot's image.
    pub fn selector(&self, selector: Selector) -> [u8; SELECTOR_LEN] {
        let mut out = [b' '; SELECTOR_LEN];
        let mut at = 0;
        let mut put = |part: &[u8]| {
            out[at..at + part.len()].copy_from_slice(part);
            at += part.len();
        };
        let kernel = |slot: Option<Slot>, put: &mut dyn FnMut(&[u8])| {
            if let Some(slot) = slot {
                put(b"kernel=");
                put(self.name(slot).as_bytes());
                put(b"\n");
            }
        };
        kernel(selector.active, &mut put);
        put(TRYBOOT);
        kernel(selector.trial, &mut put);
        put(ALL);
        put(NOTE);
        // The padding forms a comment line of its own.
        out[at] = b'#';
        out[SELECTOR_LEN - 1] = b'\n';
        out
    }

    /// What a selector file makes the bootloader start, read as it does:
    /// the last `kernel=` line counts, lines before any section and in
    /// `[all]` apply to every boot, those in `[tryboot]` to a `tryboot`
    /// boot only, those in other sections are ignored. A selector without
    /// a `[tryboot]` section (as an older single-line one) starts its
    /// normal slot on a `tryboot` boot too.
    pub fn parse_selector(&self, data: &[u8]) -> Selector {
        let Ok(text) = core::str::from_utf8(data) else {
            return Selector {
                active: None,
                trial: None,
            };
        };
        let mut normal = None;
        let mut tryboot = None;
        // Which boots the current section applies to: (normal, tryboot).
        let mut applies = (true, true);
        for line in text.lines().map(str::trim) {
            if line.starts_with('[') {
                applies = match line {
                    "[all]" => (true, true),
                    "[tryboot]" => (false, true),
                    _ => (false, false),
                };
            } else if let Some(value) = line.strip_prefix("kernel=") {
                let value = value.trim();
                if applies.0 {
                    normal = Some(value);
                }
                if applies.1 {
                    tryboot = Some(value);
                }
            }
        }
        let slot = |value: Option<&str>| {
            let value = value?;
            [Slot::A, Slot::B]
                .into_iter()
                .find(|&s| self.name(s) == value)
        };
        Selector {
            active: slot(normal),
            trial: slot(tryboot),
        }
    }
}

/// What the running image was started from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Running {
    /// One of the slots.
    Slot(Slot),
    /// The bootloader's default `kernel8.img`: no usable selector named a
    /// slot.
    Factory,
}

impl Running {
    /// `"a"`, `"b"` or `"factory"`.
    pub const fn as_str(self) -> &'static str {
        match self {
            Running::Slot(s) => s.as_str(),
            Running::Factory => "factory",
        }
    }
}

/// Why [`Boot::confirm`] is refused: this is not a trial boot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NotTrial;

/// The update state of one boot: which image runs, which slot an update
/// writes, and what a confirm changes. Read the selector and the
/// `tryboot` flag at boot ([`Boot::after_boot`]) and write the selectors
/// it returns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Boot {
    /// What runs; does not change before the next restart.
    pub running: Running,
    /// A trial boot not confirmed yet.
    pub trial: bool,
    /// The slot of a normal boot.
    pub active: Option<Slot>,
}

impl Boot {
    /// The state after a boot: `tryboot` is the bootloader's flag
    /// ([`boot_state`](super::boot_state)), `selector` what the selector
    /// file says. A `tryboot` boot is a trial only if it started a slot
    /// other than the normal one; with no slot named the bootloader
    /// started the factory image, which is never a trial.
    pub fn after_boot(tryboot: bool, selector: Selector) -> Self {
        let selected = if tryboot {
            selector.trial
        } else {
            selector.active
        };
        let running = selected.map_or(Running::Factory, Running::Slot);
        Self {
            running,
            trial: tryboot && selected.is_some() && selected != selector.active,
            active: selector.active,
        }
    }

    /// The slot an update writes: never the one that runs. From the
    /// factory image it keeps the active slot and writes the other (slot B
    /// if none is active).
    pub fn target(&self) -> Slot {
        match self.running {
            Running::Slot(s) => s.other(),
            Running::Factory => self.active.map_or(Slot::B, Slot::other),
        }
    }

    /// The selector to have before restarting with `tryboot` into
    /// [`Self::target`]: the normal boot unchanged, the trial naming the
    /// target. Usually what the selector already says.
    pub fn tryboot_selector(&self) -> Selector {
        Selector {
            active: self.active,
            trial: Some(self.target()),
        }
    }

    /// Whether an update may start: not during a trial, which must be
    /// confirmed (or return) first.
    pub fn can_update(&self) -> bool {
        !self.trial
    }

    /// Confirms a trial boot: from now on the running slot is the active
    /// one. Returns the selector to write, which names the running slot for
    /// a normal boot and the other one for the next trial.
    ///
    /// Fails with [`NotTrial`] unless this boot is an unconfirmed trial.
    pub fn confirm(&mut self) -> Result<Selector, NotTrial> {
        let Running::Slot(slot) = self.running else {
            return Err(NotTrial);
        };
        if !self.trial {
            return Err(NotTrial);
        }
        self.trial = false;
        self.active = Some(slot);
        Ok(Selector {
            active: Some(slot),
            trial: Some(slot.other()),
        })
    }

    /// `"slot a"`, `"slot b (trial)"` or `"factory image"`.
    pub const fn label(&self) -> &'static str {
        match (self.running, self.trial) {
            (Running::Slot(Slot::A), false) => "slot a",
            (Running::Slot(Slot::B), false) => "slot b",
            (Running::Slot(Slot::A), true) => "slot a (trial)",
            (Running::Slot(Slot::B), true) => "slot b (trial)",
            (Running::Factory, _) => "factory image",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILES: SlotFiles<'static> = SlotFiles::new("app_a.img", "app_b.img");

    fn sel(active: Option<Slot>, trial: Option<Slot>) -> Selector {
        Selector { active, trial }
    }

    const SLOTS: [Option<Slot>; 3] = [None, Some(Slot::A), Some(Slot::B)];

    #[test]
    fn selector_round_trips_at_one_sector() {
        for active in SLOTS {
            for trial in SLOTS {
                let data = FILES.selector(sel(active, trial));
                let text = core::str::from_utf8(&data).unwrap();
                assert!(text.ends_with('\n'));
                // A missing trial line starts the normal slot on tryboot.
                let read = sel(active, trial.or(active));
                assert_eq!(FILES.parse_selector(&data), read, "{text:?}");
            }
        }
    }

    #[test]
    fn selector_layout() {
        let data = FILES.selector(sel(Some(Slot::A), Some(Slot::B)));
        let text = core::str::from_utf8(&data).unwrap();
        assert!(
            text.starts_with("kernel=app_a.img\n[tryboot]\nkernel=app_b.img\n[all]\n#"),
            "{text:?}"
        );
        // Everything after `[all]` is a comment, so the bootloader reads
        // nothing else from it.
        assert!(text.lines().skip(4).all(|l| l.starts_with('#')), "{text:?}");
    }

    #[test]
    fn single_line_selector_starts_its_slot_on_both_boots() {
        let old = b"kernel=app_b.img\n# slot selector, rewritten in place; keep its length\n";
        assert_eq!(FILES.parse_selector(old), sel(Some(Slot::B), Some(Slot::B)));
    }

    #[test]
    fn parse_follows_sections_and_the_last_line() {
        let text = b"# note\n  kernel=app_b.img  \n[pi5]\nkernel=app_a.img\n\
            [tryboot]\nkernel=kernel8.img\nkernel=app_a.img\n[all]\n";
        assert_eq!(
            FILES.parse_selector(text),
            sel(Some(Slot::B), Some(Slot::A))
        );
        // An `[all]` line after `[tryboot]` overrides it on both boots.
        let text = b"kernel=app_a.img\n[tryboot]\nkernel=app_b.img\n[all]\nkernel=app_a.img\n";
        assert_eq!(
            FILES.parse_selector(text),
            sel(Some(Slot::A), Some(Slot::A))
        );
    }

    #[test]
    fn damaged_or_foreign_selector_names_no_slot() {
        let none = sel(None, None);
        assert_eq!(FILES.parse_selector(&[b' '; SELECTOR_LEN]), none);
        assert_eq!(FILES.parse_selector(b"kernel=kernel8.img\n"), none);
        assert_eq!(FILES.parse_selector(&[0xFF; 16]), none);
        let mut cut = FILES.selector(sel(Some(Slot::B), Some(Slot::A)));
        cut[3] = b'x';
        assert_eq!(FILES.parse_selector(&cut), sel(None, Some(Slot::A)));
    }

    #[test]
    fn longest_names_fit() {
        let long = "x".repeat(SELECTOR_LEN - OVERHEAD - 1);
        let files = SlotFiles::new(&long, "b");
        let s = sel(Some(Slot::A), Some(Slot::B));
        assert_eq!(files.parse_selector(&files.selector(s)), s);
        assert!(!SlotFiles::valid(""));
        assert!(!SlotFiles::valid("a\nb"));
        assert!(!SlotFiles::valid("a#b"));
    }

    #[test]
    #[should_panic(expected = "invalid slot file name")]
    fn too_long_names_are_refused() {
        let long = "x".repeat(SELECTOR_LEN - OVERHEAD);
        SlotFiles::new(&long, "b");
    }

    #[test]
    fn slots_name_each_other() {
        assert_eq!(Slot::A.other(), Slot::B);
        assert_eq!(Slot::B.other().index(), 0);
        assert_eq!(Slot::B.as_str(), "b");
    }

    #[test]
    fn normal_boot_runs_the_active_slot_and_writes_the_other() {
        for active in [Slot::A, Slot::B] {
            for trial in SLOTS {
                let boot = Boot::after_boot(false, sel(Some(active), trial));
                assert_eq!(boot.running, Running::Slot(active));
                assert!(!boot.trial);
                assert_eq!(boot.target(), active.other());
                assert!(boot.can_update());
                assert_eq!(
                    boot.tryboot_selector(),
                    sel(Some(active), Some(active.other()))
                );
            }
        }
    }

    #[test]
    fn tryboot_runs_the_trial_slot_as_a_trial() {
        let boot = Boot::after_boot(true, sel(Some(Slot::A), Some(Slot::B)));
        assert_eq!(boot.running, Running::Slot(Slot::B));
        assert!(boot.trial);
        assert!(!boot.can_update());
        assert_eq!(boot.label(), "slot b (trial)");
        // Never the running slot, even during the trial.
        assert_eq!(boot.target(), Slot::A);
    }

    #[test]
    fn tryboot_into_the_normal_slot_is_no_trial() {
        // A single-line selector: the bootloader started the normal slot.
        let boot = Boot::after_boot(true, sel(Some(Slot::A), Some(Slot::A)));
        assert_eq!(boot.running, Running::Slot(Slot::A));
        assert!(!boot.trial);
        assert_eq!(boot.target(), Slot::B);
        assert_eq!(boot.tryboot_selector(), sel(Some(Slot::A), Some(Slot::B)));
    }

    #[test]
    fn factory_image_keeps_the_active_slot() {
        let boot = Boot::after_boot(false, sel(None, Some(Slot::A)));
        assert_eq!(boot.running, Running::Factory);
        assert_eq!(boot.target(), Slot::B);
        assert_eq!(boot.tryboot_selector(), sel(None, Some(Slot::B)));
        // No slot for a tryboot boot: no trial.
        let boot = Boot::after_boot(true, sel(Some(Slot::A), None));
        assert_eq!(boot.running, Running::Factory);
        assert!(!boot.trial);
        assert_eq!(boot.target(), Slot::B);
        assert_eq!(boot.label(), "factory image");
        assert_eq!(Boot::after_boot(false, sel(None, None)).target(), Slot::B);
    }

    #[test]
    fn target_is_never_the_running_slot() {
        for tryboot in [false, true] {
            for active in SLOTS {
                for trial in SLOTS {
                    let boot = Boot::after_boot(tryboot, sel(active, trial));
                    assert_ne!(boot.running, Running::Slot(boot.target()), "{boot:?}");
                    if boot.running == Running::Factory {
                        assert_ne!(Some(boot.target()), boot.active, "{boot:?}");
                    }
                    // Arming a trial never changes the normal boot.
                    assert_eq!(boot.tryboot_selector().active, active);
                }
            }
        }
    }

    #[test]
    fn confirm_makes_the_trial_slot_active() {
        let mut boot = Boot::after_boot(true, sel(Some(Slot::A), Some(Slot::B)));
        assert_eq!(boot.confirm(), Ok(sel(Some(Slot::B), Some(Slot::A))));
        assert!(!boot.trial);
        assert_eq!(boot.active, Some(Slot::B));
        assert_eq!(boot.running, Running::Slot(Slot::B));
        assert_eq!(boot.label(), "slot b");
        assert!(boot.can_update());
        assert_eq!(boot.target(), Slot::A);
        // The next update needs no write before its tryboot.
        assert_eq!(boot.tryboot_selector(), sel(Some(Slot::B), Some(Slot::A)));
        // Only once.
        assert_eq!(boot.confirm(), Err(NotTrial));
    }

    #[test]
    fn confirm_needs_a_trial() {
        let mut normal = Boot::after_boot(false, sel(Some(Slot::A), Some(Slot::B)));
        assert_eq!(normal.confirm(), Err(NotTrial));
        assert_eq!(
            Boot::after_boot(true, sel(None, None)).confirm(),
            Err(NotTrial)
        );
    }

    #[test]
    fn running_names() {
        assert_eq!(Running::Slot(Slot::A).as_str(), "a");
        assert_eq!(Running::Factory.as_str(), "factory");
        assert_eq!(
            Boot::after_boot(false, sel(Some(Slot::A), None)).label(),
            "slot a"
        );
    }
}
