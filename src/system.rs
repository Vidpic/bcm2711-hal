//! System control: reboot, reboot into a partition, `tryboot`, power off.
//!
//! Each function does what Linux does before it restarts a Raspberry Pi:
//!
//! 1. runs the shutdown hooks registered with [`on_shutdown`] (quiesce
//!    DMA, USB, Ethernet, flush file systems, …),
//! 2. sets the firmware reboot flags if needed (`tryboot`) and tells the
//!    firmware a reboot is coming (`mailbox::notify_reboot`, as Linux'
//!    `rpi_firmware_notify_reboot` in `drivers/firmware/raspberrypi.c`),
//! 3. writes the boot partition into PM_RSTS and resets the chip through the
//!    PM watchdog ([`Watchdog::reset`], as Linux' `bcm2835_restart` and
//!    TF-A's `rpi3_watchdog_reset`).
//!
//! # What to quiesce before a reset
//!
//! The reset stops every bus master at once, so nothing is left running,
//! but some effects reach beyond the reset:
//!
//! - **Storage:** data still in a file system cache, a write buffer or the
//!   CPU's data cache is lost. Close files, flush the SD card driver, and
//!   make sure buffers written by DMA have completed.
//! - **USB device:** the host sees an unplug without a disconnect; harmless,
//!   but a clean `UsbDevice` shutdown is nicer.
//! - **Ethernet:** frames in flight are dropped; peers notice the link drop.
//! - **External hardware:** GPIOs float back to their reset pulls; drive
//!   board-level loads (motors, power stages) to their safe state first.
//!
//! Register a hook for each with [`on_shutdown`]; the functions here run them
//! in order before resetting.
//!
//! # Power off
//!
//! There is no real power switch: [`power_off`] resets into partition 63,
//! which the EEPROM bootloader treats as "halt". Depending on the bootloader
//! configuration (`eeprom-bootloader.adoc`, `bootflow-eeprom.adoc`), it then
//! powers the board off through the PMIC (`POWER_OFF_ON_HALT=1`,
//! `WAKE_ON_GPIO=0`) or waits in a low-power state until GPIO3 is pulled low
//! (`WAKE_ON_GPIO=1`, the default).

use crate::mailbox;
use crate::watchdog::{HALT_PARTITION, Watchdog};
use core::sync::atomic::{AtomicUsize, Ordering};

pub use crate::watchdog::ResetReason;

/// Maximum number of shutdown hooks.
pub const MAX_HOOKS: usize = 8;

static HOOKS: [AtomicUsize; MAX_HOOKS] = [const { AtomicUsize::new(0) }; MAX_HOOKS];

/// Firmware reboot flag: load `tryboot.txt` (or, with `tryboot_a_b=1` in
/// `autoboot.txt`, the `[tryboot]` partition) once on the next boot.
pub const REBOOT_FLAG_TRYBOOT: u32 = 1 << 0;

/// Errors of [`on_shutdown`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// All [`MAX_HOOKS`] slots are taken.
    TooManyHooks,
}

/// Registers `hook` to run before every reboot or power-off done through
/// this module. Hooks run in registration order, with interrupts as the
/// caller left them. They must not block for long and must not reboot.
pub fn on_shutdown(hook: fn()) -> Result<(), Error> {
    let f = hook as usize;
    for slot in &HOOKS {
        if slot
            .compare_exchange(0, f, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            return Ok(());
        }
    }
    Err(Error::TooManyHooks)
}

/// Runs the registered shutdown hooks once (they are removed).
pub fn run_shutdown_hooks() {
    for slot in &HOOKS {
        let f = slot.swap(0, Ordering::AcqRel);
        if f != 0 {
            // SAFETY: only `fn()` values are stored by `on_shutdown`.
            let hook: fn() = unsafe { core::mem::transmute::<usize, fn()>(f) };
            hook();
        }
    }
}

/// Common path: hooks, optional reboot flags, firmware notify, reset.
fn restart(wd: &mut Watchdog, partition: Option<u8>, flags: Option<u32>) -> ! {
    run_shutdown_hooks();
    if let Some(flags) = flags {
        // Linux ignores errors here too: an old firmware without the tag
        // still reboots, just without the flag.
        let _ = mailbox::set_reboot_flags(flags);
    }
    let _ = mailbox::notify_reboot();
    wd.reset(partition)
}

/// Reboots, booting the default partition (as `reboot` on Linux).
pub fn reboot(wd: &mut Watchdog) -> ! {
    restart(wd, None, None)
}

/// Reboots from `partition` (1-62; as `reboot N` on Linux). Numbers above
/// what the disk has can be matched with `[partition=N]` filters in the
/// bootloader configuration and remapped there. 63 means halt, see
/// [`power_off`].
pub fn reboot_to_partition(wd: &mut Watchdog, partition: u8) -> ! {
    restart(wd, Some(partition & 0x3F), None)
}

/// Reboots once with the `tryboot` flag set (as `reboot "N tryboot"` on
/// Linux): the next boot loads `tryboot.txt` instead of `config.txt`, or,
/// with `tryboot_a_b=1` in `autoboot.txt`, boots the partition given in its
/// `[tryboot]` section. The flag is cleared by that boot, so a crash or
/// reset afterwards falls back to the normal configuration.
///
/// `partition` 0 keeps the default selection (what A/B updates use).
pub fn tryboot(wd: &mut Watchdog, partition: u8) -> ! {
    let p = if partition == 0 {
        None
    } else {
        Some(partition & 0x3F)
    };
    restart(wd, p, Some(REBOOT_FLAG_TRYBOOT))
}

/// "Powers off": resets into the halt partition (63). What happens then
/// depends on `POWER_OFF_ON_HALT` / `WAKE_ON_GPIO` in the bootloader
/// configuration (see the module docs).
pub fn power_off(wd: &mut Watchdog) -> ! {
    restart(wd, Some(HALT_PARTITION), None)
}

/// Why the chip last reset (PM_RSTS).
pub fn reset_reason(wd: &Watchdog) -> ResetReason {
    wd.reset_reason()
}

#[cfg(test)]
mod tests {
    use super::*;

    static COUNT: AtomicUsize = AtomicUsize::new(0);

    fn bump() {
        COUNT.fetch_add(1, Ordering::Relaxed);
    }

    #[test]
    fn hooks_run_once() {
        on_shutdown(bump).unwrap();
        on_shutdown(bump).unwrap();
        run_shutdown_hooks();
        run_shutdown_hooks();
        assert_eq!(COUNT.load(Ordering::Relaxed), 2);
        for _ in 0..MAX_HOOKS {
            on_shutdown(bump).unwrap();
        }
        assert_eq!(on_shutdown(bump), Err(Error::TooManyHooks));
        run_shutdown_hooks();
    }
}
