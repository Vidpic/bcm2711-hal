//! Starting cores 1-3 (`rt` feature).
//!
//! The firmware's ARM stub parks cores 1-3 in EL2 in a WFE loop, each
//! polling its spin-table slot (core n at 0xD8 + 8 n). [`spawn`] writes the
//! address of the runtime's secondary entry there and wakes the core with
//! SEV. The core then drops to EL1, takes its stack from `link.x`
//! (`__stack_size` per core), installs the vectors, enables the MMU with the
//! shared tables and calls the closure.
//!
//! Core 3's slot (0xF0) overlaps the stub's magic word 0x5AFE570B, which
//! the firmware clears after reading it (`armstub8.S`); should it still be
//! set, [`spawn`] reports [`Error::NotParked`] for core 3.
//!
//! When the closure returns, the core waits in `WFE` (asleep, see
//! [`crate::power`]) until [`spawn`] gives it the next one; [`is_running`]
//! tells whether it is busy. [`park`] instead parks the calling core for
//! good.
//!
//! The closure is moved into a reserved area at the top of the core's stack
//! ([`MAX_CLOSURE_SIZE`]); capture large data by reference (`&'static`).
//!
//! Each core has its own GIC CPU interface and its own generic timer; call
//! `interrupt::init_core()` on the new core before using interrupts there.
//!
//! # Executors on several cores
//!
//! With the `embassy-executor` feature, `spawn_executor` starts an
//! `embassy::Executor` on a core. Every core runs its
//! own tasks; they talk through anything `Sync`, e.g. `embassy-sync`
//! channels and signals with a `CriticalSectionRawMutex` (the
//! `critical-section-impl` feature makes critical sections safe across
//! cores). A task woken from another core is picked up at once: the waker
//! sends `SEV`. Tasks can also be started on another core's executor with
//! the `SendSpawner` that `spawn_executor` hands back.

use crate::{arch, cache, rt};
use core::sync::atomic::{AtomicU8, Ordering};

/// Spin-table slot of core 0; core n polls `SPIN_TABLE + 8 n`.
const SPIN_TABLE: usize = 0xD8;

/// Parked by the firmware's spin table, never started.
const IDLE: u8 = 0;
/// `spawn` is releasing it from the spin table.
const STARTING: u8 = 1;
/// Running a closure.
const RUNNING: u8 = 2;
/// Waiting in Rust for the next closure.
const READY: u8 = 3;
/// `spawn` is writing the next closure.
const LOADING: u8 = 4;
/// The next closure is in place.
const LOADED: u8 = 5;

/// Bytes at the top of each core's stack reserved for the closure.
pub const MAX_CLOSURE_SIZE: usize = 4096;

static STATE: [AtomicU8; 4] = [
    AtomicU8::new(RUNNING),
    AtomicU8::new(IDLE),
    AtomicU8::new(IDLE),
    AtomicU8::new(IDLE),
];

/// Entry trampoline and closure pointer per core.
static mut ENTRY: [(usize, usize); 4] = [(0, 0); 4];

/// A core number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Core {
    /// Core 1.
    Core1 = 1,
    /// Core 2.
    Core2 = 2,
    /// Core 3.
    Core3 = 3,
}

/// Errors of [`spawn`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The core is busy with an earlier closure (or being started).
    AlreadyRunning,
    /// The closure (plus alignment) is larger than [`MAX_CLOSURE_SIZE`].
    ClosureTooLarge,
    /// The core did not report running within 500 ms (not parked in the
    /// spin table, e.g. `arm_64bit=0` or a custom armstub).
    Timeout,
    /// The core's spin-table slot is not zero, so the core is not waiting
    /// there (already released, or an armstub without a spin table).
    NotParked,
}

/// Index of the calling core (0-3).
pub fn current_core() -> usize {
    arch::core_id()
}

/// Whether `core` is running a closure.
pub fn is_running(core: Core) -> bool {
    matches!(
        STATE[core as usize].load(Ordering::Acquire),
        RUNNING | STARTING | LOADING | LOADED
    )
}

/// Whether `core` has finished its closure and waits for the next one.
pub fn is_ready(core: Core) -> bool {
    STATE[core as usize].load(Ordering::Acquire) == READY
}

/// Where the closure goes: the top of the core's stack, aligned down.
fn closure_slot(n: usize, size: usize, align: usize) -> usize {
    (rt::stack_top(n) - size) & !(align - 1)
}

/// Starts `core` running `f`, either released from the firmware's spin
/// table (first time) or woken from waiting for its next closure. The
/// closure is moved to the top of the core's stack. Waits until the core
/// has entered Rust (at most 500 ms) on the first start; later starts
/// return at once.
pub fn spawn<F>(core: Core, f: F) -> Result<(), Error>
where
    F: FnOnce() + Send + 'static,
{
    let n = core as usize;
    let size = core::mem::size_of::<F>();
    let align = core::mem::align_of::<F>().max(16);
    if size + align > MAX_CLOSURE_SIZE.min(rt::stack_size() / 4) {
        return Err(Error::ClosureTooLarge);
    }
    if STATE[n]
        .compare_exchange(READY, LOADING, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
    {
        // The core waits in `secondary_entry` with its MMU and caches on
        // (coherent), below the closure area.
        let slot = closure_slot(n, size, align);
        unsafe {
            core::ptr::write(slot as *mut F, f);
            ENTRY[n] = (trampoline::<F> as fn(usize) as usize, slot);
        }
        STATE[n].store(LOADED, Ordering::Release);
        arch::dsb();
        arch::sev();
        return Ok(());
    }
    if STATE[n]
        .compare_exchange(IDLE, STARTING, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return Err(Error::AlreadyRunning);
    }

    let release = SPIN_TABLE + 8 * n;
    // A parked core polls a zero slot (the firmware's armstub8 at 0xD8 +
    // 8 n, also what Circle checks before releasing a core).
    cache::clean_invalidate(release as *const u8, 8);
    if unsafe { core::ptr::read_volatile(release as *const u64) } != 0 {
        STATE[n].store(IDLE, Ordering::Release);
        return Err(Error::NotParked);
    }

    let slot = closure_slot(n, size, align);
    unsafe {
        core::ptr::write(slot as *mut F, f);
        ENTRY[n] = (trampoline::<F> as fn(usize) as usize, slot);
        // The stack starts below the closure area, so later closures can
        // be written there while the core waits in `secondary_entry`.
        rt::__bcm2711_core_stack[n] = (rt::stack_top(n) - MAX_CLOSURE_SIZE) as u64;
    }
    // The new core starts with its MMU (and so its caches) off: everything
    // it reads before enabling them must be in RAM.
    cache::clean(slot as *const u8, size.max(1));
    let entry = &raw const ENTRY;
    cache::clean(
        entry as *const u8,
        core::mem::size_of_val(unsafe { &*entry }),
    );
    let stacks = &raw const rt::__bcm2711_core_stack;
    cache::clean(
        stacks as *const u8,
        core::mem::size_of_val(unsafe { &*stacks }),
    );

    unsafe extern "C" {
        fn __bcm2711_secondary_start();
    }
    unsafe {
        core::ptr::write_volatile(
            release as *mut u64,
            __bcm2711_secondary_start as unsafe extern "C" fn() as usize as u64,
        )
    };
    cache::clean(release as *const u8, 8);

    // Repeat SEV while waiting: cheap, and covers a core that was not yet
    // in WFE when the first event went out.
    let start = crate::arch_timer::now();
    while STATE[n].load(Ordering::Acquire) == STARTING {
        arch::sev();
        if crate::arch_timer::now() - start > crate::arch_timer::Duration::millis(500) {
            return Err(Error::Timeout);
        }
        core::hint::spin_loop();
    }
    Ok(())
}

fn trampoline<F: FnOnce()>(closure: usize) {
    let f = unsafe { core::ptr::read(closure as *mut F) };
    f()
}

/// Called by the runtime on a secondary core with the MMU on. Runs the
/// closure, then waits for the next one.
pub(crate) fn secondary_entry(core: usize) -> ! {
    loop {
        let (entry, arg) = unsafe { ENTRY[core] };
        STATE[core].store(RUNNING, Ordering::Release);
        let entry: fn(usize) = unsafe { core::mem::transmute(entry) };
        entry(arg);
        STATE[core].store(READY, Ordering::Release);
        while STATE[core].load(Ordering::Acquire) != LOADED {
            crate::power::wait_for_event();
        }
    }
}

/// Parks the calling core for good.
pub fn park() -> ! {
    loop {
        arch::wfe();
    }
}

/// Starts an [`Executor`](crate::embassy::Executor) on `core` (made with
/// `executor`, e.g. `Executor::new`) and calls `init` there with its
/// spawner. Returns a `SendSpawner` for that executor, to spawn further
/// tasks onto it from any core. The executor runs forever, so the core
/// cannot be given another closure afterwards.
#[cfg(feature = "embassy-executor")]
pub fn spawn_executor(
    core: Core,
    executor: fn() -> crate::embassy::Executor,
    init: impl FnOnce(embassy_executor::Spawner) + Send + 'static,
) -> Result<embassy_executor::SendSpawner, Error> {
    use core::cell::Cell;
    use core::mem::MaybeUninit;
    use critical_section::Mutex;
    use embassy_executor::SendSpawner;

    static mut EXECUTORS: [MaybeUninit<crate::embassy::Executor>; 4] =
        [const { MaybeUninit::uninit() }; 4];
    static SPAWNERS: [Mutex<Cell<Option<SendSpawner>>>; 4] =
        [const { Mutex::new(Cell::new(None)) }; 4];

    let n = core as usize;
    critical_section::with(|cs| SPAWNERS[n].borrow(cs).set(None));
    spawn(core, move || {
        // SAFETY: slot n is only touched by core n, once: the executor
        // never returns, so the core cannot be spawned again.
        let slot = unsafe {
            &mut *(&raw mut EXECUTORS)
                .cast::<MaybeUninit<crate::embassy::Executor>>()
                .add(n)
        };
        let ex = slot.write(executor());
        ex.run(move |spawner| {
            critical_section::with(|cs| SPAWNERS[n].borrow(cs).set(Some(spawner.make_send())));
            init(spawner);
        })
    })?;
    let start = crate::arch_timer::now();
    loop {
        if let Some(s) = critical_section::with(|cs| SPAWNERS[n].borrow(cs).get()) {
            return Ok(s);
        }
        if crate::arch_timer::now() - start > crate::arch_timer::Duration::millis(500) {
            return Err(Error::Timeout);
        }
        core::hint::spin_loop();
    }
}
