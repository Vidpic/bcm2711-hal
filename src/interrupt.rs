//! Interrupts: the GIC-400 interrupt controller, interrupt ids and handler
//! registration.
//!
//! The BCM2711 routes every interrupt source through an ARM GIC-400 (GICv2,
//! 4 CPUs, 192 SPIs, so ids 0-223):
//!
//! | GIC ids  | Sources |
//! |----------|---------|
//! | 0-15     | SGIs (software generated, inter-core) |
//! | 26-31    | per-core PPIs: generic timers, legacy IRQ/FIQ |
//! | 32-53    | ARM-local: core mailboxes, PMUs, AXI error, local timer |
//! | 64-79    | ARMC: ARM timer, doorbells, software interrupts |
//! | 96-159   | VideoCore peripherals (id = 96 + VC IRQ number) |
//! | 160-216  | ETH_PCIe block: GENET, PCIe, xHCI, AVS |
//!
//! ```no_run
//! use bcm2711_hal::interrupt::{self, Interrupt};
//!
//! fn on_timer() { /* clear the source, do work */ }
//!
//! interrupt::init();
//! interrupt::register(Interrupt::SystemTimer1, on_timer);
//! interrupt::enable(Interrupt::SystemTimer1);
//! interrupt::enable_irqs();
//! ```
//!
//! The `rt` IRQ vector calls [`dispatch`], which acknowledges the highest
//! priority pending interrupt, runs its handler with IRQs still masked (no
//! nesting) and signals end of interrupt. Handlers must clear the source
//! (level-triggered interrupts fire again otherwise). An interrupt without
//! a handler is disabled and counted in [`unhandled_count`].
//!
//! # Shared lines
//!
//! Several VideoCore lines are OR-ed:
//!
//! - [`Interrupt::Gpio0`]-[`Interrupt::Gpio3`]: bank 0 (GPIO 0-27), bank 1
//!   (GPIO 28-45), bank 2 (GPIO 46-57), and any GPIO, as in Linux'
//!   `pinctrl-bcm2835`. Find the pin with `gpio::bank::events`.
//! - [`Interrupt::I2c`], [`Interrupt::Spi`], [`Interrupt::Uart`]: see
//!   [`pactl_status`] for which controller fired.
//! - [`Interrupt::Aux`]: mini UART, SPI1, SPI2; see [`aux_status`].
//! - [`Interrupt::Dma7And8`], [`Interrupt::Dma9And10`],
//!   [`Interrupt::PixelValve1And4`], [`Interrupt::Emmc`]: read the
//!   peripherals' own status registers.
//!
//! # Security state
//!
//! The firmware's ARM stub hands over in non-secure EL2 and has already put
//! all interrupts into group 1. The non-secure view then hides the group
//! registers, and writing 1 to GICD_CTLR / GICC_CTLR enables group 1. If
//! the stub is bypassed and the program runs secure, the same writes put
//! all interrupts into group 0 and enable that instead, so [`init`] works
//! in both cases.

use crate::arch;
use crate::pac::{GIC, Mmio, Peripheral};
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

/// Number of interrupt ids of the GIC-400 on the BCM2711.
pub const NUM_IRQS: usize = 224;

const GICD: usize = 0x1000;
const GICC: usize = 0x2000;

const GICD_CTLR: usize = GICD;
const GICD_IGROUPR: usize = GICD + 0x080;
const GICD_ISENABLER: usize = GICD + 0x100;
const GICD_ICENABLER: usize = GICD + 0x180;
const GICD_ISPENDR: usize = GICD + 0x200;
const GICD_ICPENDR: usize = GICD + 0x280;
const GICD_ISACTIVER: usize = GICD + 0x300;
const GICD_ICACTIVER: usize = GICD + 0x380;
const GICD_IPRIORITYR: usize = GICD + 0x400;
const GICD_ITARGETSR: usize = GICD + 0x800;
const GICD_ICFGR: usize = GICD + 0xC00;
const GICD_SGIR: usize = GICD + 0xF00;

const GICC_CTLR: usize = GICC;
const GICC_PMR: usize = GICC + 0x004;
const GICC_BPR: usize = GICC + 0x008;
const GICC_IAR: usize = GICC + 0x00C;
const GICC_EOIR: usize = GICC + 0x010;

/// Priority given to every interrupt by [`init`] (lower is more urgent).
pub const DEFAULT_PRIORITY: u8 = 0xA0;

/// PACTL_CS: summary of the OR-ed SPI/I2C/UART interrupts.
const PACTL_CS: usize = 0xFE20_4E00;
/// AUX_IRQ: summary of the AUX interrupt.
const AUX_IRQ: usize = 0xFE21_5000;
/// ARMC SWIRQ_SET / SWIRQ_CLEAR.
const SWIRQ_SET: usize = 0xFE00_B3F0;
const SWIRQ_CLEAR: usize = 0xFE00_B3F4;

fn gic() -> Mmio {
    GIC::regs()
}

/// A GIC interrupt id (0-223).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IrqId(pub u16);

impl IrqId {
    /// Software generated interrupt `n` (0-15).
    pub const fn sgi(n: u8) -> Self {
        Self((n & 0xF) as u16)
    }

    /// The id of VideoCore peripheral IRQ `n` (0-63, datasheet table 102).
    pub const fn videocore(n: u8) -> Self {
        Self(96 + (n & 63) as u16)
    }

    /// The id of ETH_PCIe L2 IRQ `n` (0-56, datasheet table 103).
    pub const fn eth_pcie(n: u8) -> Self {
        Self(160 + n as u16)
    }

    /// Whether this is an SGI (0-15).
    pub const fn is_sgi(self) -> bool {
        self.0 < 16
    }

    /// Whether this is a per-core PPI or SGI (0-31, banked per core).
    pub const fn is_banked(self) -> bool {
        self.0 < 32
    }

    /// Whether the id exists.
    pub const fn is_valid(self) -> bool {
        (self.0 as usize) < NUM_IRQS
    }
}

impl From<Interrupt> for IrqId {
    fn from(i: Interrupt) -> Self {
        IrqId(i as u16)
    }
}

/// Named interrupt sources, with their GIC ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u16)]
#[allow(missing_docs)]
pub enum Interrupt {
    // --- PPIs (per core) ---
    /// EL2 physical timer.
    HypervisorTimer = 26,
    /// Virtual timer.
    VirtualTimer = 27,
    /// Legacy interrupt controller FIQ output.
    LegacyFiq = 28,
    /// Secure physical timer.
    SecurePhysicalTimer = 29,
    /// Non-secure EL1 physical timer (`arch_timer::PhysicalTimer`).
    PhysicalTimer = 30,
    /// Legacy interrupt controller IRQ output.
    LegacyIrq = 31,

    // --- ARM-local (id 32 + 4 * core + mailbox) ---
    Core0Mailbox0 = 32,
    Core0Mailbox1 = 33,
    Core0Mailbox2 = 34,
    Core0Mailbox3 = 35,
    Core1Mailbox0 = 36,
    Core1Mailbox1 = 37,
    Core1Mailbox2 = 38,
    Core1Mailbox3 = 39,
    Core2Mailbox0 = 40,
    Core2Mailbox1 = 41,
    Core2Mailbox2 = 42,
    Core2Mailbox3 = 43,
    Core3Mailbox0 = 44,
    Core3Mailbox1 = 45,
    Core3Mailbox2 = 46,
    Core3Mailbox3 = 47,
    Pmu0 = 48,
    Pmu1 = 49,
    Pmu2 = 50,
    Pmu3 = 51,
    /// AXI error reported by the L2 cache.
    AxiError = 52,
    /// ARM-local timer (`arm_local::LocalTimer`).
    LocalTimer = 53,

    // --- ARMC (id 64 + n) ---
    /// SP804-style ARM timer (`arm_timer`).
    ArmTimer = 64,
    ArmMailbox = 65,
    Doorbell0 = 66,
    Doorbell1 = 67,
    Vpu0Halted = 68,
    Vpu1Halted = 69,
    ArmAddressError = 70,
    ArmAxiError = 71,
    SoftwareInterrupt0 = 72,
    SoftwareInterrupt1 = 73,
    SoftwareInterrupt2 = 74,
    SoftwareInterrupt3 = 75,
    SoftwareInterrupt4 = 76,
    SoftwareInterrupt5 = 77,
    SoftwareInterrupt6 = 78,
    SoftwareInterrupt7 = 79,

    // --- VideoCore peripherals (id 96 + n) ---
    /// System timer compare 0 (used by the VideoCore).
    SystemTimer0 = 96,
    /// System timer compare 1 (`timer::Alarm1`).
    SystemTimer1 = 97,
    /// System timer compare 2 (used by the VideoCore).
    SystemTimer2 = 98,
    /// System timer compare 3 (`timer::Alarm3`).
    SystemTimer3 = 99,
    H264_0 = 100,
    H264_1 = 101,
    H264_2 = 102,
    Jpeg = 103,
    Isp = 104,
    /// DWC2 USB OTG controller.
    Usb = 105,
    V3d = 106,
    Transposer = 107,
    MulticoreSync0 = 108,
    MulticoreSync1 = 109,
    MulticoreSync2 = 110,
    MulticoreSync3 = 111,
    Dma0 = 112,
    Dma1 = 113,
    Dma2 = 114,
    Dma3 = 115,
    Dma4 = 116,
    Dma5 = 117,
    Dma6 = 118,
    /// DMA channels 7 and 8 (shared line).
    Dma7And8 = 119,
    /// DMA channels 9 and 10 (shared line).
    Dma9And10 = 120,
    Dma11 = 121,
    Dma12 = 122,
    Dma13 = 123,
    Dma14 = 124,
    /// Mini UART, SPI1, SPI2 (see [`aux_status`]).
    Aux = 125,
    Arm = 126,
    Dma15 = 127,
    HdmiCec = 128,
    Hvs = 129,
    Rpivid = 130,
    Sdc = 131,
    Dsi0 = 132,
    PixelValve2 = 133,
    Camera0 = 134,
    Camera1 = 135,
    Hdmi0 = 136,
    Hdmi1 = 137,
    PixelValve3 = 138,
    /// BSC/SPI slave.
    SpiBscSlave = 139,
    Dsi1 = 140,
    PixelValve0 = 141,
    PixelValve1And4 = 142,
    Cpr = 143,
    Smi = 144,
    /// GPIO bank 0 (GPIO 0-27).
    Gpio0 = 145,
    /// GPIO bank 1 (GPIO 28-45).
    Gpio1 = 146,
    /// GPIO bank 2 (GPIO 46-57).
    Gpio2 = 147,
    /// Any GPIO.
    Gpio3 = 148,
    /// All BSC I2C masters (see [`pactl_status`]).
    I2c = 149,
    /// All SPI masters (see [`pactl_status`]).
    Spi = 150,
    /// PCM / I2S.
    Pcm = 151,
    SdHost = 152,
    /// All PL011 UARTs (see [`pactl_status`]).
    Uart = 153,
    /// OR of all ETH_PCIe L2 interrupts.
    EthPcie = 154,
    Vec = 155,
    Cpg = 156,
    /// RNG200.
    Rng = 157,
    /// EMMC and EMMC2.
    Emmc = 158,
    EthPcieSecure = 159,

    // --- ETH_PCIe L2 (id 160 + n) ---
    Avs = 169,
    PcieInta = 175,
    PcieIntb = 176,
    PcieIntc = 177,
    PcieIntd = 178,
    PcieMsi = 180,
    /// GENET interrupt A (default queue, MDIO, link).
    Genet0A = 189,
    /// GENET interrupt B (priority queues).
    Genet0B = 190,
    /// VL805 / xHCI USB 3 host on the Pi 4 (not wired on the CM4).
    UsbXhci = 208,
}

impl Interrupt {
    /// GIC id.
    pub const fn id(self) -> IrqId {
        IrqId(self as u16)
    }

    /// The interrupt of ARM-local mailbox `mailbox` (0-3) of `core` (0-3).
    pub const fn core_mailbox(core: usize, mailbox: usize) -> IrqId {
        IrqId(32 + 4 * (core as u16 & 3) + (mailbox as u16 & 3))
    }
}

/// Edge or level triggering of an SPI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Trigger {
    /// Active while the source is high (default for all peripherals).
    Level,
    /// Latched on the rising edge.
    Edge,
}

/// Target of an SGI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SgiTarget {
    /// The cores in the mask (bit n = core n).
    Cores(u8),
    /// All cores except the caller.
    AllOthers,
    /// The calling core.
    Myself,
}

// ---------------------------------------------------------------------------
// Register index math (pure, host-tested)

/// Register offset and bit of `id` in a one-bit-per-id bank at `base`.
const fn bit_reg(base: usize, id: u16) -> (usize, u32) {
    (base + 4 * (id as usize / 32), 1 << (id % 32))
}

/// Register offset and shift of `id` in a two-bit-per-id bank (ICFGR).
const fn cfg_reg(id: u16) -> (usize, u32) {
    (GICD_ICFGR + 4 * (id as usize / 16), 2 * (id as u32 % 16))
}

/// Register offset and shift of `id` in a byte-per-id bank.
const fn byte_reg(base: usize, id: u16) -> (usize, u32) {
    (base + (id as usize & !3), 8 * (id as u32 % 4))
}

/// GICD_SGIR value.
const fn sgir(id: u8, target: SgiTarget) -> u32 {
    let (filter, list) = match target {
        SgiTarget::Cores(mask) => (0, mask as u32),
        SgiTarget::AllOthers => (1, 0),
        SgiTarget::Myself => (2, 0),
    };
    filter << 24 | list << 16 | (id as u32 & 0xF)
}

// ---------------------------------------------------------------------------
// GIC control

/// Initialises the distributor and the calling core's CPU interface: all
/// SPIs disabled, level-triggered, priority [`DEFAULT_PRIORITY`], routed to
/// the calling core. Call once, on the boot core, before enabling
/// interrupts. Does not unmask IRQs on the CPU (see [`enable_irqs`]).
pub fn init() {
    let g = gic();
    let me = 1u32 << arch::core_id();
    g.write(GICD_CTLR, 0);
    for reg in 1..NUM_IRQS / 32 {
        g.write(GICD_ICENABLER + 4 * reg, 0xFFFF_FFFF);
        g.write(GICD_ICPENDR + 4 * reg, 0xFFFF_FFFF);
        g.write(GICD_ICACTIVER + 4 * reg, 0xFFFF_FFFF);
        // Group 0 if secure; write-ignored (group 1 from the stub) if not.
        g.write(GICD_IGROUPR + 4 * reg, 0);
    }
    let prio = u32::from_ne_bytes([DEFAULT_PRIORITY; 4]);
    let target = me * 0x0101_0101;
    for reg in 8..NUM_IRQS / 4 {
        g.write(GICD_IPRIORITYR + 4 * reg, prio);
        g.write(GICD_ITARGETSR + 4 * reg, target);
    }
    for reg in 2..NUM_IRQS / 16 {
        g.write(GICD_ICFGR + 4 * reg, 0);
    }
    init_core();
    g.write(GICD_CTLR, 1);
}

/// Initialises the calling core's banked SGIs/PPIs and CPU interface. Done
/// by [`init`] for the boot core; call it on every other core that takes
/// interrupts (e.g. at the start of a `multicore::spawn` closure).
pub fn init_core() {
    let g = gic();
    g.write(GICD_ICENABLER, 0xFFFF_FFFF);
    g.write(GICD_ICPENDR, 0xFFFF_FFFF);
    g.write(GICD_ICACTIVER, 0xFFFF_FFFF);
    g.write(GICD_IGROUPR, 0);
    let prio = u32::from_ne_bytes([DEFAULT_PRIORITY; 4]);
    for reg in 0..8 {
        g.write(GICD_IPRIORITYR + 4 * reg, prio);
    }
    g.write(GICC_PMR, 0xFF);
    g.write(GICC_BPR, 0);
    // Bit 0 enables signalling (EnableGrp1 in the Non-secure copy, which
    // the armstub leaves us; EnableGrp0 if running Secure). Bits 5/6 are
    // the FIQ/IRQ bypass disables for that group (GICv2 architecture
    // spec IHI 0048B, tables 4-30 and 4-31), so the legacy IRQ/FIQ
    // lines can't reach the core around the GIC.
    g.write(GICC_CTLR, 1 | 1 << 5 | 1 << 6);
}

/// Enables `irq`. SGIs/PPIs are enabled for the calling core only.
pub fn enable(irq: impl Into<IrqId>) {
    let (off, bit) = bit_reg(GICD_ISENABLER, irq.into().0);
    gic().write(off, bit);
}

/// Disables `irq`.
pub fn disable(irq: impl Into<IrqId>) {
    let (off, bit) = bit_reg(GICD_ICENABLER, irq.into().0);
    gic().write(off, bit);
    arch::dsb();
}

/// Whether `irq` is enabled.
pub fn is_enabled(irq: impl Into<IrqId>) -> bool {
    let (off, bit) = bit_reg(GICD_ISENABLER, irq.into().0);
    gic().read(off) & bit != 0
}

/// Whether `irq` is pending.
pub fn is_pending(irq: impl Into<IrqId>) -> bool {
    let (off, bit) = bit_reg(GICD_ISPENDR, irq.into().0);
    gic().read(off) & bit != 0
}

/// Whether `irq` is active (being handled).
pub fn is_active(irq: impl Into<IrqId>) -> bool {
    let (off, bit) = bit_reg(GICD_ISACTIVER, irq.into().0);
    gic().read(off) & bit != 0
}

/// Makes `irq` pending by software (not for SGIs, see [`send_sgi`]).
pub fn pend(irq: impl Into<IrqId>) {
    let (off, bit) = bit_reg(GICD_ISPENDR, irq.into().0);
    gic().write(off, bit);
}

/// Clears a pending `irq` (edge-triggered; a level source re-pends).
pub fn unpend(irq: impl Into<IrqId>) {
    let (off, bit) = bit_reg(GICD_ICPENDR, irq.into().0);
    gic().write(off, bit);
}

/// Sets the priority of `irq` (0 = most urgent). The GIC implements the
/// upper bits only; in the non-secure view the value is shifted, so keep
/// to multiples of 0x10.
pub fn set_priority(irq: impl Into<IrqId>, priority: u8) {
    let (off, shift) = byte_reg(GICD_IPRIORITYR, irq.into().0);
    critical_section::with(|_| gic().modify(off, 0xFF << shift, (priority as u32) << shift));
}

/// Priority of `irq`.
pub fn priority(irq: impl Into<IrqId>) -> u8 {
    let (off, shift) = byte_reg(GICD_IPRIORITYR, irq.into().0);
    (gic().read(off) >> shift) as u8
}

/// Routes the SPI `irq` to the cores in `cores` (bit n = core n). Has no
/// effect on SGIs and PPIs.
pub fn set_targets(irq: impl Into<IrqId>, cores: u8) {
    let id = irq.into().0;
    if id < 32 {
        return;
    }
    let (off, shift) = byte_reg(GICD_ITARGETSR, id);
    critical_section::with(|_| gic().modify(off, 0xFF << shift, (cores as u32 & 0xF) << shift));
}

/// Cores the SPI `irq` is routed to.
pub fn targets(irq: impl Into<IrqId>) -> u8 {
    let (off, shift) = byte_reg(GICD_ITARGETSR, irq.into().0);
    (gic().read(off) >> shift) as u8
}

/// Sets level or edge triggering of the SPI `irq`. Change it only while
/// the interrupt is disabled.
pub fn set_trigger(irq: impl Into<IrqId>, trigger: Trigger) {
    let id = irq.into().0;
    if id < 32 {
        return;
    }
    let (off, shift) = cfg_reg(id);
    let v = match trigger {
        Trigger::Level => 0,
        Trigger::Edge => 0b10,
    };
    critical_section::with(|_| gic().modify(off, 0b11 << shift, v << shift));
}

/// Sends SGI `id` (0-15) to `target`.
pub fn send_sgi(id: u8, target: SgiTarget) {
    arch::dsb();
    gic().write(GICD_SGIR, sgir(id, target));
}

// ---------------------------------------------------------------------------
// CPU IRQ mask

/// Unmasks IRQs on the calling core.
pub fn enable_irqs() {
    arch::irq_enable();
}

/// Masks IRQs on the calling core.
pub fn disable_irqs() {
    arch::irq_disable();
}

/// Runs `f` with IRQs and FIQs masked on the calling core (other cores
/// keep running; use `critical_section` to exclude them too).
pub fn free<R>(f: impl FnOnce() -> R) -> R {
    let daif = arch::irq_save();
    let r = f();
    arch::irq_restore(daif);
    r
}

// ---------------------------------------------------------------------------
// Handlers

/// A handler entry: function pointer (0 = none) and its argument.
struct Slot {
    func: AtomicUsize,
    arg: AtomicUsize,
}

#[allow(clippy::declare_interior_mutable_const)]
const EMPTY: Slot = Slot {
    func: AtomicUsize::new(0),
    arg: AtomicUsize::new(0),
};

static HANDLERS: [Slot; NUM_IRQS] = [EMPTY; NUM_IRQS];
static UNHANDLED: AtomicU32 = AtomicU32::new(0);

fn call_plain(arg: usize) {
    // SAFETY: stored by `register` from a `fn()`.
    let f: fn() = unsafe { core::mem::transmute::<usize, fn()>(arg) };
    f()
}

/// Installs `handler` for `irq`, replacing any previous one. Does not
/// enable the interrupt.
pub fn register(irq: impl Into<IrqId>, handler: fn()) {
    register_with_arg(irq, call_plain, handler as usize);
}

/// Installs `handler` for `irq`, called with `arg` (e.g. a pointer to a
/// driver's state or a channel number).
///
/// Replacing the handler of an interrupt that may be running on another
/// core at that moment can hand the old function the new argument;
/// disable the interrupt around such changes.
pub fn register_with_arg(irq: impl Into<IrqId>, handler: fn(usize), arg: usize) {
    let id = irq.into().0 as usize;
    if id >= NUM_IRQS {
        return;
    }
    critical_section::with(|_| {
        HANDLERS[id].func.store(0, Ordering::Release);
        HANDLERS[id].arg.store(arg, Ordering::Release);
        HANDLERS[id].func.store(handler as usize, Ordering::Release);
    });
}

/// Removes the handler of `irq` (and disables it).
pub fn unregister(irq: impl Into<IrqId>) {
    let id = irq.into();
    disable(id);
    if (id.0 as usize) < NUM_IRQS {
        HANDLERS[id.0 as usize].func.store(0, Ordering::Release);
    }
}

/// Number of interrupts taken without a handler (each was disabled).
pub fn unhandled_count() -> u32 {
    UNHANDLED.load(Ordering::Relaxed)
}

/// Handles one pending interrupt: acknowledge, run the handler, end of
/// interrupt. The SGI source core is not passed to handlers; send that
/// through a mailbox or shared memory if needed. Called from the `rt` IRQ
/// vector; call it yourself only from a custom `IrqHandler`.
pub fn dispatch() {
    let g = gic();
    let iar = g.read(GICC_IAR);
    let id = (iar & 0x3FF) as usize;
    if id >= 1020 {
        // Spurious: nothing to acknowledge.
        return;
    }
    match HANDLERS.get(id) {
        Some(slot) => {
            let func = slot.func.load(Ordering::Acquire);
            if func != 0 {
                let arg = slot.arg.load(Ordering::Acquire);
                // SAFETY: stored by `register_with_arg` from a `fn(usize)`.
                let f: fn(usize) = unsafe { core::mem::transmute::<usize, fn(usize)>(func) };
                f(arg);
            } else {
                disable(IrqId(id as u16));
                UNHANDLED.fetch_add(1, Ordering::Relaxed);
            }
        }
        None => {
            UNHANDLED.fetch_add(1, Ordering::Relaxed);
        }
    }
    g.write(GICC_EOIR, iar);
}

// ---------------------------------------------------------------------------
// Summary registers of shared lines

/// Interrupt summary of the shared SPI/I2C/UART lines (PACTL_CS).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PactlStatus(pub u32);

impl PactlStatus {
    /// Whether SPI `n` (0-6; 1 and 2 are the AUX SPIs) is interrupting.
    pub const fn spi(self, n: u8) -> bool {
        n < 7 && self.0 & (1 << n) != 0
    }

    /// Whether BSC (I2C) master `n` (0-7) is interrupting.
    pub const fn i2c(self, n: u8) -> bool {
        n < 8 && self.0 & (1 << (8 + n)) != 0
    }

    /// Whether PL011 UART `n` (0, 2, 3, 4, 5) is interrupting.
    pub const fn uart(self, n: u8) -> bool {
        let bit = match n {
            0 => 20,
            2 => 19,
            3 => 18,
            4 => 17,
            5 => 16,
            _ => return false,
        };
        self.0 & (1 << bit) != 0
    }
}

/// Reads PACTL_CS (0x7E20_4E00): which SPI, I2C and UART controllers are
/// behind [`Interrupt::Spi`], [`Interrupt::I2c`] and [`Interrupt::Uart`].
pub fn pactl_status() -> PactlStatus {
    // SAFETY: read-only access to a status register.
    PactlStatus(unsafe { core::ptr::read_volatile(PACTL_CS as *const u32) } & 0x1F_FF7F)
}

/// AUX_IRQ bits behind [`Interrupt::Aux`]: bit 0 mini UART, bit 1 SPI1,
/// bit 2 SPI2.
pub fn aux_status() -> u32 {
    // SAFETY: read-only access to a status register.
    unsafe { core::ptr::read_volatile(AUX_IRQ as *const u32) & 0b111 }
}

/// Raises (`true`) or clears ARMC software interrupt `n` (0-7, ids
/// [`Interrupt::SoftwareInterrupt0`] + n). Stays raised until cleared.
pub fn set_software_interrupt(n: u8, raised: bool) {
    let reg = if raised { SWIRQ_SET } else { SWIRQ_CLEAR };
    // SAFETY: write-1-to-set/clear register; other bits are unaffected.
    unsafe { core::ptr::write_volatile(reg as *mut u32, 1 << (n & 7)) };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids() {
        assert_eq!(Interrupt::SystemTimer1.id(), IrqId::videocore(1));
        assert_eq!(Interrupt::Gpio0.id(), IrqId::videocore(49));
        assert_eq!(Interrupt::Uart.id(), IrqId::videocore(57));
        assert_eq!(Interrupt::Rng.id(), IrqId::videocore(61));
        assert_eq!(Interrupt::Genet0A.id(), IrqId::eth_pcie(29));
        assert_eq!(Interrupt::UsbXhci.id(), IrqId::eth_pcie(48));
        assert_eq!(Interrupt::core_mailbox(1, 2), IrqId(38));
        assert!(IrqId(223).is_valid() && !IrqId(224).is_valid());
    }

    #[test]
    fn register_math() {
        assert_eq!(bit_reg(GICD_ISENABLER, 97), (GICD_ISENABLER + 12, 1 << 1));
        assert_eq!(cfg_reg(97), (GICD_ICFGR + 24, 2));
        assert_eq!(byte_reg(GICD_IPRIORITYR, 97), (GICD_IPRIORITYR + 96, 8));
        assert_eq!(sgir(3, SgiTarget::Cores(0b10)), 0x0002_0003);
        assert_eq!(sgir(1, SgiTarget::AllOthers), 0x0100_0001);
        assert_eq!(sgir(1, SgiTarget::Myself), 0x0200_0001);
    }

    #[test]
    fn pactl() {
        let s = PactlStatus(1 << 20 | 1 << 9 | 1);
        assert!(s.uart(0) && !s.uart(2));
        assert!(s.i2c(1) && !s.i2c(0));
        assert!(s.spi(0) && !s.spi(3));
    }
}
