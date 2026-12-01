//! PCIe 2.0 root complex (Broadcom STB "brcmstb" controller, one lane):
//! link bring-up, configuration space access, enumeration and BAR
//! assignment.
//!
//! On the Pi 4B the lane is wired to the VIA VL805 USB 3 controller
//! (1106:3483); on the CM4 it goes to the carrier board (an NVMe SSD, a
//! switch, a NIC, ...). The bring-up sequence and all register offsets
//! follow U-Boot's `drivers/pci/pcie_brcmstb.c` (BCM2711 path) and
//! `arch/arm/mach-bcm283x/include/mach/acpi/bcm2711.h`, cross-checked with
//! Linux `drivers/pci/controller/pcie-brcmstb.c`. The address windows are
//! those of the `pcie0` node in Linux' `bcm2711.dtsi`.
//!
//! ```ignore
//! let mut pcie = Pcie::new(p.PCIE, Config::default())?;      // link up
//! let mut devices = [None; 8];
//! let n = pcie.enumerate(&mut devices)?;                     // BARs assigned
//! for d in devices[..n].iter().flatten() { /* d.bars[0].cpu_address ... */ }
//! ```
//!
//! # Address windows
//!
//! - **Outbound** (CPU → PCIe, device registers): CPU 0x6_0000_0000 maps to
//!   PCI 0xF800_0000, 64 MiB ([`OUTBOUND_CPU`], [`OUTBOUND_PCI`],
//!   [`OUTBOUND_SIZE`]). The CPU window lies above 4 GiB, outside the `rt`
//!   identity map: [`Pcie::new`] maps the GiB at 0x6_0000_0000 as device
//!   memory through `rt::mmu::map_device_gib(24)` when the `rt` feature is
//!   on; without it, map that range yourself before touching BARs.
//! - **Inbound** (PCIe device DMA → RAM): PCI address = ARM physical
//!   address for the first 3 GiB ([`INBOUND_SIZE`]; the controller's
//!   wrapper cannot reach beyond, see the `dma-ranges` comment in
//!   `bcm2711.dtsi`). Use [`dma_address`]. Devices are not cache coherent:
//!   clean / invalidate buffers with [`crate::cache`] or put them in the
//!   non-cacheable `.dma` section.
//!
//!   Linux and NetBSD (`bcm2838_pcie.c`: "RPI4 limits PCIe DMA to the first
//!   3GB") use 3 GiB. FreeBSD (`bcm2838_pci.c`) reports data corruption
//!   above 960 MiB with its driver and limits PCIe DMA to
//!   [`DMA_CONSERVATIVE_LIMIT`] (a value taken from OpenBSD); Circle notes
//!   that targets at or above 0xC000_0000 may need bounce buffers. Keeping
//!   DMA buffers below 960 MiB (e.g. in `.dma`, which `link.x` places low)
//!   is the safe choice.
//!
//! # Cross-checks
//!
//! The sequence matches EDK2 (`Bcm2711PciHostBridgeLibConstructor.c`),
//! FreeBSD (`bcm2838_pci.c`), NetBSD (`bcm2838_pcie.c`) and Circle in the
//! points that matter: PERST#/INIT via RGR1_SW_INIT_1 (0x9210; FreeBSD
//! calls bit 0 "disable" and bit 1 "reset"), SerDes power-up through
//! HARD_DEBUG, link-up = PCIE_STATUS bits 0x30, RC-mode check bit 0x80,
//! root-port class code rewrite, little-endian BAR2. EDK2 sizes the inbound
//! window at 4 GiB as here (RC_BAR2 size code 0x11).
//!
//! CLKREQ#: EDK2, FreeBSD, NetBSD and Circle set
//! HARD_DEBUG.CLKREQ_DEBUG_ENABLE (bit 1, gate the reference clock with
//! CLKREQ#) unconditionally after link-up; U-Boot stopped doing so
//! because "a few PCIe cards don't attach anything to the CLKREQ# line",
//! and Linux enables it only for endpoints that advertise clock power
//! management. It is off by default here and can be enabled with
//! [`Config::clkreq_gating`] (only useful together with ASPM, which is not
//! advertised).
//!
//! # Limits
//!
//! - Interrupts: legacy INTx are GIC SPIs 175-178
//!   (`interrupt::Interrupt::PcieInta`..`PcieIntd`, register a handler
//!   directly); MSI and MSI-X go through the brcmstb MSI controller (GIC
//!   SPI 180), see [`msi`], [`Pcie::configure_msi`] and
//!   [`Pcie::configure_msix`]. 32 vectors, 64-bit MSI addresses only.
//! - No I/O space window: I/O BARs are reported but not assigned.
//! - All BARs, also 64-bit prefetchable ones, are placed in the single
//!   64 MiB window below 4 GiB on the PCI side.
//! - [`vl805_init`] only gets the VL805 running; the USB host stack on
//!   top is the `xhci` module (`xhci` feature).
//! - CM4: the carrier must provide the PCIe reference clock and wire
//!   PERST# (driven by the controller) and, if used, CLKREQ#. ASPM is not
//!   advertised (as in U-Boot), so CLKREQ# may be left unconnected.

mod config_space;
mod controller;
mod enumerate;
mod mdio;
mod msi_setup;
mod regs;
mod types;
mod vl805;
mod window;

/// Message signalled interrupts through the brcmstb MSI controller.
///
/// ```ignore
/// let mut pcie = Pcie::new(p.PCIE, Config::default())?;
/// let n = pcie.enumerate(&mut devices)?;
/// interrupt::init();
/// pcie.enable_msi();
/// pcie::msi::enable();
/// pcie::msi::register(0, on_nvme_completion);
/// pcie.configure_msix(&dev, 0, 0)?;   // or configure_msi(dev.bdf, 0)
/// interrupt::enable_irqs();
/// ```
///
/// The root complex catches memory writes to [`TARGET_ADDRESS`](msi::TARGET_ADDRESS) whose data
/// is 0x6540 + vector, latches the vector in its MSI status register and
/// raises GIC SPI 180. [`on_interrupt`](msi::on_interrupt) clears each latched vector and
/// then calls its handler, so an MSI arriving during the handler is not
/// lost.
///
/// The target address lies above 4 GiB (0xF_FFFF_FFFC, Linux
/// `BRCM_MSI_TARGET_ADDR_GT_4GB`): the inbound window covers PCI 0-4 GiB
/// (3 GiB rounded up), so a target below 4 GiB would collide with RAM.
/// Functions whose MSI capability has only 32-bit addresses can therefore
/// not use MSI here; MSI-X entries always take 64-bit addresses.
///
/// Controllers before revision 3.3 have 8 vectors in the CPU INTR2 block,
/// later ones 32 in their own block; [`Pcie::enable_msi`] picks by
/// [`Pcie::revision`] as Linux does (the BCM2711 is expected to have the
/// 32-vector block, which U-Boot's bring-up already masks).
pub mod msi;
#[cfg(test)]
mod tests;

pub use controller::Pcie;
pub use regs::{
    PCI_CAP_ID_EXP, PCI_CAP_ID_MSI, PCI_CAP_ID_MSIX, PCI_CLASS_BRIDGE_PCI,
    PCI_CLASS_SERIAL_USB_XHCI, PCI_CLASS_STORAGE_NVME,
};
pub use types::{Bar, Bdf, Config, Device, Error, LinkSpeed, LinkStatus};
pub use vl805::{VL805_FIRMWARE_REG, notify_xhci_reset, vl805_init};
pub use window::{
    DMA_CONSERVATIVE_LIMIT, INBOUND_SIZE, OUTBOUND_CPU, OUTBOUND_PCI, OUTBOUND_SIZE, cpu_address,
    dma_address, encode_ibar_size,
};
