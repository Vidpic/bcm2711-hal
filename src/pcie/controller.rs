//! The root complex handle: reset, link bring-up and shutdown.

use super::mdio::set_ssc;
use super::regs::*;
use super::window::round_pow2;
use super::{
    Config, Error, INBOUND_SIZE, LinkSpeed, LinkStatus, OUTBOUND_CPU, OUTBOUND_PCI, OUTBOUND_SIZE,
    encode_ibar_size,
};
use crate::arch_timer::{self, Duration};
use crate::pac::{self, Mmio, Peripheral};

/// The PCIe root complex, link up.
#[derive(Debug)]
pub struct Pcie {
    _pcie: pac::PCIE,
    pub(super) regs: Mmio,
    link: LinkStatus,
    pub(super) revision: u32,
    pub(super) msi: bool,
}

pub(super) fn wait(d: Duration) {
    arch_timer::wait(d);
}

impl Pcie {
    /// Resets and configures the controller, releases PERST# and waits for
    /// the link (U-Boot `brcm_pcie_probe`, BCM2711 path):
    ///
    /// 1. assert bridge reset (RGR1_SW_INIT_1.INIT) and PERST#, 100 µs,
    ///    release bridge reset,
    /// 2. power up the SerDes (clear HARD_DEBUG.SERDES_IDDQ), 100 µs,
    /// 3. MISC_CTRL: SCB access, UR on config reads of absent devices,
    ///    RCB/MPS mode, 128-byte bursts, SCB0 size = inbound window,
    /// 4. disable RC BAR1/BAR3, mask and clear MSIs,
    /// 5. inbound window RC_BAR2: offset 0, 3 GiB rounded to 4 GiB,
    /// 6. optional generation limit, release PERST#, 100 ms, poll link,
    /// 7. check RC mode, outbound window 0, root port class = PCI bridge,
    ///    SSC, little-endian BAR2, ASPM not advertised.
    pub fn new(pcie: pac::PCIE, config: Config) -> Result<Self, Error> {
        let regs = pac::PCIE::regs();

        regs.set_bits(PCIE_RGR1_SW_INIT_1, RGR1_SW_INIT_1_INIT);
        regs.set_bits(PCIE_RGR1_SW_INIT_1, RGR1_SW_INIT_1_PERST);
        wait(Duration::micros(100));
        regs.clear_bits(PCIE_RGR1_SW_INIT_1, RGR1_SW_INIT_1_INIT);

        regs.clear_bits(PCIE_MISC_HARD_PCIE_HARD_DEBUG, HARD_DEBUG_SERDES_IDDQ);
        wait(Duration::micros(100));

        regs.modify(
            PCIE_MISC_MISC_CTRL,
            MISC_CTRL_MAX_BURST_SIZE_MASK
                | MISC_CTRL_SCB_ACCESS_EN
                | MISC_CTRL_CFG_READ_UR_MODE
                | MISC_CTRL_PCIE_RCB_MPS_MODE,
            MISC_CTRL_SCB_ACCESS_EN
                | MISC_CTRL_CFG_READ_UR_MODE
                | MISC_CTRL_PCIE_RCB_MPS_MODE
                | MISC_CTRL_MAX_BURST_SIZE_128,
        );
        let inbound = round_pow2(INBOUND_SIZE);
        let scb0 = (63 - inbound.leading_zeros()) - 15;
        regs.modify(
            PCIE_MISC_MISC_CTRL,
            MISC_CTRL_SCB0_SIZE_MASK,
            scb0 << MISC_CTRL_SCB0_SIZE_SHIFT,
        );

        regs.clear_bits(PCIE_MISC_RC_BAR1_CONFIG_LO, RC_BAR_CONFIG_LO_SIZE_MASK);
        regs.clear_bits(PCIE_MISC_RC_BAR3_CONFIG_LO, RC_BAR_CONFIG_LO_SIZE_MASK);
        regs.write(PCIE_MSI_INTR2_MASK_SET, 0xFFFF_FFFF);
        regs.write(PCIE_MSI_INTR2_CLR, 0xFFFF_FFFF);

        // Inbound: the BCM2711 BAR holds the offset PCI - CPU (0 here).
        regs.write(PCIE_MISC_RC_BAR2_CONFIG_LO, encode_ibar_size(inbound));
        regs.write(PCIE_MISC_RC_BAR2_CONFIG_HI, 0);

        if let Some(generation) = config.max_gen {
            let cap = BRCM_PCIE_CAP_REGS;
            let lnkcap = regs.read(cap + PCI_EXP_LNKCAP);
            regs.write(cap + PCI_EXP_LNKCAP, (lnkcap & !0xF) | generation as u32);
            let lnkctl2 = read16(regs.base() + cap + PCI_EXP_LNKCTL2);
            write16(
                regs.base() + cap + PCI_EXP_LNKCTL2,
                (lnkctl2 & !0xF) | generation as u16,
            );
        }

        regs.clear_bits(PCIE_RGR1_SW_INIT_1, RGR1_SW_INIT_1_PERST);
        // PCIe CEM: 100 ms after PERST# deassertion.
        wait(Duration::millis(100));
        let start = arch_timer::now();
        while !link_up(regs) {
            if arch_timer::now() - start > config.link_timeout {
                return Err(Error::LinkDown);
            }
            wait(Duration::millis(5));
        }
        if regs.read(PCIE_MISC_PCIE_STATUS) & STATUS_PCIE_PORT == 0 {
            return Err(Error::EndpointMode);
        }

        set_outbound_window(regs, 0, OUTBOUND_CPU, OUTBOUND_PCI, OUTBOUND_SIZE);
        regs.modify(
            PCIE_RC_CFG_PRIV1_ID_VAL3,
            PRIV1_ID_VAL3_CLASS_CODE_MASK,
            PCI_CLASS_BRIDGE_PCI,
        );

        let ssc = config.ssc && set_ssc(regs).is_ok();

        let lnksta = read16(regs.base() + BRCM_PCIE_CAP_REGS + PCI_EXP_LNKSTA);
        let speed = match lnksta & 0xF {
            1 => LinkSpeed::Gen1,
            2 => LinkSpeed::Gen2,
            3 => LinkSpeed::Gen3,
            x => LinkSpeed::Unknown(x as u8),
        };
        let width = ((lnksta >> 4) & 0x3F) as u8;

        regs.clear_bits(
            PCIE_RC_CFG_VENDOR_VENDOR_SPECIFIC_REG1,
            VENDOR_SPECIFIC_REG1_ENDIAN_MODE_BAR2_MASK,
        );
        regs.clear_bits(
            PCIE_RC_CFG_PRIV1_LINK_CAPABILITY,
            LINK_CAPABILITY_ASPM_SUPPORT_MASK,
        );
        if config.clkreq_gating {
            regs.set_bits(
                PCIE_MISC_HARD_PCIE_HARD_DEBUG,
                HARD_DEBUG_CLKREQ_DEBUG_ENABLE,
            );
        }

        #[cfg(feature = "rt")]
        // SAFETY: the GiB at 0x6_0000_0000 holds only the PCIe window.
        unsafe {
            crate::rt::mmu::map_device_gib((OUTBOUND_CPU >> 30) as usize)
        };

        Ok(Self {
            _pcie: pcie,
            regs,
            link: LinkStatus { speed, width, ssc },
            revision: regs.read(PCIE_MISC_REVISION) & 0xFFFF,
            msi: false,
        })
    }

    /// Negotiated link at bring-up.
    pub fn link(&self) -> LinkStatus {
        self.link
    }

    /// Whether the link is still up (PHY link up and data link active).
    pub fn is_link_up(&self) -> bool {
        link_up(self.regs)
    }

    /// Controller revision (MISC_REVISION, major.minor).
    pub fn revision(&self) -> u32 {
        self.revision
    }

    /// Asserts PERST#, powers the SerDes down and holds the bridge in
    /// reset (U-Boot `brcm_pcie_remove`), and returns the peripheral.
    pub fn shutdown(self) -> pac::PCIE {
        self.regs
            .set_bits(PCIE_RGR1_SW_INIT_1, RGR1_SW_INIT_1_PERST);
        self.regs
            .set_bits(PCIE_MISC_HARD_PCIE_HARD_DEBUG, HARD_DEBUG_SERDES_IDDQ);
        self.regs.set_bits(PCIE_RGR1_SW_INIT_1, RGR1_SW_INIT_1_INIT);
        self._pcie
    }
}

pub(super) fn link_up(regs: Mmio) -> bool {
    let s = regs.read(PCIE_MISC_PCIE_STATUS);
    s & STATUS_PCIE_DL_ACTIVE != 0 && s & STATUS_PCIE_PHYLINKUP != 0
}

pub(super) fn read16(addr: usize) -> u16 {
    unsafe { core::ptr::read_volatile(addr as *const u16) }
}

pub(super) fn write16(addr: usize, v: u16) {
    unsafe { core::ptr::write_volatile(addr as *mut u16, v) }
}

/// Programs outbound window `win` (`brcm_pcie_set_outbound_win`; register
/// strides as in Linux, U-Boot only ever uses window 0).
fn set_outbound_window(regs: Mmio, win: usize, cpu: u64, pci: u64, size: u64) {
    regs.write(PCIE_MISC_CPU_2_PCIE_MEM_WIN0_LO + 8 * win, pci as u32);
    regs.write(
        PCIE_MISC_CPU_2_PCIE_MEM_WIN0_HI + 8 * win,
        (pci >> 32) as u32,
    );

    let base_mb = cpu >> 20;
    let limit_mb = (cpu + size - 1) >> 20;
    regs.modify(
        PCIE_MISC_CPU_2_PCIE_MEM_WIN0_BASE_LIMIT + 4 * win,
        MEM_WIN0_BASE_LIMIT_BASE_MASK | MEM_WIN0_BASE_LIMIT_LIMIT_MASK,
        ((base_mb as u32) << MEM_WIN0_BASE_LIMIT_BASE_SHIFT) & MEM_WIN0_BASE_LIMIT_BASE_MASK
            | ((limit_mb as u32) << MEM_WIN0_BASE_LIMIT_LIMIT_SHIFT)
                & MEM_WIN0_BASE_LIMIT_LIMIT_MASK,
    );
    regs.modify(
        PCIE_MISC_CPU_2_PCIE_MEM_WIN0_BASE_HI + 8 * win,
        MEM_WIN0_HI_MASK,
        (base_mb >> MEM_WIN0_BASE_LIMIT_BASE_HI_SHIFT) as u32,
    );
    regs.modify(
        PCIE_MISC_CPU_2_PCIE_MEM_WIN0_LIMIT_HI + 8 * win,
        MEM_WIN0_HI_MASK,
        (limit_mb >> MEM_WIN0_BASE_LIMIT_BASE_HI_SHIFT) as u32,
    );
}
