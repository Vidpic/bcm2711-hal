//! Controller register offsets and bits, MDIO/SSC registers and the PCI
//! header layout.

// --- Controller registers (U-Boot bcm2711.h, pcie_brcmstb.c) --------------

/// PCIe capability of the root port, in its own config space.
pub(super) const BRCM_PCIE_CAP_REGS: usize = 0x00AC;
pub(super) const PCI_EXP_LNKCAP: usize = 0x0C;
pub(super) const PCI_EXP_LNKSTA: usize = 0x12;
pub(super) const PCI_EXP_LNKCTL2: usize = 0x30;

pub(super) const PCIE_RC_CFG_VENDOR_VENDOR_SPECIFIC_REG1: usize = 0x0188;
pub(super) const VENDOR_SPECIFIC_REG1_ENDIAN_MODE_BAR2_MASK: u32 = 0xC;
pub(super) const PCIE_RC_CFG_PRIV1_ID_VAL3: usize = 0x043C;
pub(super) const PRIV1_ID_VAL3_CLASS_CODE_MASK: u32 = 0x00FF_FFFF;
pub(super) const PCIE_RC_CFG_PRIV1_LINK_CAPABILITY: usize = 0x04DC;
pub(super) const LINK_CAPABILITY_ASPM_SUPPORT_MASK: u32 = 0xC00;

pub(super) const PCIE_RC_DL_MDIO_ADDR: usize = 0x1100;
pub(super) const PCIE_RC_DL_MDIO_WR_DATA: usize = 0x1104;
pub(super) const PCIE_RC_DL_MDIO_RD_DATA: usize = 0x1108;

pub(super) const PCIE_MISC_MISC_CTRL: usize = 0x4008;
pub(super) const MISC_CTRL_SCB_ACCESS_EN: u32 = 0x1000;
pub(super) const MISC_CTRL_CFG_READ_UR_MODE: u32 = 0x2000;
pub(super) const MISC_CTRL_PCIE_RCB_MPS_MODE: u32 = 0x400;
pub(super) const MISC_CTRL_MAX_BURST_SIZE_MASK: u32 = 0x30_0000;
pub(super) const MISC_CTRL_MAX_BURST_SIZE_128: u32 = 0;
pub(super) const MISC_CTRL_SCB0_SIZE_MASK: u32 = 0xF800_0000;
pub(super) const MISC_CTRL_SCB0_SIZE_SHIFT: u32 = 27;

pub(super) const PCIE_MISC_CPU_2_PCIE_MEM_WIN0_LO: usize = 0x400C;
pub(super) const PCIE_MISC_CPU_2_PCIE_MEM_WIN0_HI: usize = 0x4010;
pub(super) const PCIE_MISC_RC_BAR1_CONFIG_LO: usize = 0x402C;
pub(super) const PCIE_MISC_RC_BAR2_CONFIG_LO: usize = 0x4034;
pub(super) const PCIE_MISC_RC_BAR2_CONFIG_HI: usize = 0x4038;
pub(super) const PCIE_MISC_RC_BAR3_CONFIG_LO: usize = 0x403C;
pub(super) const RC_BAR_CONFIG_LO_SIZE_MASK: u32 = 0x1F;

pub(super) const PCIE_MISC_PCIE_STATUS: usize = 0x4068;
pub(super) const STATUS_PCIE_PORT: u32 = 0x80;
pub(super) const STATUS_PCIE_DL_ACTIVE: u32 = 0x20;
pub(super) const STATUS_PCIE_PHYLINKUP: u32 = 0x10;
pub(super) const PCIE_MISC_REVISION: usize = 0x406C;

pub(super) const PCIE_MISC_CPU_2_PCIE_MEM_WIN0_BASE_LIMIT: usize = 0x4070;
pub(super) const MEM_WIN0_BASE_LIMIT_LIMIT_MASK: u32 = 0xFFF0_0000;
pub(super) const MEM_WIN0_BASE_LIMIT_LIMIT_SHIFT: u32 = 20;
pub(super) const MEM_WIN0_BASE_LIMIT_BASE_MASK: u32 = 0xFFF0;
pub(super) const MEM_WIN0_BASE_LIMIT_BASE_SHIFT: u32 = 4;
pub(super) const MEM_WIN0_BASE_LIMIT_BASE_HI_SHIFT: u32 = 12;
pub(super) const PCIE_MISC_CPU_2_PCIE_MEM_WIN0_BASE_HI: usize = 0x4080;
pub(super) const PCIE_MISC_CPU_2_PCIE_MEM_WIN0_LIMIT_HI: usize = 0x4084;
pub(super) const MEM_WIN0_HI_MASK: u32 = 0xFF;

pub(super) const PCIE_MISC_HARD_PCIE_HARD_DEBUG: usize = 0x4204;
pub(super) const HARD_DEBUG_SERDES_IDDQ: u32 = 0x0800_0000;
/// Gate the reference clock with CLKREQ# (Linux, EDK2, FreeBSD, Circle).
pub(super) const HARD_DEBUG_CLKREQ_DEBUG_ENABLE: u32 = 0x2;

pub(super) const PCIE_MISC_MSI_BAR_CONFIG_LO: usize = 0x4044;
pub(super) const PCIE_MISC_MSI_BAR_CONFIG_HI: usize = 0x4048;
pub(super) const PCIE_MISC_MSI_DATA_CONFIG: usize = 0x404C;
/// MSI data match for 32 vectors: data[15:5] must be 0x6540 >> 5
/// (Linux `PCIE_MISC_MSI_DATA_CONFIG_VAL_32`).
pub(super) const MSI_DATA_CONFIG_VAL_32: u32 = 0xFFE0_6540;
/// The same for the 8-vector legacy MSI block of revisions < 3.3.
pub(super) const MSI_DATA_CONFIG_VAL_8: u32 = 0xFFF8_6540;
/// Controller revision from which the 32-vector MSI block at 0x4500
/// exists (Linux `BRCM_PCIE_HW_REV_33`).
pub(super) const HW_REV_33: u32 = 0x0303;

/// INTR2 register block of the 32-vector MSI controller.
pub(super) const PCIE_MSI_INTR2_BASE: usize = 0x4500;
/// INTR2 block of the CPU interrupts; MSIs in bits 31:24 before rev 3.3.
pub(super) const PCIE_INTR2_CPU_BASE: usize = 0x4300;
pub(super) const INTR2_STATUS: usize = 0x00;
pub(super) const INTR2_CLR: usize = 0x08;
pub(super) const INTR2_MASK_SET: usize = 0x10;
pub(super) const INTR2_MASK_CLR: usize = 0x14;
pub(super) const PCIE_MSI_INTR2_CLR: usize = PCIE_MSI_INTR2_BASE + INTR2_CLR;
pub(super) const PCIE_MSI_INTR2_MASK_SET: usize = PCIE_MSI_INTR2_BASE + INTR2_MASK_SET;

pub(super) const PCIE_EXT_CFG_DATA: usize = 0x8000;
pub(super) const PCIE_EXT_CFG_INDEX: usize = 0x9000;
pub(super) const PCIE_RGR1_SW_INIT_1: usize = 0x9210;
pub(super) const RGR1_SW_INIT_1_PERST: u32 = 0x1;
pub(super) const RGR1_SW_INIT_1_INIT: u32 = 0x2;

// --- MDIO / SSC (U-Boot pcie_brcmstb.c) ---------------------------------

pub(super) const MDIO_PORT0: u32 = 0;
pub(super) const MDIO_CMD_READ: u32 = 1;
pub(super) const MDIO_CMD_WRITE: u32 = 0;
pub(super) const MDIO_DATA_MASK: u32 = 0x7FFF_FFFF;
pub(super) const MDIO_DATA_DONE: u32 = 0x8000_0000;
pub(super) const SSC_REGS_ADDR: u16 = 0x1100;
pub(super) const SET_ADDR_OFFSET: u32 = 0x1F;
pub(super) const SSC_CNTL_OFFSET: u32 = 0x2;
pub(super) const SSC_CNTL_OVRD_EN: u32 = 0x8000;
pub(super) const SSC_CNTL_OVRD_VAL: u32 = 0x4000;
pub(super) const SSC_STATUS_OFFSET: u32 = 0x1;
pub(super) const SSC_STATUS_SSC: u32 = 0x400;
pub(super) const SSC_STATUS_PLL_LOCK: u32 = 0x800;

// --- Standard PCI configuration header ------------------------------------

pub(super) const PCI_VENDOR_ID: u16 = 0x00;
pub(super) const PCI_COMMAND: u16 = 0x04;
pub(super) const PCI_COMMAND_MEMORY: u16 = 1 << 1;
pub(super) const PCI_COMMAND_MASTER: u16 = 1 << 2;
pub(super) const PCI_COMMAND_INTX_DISABLE: u16 = 1 << 10;
pub(super) const PCI_STATUS: u16 = 0x06;
pub(super) const PCI_STATUS_CAP_LIST: u16 = 1 << 4;
pub(super) const PCI_CAPABILITY_LIST: u16 = 0x34;
/// Capability id of MSI.
pub const PCI_CAP_ID_MSI: u8 = 0x05;
/// Capability id of the PCI Express capability.
pub const PCI_CAP_ID_EXP: u8 = 0x10;
/// Capability id of MSI-X.
pub const PCI_CAP_ID_MSIX: u8 = 0x11;
pub(super) const PCI_CLASS_REVISION: u16 = 0x08;
pub(super) const PCI_HEADER_TYPE: u16 = 0x0E;
pub(super) const PCI_BAR0: u16 = 0x10;
pub(super) const PCI_PRIMARY_BUS: u16 = 0x18;
pub(super) const PCI_MEMORY_BASE: u16 = 0x20;
pub(super) const PCI_PREF_MEMORY_BASE: u16 = 0x24;
pub(super) const PCI_PREF_BASE_UPPER32: u16 = 0x28;
pub(super) const PCI_PREF_LIMIT_UPPER32: u16 = 0x2C;

/// PCI class code of a PCI-to-PCI bridge (base 06, sub 04, prog-if 00).
pub const PCI_CLASS_BRIDGE_PCI: u32 = 0x06_0400;
/// PCI class code of an xHCI controller (base 0C, sub 03, prog-if 30).
pub const PCI_CLASS_SERIAL_USB_XHCI: u32 = 0x0C_0330;
/// PCI class code of an NVMe controller (base 01, sub 08, prog-if 02).
pub const PCI_CLASS_STORAGE_NVME: u32 = 0x01_0802;

pub(super) const MSI_CTRL_ENABLE: u16 = 1 << 0;
pub(super) const MSI_CTRL_MME: u16 = 0b111 << 4;
pub(super) const MSI_CTRL_64BIT: u16 = 1 << 7;
pub(super) const MSI_CTRL_PVM: u16 = 1 << 8;
pub(super) const MSIX_CTRL_MASKALL: u16 = 1 << 14;
pub(super) const MSIX_CTRL_ENABLE: u16 = 1 << 15;
