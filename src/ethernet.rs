//! GENET v5 Ethernet MAC with the BCM54213PE PHY (`ethernet` feature),
//! polled. With the `smoltcp` feature it is a `smoltcp::phy::Device`, with
//! the `embassy-net` feature an `embassy_net_driver::Driver`.
//!
//! Ported from an earlier bare-metal firmware. Register layout and init
//! sequence follow U-Boot's `bcmgenet.c`, which drives the same controller
//! on the Pi 4 and CM4 without interrupts: only the default DMA queue (16)
//! is used, for both directions, with 256 descriptors of 2 KiB buffers
//! each. The buffers must be non-cacheable (the `.dma` section), so no
//! cache maintenance is needed.
//!
//! RGMII clock delays follow Linux for the CM4's `phy-mode = "rgmii-rxid"`
//! (`bcmmii.c`, `broadcom.c`): the PHY delays RX (RGMII skew on), the MAC
//! delays TX (`ID_MODE_DIS` clear), the PHY's own TX delay is off. The
//! Pi 4B device tree uses `rgmii-rxid` as well. EEE is not advertised.
//!
//! ```ignore
//! let (dma, len) = bcm2711_hal::rt::dma_region();
//! assert!(len >= ethernet::DMA_BYTES);
//! let mac = mailbox::board_mac().unwrap();
//! let mut eth = unsafe { Genet::new(p.GENET, mac, dma) }.unwrap();
//! while eth.poll_link().is_none() {}
//! // hand `eth` to a smoltcp Interface
//! ```

// The RX path and the tokens are only used by a network stack glue.
#![cfg_attr(
    not(any(feature = "smoltcp", feature = "embassy-net")),
    allow(dead_code)
)]

use crate::pac::{self, Mmio, Peripheral};
use crate::time::{Instant, sleep};
use core::time::Duration;

pub use crate::mailbox::MacAddr;

// --- System, RGMII and buffer registers ---
const SYS_REV_CTRL: usize = 0x0000;
const SYS_PORT_CTRL: usize = 0x0004;
const SYS_RBUF_FLUSH_CTRL: usize = 0x0008;
const PORT_MODE_EXT_GPHY: u32 = 3;

const EXT_RGMII_OOB_CTRL: usize = 0x0080 + 0x0C;
const RGMII_LINK: u32 = 1 << 4;
const OOB_DISABLE: u32 = 1 << 5;
const RGMII_MODE_EN: u32 = 1 << 6;
const ID_MODE_DIS: u32 = 1 << 16;

const RBUF_CTRL: usize = 0x0300;
const RBUF_ALIGN_2B: u32 = 1 << 1;
const RBUF_TBUF_SIZE_CTRL: usize = 0x0300 + 0xB4;

// --- UniMAC ---
const UMAC_CMD: usize = 0x0800 + 0x008;
const UMAC_MAC0: usize = 0x0800 + 0x00C;
const UMAC_MAC1: usize = 0x0800 + 0x010;
const UMAC_MAX_FRAME_LEN: usize = 0x0800 + 0x014;
const UMAC_TX_FLUSH: usize = 0x0800 + 0x334;
const UMAC_MIB_CTRL: usize = 0x0800 + 0x580;
const MDIO_CMD: usize = 0x0800 + 0x614;

const CMD_TX_EN: u32 = 1 << 0;
const CMD_RX_EN: u32 = 1 << 1;
const CMD_SPEED_SHIFT: u32 = 2;
const CMD_PROMISC: u32 = 1 << 4;
const CMD_HD_EN: u32 = 1 << 10;
const CMD_SW_RESET: u32 = 1 << 13;
const CMD_LCL_LOOP_EN: u32 = 1 << 15;

const MIB_RESET_RX: u32 = 1 << 0;
const MIB_RESET_RUNT: u32 = 1 << 1;
const MIB_RESET_TX: u32 = 1 << 2;

const MDIO_START_BUSY: u32 = 1 << 29;
const MDIO_READ_FAIL: u32 = 1 << 28;
const MDIO_RD: u32 = 2 << 26;
const MDIO_WR: u32 = 1 << 26;
const MDIO_PMD_SHIFT: u32 = 21;
const MDIO_REG_SHIFT: u32 = 16;

/// Body (1500) + Ethernet header (14) + VLAN tag (4) + Broadcom tag (6) +
/// FCS (4) + pad (8).
const MAX_FRAME_LEN: u32 = 1536;

// --- DMA ---
const NUM_DESCS: usize = 256;
const DEFAULT_Q: usize = 16;
const DESC_SIZE: usize = 12;
const DESC_LENGTH_STATUS: usize = 0x00;
const DESC_ADDRESS_LO: usize = 0x04;
const DESC_ADDRESS_HI: usize = 0x08;

const RX_OFF: usize = 0x2000;
const TX_OFF: usize = 0x4000;
const RDMA_REG_OFF: usize = RX_OFF + NUM_DESCS * DESC_SIZE;
const TDMA_REG_OFF: usize = TX_OFF + NUM_DESCS * DESC_SIZE;
const DMA_RING_SIZE: usize = 0x40;
const DMA_RINGS_SIZE: usize = DMA_RING_SIZE * (DEFAULT_Q + 1);

/// Per-ring registers of the default queue.
const RDMA_RING: usize = RDMA_REG_OFF + DEFAULT_Q * DMA_RING_SIZE;
const TDMA_RING: usize = TDMA_REG_OFF + DEFAULT_Q * DMA_RING_SIZE;
const RING_WRITE_PTR_RX: usize = 0x00; // RDMA_WRITE_PTR / TDMA_READ_PTR
const RING_PROD_INDEX_RX: usize = 0x08; // RDMA_PROD_INDEX / TDMA_CONS_INDEX
const RING_CONS_INDEX_RX: usize = 0x0C; // RDMA_CONS_INDEX / TDMA_PROD_INDEX
const RING_BUF_SIZE: usize = 0x10;
const RING_START_ADDR: usize = 0x14;
const RING_END_ADDR: usize = 0x1C;
const RING_MBUF_DONE_THRESH: usize = 0x24;
const RING_FLOW: usize = 0x28; // RDMA_XON_XOFF_THRESH / TDMA_FLOW_PERIOD
const RING_READ_PTR_RX: usize = 0x2C; // RDMA_READ_PTR / TDMA_WRITE_PTR

const TDMA_READ_PTR: usize = TDMA_RING + RING_WRITE_PTR_RX;
const TDMA_CONS_INDEX: usize = TDMA_RING + RING_PROD_INDEX_RX;
const TDMA_PROD_INDEX: usize = TDMA_RING + RING_CONS_INDEX_RX;
const TDMA_WRITE_PTR: usize = TDMA_RING + RING_READ_PTR_RX;
const RDMA_WRITE_PTR: usize = RDMA_RING + RING_WRITE_PTR_RX;
const RDMA_PROD_INDEX: usize = RDMA_RING + RING_PROD_INDEX_RX;
const RDMA_CONS_INDEX: usize = RDMA_RING + RING_CONS_INDEX_RX;
const RDMA_READ_PTR: usize = RDMA_RING + RING_READ_PTR_RX;

/// Global DMA registers after the per-ring blocks.
const RDMA_REGS: usize = RDMA_REG_OFF + DMA_RINGS_SIZE;
const TDMA_REGS: usize = TDMA_REG_OFF + DMA_RINGS_SIZE;
const DMA_RING_CFG: usize = 0x00;
const DMA_CTRL: usize = 0x04;
const DMA_SCB_BURST_SIZE: usize = 0x0C;
const DMA_EN: u32 = 1 << 0;
const DMA_RING_BUF_EN_SHIFT: usize = 1;
const DMA_MAX_BURST_LENGTH: u32 = 0x08;

const DMA_BUFLENGTH_SHIFT: u32 = 16;
const DMA_BUFLENGTH_MASK: u32 = 0x0FFF;
const DMA_RING_SIZE_SHIFT: u32 = 16;
const DMA_OWN: u32 = 0x8000;
const DMA_EOP: u32 = 0x4000;
const DMA_SOP: u32 = 0x2000;
const DMA_TX_APPEND_CRC: u32 = 0x0040;
const DMA_TX_QTAG_SHIFT: u32 = 7;
/// RX errors: overrun, CRC, RXER, no-buffer, oversize.
const DMA_RX_ERRORS: u32 = 0x001F;

const DMA_FC_THRESH_HI: u32 = (NUM_DESCS >> 4) as u32;
const DMA_FC_THRESH_LO: u32 = 5;

/// Size of each RX/TX buffer.
pub const BUF_LEN: usize = 2048;
/// The MAC puts 2 bytes before each frame so the IP header is aligned.
const RX_BUF_OFFSET: usize = 2;
/// Bytes of DMA memory the driver needs (RX then TX buffers).
pub const DMA_BYTES: usize = 2 * NUM_DESCS * BUF_LEN;
/// Shortest Ethernet frame without FCS; shorter frames are zero-padded.
const MIN_FRAME_LEN: usize = 60;

// --- MII registers ---
const MII_BMCR: u32 = 0x00;
const MII_BMSR: u32 = 0x01;
const MII_PHYSID1: u32 = 0x02;
const MII_PHYSID2: u32 = 0x03;
const MII_ADVERTISE: u32 = 0x04;
const MII_LPA: u32 = 0x05;
const MII_CTRL1000: u32 = 0x09;
const MII_STAT1000: u32 = 0x0A;
const BMCR_RESET: u16 = 0x8000;
const BMCR_ANENABLE: u16 = 0x1000;
const BMCR_ANRESTART: u16 = 0x0200;
const BMSR_LSTATUS: u16 = 0x0004;
const BMSR_ANEGCOMPLETE: u16 = 0x0020;
const ADVERTISE_ALL_10_100: u16 = 0x01E1;
const ADVERTISE_1000FULL: u16 = 0x0200;
const LPA_1000FULL: u16 = 0x0800;
/// Clause 45 access through clause 22 (MMD access control / data).
const MII_MMD_CTRL: u32 = 0x0D;
const MII_MMD_DATA: u32 = 0x0E;
const MMD_FUNC_DATA: u16 = 0x4000;
/// MMD 7 (AN), register 60: EEE advertisement.
const MMD_AN: u16 = 7;
const MMD_AN_EEE_ADV: u16 = 60;

// Broadcom PHY shadow registers.
const BCM_AUX_CTL: u32 = 0x18;
const BCM_AUXCTL_SHDWSEL_MISC: u16 = 0x07;
const BCM_AUXCTL_MISC_WREN: u16 = 0x8000;
const BCM_AUXCTL_MISC_RGMII_SKEW_EN: u16 = 0x0100;
const BCM_SHADOW_1C: u32 = 0x1C;
const BCM_SHD_CLK_CTL: u16 = 0x03;
const BCM_SHD_CLK_GTXCLK_EN: u16 = 0x0200;

/// Driver errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The controller is not a GENET v5 (SYS_REV_CTRL; shown via Debug).
    UnsupportedRevision(u32),
    /// No PHY answered on MDIO.
    NoPhy,
    /// An MDIO transaction timed out or failed.
    Mdio,
}

/// Negotiated link parameters; shown as `1000 Mbit/s full duplex`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Link {
    /// 10, 100 or 1000.
    pub mbps: u32,
    /// Full duplex.
    pub full_duplex: bool,
}

impl core::fmt::Display for Link {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let duplex = if self.full_duplex { "full" } else { "half" };
        write!(f, "{} Mbit/s {duplex} duplex", self.mbps)
    }
}

struct RxRing {
    regs: Mmio,
    buffers: *mut u8,
    /// Consumer index (16 bit, wraps).
    c_index: u32,
    /// Descriptor of the next frame.
    index: usize,
}

struct TxRing {
    regs: Mmio,
    buffers: *mut u8,
    /// Producer index (16 bit, wraps).
    prod_index: u32,
    /// Descriptor for the next frame.
    index: usize,
    /// Frames submitted since `Genet::new`.
    count: u32,
}

/// The Ethernet controller.
pub struct Genet {
    regs: Mmio,
    mac: [u8; 6],
    phy: u32,
    link: Option<Link>,
    next_link_check: Instant,
    rx: RxRing,
    tx: TxRing,
    /// RX counters (TX is counted in the ring).
    stats: Stats,
}

/// Frame counters since [`Genet::new`].
#[derive(Clone, Copy, Default, Debug)]
pub struct Stats {
    /// Good frames received.
    pub rx: u32,
    /// Frames dropped for errors (CRC, overrun, oversize, fragments).
    pub rx_errors: u32,
    /// Frames queued for sending.
    pub tx: u32,
}

/// Hardware MIB counters of the UniMAC (read-only, since the last MIB
/// reset in [`Genet::new`]). Offsets from Linux' `bcmgenet.h`
/// (`struct bcmgenet_rx_counters` / `bcmgenet_tx_counters`, UMAC_MIB_START
/// 0x400 in the UMAC block; the TX block starts at 0x480).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MibCounters {
    /// Frames received (all).
    pub rx_frames: u32,
    /// Bytes received.
    pub rx_bytes: u32,
    /// Good frames received.
    pub rx_good: u32,
    /// Frames received with an FCS (CRC) error.
    pub rx_fcs_errors: u32,
    /// Frames received with an alignment error.
    pub rx_align_errors: u32,
    /// Oversize frames received.
    pub rx_oversize: u32,
    /// Frames transmitted (all).
    pub tx_frames: u32,
    /// Bytes transmitted.
    pub tx_bytes: u32,
    /// Good frames transmitted.
    pub tx_good: u32,
}

const UMAC_MIB: usize = 0x0800 + 0x400;

impl Genet {
    /// Controller revision (SYS_REV_CTRL), 0x0600_0000 for the BCM2711's
    /// GENET v5.
    pub fn revision(&self) -> u32 {
        self.regs.read(SYS_REV_CTRL)
    }

    /// MDIO address of the PHY found in [`Genet::new`].
    pub fn phy_address(&self) -> u32 {
        self.phy
    }

    /// PHY identifier registers (MII PHYSID1, PHYSID2), e.g. 600d:84a2 for
    /// the BCM54213PE.
    pub fn phy_id(&self) -> Result<(u16, u16), Error> {
        Ok((self.mdio_read(MII_PHYSID1)?, self.mdio_read(MII_PHYSID2)?))
    }

    /// Reads the UniMAC MIB counters.
    pub fn mib_counters(&self) -> MibCounters {
        let r = |off: usize| self.regs.read(UMAC_MIB + off);
        MibCounters {
            rx_frames: r(0x28),
            rx_bytes: r(0x2C),
            rx_fcs_errors: r(0x38),
            rx_align_errors: r(0x48),
            rx_oversize: r(0x58),
            rx_good: r(0x64),
            tx_frames: r(0xA8),
            tx_bytes: r(0xE8),
            tx_good: r(0xEC),
        }
    }

    /// Frame counters since [`Self::new`].
    pub fn stats(&self) -> Stats {
        Stats {
            tx: self.tx.count,
            ..self.stats
        }
    }
}

fn barrier() {
    crate::arch::dsb();
}

impl Genet {
    /// Resets the MAC, programs `mac` (e.g. from
    /// [`mailbox::board_mac`](crate::mailbox::board_mac)), sets up both DMA
    /// rings in `dma` ([`DMA_BYTES`] of non-cacheable memory, also the bus
    /// address) and starts PHY autonegotiation. The link comes up later, see
    /// [`Self::poll_link`].
    ///
    /// # Safety
    /// `dma` must point to [`DMA_BYTES`] of memory that is mapped
    /// non-cacheable (e.g. the `.dma` section, see `rt::dma_region()`),
    /// lies below 4 GiB, and is used for nothing else while the driver
    /// lives.
    pub unsafe fn new(_genet: pac::GENET, mac: MacAddr, dma: *mut u8) -> Result<Self, Error> {
        let mac = mac.0;
        let regs = pac::GENET::regs();

        let rev = regs.read(SYS_REV_CTRL);
        let major = (rev >> 24) & 0x0F;
        // GENET v5 reports major revision 6.
        if major != 6 {
            return Err(Error::UnsupportedRevision(rev));
        }

        regs.write(SYS_PORT_CTRL, PORT_MODE_EXT_GPHY);
        regs.write(SYS_RBUF_FLUSH_CTRL, 0);
        regs.write(UMAC_CMD, 0);
        // Soft reset with local loopback for a stable RX clock.
        regs.write(UMAC_CMD, CMD_SW_RESET | CMD_LCL_LOOP_EN);
        sleep(Duration::from_micros(10));

        let mut genet = Self {
            regs,
            mac,
            phy: 0,
            link: None,
            next_link_check: Instant::now(),
            stats: Stats::default(),
            rx: RxRing {
                regs,
                buffers: dma,
                c_index: 0,
                index: 0,
            },
            tx: TxRing {
                regs,
                buffers: dma.wrapping_add(NUM_DESCS * BUF_LEN),
                prod_index: 0,
                index: 0,
                count: 0,
            },
        };

        genet.phy = genet.find_phy()?;
        genet.phy_init()?;

        genet.umac_reset();
        genet.set_mac(mac);
        genet.disable_dma();
        genet.rx_ring_init();
        genet.tx_ring_init();
        genet.enable_dma();
        Ok(genet)
    }

    /// The current link, if up.
    pub fn link(&self) -> Option<Link> {
        self.link
    }

    // --- MDIO / PHY ---

    fn mdio_wait(&self) -> Result<u32, Error> {
        let start = Instant::now();
        loop {
            let v = self.regs.read(MDIO_CMD);
            if v & MDIO_START_BUSY == 0 {
                return Ok(v);
            }
            if start.elapsed() > Duration::from_millis(20) {
                return Err(Error::Mdio);
            }
        }
    }

    fn mdio_read_at(&self, phy: u32, reg: u32) -> Result<u16, Error> {
        let cmd = MDIO_RD | (phy << MDIO_PMD_SHIFT) | (reg << MDIO_REG_SHIFT);
        self.regs.write(MDIO_CMD, cmd);
        self.regs.write(MDIO_CMD, cmd | MDIO_START_BUSY);
        let v = self.mdio_wait()?;
        if v & MDIO_READ_FAIL != 0 {
            return Err(Error::Mdio);
        }
        Ok(v as u16)
    }

    fn mdio_read(&self, reg: u32) -> Result<u16, Error> {
        self.mdio_read_at(self.phy, reg)
    }

    fn mdio_write(&self, reg: u32, value: u16) -> Result<(), Error> {
        let cmd = MDIO_WR | (self.phy << MDIO_PMD_SHIFT) | (reg << MDIO_REG_SHIFT) | value as u32;
        self.regs.write(MDIO_CMD, cmd);
        self.regs.write(MDIO_CMD, cmd | MDIO_START_BUSY);
        self.mdio_wait().map(|_| ())
    }

    /// Returns the first MDIO address with a PHY (0 on the CM4, 1 on the Pi 4).
    fn find_phy(&self) -> Result<u32, Error> {
        for addr in 0..32 {
            let Ok(id1) = self.mdio_read_at(addr, MII_PHYSID1) else {
                continue;
            };
            if id1 == 0 || id1 == 0xFFFF {
                continue;
            }
            return Ok(addr);
        }
        Err(Error::NoPhy)
    }

    /// Resets the PHY, sets the RGMII clock delays and starts
    /// autonegotiation for 10/100 (both duplex modes) and 1000 full duplex.
    fn phy_init(&mut self) -> Result<(), Error> {
        self.mdio_write(MII_BMCR, BMCR_RESET)?;
        let start = Instant::now();
        while self.mdio_read(MII_BMCR)? & BMCR_RESET != 0 {
            if start.elapsed() > Duration::from_millis(500) {
                return Err(Error::Mdio);
            }
        }

        // RX clock delay on: AUXCTL shadow "misc", RGMII skew enable.
        self.mdio_write(
            BCM_AUX_CTL,
            BCM_AUXCTL_SHDWSEL_MISC | (BCM_AUXCTL_SHDWSEL_MISC << 12),
        )?;
        let misc = self.mdio_read(BCM_AUX_CTL)?;
        let misc = misc | BCM_AUXCTL_MISC_WREN | BCM_AUXCTL_MISC_RGMII_SKEW_EN;
        self.mdio_write(BCM_AUX_CTL, BCM_AUXCTL_SHDWSEL_MISC | misc)?;

        // TX clock delay off: shadow 0x1C, clock control, GTXCLK delay.
        self.mdio_write(BCM_SHADOW_1C, BCM_SHD_CLK_CTL << 10)?;
        let clk = self.mdio_read(BCM_SHADOW_1C)? & 0x03FF & !BCM_SHD_CLK_GTXCLK_EN;
        self.mdio_write(BCM_SHADOW_1C, 0x8000 | (BCM_SHD_CLK_CTL << 10) | clk)?;

        self.mdio_write(MII_ADVERTISE, ADVERTISE_ALL_10_100)?;
        self.mdio_write(MII_CTRL1000, ADVERTISE_1000FULL)?;
        self.mmd_write(MMD_AN, MMD_AN_EEE_ADV, 0)?;
        self.mdio_write(MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART)?;
        Ok(())
    }

    /// Writes an MMD register through the clause 22 indirection.
    fn mmd_write(&self, mmd: u16, reg: u16, value: u16) -> Result<(), Error> {
        self.mdio_write(MII_MMD_CTRL, mmd)?;
        self.mdio_write(MII_MMD_DATA, reg)?;
        self.mdio_write(MII_MMD_CTRL, MMD_FUNC_DATA | mmd)?;
        self.mdio_write(MII_MMD_DATA, value)
    }

    /// Reads the PHY's link state and the negotiated mode.
    fn read_link(&self) -> Result<Option<Link>, Error> {
        // The link bit latches low; the second read is the current state.
        let _ = self.mdio_read(MII_BMSR)?;
        let bmsr = self.mdio_read(MII_BMSR)?;
        if bmsr & BMSR_LSTATUS == 0 || bmsr & BMSR_ANEGCOMPLETE == 0 {
            return Ok(None);
        }
        let ctrl1000 = self.mdio_read(MII_CTRL1000)?;
        let stat1000 = self.mdio_read(MII_STAT1000)?;
        if ctrl1000 & ADVERTISE_1000FULL != 0 && stat1000 & LPA_1000FULL != 0 {
            return Ok(Some(Link {
                mbps: 1000,
                full_duplex: true,
            }));
        }
        let common = self.mdio_read(MII_ADVERTISE)? & self.mdio_read(MII_LPA)?;
        let link = if common & 0x0100 != 0 {
            Link {
                mbps: 100,
                full_duplex: true,
            }
        } else if common & 0x0080 != 0 {
            Link {
                mbps: 100,
                full_duplex: false,
            }
        } else if common & 0x0040 != 0 {
            Link {
                mbps: 10,
                full_duplex: true,
            }
        } else {
            Link {
                mbps: 10,
                full_duplex: false,
            }
        };
        Ok(Some(link))
    }

    /// Waits up to `timeout` for the link to come up ([`Self::poll_link`]
    /// every 50 ms); returns it, or `None` if it stayed down.
    pub fn wait_link(&mut self, timeout: Duration) -> Option<Link> {
        let start = Instant::now();
        loop {
            let link = self.poll_link();
            if link.is_some() || start.elapsed() >= timeout {
                return link;
            }
            sleep(Duration::from_millis(50));
        }
    }

    /// Checks the link every 500 ms and reprograms the MAC when it changes.
    /// Returns the current link.
    pub fn poll_link(&mut self) -> Option<Link> {
        let now = Instant::now();
        if now < self.next_link_check {
            return self.link;
        }
        self.next_link_check = now + Duration::from_millis(500);

        let link = match self.read_link() {
            Ok(link) => link,
            Err(_) => {
                return self.link;
            }
        };
        if link != self.link {
            match link {
                Some(l) => {
                    self.adjust_link(l);
                }
                None => {
                    self.regs.modify(EXT_RGMII_OOB_CTRL, RGMII_LINK, 0);
                }
            }
            self.link = link;
        }
        self.link
    }

    // --- MAC ---

    fn adjust_link(&self, link: Link) {
        let speed = match link.mbps {
            1000 => 2,
            100 => 1,
            _ => 0,
        };
        // ID_MODE_DIS clear: the MAC adds the 2 ns TX clock delay (rgmii-rxid).
        let oob = self.regs.read(EXT_RGMII_OOB_CTRL);
        self.regs.write(
            EXT_RGMII_OOB_CTRL,
            (oob & !(OOB_DISABLE | ID_MODE_DIS)) | RGMII_LINK | RGMII_MODE_EN,
        );
        // Promiscuous: the MAC destination filter is not programmed, and this is
        // the simplest way to receive the mDNS multicast group. smoltcp drops
        // frames not addressed to it.
        let mut cmd = (speed << CMD_SPEED_SHIFT) | CMD_PROMISC | CMD_TX_EN | CMD_RX_EN;
        if !link.full_duplex {
            cmd |= CMD_HD_EN;
        }
        self.regs.write(UMAC_CMD, cmd);
    }

    fn umac_reset(&self) {
        let r = &self.regs;
        let flush = r.read(SYS_RBUF_FLUSH_CTRL);
        r.write(SYS_RBUF_FLUSH_CTRL, flush | (1 << 1));
        sleep(Duration::from_micros(10));
        r.write(SYS_RBUF_FLUSH_CTRL, flush & !(1 << 1));
        sleep(Duration::from_micros(10));
        r.write(SYS_RBUF_FLUSH_CTRL, 0);
        sleep(Duration::from_micros(10));

        r.write(UMAC_CMD, 0);
        r.write(UMAC_CMD, CMD_SW_RESET | CMD_LCL_LOOP_EN);
        sleep(Duration::from_micros(2));
        r.write(UMAC_CMD, 0);

        r.write(UMAC_MIB_CTRL, MIB_RESET_RX | MIB_RESET_TX | MIB_RESET_RUNT);
        r.write(UMAC_MIB_CTRL, 0);
        r.write(UMAC_MAX_FRAME_LEN, MAX_FRAME_LEN);

        r.modify(RBUF_CTRL, RBUF_ALIGN_2B, RBUF_ALIGN_2B);
        r.write(RBUF_TBUF_SIZE_CTRL, 1);
    }

    fn set_mac(&self, mac: [u8; 6]) {
        self.regs.write(
            UMAC_MAC0,
            u32::from_be_bytes([mac[0], mac[1], mac[2], mac[3]]),
        );
        self.regs
            .write(UMAC_MAC1, u32::from_be_bytes([0, 0, mac[4], mac[5]]));
    }

    fn disable_dma(&self) {
        self.regs.modify(TDMA_REGS + DMA_CTRL, DMA_EN, 0);
        self.regs.modify(RDMA_REGS + DMA_CTRL, DMA_EN, 0);
        self.regs.write(UMAC_TX_FLUSH, 1);
        sleep(Duration::from_micros(10));
        self.regs.write(UMAC_TX_FLUSH, 0);
    }

    fn enable_dma(&self) {
        let ctrl = (1 << (DEFAULT_Q + DMA_RING_BUF_EN_SHIFT)) | DMA_EN;
        self.regs.write(TDMA_REGS + DMA_CTRL, ctrl);
        self.regs.modify(RDMA_REGS + DMA_CTRL, ctrl, ctrl);
    }

    fn rx_ring_init(&mut self) {
        let r = &self.regs;
        r.write(RDMA_REGS + DMA_SCB_BURST_SIZE, DMA_MAX_BURST_LENGTH);
        r.write(RDMA_RING + RING_START_ADDR, 0);
        r.write(RDMA_READ_PTR, 0);
        r.write(RDMA_WRITE_PTR, 0);
        r.write(
            RDMA_RING + RING_END_ADDR,
            (NUM_DESCS * DESC_SIZE / 4 - 1) as u32,
        );

        // PROD_INDEX cannot be reset; start the consumer where it is.
        self.rx.c_index = r.read(RDMA_PROD_INDEX) & 0xFFFF;
        r.write(RDMA_CONS_INDEX, self.rx.c_index);
        self.rx.index = (self.rx.c_index as usize) % NUM_DESCS;
        r.write(
            RDMA_RING + RING_BUF_SIZE,
            ((NUM_DESCS as u32) << DMA_RING_SIZE_SHIFT) | BUF_LEN as u32,
        );
        r.write(
            RDMA_RING + RING_FLOW,
            (DMA_FC_THRESH_LO << 16) | DMA_FC_THRESH_HI,
        );
        r.write(RDMA_REGS + DMA_RING_CFG, 1 << DEFAULT_Q);

        let len_stat = ((BUF_LEN as u32) << DMA_BUFLENGTH_SHIFT) | DMA_OWN;
        for i in 0..NUM_DESCS {
            let desc = RX_OFF + i * DESC_SIZE;
            let addr = self.rx.buffers as usize + i * BUF_LEN;
            r.write(desc + DESC_ADDRESS_LO, addr as u32);
            r.write(desc + DESC_ADDRESS_HI, (addr as u64 >> 32) as u32);
            r.write(desc + DESC_LENGTH_STATUS, len_stat);
        }
    }

    fn tx_ring_init(&mut self) {
        let r = &self.regs;
        r.write(TDMA_REGS + DMA_SCB_BURST_SIZE, DMA_MAX_BURST_LENGTH);
        r.write(TDMA_RING + RING_START_ADDR, 0);
        r.write(TDMA_READ_PTR, 0);
        r.write(TDMA_WRITE_PTR, 0);
        r.write(
            TDMA_RING + RING_END_ADDR,
            (NUM_DESCS * DESC_SIZE / 4 - 1) as u32,
        );

        // CONS_INDEX cannot be reset; start the producer where it is.
        self.tx.prod_index = r.read(TDMA_CONS_INDEX) & 0xFFFF;
        r.write(TDMA_PROD_INDEX, self.tx.prod_index);
        self.tx.index = (self.tx.prod_index as usize) % NUM_DESCS;
        r.write(TDMA_RING + RING_MBUF_DONE_THRESH, 1);
        r.write(TDMA_RING + RING_FLOW, 0);
        r.write(
            TDMA_RING + RING_BUF_SIZE,
            ((NUM_DESCS as u32) << DMA_RING_SIZE_SHIFT) | BUF_LEN as u32,
        );
        r.write(TDMA_REGS + DMA_RING_CFG, 1 << DEFAULT_Q);
    }

    // --- Data path ---

    /// Sends a broadcast frame with `ethertype` and `payload` (at most 1500
    /// bytes) straight to the TX ring, bypassing smoltcp. Returns false if
    /// the link is down or the ring is full.
    pub fn send_raw(&mut self, ethertype: u16, payload: &[u8]) -> bool {
        if self.link.is_none() || !self.tx_free() {
            return false;
        }
        let payload = &payload[..payload.len().min(1500)];
        let len = (14 + payload.len()).max(MIN_FRAME_LEN);
        let buf = unsafe {
            core::slice::from_raw_parts_mut(self.tx.buffers.add(self.tx.index * BUF_LEN), len)
        };
        buf[..6].fill(0xFF);
        buf[6..12].copy_from_slice(&self.mac);
        buf[12..14].copy_from_slice(&ethertype.to_be_bytes());
        buf[14..14 + payload.len()].copy_from_slice(payload);
        buf[14 + payload.len()..].fill(0);
        self.tx.submit(len);
        true
    }

    /// Returns the next good received frame, skipping errored ones.
    fn rx_next(&mut self) -> Option<(usize, usize)> {
        loop {
            let prod = self.regs.read(RDMA_PROD_INDEX) & 0xFFFF;
            if prod == self.rx.c_index {
                return None;
            }
            barrier();
            let desc = RX_OFF + self.rx.index * DESC_SIZE;
            let status = self.regs.read(desc + DESC_LENGTH_STATUS);
            let len = ((status >> DMA_BUFLENGTH_SHIFT) & DMA_BUFLENGTH_MASK) as usize;
            let complete = status & (DMA_SOP | DMA_EOP) == DMA_SOP | DMA_EOP;
            if complete && status & DMA_RX_ERRORS == 0 && len > RX_BUF_OFFSET && len <= BUF_LEN {
                self.stats.rx += 1;
                return Some((self.rx.index, len));
            }
            self.stats.rx_errors += 1;
            self.rx.release();
        }
    }

    /// Whether a TX descriptor is free.
    fn tx_free(&self) -> bool {
        let cons = self.regs.read(TDMA_CONS_INDEX) & 0xFFFF;
        (self.tx.prod_index.wrapping_sub(cons) & 0xFFFF) < (NUM_DESCS as u32 - 1)
    }
}

impl RxRing {
    /// Hands the current descriptor back to the MAC.
    fn release(&mut self) {
        self.c_index = (self.c_index + 1) & 0xFFFF;
        self.regs.write(RDMA_CONS_INDEX, self.c_index);
        self.index = (self.index + 1) % NUM_DESCS;
    }
}

impl TxRing {
    /// Queues the frame in descriptor `index`'s buffer.
    fn submit(&mut self, len: usize) {
        let desc = TX_OFF + self.index * DESC_SIZE;
        let addr = self.buffers as usize + self.index * BUF_LEN;
        let len_stat = ((len as u32) << DMA_BUFLENGTH_SHIFT)
            | (0x3F << DMA_TX_QTAG_SHIFT)
            | DMA_TX_APPEND_CRC
            | DMA_SOP
            | DMA_EOP;
        barrier();
        self.regs.write(desc + DESC_ADDRESS_LO, addr as u32);
        self.regs
            .write(desc + DESC_ADDRESS_HI, (addr as u64 >> 32) as u32);
        self.regs.write(desc + DESC_LENGTH_STATUS, len_stat);
        self.index = (self.index + 1) % NUM_DESCS;
        self.prod_index = (self.prod_index + 1) & 0xFFFF;
        self.regs.write(TDMA_PROD_INDEX, self.prod_index);
        self.count = self.count.wrapping_add(1);
    }
}

// --- Tokens for the network stacks ---

/// A received frame, handed to the network stack.
pub struct RxToken<'a> {
    ring: &'a mut RxRing,
    len: usize,
}

/// A free TX buffer, handed to the network stack.
pub struct TxToken<'a> {
    ring: &'a mut TxRing,
}

// --- smoltcp glue ---

/// [`smoltcp::phy::Device`] for the polled GENET (`smoltcp` feature).
#[cfg(feature = "smoltcp")]
mod smoltcp_glue {
    use super::{BUF_LEN, Genet, MIN_FRAME_LEN, RX_BUF_OFFSET, RxToken, TxToken};
    use smoltcp::phy::{Device, DeviceCapabilities, Medium};
    use smoltcp::time::Instant as NetInstant;

    impl smoltcp::phy::RxToken for RxToken<'_> {
        fn consume<R, F>(self, f: F) -> R
        where
            F: FnOnce(&[u8]) -> R,
        {
            let buf = unsafe {
                core::slice::from_raw_parts(
                    self.ring
                        .buffers
                        .add(self.ring.index * BUF_LEN + RX_BUF_OFFSET),
                    self.len - RX_BUF_OFFSET,
                )
            };
            let result = f(buf);
            self.ring.release();
            result
        }
    }

    impl smoltcp::phy::TxToken for TxToken<'_> {
        fn consume<R, F>(self, len: usize, f: F) -> R
        where
            F: FnOnce(&mut [u8]) -> R,
        {
            let frame_len = len.clamp(MIN_FRAME_LEN, BUF_LEN);
            let buf = unsafe {
                core::slice::from_raw_parts_mut(
                    self.ring.buffers.add(self.ring.index * BUF_LEN),
                    frame_len,
                )
            };
            buf[len.min(frame_len)..].fill(0);
            let result = f(&mut buf[..len.min(frame_len)]);
            self.ring.submit(frame_len);
            result
        }
    }

    impl Device for Genet {
        type RxToken<'a> = RxToken<'a>;
        type TxToken<'a> = TxToken<'a>;

        fn receive(&mut self, _timestamp: NetInstant) -> Option<(RxToken<'_>, TxToken<'_>)> {
            self.link?;
            let (_, len) = self.rx_next()?;
            if !self.tx_free() {
                return None;
            }
            Some((
                RxToken {
                    ring: &mut self.rx,
                    len,
                },
                TxToken { ring: &mut self.tx },
            ))
        }

        fn transmit(&mut self, _timestamp: NetInstant) -> Option<TxToken<'_>> {
            if self.link.is_none() || !self.tx_free() {
                return None;
            }
            Some(TxToken { ring: &mut self.tx })
        }

        fn capabilities(&self) -> DeviceCapabilities {
            let mut caps = DeviceCapabilities::default();
            caps.medium = Medium::Ethernet;
            caps.max_transmission_unit = 1514;
            caps.max_burst_size = Some(1);
            caps
        }
    }
}

// --- embassy-net glue ---

/// [`embassy_net_driver::Driver`] for the polled GENET (`embassy-net`
/// feature). Nothing raises an interrupt, so whenever the driver has
/// nothing to hand out it wakes the network task again at once; it is
/// polled on every executor pass. [`Driver::link_state`] also runs
/// [`Genet::poll_link`], which reads the PHY at most every 500 ms.
///
/// [`Driver::link_state`]: embassy_net_driver::Driver::link_state
#[cfg(feature = "embassy-net")]
mod embassy_net_glue {
    use super::{BUF_LEN, Genet, MIN_FRAME_LEN, RX_BUF_OFFSET, RxToken, TxToken};
    use core::task::Context;
    use embassy_net_driver::{Capabilities, Driver, HardwareAddress, LinkState};

    impl embassy_net_driver::RxToken for RxToken<'_> {
        fn consume<R, F>(self, f: F) -> R
        where
            F: FnOnce(&mut [u8]) -> R,
        {
            let buf = unsafe {
                core::slice::from_raw_parts_mut(
                    self.ring
                        .buffers
                        .add(self.ring.index * BUF_LEN + RX_BUF_OFFSET),
                    self.len - RX_BUF_OFFSET,
                )
            };
            let result = f(buf);
            self.ring.release();
            result
        }
    }

    impl embassy_net_driver::TxToken for TxToken<'_> {
        fn consume<R, F>(self, len: usize, f: F) -> R
        where
            F: FnOnce(&mut [u8]) -> R,
        {
            let frame_len = len.clamp(MIN_FRAME_LEN, BUF_LEN);
            let buf = unsafe {
                core::slice::from_raw_parts_mut(
                    self.ring.buffers.add(self.ring.index * BUF_LEN),
                    frame_len,
                )
            };
            buf[len.min(frame_len)..].fill(0);
            let result = f(&mut buf[..len.min(frame_len)]);
            self.ring.submit(frame_len);
            result
        }
    }

    impl Driver for Genet {
        type RxToken<'a> = RxToken<'a>;
        type TxToken<'a> = TxToken<'a>;

        fn receive(&mut self, cx: &mut Context) -> Option<(RxToken<'_>, TxToken<'_>)> {
            let ready = self.link.is_some() && self.tx_free();
            let frame = if ready { self.rx_next() } else { None };
            let Some((_, len)) = frame else {
                cx.waker().wake_by_ref();
                return None;
            };
            Some((
                RxToken {
                    ring: &mut self.rx,
                    len,
                },
                TxToken { ring: &mut self.tx },
            ))
        }

        fn transmit(&mut self, cx: &mut Context) -> Option<TxToken<'_>> {
            if self.link.is_none() || !self.tx_free() {
                cx.waker().wake_by_ref();
                return None;
            }
            Some(TxToken { ring: &mut self.tx })
        }

        fn link_state(&mut self, cx: &mut Context) -> LinkState {
            cx.waker().wake_by_ref();
            match self.poll_link() {
                Some(_) => LinkState::Up,
                None => LinkState::Down,
            }
        }

        fn capabilities(&self) -> Capabilities {
            let mut caps = Capabilities::default();
            caps.max_transmission_unit = 1514;
            caps.max_burst_size = Some(1);
            caps
        }

        fn hardware_address(&self) -> HardwareAddress {
            HardwareAddress::Ethernet(self.mac)
        }
    }
}
