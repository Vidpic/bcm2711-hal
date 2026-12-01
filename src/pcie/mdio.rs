//! SerDes MDIO access and spread-spectrum clocking.

use super::controller::wait;
use super::regs::*;
use crate::arch_timer::{self, Duration};
use crate::pac::Mmio;

pub(super) fn mdio_packet(port: u32, regad: u32, cmd: u32) -> u32 {
    (port << 16) & 0xF_0000 | regad & 0xFFFF | (cmd << 20) & 0xFFF0_0000
}

/// Polls `reg` until `done(value)`, at most ~100 µs (U-Boot's
/// `readl_poll_timeout(.., 100)`).
fn mdio_poll(regs: Mmio, reg: usize, done: impl Fn(u32) -> bool) -> Result<u32, ()> {
    let start = arch_timer::now();
    loop {
        let v = regs.read(reg);
        if done(v) {
            return Ok(v);
        }
        if arch_timer::now() - start > Duration::micros(100) {
            return Err(());
        }
    }
}

fn mdio_read(regs: Mmio, port: u32, regad: u32) -> Result<u32, ()> {
    regs.write(
        PCIE_RC_DL_MDIO_ADDR,
        mdio_packet(port, regad, MDIO_CMD_READ),
    );
    regs.read(PCIE_RC_DL_MDIO_ADDR);
    mdio_poll(regs, PCIE_RC_DL_MDIO_RD_DATA, |d| d & MDIO_DATA_DONE != 0)
        .map(|d| d & MDIO_DATA_MASK)
}

fn mdio_write(regs: Mmio, port: u32, regad: u32, data: u16) -> Result<(), ()> {
    regs.write(
        PCIE_RC_DL_MDIO_ADDR,
        mdio_packet(port, regad, MDIO_CMD_WRITE),
    );
    regs.read(PCIE_RC_DL_MDIO_ADDR);
    regs.write(PCIE_RC_DL_MDIO_WR_DATA, MDIO_DATA_DONE | data as u32);
    mdio_poll(regs, PCIE_RC_DL_MDIO_WR_DATA, |d| d & MDIO_DATA_DONE == 0).map(|_| ())
}

/// Enables spread-spectrum clocking through the SerDes MDIO registers
/// (`brcm_pcie_set_ssc`); `Ok` once SSC is on and the PLL locked.
pub(super) fn set_ssc(regs: Mmio) -> Result<(), ()> {
    mdio_write(regs, MDIO_PORT0, SET_ADDR_OFFSET, SSC_REGS_ADDR)?;
    let ctl = mdio_read(regs, MDIO_PORT0, SSC_CNTL_OFFSET)?;
    mdio_write(
        regs,
        MDIO_PORT0,
        SSC_CNTL_OFFSET,
        (ctl | SSC_CNTL_OVRD_EN | SSC_CNTL_OVRD_VAL) as u16,
    )?;
    wait(Duration::millis(1));
    let status = mdio_read(regs, MDIO_PORT0, SSC_STATUS_OFFSET)?;
    if status & SSC_STATUS_SSC != 0 && status & SSC_STATUS_PLL_LOCK != 0 {
        Ok(())
    } else {
        Err(())
    }
}
