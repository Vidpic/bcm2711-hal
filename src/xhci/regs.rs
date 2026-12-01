//! Register offsets and bits (xHCI 1.2, chapter 5) and MMIO helpers.

use crate::arch_timer::{self, Duration};

// ---------------------------------------------------------------------------
// Registers (xHCI 1.2, chapter 5)

pub(super) const CAPLENGTH: usize = 0x00;
pub(super) const HCSPARAMS1: usize = 0x04;
pub(super) const HCSPARAMS2: usize = 0x08;
pub(super) const HCCPARAMS1: usize = 0x10;
pub(super) const DBOFF: usize = 0x14;
pub(super) const RTSOFF: usize = 0x18;

pub(super) const USBCMD: usize = 0x00;
pub(super) const USBSTS: usize = 0x04;
pub(super) const PAGESIZE: usize = 0x08;
pub(super) const CRCR: usize = 0x18;
pub(super) const DCBAAP: usize = 0x30;
pub(super) const CONFIG: usize = 0x38;
pub(super) const PORTSC_BASE: usize = 0x400;

pub(super) const CMD_RS: u32 = 1 << 0;
pub(super) const CMD_HCRST: u32 = 1 << 1;
pub(super) const CMD_INTE: u32 = 1 << 2;

pub(super) const STS_HCH: u32 = 1 << 0;
pub(super) const STS_HSE: u32 = 1 << 2;
pub(super) const STS_EINT: u32 = 1 << 3;
pub(super) const STS_PCD: u32 = 1 << 4;
pub(super) const STS_CNR: u32 = 1 << 11;
pub(super) const STS_HCE: u32 = 1 << 12;

pub(super) const HCC_PPC: u32 = 1 << 3;
pub(super) const HCC_CSZ: u32 = 1 << 2;

// Interrupter 0 (runtime base + 0x20).
const IR0: usize = 0x20;
pub(super) const IMAN: usize = IR0;
pub(super) const IMOD: usize = IR0 + 0x04;
pub(super) const ERSTSZ: usize = IR0 + 0x08;
pub(super) const ERSTBA: usize = IR0 + 0x10;
pub(super) const ERDP: usize = IR0 + 0x18;
pub(super) const IMAN_IP: u32 = 1 << 0;
pub(super) const IMAN_IE: u32 = 1 << 1;
pub(super) const ERDP_EHB: u32 = 1 << 3;

// PORTSC.
pub(super) const PORT_CCS: u32 = 1 << 0;
pub(super) const PORT_PED: u32 = 1 << 1;
pub(super) const PORT_OCA: u32 = 1 << 3;
pub(super) const PORT_PR: u32 = 1 << 4;
pub(super) const PORT_PP: u32 = 1 << 9;
/// Change bits (write 1 to clear): CSC, PEC, WRC, OCC, PRC, PLC, CEC.
pub(super) const PORT_CHANGES: u32 = 0x7F << 17;
/// Bits to write back unchanged (Linux `xhci_port_state_to_neutral`:
/// read-only and read-write-sticky bits; never PED or a change bit).
pub(super) const PORT_NEUTRAL: u32 = (1 << 0) | (1 << 3) | (0xF << 10) | (1 << 30) // RO
    | (0xF << 5) | (1 << 9) | (0x3 << 14) | (0x7 << 25); // RWS

pub(super) fn rd32(a: usize) -> u32 {
    unsafe { core::ptr::read_volatile(a as *const u32) }
}

pub(super) fn wr32(a: usize, v: u32) {
    unsafe { core::ptr::write_volatile(a as *mut u32, v) }
}

/// 64-bit register write as two 32-bit halves, low first (works on
/// controllers without 64-bit MMIO).
pub(super) fn wr64(a: usize, v: u64) {
    wr32(a, v as u32);
    wr32(a + 4, (v >> 32) as u32);
}

pub(super) fn wait_until(timeout: Duration, mut f: impl FnMut() -> bool) -> bool {
    let start = arch_timer::now();
    loop {
        if f() {
            return true;
        }
        if arch_timer::now() - start > timeout {
            return false;
        }
        core::hint::spin_loop();
    }
}
