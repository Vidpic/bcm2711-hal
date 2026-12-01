//! Bus enumeration, BAR sizing and assignment and bridge windows.

use super::regs::*;
use super::{Bar, Bdf, Device, Error, OUTBOUND_PCI, OUTBOUND_SIZE, Pcie, cpu_address};

impl Pcie {
    /// Enumerates everything behind the root port: assigns bus numbers,
    /// sizes and assigns memory BARs from the outbound window, programs
    /// bridge windows and enables memory decoding and bus mastering. Fills
    /// `out` with the functions found (the root port is not included) and
    /// returns their count.
    ///
    /// Safe to call again: everything is reassigned from scratch.
    pub fn enumerate(&mut self, out: &mut [Option<Device>]) -> Result<usize, Error> {
        out.fill(None);
        let mut state = Enum {
            next_bus: 1,
            next_mem: OUTBOUND_PCI,
            count: 0,
        };
        // The root port is a bridge: bus 0 → 1..=subordinate.
        let window_start = state.next_mem;
        self.write_config32(Bdf::ROOT, PCI_PRIMARY_BUS, 0x00FF_0100)?;
        self.scan_bus(1, &mut state, out, 0)?;
        let subordinate = state.next_bus - 1;
        self.write_config32(
            Bdf::ROOT,
            PCI_PRIMARY_BUS,
            (subordinate as u32) << 16 | 0x0100,
        )?;
        self.set_bridge_window(Bdf::ROOT, window_start, state.next_mem)?;
        let cmd = self.read_config16(Bdf::ROOT, PCI_COMMAND)?;
        self.write_config16(
            Bdf::ROOT,
            PCI_COMMAND,
            cmd | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER,
        )?;
        Ok(state.count)
    }

    fn scan_bus(
        &mut self,
        bus: u8,
        state: &mut Enum,
        out: &mut [Option<Device>],
        depth: u8,
    ) -> Result<(), Error> {
        let devices = if bus < 2 { 1 } else { 32 };
        for dev in 0..devices {
            for func in 0..8 {
                let bdf = Bdf::new(bus, dev, func);
                let Some((vendor, device)) = self.probe(bdf) else {
                    if func == 0 {
                        break;
                    }
                    continue;
                };
                let class_rev = self.read_config32(bdf, PCI_CLASS_REVISION)?;
                let header = self.read_config8(bdf, PCI_HEADER_TYPE)?;
                let header_type = header & 0x7F;
                let multi = header & 0x80 != 0;

                // Disable decoding while sizing BARs.
                let cmd = self.read_config16(bdf, PCI_COMMAND)?;
                self.write_config16(
                    bdf,
                    PCI_COMMAND,
                    cmd & !(PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER),
                )?;
                let nbars = if header_type == 1 {
                    2
                } else if header_type == 0 {
                    6
                } else {
                    0
                };
                let bars = self.assign_bars(bdf, nbars, state)?;

                if header_type == 1 && depth < 8 {
                    // Bridge (switch port): number its secondary bus and
                    // recurse, then close its window around the children.
                    let secondary = state.next_bus;
                    state.next_bus = state.next_bus.saturating_add(1);
                    self.write_config32(
                        bdf,
                        PCI_PRIMARY_BUS,
                        0xFF << 16 | (secondary as u32) << 8 | bus as u32,
                    )?;
                    let start = align_up(state.next_mem, 1 << 20);
                    state.next_mem = start;
                    self.scan_bus(secondary, state, out, depth + 1)?;
                    let subordinate = state.next_bus - 1;
                    self.write_config32(
                        bdf,
                        PCI_PRIMARY_BUS,
                        (subordinate as u32) << 16 | (secondary as u32) << 8 | bus as u32,
                    )?;
                    self.set_bridge_window(bdf, start, state.next_mem)?;
                }

                self.write_config16(
                    bdf,
                    PCI_COMMAND,
                    cmd | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER,
                )?;

                let slot = out.get_mut(state.count).ok_or(Error::TooManyDevices)?;
                *slot = Some(Device {
                    bdf,
                    vendor,
                    device,
                    class: class_rev >> 8,
                    revision: class_rev as u8,
                    header_type,
                    bars,
                });
                state.count += 1;

                if func == 0 && !multi {
                    break;
                }
            }
        }
        Ok(())
    }

    /// Sizes BARs 0..n and assigns memory BARs from the window.
    fn assign_bars(
        &mut self,
        bdf: Bdf,
        n: u8,
        state: &mut Enum,
    ) -> Result<[Option<Bar>; 6], Error> {
        let mut bars = [None; 6];
        let mut i = 0;
        while i < n {
            let off = PCI_BAR0 + 4 * i as u16;
            let orig = self.read_config32(bdf, off)?;
            self.write_config32(bdf, off, 0xFFFF_FFFF)?;
            let lo = self.read_config32(bdf, off)?;
            self.write_config32(bdf, off, orig)?;
            if lo == 0 || lo == 0xFFFF_FFFF && orig == 0xFFFF_FFFF {
                i += 1;
                continue;
            }
            if lo & 1 != 0 {
                // I/O BAR: report the size, leave it unassigned.
                let size = (!(lo & !0x3) as u64 + 1) & 0xFFFF_FFFF;
                bars[i as usize] = Some(Bar {
                    index: i,
                    size,
                    pci_address: 0,
                    cpu_address: 0,
                    is_64bit: false,
                    prefetchable: false,
                    io: true,
                });
                i += 1;
                continue;
            }
            let is_64bit = (lo >> 1) & 3 == 2;
            let prefetchable = lo & 8 != 0;
            let mut mask = (lo & !0xF) as u64;
            if is_64bit && i + 1 < 6 {
                let off_hi = off + 4;
                let orig_hi = self.read_config32(bdf, off_hi)?;
                self.write_config32(bdf, off_hi, 0xFFFF_FFFF)?;
                let hi = self.read_config32(bdf, off_hi)?;
                self.write_config32(bdf, off_hi, orig_hi)?;
                mask |= (hi as u64) << 32;
            } else {
                mask |= 0xFFFF_FFFF_0000_0000;
            }
            let size = (!mask).wrapping_add(1);
            if size == 0 {
                i += if is_64bit { 2 } else { 1 };
                continue;
            }
            let addr = align_up(state.next_mem, size);
            if addr + size > OUTBOUND_PCI + OUTBOUND_SIZE {
                return Err(Error::WindowExhausted);
            }
            state.next_mem = addr + size;
            self.write_config32(bdf, off, addr as u32)?;
            if is_64bit {
                self.write_config32(bdf, off + 4, (addr >> 32) as u32)?;
            }
            bars[i as usize] = Some(Bar {
                index: i,
                size,
                pci_address: addr,
                cpu_address: cpu_address(addr).unwrap_or(0),
                is_64bit,
                prefetchable,
                io: false,
            });
            i += if is_64bit { 2 } else { 1 };
        }
        Ok(bars)
    }

    /// Programs the non-prefetchable memory window of a bridge to cover
    /// `[start, end)` (1 MiB granularity) and closes its prefetchable
    /// window: all BARs, also prefetchable ones, live in the single
    /// outbound window below 4 GiB.
    fn set_bridge_window(&mut self, bdf: Bdf, start: u64, end: u64) -> Result<(), Error> {
        let end = align_up(end, 1 << 20);
        if end > start {
            let base = ((start >> 16) as u32) & 0xFFF0;
            let limit = (((end - 1) >> 16) as u32) & 0xFFF0;
            self.write_config32(bdf, PCI_MEMORY_BASE, limit << 16 | base)?;
        } else {
            // Base above limit: window closed.
            self.write_config32(bdf, PCI_MEMORY_BASE, 0x0000_FFF0)?;
        }
        self.write_config32(bdf, PCI_PREF_MEMORY_BASE, 0x0000_FFF0)?;
        self.write_config32(bdf, PCI_PREF_BASE_UPPER32, 0)?;
        self.write_config32(bdf, PCI_PREF_LIMIT_UPPER32, 0)?;
        Ok(())
    }
}

struct Enum {
    next_bus: u8,
    next_mem: u64,
    count: usize,
}

pub(super) const fn align_up(v: u64, align: u64) -> u64 {
    (v + align - 1) & !(align - 1)
}
