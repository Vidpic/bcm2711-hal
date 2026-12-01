//! Card identification and initialisation for SD and MMC/eMMC.

use super::card::*;
use super::regs::*;
use super::*;
use crate::arch_timer::{self, Duration};
use crate::mailbox;
use fugit::HertzU32;

impl<I: SdhciInstance> Sdhci<I> {
    // --- card initialisation ---

    /// Identifies and initialises the card: SD first, then MMC/eMMC.
    /// Leaves it selected, at the widest bus and fastest timing allowed by
    /// card, controller and [`Config`].
    pub fn init_card(&mut self) -> Result<CardInfo, Error> {
        self.card = None;
        if self.config.select_3v3_io
            && let Some(line) = I::IO_VOLTAGE_EXPANDER_LINE
        {
            // Expander lines are 128 + n for the mailbox GPIO tags. A
            // firmware without the expander (e.g. 0x6a0eea79 on a CM4)
            // does not handle the tag: then there is no line to switch
            // and the I/O voltage stays as booted.
            match mailbox::set_firmware_gpio(128 + line, false) {
                Ok(()) => arch_timer::wait(Duration::millis(5)),
                Err(mailbox::Error::TagNotHandled(_)) => {}
                Err(e) => return Err(Error::Mailbox(e)),
            }
        }
        self.reset_host()?;
        if self.config.check_card_detect && !self.card_present() {
            return Err(Error::NoCard);
        }
        // >= 74 clocks after power-up.
        arch_timer::wait(Duration::millis(2));

        self.command(0, 0, Resp::None, None)?;
        arch_timer::wait(Duration::millis(1));

        // CMD8: SD v2 voltage check (pattern 0xAA, 2.7-3.6 V).
        let v2 = match self.command(8, 0x1AA, Resp::R1, None) {
            Ok(r) if r[0] & 0xFFF == 0x1AA => true,
            Ok(_) => return Err(Error::VoltageMismatch),
            Err(Error::CommandTimeout(_)) | Err(Error::Timeout) => false,
            Err(e) => return Err(e),
        };

        match self.sd_power_up(v2) {
            Ok(kind) => self.init_sd(kind),
            Err(Error::CommandTimeout(_)) | Err(Error::Timeout) | Err(Error::InitTimeout) => {
                // No SD answer: try MMC.
                self.command(0, 0, Resp::None, None)?;
                arch_timer::wait(Duration::millis(1));
                let kind = self.mmc_power_up()?;
                self.init_mmc(kind)
            }
            Err(e) => Err(e),
        }
    }

    fn sd_power_up(&mut self, v2: bool) -> Result<CardKind, Error> {
        let arg = OCR_VOLTAGES | if v2 { OCR_HCS } else { 0 };
        let start = arch_timer::now();
        loop {
            let ocr = self.app_command(41, arg, Resp::R3, None)?[0];
            if ocr & OCR_BUSY_DONE != 0 {
                if ocr & OCR_VOLTAGES == 0 {
                    return Err(Error::VoltageMismatch);
                }
                return Ok(match (v2, ocr & OCR_HCS != 0) {
                    (false, _) => CardKind::SdV1,
                    (true, false) => CardKind::SdSc,
                    (true, true) => CardKind::SdHc,
                });
            }
            if arch_timer::now() - start > Duration::millis(1000) {
                return Err(Error::InitTimeout);
            }
            arch_timer::wait(Duration::millis(10));
        }
    }

    fn mmc_power_up(&mut self) -> Result<CardKind, Error> {
        let start = arch_timer::now();
        loop {
            let ocr = match self.command(1, OCR_VOLTAGES | OCR_HCS, Resp::R3, None) {
                Ok(r) => r[0],
                Err(Error::CommandTimeout(_)) | Err(Error::Timeout) => {
                    return Err(Error::NoResponse);
                }
                Err(e) => return Err(e),
            };
            if ocr & OCR_BUSY_DONE != 0 {
                // Access mode bits 30:29 = 0b10: sector mode.
                return Ok(if (ocr >> 29) & 3 == 2 {
                    CardKind::MmcHc
                } else {
                    CardKind::Mmc
                });
            }
            if arch_timer::now() - start > Duration::millis(1000) {
                return Err(Error::InitTimeout);
            }
            arch_timer::wait(Duration::millis(10));
        }
    }

    /// CMD2 + CMD3 + CMD9; returns (rca, cid, csd).
    fn identify(&mut self, sd: bool) -> Result<(u16, u128, u128), Error> {
        let cid = r2_to_u128(self.command(2, 0, Resp::R2, None)?);
        let rca = if sd {
            (self.command(3, 0, Resp::R1, None)?[0] >> 16) as u16
        } else {
            self.command(3, 1 << 16, Resp::R1, None)?;
            1
        };
        let csd = r2_to_u128(self.command(9, (rca as u32) << 16, Resp::R2, None)?);
        Ok((rca, cid, csd))
    }

    fn finish(&mut self, info: CardInfo) -> Result<CardInfo, Error> {
        if !info.kind.block_addressed() {
            self.command(16, BLOCK_LEN as u32, Resp::R1, None)?;
        }
        self.card = Some(info);
        Ok(info)
    }

    fn init_sd(&mut self, kind: CardKind) -> Result<CardInfo, Error> {
        let (rca, cid_raw, csd) = self.identify(true)?;
        let mut info = CardInfo {
            kind,
            rca,
            cid: Cid::decode(cid_raw, true),
            csd,
            num_blocks: csd_capacity_blocks(csd),
            bus_width: BusWidth::One,
            frequency: HertzU32::from_raw(0),
            high_speed: false,
        };
        self.card = Some(info);
        let f = self.set_clock(25_000_000.min(self.config.max_frequency.raw()))?;
        self.command(7, (rca as u32) << 16, Resp::R1b, None)?;

        // SCR: supported bus widths and spec version.
        let mut scr = [0u8; 8];
        self.app_command(
            51,
            0,
            Resp::R1,
            Some(DataSetup {
                block_size: 8,
                blocks: 1,
                read: true,
            }),
        )?;
        self.read_pio(51, 8, 1, |_, d| scr.copy_from_slice(d))?;
        let scr = u64::from_be_bytes(scr);
        let spec = (scr >> 56) & 0xF;
        let widths = (scr >> 48) & 0xF;

        if widths & 0b100 != 0 && self.config.max_bus_width >= BusWidth::Four {
            self.app_command(6, 2, Resp::R1, None)?;
            self.set_bus_width(BusWidth::Four);
            info.bus_width = BusWidth::Four;
        }
        info.frequency = HertzU32::from_raw(f);

        if self.config.high_speed
            && spec >= 1
            && self.caps_high_speed()
            && self.config.max_frequency.raw() > 25_000_000
        {
            // CMD6 mode 0: query function group 1.
            let mut status = [0u8; 64];
            self.command(
                6,
                0x00FF_FFF1,
                Resp::R1,
                Some(DataSetup {
                    block_size: 64,
                    blocks: 1,
                    read: true,
                }),
            )?;
            self.read_pio(6, 64, 1, |_, d| status.copy_from_slice(d))?;
            if status[13] & 0x02 != 0 {
                self.command(
                    6,
                    0x80FF_FFF1,
                    Resp::R1,
                    Some(DataSetup {
                        block_size: 64,
                        blocks: 1,
                        read: true,
                    }),
                )?;
                self.read_pio(6, 64, 1, |_, d| status.copy_from_slice(d))?;
                if status[16] & 0xF == 1 {
                    self.set_high_speed();
                    let f = self.set_clock(50_000_000.min(self.config.max_frequency.raw()))?;
                    info.high_speed = true;
                    info.frequency = HertzU32::from_raw(f);
                }
            }
        }
        self.finish(info)
    }

    fn caps_high_speed(&self) -> bool {
        // The Arasan reports no capabilities; it still does 50 MHz.
        I::ARASAN || self.caps & CAP_HIGH_SPEED != 0
    }

    /// CMD6 SWITCH (write byte `value` to EXT_CSD[`index`]), then checks.
    fn mmc_switch(&mut self, index: u8, value: u8) -> Result<(), Error> {
        let arg = 3 << 24 | (index as u32) << 16 | (value as u32) << 8;
        self.command(6, arg, Resp::R1b, None)?;
        let s = self.card_status()?;
        if s & R1_SWITCH_ERROR != 0 {
            return Err(Error::SwitchFailed);
        }
        Ok(())
    }

    fn init_mmc(&mut self, kind: CardKind) -> Result<CardInfo, Error> {
        let (rca, cid_raw, csd) = self.identify(false)?;
        let mut info = CardInfo {
            kind,
            rca,
            cid: Cid::decode(cid_raw, false),
            csd,
            num_blocks: csd_capacity_blocks(csd),
            bus_width: BusWidth::One,
            frequency: HertzU32::from_raw(0),
            high_speed: false,
        };
        self.card = Some(info);
        let f = self.set_clock(20_000_000.min(self.config.max_frequency.raw()))?;
        info.frequency = HertzU32::from_raw(f);
        self.command(7, (rca as u32) << 16, Resp::R1b, None)?;

        let spec_vers = bits(csd, 125, 122);
        if spec_vers >= 4 {
            let mut ext = [0u8; BLOCK_LEN];
            self.command(
                8,
                0,
                Resp::R1,
                Some(DataSetup {
                    block_size: 512,
                    blocks: 1,
                    read: true,
                }),
            )?;
            self.read_pio(8, BLOCK_LEN, 1, |_, d| ext.copy_from_slice(d))?;
            let sectors = u32::from_le_bytes([ext[212], ext[213], ext[214], ext[215]]);
            if kind == CardKind::MmcHc && sectors != 0 {
                info.num_blocks = sectors as u64;
            }
            let card_type = ext[196];

            let width = self.config.max_bus_width.min(I::MAX_BUS_WIDTH);
            let width = if width == BusWidth::Eight && self.caps & CAP_8BIT == 0 {
                BusWidth::Four
            } else {
                width
            };
            let code = match width {
                BusWidth::One => 0,
                BusWidth::Four => 1,
                BusWidth::Eight => 2,
            };
            if code != 0 {
                self.mmc_switch(183, code)?;
                self.set_bus_width(width);
                info.bus_width = width;
            }
            let max = self.config.max_frequency.raw();
            if self.config.high_speed
                && card_type & 0x3 != 0
                && max > 20_000_000
                && self.caps_high_speed()
            {
                self.mmc_switch(185, 1)?;
                self.set_high_speed();
                let target = if card_type & 0x2 != 0 {
                    52_000_000
                } else {
                    26_000_000
                };
                let f = self.set_clock(target.min(max))?;
                info.high_speed = true;
                info.frequency = HertzU32::from_raw(f);
            }
        }
        self.finish(info)
    }
}
