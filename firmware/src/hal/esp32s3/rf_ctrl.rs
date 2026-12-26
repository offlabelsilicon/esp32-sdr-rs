//! Extended ESP32-S3 RF controls and diagnostics beyond basic gain/filter tuning:
//! RSSI/noise-floor/CCA/saturation readback, PBUS gain-stage words, raw gain-index
//! forcing/refresh (`0..=82`), receive I/Q correction, arbitrary analog RC filter codes
//! with save/restore, and (`tx`) on-die PA envelope TX I/Q self-calibration.
//!
//! Register layouts are derived from vendor `libphy.a`, `esp-sdr` (`rx_gain_verify.c`),
//! `eSpDR`, and `esp32-sdr-trx`, and verified live on `ESP32-S3-N8R2` silicon.

use esp_hal::delay::Delay;

#[cfg(feature = "tx")]
use super::regs::rom;
use super::regs::{
    AGC_CTRL_REG, AGC_DISABLE_REG, AGC_RX_FORCE_REG, FE_WIDTH_REG, GAIN, I2C_BB_FILTER,
    IQ_CORR_REG, NOISE_FLOOR_REG, PBUS_BB_GAIN_REG, PBUS_RF_GAIN_REG, PBUS_STATUS_REG, RSSI_REG,
    RX_SAT_REG, analog_read, analog_write, peek, poke,
};
use super::{RadioError, SocRadio};

/// Receive I/Q correction field + mode bits in [`IQ_CORR_REG`] (`0x6000607C[28:16]`).
const RX_IQ_MASK: u32 = 0x1FFF_0000;
/// TX I/Q correction field + mode bits in [`IQ_CORR_REG`] (`0x6000607C[12:0]`).
#[cfg(feature = "tx")]
const TX_IQ_MASK: u32 = 0x1FFF;
/// Manual TX IQ mode bits: bit 11 set (`0x0800`), bit 12 clear.
#[cfg(feature = "tx")]
const TX_IQ_MANUAL: u32 = 1 << 11;
/// Maximum calibrated ESP32-S3 RX gain-table index (`AGC_GAIN_MAX_VALID = 82`,
/// matching observed `GAIN[14:8] = 0x52` on ESP32-S3 silicon).
///
/// Silicon-verified direction: `0` = minimum gain, `82` = maximum gain (~`1 dB`/step).
pub const RX_GAIN_INDEX_MAX: u8 = 82;
/// Silicon-verified RX clock-domain PBUS latch settle after writing `GAIN`
/// (`0/50` readback misses vs. `49/50` immediate on ESP32-S3-N8R2).
const PBUS_LATCH_SETTLE_US: u32 = 2;

/// Snapshot of ESP32-S3 RF/analog status and raw control registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RfDiag {
    /// Signed `phy_get_rssi` estimate: `(0x6001C06C[15:8]) + (noise_floor >> 2)`.
    pub rssi_raw: i16,
    /// Signed noise floor: `(0x6001C050 & 0x3FF) - 0x400`.
    pub noise_floor_raw: i16,
    /// Low 8 bits of `phy_get_cca` (`0x6001C01C & 0xFF`).
    pub cca_raw: u8,
    /// Raw 7-bit RX saturation monitor field `0x6001C08C[18:12]`.
    pub rx_sat_field: u8,
    /// Raw RX saturation monitor register `0x6001C08C`.
    pub rx_sat_reg: u32,
    /// Raw AGC control register `0x6001C01C`.
    pub agc_ctrl: u32,
    /// Raw AGC gain-force register `0x6001C02C` (index `31:24`, force `23`).
    pub gain_force: u32,
    /// Raw AGC RX-force register `0x6001C080`.
    pub agc_rx_force: u32,
    /// RF/LNA PBUS readback word `0x60006118[17:9]` (`0x180 | rf`).
    pub pbus_rf_word: u16,
    /// Baseband fine-gain PBUS readback word `0x6000611C[26:18]` (`bb 0..511`).
    pub pbus_bb_word: u16,
    /// Raw RX/TX I/Q correction register `0x6000607C`.
    pub iq_correction: u32,
    /// Raw front-end width register `0x60006100`.
    pub fe_width: u32,
}

/// Result of the on-die PA envelope TX I/Q self-calibration (`tx` feature).
#[cfg(feature = "tx")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxIqCal {
    /// Best gain coefficient from the two-pass coordinate search.
    pub gain: i8,
    /// Best phase coefficient from the two-pass coordinate search.
    pub phase: i8,
    /// Sum of uncalibrated envelope-detector mismatch terms (lower is better).
    pub mismatch_before: i32,
    /// Mean post-search mismatch term (same metric as vendor reference selfcal).
    pub mismatch_after: i32,
    /// Raw `IQ_CORR_REG` value holding the calibrated TX fields + manual mode.
    pub register: u32,
}

#[inline]
const fn sign_extend(value: u32, bits: u32) -> i8 {
    let shift = 32 - bits;
    ((value << shift) as i32 >> shift) as i8
}

impl SocRadio {
    /// Reads a coherent snapshot of RSSI, noise floor, CCA, saturation, AGC,
    /// PBUS gain-stage, I/Q correction, and width registers.
    #[must_use]
    pub fn read_rf_diag(&self) -> RfDiag {
        let noise_floor_raw = (((peek(NOISE_FLOOR_REG) & 0x3FF) as i32) - 0x400) as i16;
        let rssi_byte = (peek(RSSI_REG) & 0xFF00) >> 8;
        let rssi_raw = (rssi_byte as i32 + i32::from(noise_floor_raw >> 2)) as i16;
        let rx_sat_reg = peek(RX_SAT_REG);
        let gain_force = peek(GAIN);
        RfDiag {
            rssi_raw,
            noise_floor_raw,
            cca_raw: (peek(AGC_CTRL_REG) & 0xFF) as u8,
            rx_sat_field: ((rx_sat_reg >> 12) & 0x7F) as u8,
            rx_sat_reg,
            agc_ctrl: peek(AGC_CTRL_REG),
            gain_force,
            agc_rx_force: peek(AGC_RX_FORCE_REG),
            pbus_rf_word: ((peek(PBUS_RF_GAIN_REG) >> 9) & 0x1FF) as u16,
            pbus_bb_word: ((peek(PBUS_BB_GAIN_REG) >> 18) & 0x1FF) as u16,
            iq_correction: peek(IQ_CORR_REG),
            fe_width: peek(FE_WIDTH_REG),
        }
    }

    /// Reads the hardware-selected PBUS gain words `(rf_word, bb_word)`.
    ///
    /// `rf_word` is `0x60006118[17:9]` (`0x180 | rf`); `bb_word` is
    /// `0x6000611C[26:18]` (`bb 0..511`). A lost force can be detected by
    /// checking whether these words still match a previously captured snapshot.
    #[must_use]
    pub fn read_pbus_gain_words(&self) -> (u16, u16) {
        (
            ((peek(PBUS_RF_GAIN_REG) >> 9) & 0x1FF) as u16,
            ((peek(PBUS_BB_GAIN_REG) >> 18) & 0x1FF) as u16,
        )
    }

    /// Re-applies the currently held forced RX gain selector (`GAIN` register
    /// `0x6001C02C`, bits `31:22`) and waits `2 us` for the RX clock domain
    /// to latch the new PBUS RF/BB words cleanly.
    pub fn refresh_rx_gain(&self) {
        poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
        Delay::new().delay_micros(PBUS_LATCH_SETTLE_US);
    }

    /// Disables the Wi-Fi RX AGC and forces a raw gain-table index `0..=82`
    /// (`0` = minimum gain, `82` = maximum gain, ~`1 dB`/step) using the full
    /// receive-front-end interlock (`AGC_CTRL[22:16] = 0x7F`, `AGC_DISABLE[7] = 1`,
    /// `AGC_RX_FORCE[0] = 1`, `GAIN[31:22] = index | 0b11`, `PBUS_STATUS[15:14] = 0b11`).
    ///
    /// Note that setting `AGC_DISABLE[7]` also freezes the hardware `rssi_raw` monitor;
    /// prefer [`Self::set_rx_gain_index`] when you want manual gain while keeping live
    /// RSSI/noise-floor readback active. Call [`Self::release_manual_rx_gain`] (or
    /// `set_rx_gain_pct(None)`) to restore the saved AGC state.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] for `index > 82`.
    pub fn force_manual_rx_gain(&mut self, index: u8) -> Result<(), RadioError> {
        if index > RX_GAIN_INDEX_MAX {
            return Err(RadioError::OutOfRange);
        }
        self.agc_saved.get_or_insert_with(|| {
            [
                peek(AGC_CTRL_REG),
                peek(AGC_DISABLE_REG),
                peek(AGC_RX_FORCE_REG),
                peek(PBUS_STATUS_REG),
            ]
        });
        self.held_gain = (u32::from(index) << 24) | (0b11 << 22);
        poke(
            AGC_CTRL_REG,
            (peek(AGC_CTRL_REG) & 0xFF00_FFFF) | 0x007F_0000,
        );
        poke(AGC_DISABLE_REG, peek(AGC_DISABLE_REG) | 0x80);
        poke(AGC_RX_FORCE_REG, peek(AGC_RX_FORCE_REG) | 1);
        poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
        poke(PBUS_STATUS_REG, peek(PBUS_STATUS_REG) | 0xC000);
        Delay::new().delay_micros(PBUS_LATCH_SETTLE_US);
        Ok(())
    }

    /// Releases a manual RX gain force applied by [`Self::force_manual_rx_gain`] or
    /// [`Self::set_rx_gain_index`], restoring any saved AGC/PBUS fields and clearing
    /// `GAIN[31:22]`.
    pub fn release_manual_rx_gain(&mut self) {
        if let Some([agc_ctrl, agc_disable, agc_rx_force, pbus_status]) = self.agc_saved.take() {
            let cur = peek(AGC_CTRL_REG);
            poke(
                AGC_CTRL_REG,
                (cur & !0x007F_0000) | (agc_ctrl & 0x007F_0000),
            );
            let cur = peek(AGC_DISABLE_REG);
            poke(AGC_DISABLE_REG, (cur & !0x80) | (agc_disable & 0x80));
            let cur = peek(AGC_RX_FORCE_REG);
            poke(AGC_RX_FORCE_REG, (cur & !1) | (agc_rx_force & 1));
            let cur = peek(PBUS_STATUS_REG);
            poke(PBUS_STATUS_REG, (cur & !0xC000) | (pbus_status & 0xC000));
        }
        self.held_gain = 0;
        poke(GAIN, peek(GAIN) & 0x003F_FFFF);
        Delay::new().delay_micros(PBUS_LATCH_SETTLE_US);
    }

    /// Forces a raw RX gain-table selector index in `0..=82` (`0` = minimum gain,
    /// `82` = maximum gain, ~`1 dB`/step), preserving the hardware RSSI/noise-floor
    /// monitor and waiting `2 us` for the PBUS words to latch.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] for `index > 82`.
    pub fn set_rx_gain_index(&mut self, index: u8) -> Result<(), RadioError> {
        if index > RX_GAIN_INDEX_MAX {
            return Err(RadioError::OutOfRange);
        }
        self.held_gain = (u32::from(index) << 24) | (0b11 << 22);
        self.refresh_rx_gain();
        Ok(())
    }

    /// Decodes the receive I/Q correction fields `(amplitude, phase)` from
    /// `IQ_CORR_REG` (`0x6000607C`): signed 5-bit amplitude in bits `20:16`
    /// and signed 6-bit phase in bits `26:21`.
    #[must_use]
    pub fn rx_iq_correction(&self) -> (i8, i8) {
        let reg = peek(IQ_CORR_REG);
        (
            sign_extend((reg >> 16) & 0x1F, 5),
            sign_extend((reg >> 21) & 0x3F, 6),
        )
    }

    /// Returns `true` when manual receive I/Q correction mode is active
    /// (`0x6000607C[27] = 1`, bit 28 = 0). When bit 28 is set, hardware auto RX I/Q
    /// overrides the manual fields.
    #[must_use]
    pub fn rx_iq_correction_enabled(&self) -> bool {
        let reg = peek(IQ_CORR_REG);
        (reg & (1 << 27)) != 0 && (reg & (1 << 28)) == 0
    }

    /// Applies manual receive I/Q correction coefficients.
    ///
    /// `amplitude` is clamped to `-16..=15` (bits `20:16`) and `phase` to
    /// `-32..=31` (bits `26:21`). Sets bit 27 and clears bit 28 so silicon applies
    /// the manual fields instead of the auto RX I/Q register. TX fields (`12:0`) are
    /// preserved.
    pub fn set_rx_iq_correction(&mut self, amplitude: i8, phase: i8) {
        let amp = u32::from(i32::from(amplitude.clamp(-16, 15)) as u16 & 0x1F);
        let ph = u32::from(i32::from(phase.clamp(-32, 31)) as u16 & 0x3F);
        let fields = (amp << 16) | (ph << 21) | (1 << 27);
        let reg = (peek(IQ_CORR_REG) & !RX_IQ_MASK) | fields;
        poke(IQ_CORR_REG, reg & !(1 << 28));
    }

    /// Restores the receive I/Q correction fields and mode bits to the values
    /// captured during [`SocRadio::new`] (leaving TX fields untouched).
    pub fn restore_rx_iq_correction(&mut self) {
        let reg = (peek(IQ_CORR_REG) & !RX_IQ_MASK) | (self.rx_iq_saved & RX_IQ_MASK);
        poke(IQ_CORR_REG, reg);
    }

    /// Reads the active RX analog RC filter pair `(i_code, q_code)` (`0..=63`).
    #[must_use]
    pub fn active_rx_filter_codes(&self) -> (u8, u8) {
        let base = if self.rx_wideband { 6 } else { 4 };
        (
            analog_read(I2C_BB_FILTER, base) & 63,
            analog_read(I2C_BB_FILTER, base + 1) & 63,
        )
    }

    /// Writes the active RX analog filter bank (`I2C_BB_FILTER` `0x67` regs
    /// `4/5` for 20 MHz or `6/7` for 40 MHz mode) with identical I/Q RC codes.
    ///
    /// Higher codes narrow the analog passband; `0` is widest (`0..=63`).
    pub fn set_rx_filter_code(&mut self, code: u8) {
        self.set_rx_filter_codes(code, code);
    }

    /// Writes independent I and Q RC codes into the active RX analog filter
    /// bank (`0..=63` each).
    pub fn set_rx_filter_codes(&mut self, i_code: u8, q_code: u8) {
        let base = if self.rx_wideband { 6 } else { 4 };
        analog_write(I2C_BB_FILTER, base, i_code & 63);
        analog_write(I2C_BB_FILTER, base + 1, q_code & 63);
    }

    /// Restores all four RX analog filter registers (`4/5` and `6/7`) to the
    /// values captured at [`SocRadio::new`].
    pub fn restore_rx_filter_codes(&mut self) {
        for (bank, regs) in self.rx_filter_saved.iter().enumerate() {
            let base = if bank == 0 { 4 } else { 6 };
            analog_write(I2C_BB_FILTER, base, regs[0]);
            analog_write(I2C_BB_FILTER, base + 1, regs[1]);
        }
    }

    /// Writes independent TX analog filter RC codes (`I2C_BB_FILTER` `0x67`
    /// regs `12/13`, `0..=63` each), saving the boot values on first use.
    pub fn set_tx_filter_codes(&mut self, i_code: u8, q_code: u8) {
        if self.tx_filt_saved.is_none() {
            self.tx_filt_saved = Some((
                analog_read(I2C_BB_FILTER, 12),
                analog_read(I2C_BB_FILTER, 13),
            ));
        }
        analog_write(I2C_BB_FILTER, 12, i_code & 63);
        analog_write(I2C_BB_FILTER, 13, q_code & 63);
    }

    /// Restores the TX analog filter registers (`12/13`) to the values saved
    /// before the first [`Self::set_tx_wideband`] or [`Self::set_tx_filter_codes`]
    /// call.
    pub fn restore_tx_filter_codes(&mut self) {
        if let Some((i_code, q_code)) = self.tx_filt_saved {
            analog_write(I2C_BB_FILTER, 12, i_code);
            analog_write(I2C_BB_FILTER, 13, q_code);
        }
    }

    /// Restores the TX I/Q correction fields and mode bits in `IQ_CORR_REG`
    /// (`0x6000607C[12:0]`) to the boot-time capture (leaving RX fields untouched).
    #[cfg(feature = "tx")]
    pub fn restore_tx_iq_correction(&mut self) {
        let reg = (peek(IQ_CORR_REG) & !TX_IQ_MASK) | (self.tx_iq_saved & TX_IQ_MASK);
        poke(IQ_CORR_REG, reg);
    }

    /// Returns `true` when manual TX I/Q correction mode is active
    /// (`0x6000607C[11] = 1`, bit 12 = 0).
    #[cfg(feature = "tx")]
    #[must_use]
    pub fn tx_iq_correction_enabled(&self) -> bool {
        let reg = peek(IQ_CORR_REG);
        (reg & TX_IQ_MANUAL) != 0 && (reg & (1 << 12)) == 0
    }

    /// Calibrates the TX I/Q correction fields via the on-die PA envelope
    /// detector (`libphy.a` `txcal_debuge_mode` / `txiq_get_mis_pwr`, `~23 ms`).
    ///
    /// This is an opt-in bench/calibration routine: it keys the PA briefly,
    /// pauses normal reception, and restores the RX front end, PLL state, and
    /// calibrated TX I/Q bits (preserving all RX I/Q fields in bits `31:13`).
    ///
    /// # Errors
    /// Returns a tuning error if restoring the pre-calibration RX frequency fails.
    #[cfg(feature = "tx")]
    pub fn calibrate_tx_iq(&mut self) -> Result<TxIqCal, RadioError> {
        let reg_before = peek(IQ_CORR_REG);
        // Clear TX fields (`12:0`) and select manual TX I/Q mode (bit 11 = 1, bit 12 = 0).
        poke(IQ_CORR_REG, (reg_before & !TX_IQ_MASK) | TX_IQ_MANUAL);
        // SAFETY: `esp-phy` has initialized `libphy` callbacks; single-threaded HAL.
        unsafe {
            txcal_debuge_mode();
        }
        poke(IQ_CORR_REG, (peek(IQ_CORR_REG) | TX_IQ_MANUAL) & !(1 << 12));
        // SAFETY: libphy callbacks are initialized; arguments mirror reference selfcal.
        unsafe {
            txiq_set_reg(0, 0);
            txiq_set_reg(0, 1);
        }
        let mismatch_before = tx_mis_mismatch(0) + tx_mis_mismatch(1);
        let mut best_gain = 0i32;
        let mut best_phase = 0i32;
        let mut best_mis_gain = i32::MAX;
        let mut best_mis_phase = i32::MAX;

        for pass in 0..2 {
            let (g_lo, g_hi, g_step) = if pass == 0 {
                (-28, 28, 4)
            } else {
                ((best_gain - 5).max(-31), (best_gain + 5).min(31), 1)
            };
            best_mis_gain = i32::MAX;
            let mut gain = g_lo;
            while gain <= g_hi {
                // SAFETY: `txiq_set_reg` is the vendor `libphy` register setter.
                unsafe {
                    txiq_set_reg(gain, 0);
                }
                let acc = tx_mis_mismatch(0) + tx_mis_mismatch(0);
                if acc < best_mis_gain {
                    best_mis_gain = acc;
                    best_gain = gain;
                }
                gain += g_step;
            }
            // SAFETY: Same valid register writer.
            unsafe {
                txiq_set_reg(best_gain, 0);
            }

            let (p_lo, p_hi, p_step) = if pass == 0 {
                (-14, 14, 2)
            } else {
                ((best_phase - 3).max(-15), (best_phase + 3).min(15), 1)
            };
            best_mis_phase = i32::MAX;
            let mut phase = p_lo;
            while phase <= p_hi {
                // SAFETY: `txiq_set_reg` is the vendor `libphy` register setter.
                unsafe {
                    txiq_set_reg(phase, 1);
                }
                let acc = tx_mis_mismatch(1) + tx_mis_mismatch(1);
                if acc < best_mis_phase {
                    best_mis_phase = acc;
                    best_phase = phase;
                }
                phase += p_step;
            }
            // SAFETY: Same valid register writer.
            unsafe {
                txiq_set_reg(best_phase, 1);
            }
        }

        let mismatch_after = i32::midpoint(best_mis_gain, best_mis_phase);
        let tx_cal_fields = (peek(IQ_CORR_REG) & TX_IQ_MASK & !(1 << 12)) | TX_IQ_MANUAL;
        // SAFETY: `txcal_work_mode` restores the normal PHY TX calibration path.
        unsafe {
            txcal_work_mode();
        }
        // Apply only the TX fields (`12:0`) so RX I/Q correction (`31:13`) is preserved.
        poke(
            IQ_CORR_REG,
            (peek(IQ_CORR_REG) & !TX_IQ_MASK) | tx_cal_fields,
        );
        self.pll_cache.clear();
        let saved_freq_khz = self.freq_khz;
        if saved_freq_khz != 0 {
            self.freq_khz = 0;
            self.tune_rom_khz(saved_freq_khz)?;
        } else {
            rom::work_mode();
            rom::transmitter_off();
            rom::receiver(true);
            rom::receive_clock(true);
            self.refresh_rx_gain();
        }
        let final_reg = (peek(IQ_CORR_REG) & !TX_IQ_MASK) | tx_cal_fields;
        poke(IQ_CORR_REG, final_reg);
        Ok(TxIqCal {
            gain: best_gain as i8,
            phase: best_phase as i8,
            mismatch_before,
            mismatch_after,
            register: final_reg,
        })
    }
}

#[cfg(feature = "tx")]
unsafe extern "C" {
    fn txiq_set_reg(value: i32, is_phase: u32);
    fn txiq_get_mis_pwr(is_phase: u32, amp: u32, freq_step: i32, p0: *mut i16, p1: *mut i16);
    fn txcal_debuge_mode();
    fn txcal_work_mode();
}

/// Measures one on-die PA envelope-detector mismatch term (`|p0 - p1|`).
#[cfg(feature = "tx")]
fn tx_mis_mismatch(is_phase: u32) -> i32 {
    let mut p0 = 0i16;
    let mut p1 = 0i16;
    // SAFETY: libphy writes two signed power counts to the valid stack pointers.
    unsafe {
        txiq_get_mis_pwr(
            is_phase,
            48,
            32,
            core::ptr::addr_of_mut!(p0),
            core::ptr::addr_of_mut!(p1),
        );
    }
    (i32::from(p0) - i32::from(p1)).abs()
}
