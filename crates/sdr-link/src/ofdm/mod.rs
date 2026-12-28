//! Pure-integer, `#![no_std]`, zero-heap, zero-float 64-pt OFDM PHY for `sdr-link`
//! `MCS 5` (`QPSK R1/2`, `4.8 Mbps`), `MCS 6` (`16-QAM R1/2`, `9.6 Mbps`), and
//! `MCS 7` (`64-QAM R2/3`, `14.4 Mbps`) implementing [`BurstRxModem`] and [`TxModem`].
//!
//! ## Waveform Geometry
//! - `8.0 MS/s` baseband (`40.0 MS/s` 5x linearly interpolated DAC TX; `2x` boxcar
//!   decimated from `16.0 MS/s` RX).
//! - `N = 64` subcarriers (`125 kHz` spacing), `CP = 16` cyclic prefix (`2.0 us`),
//!   `SYM = 80` samples (`10.0 us`/symbol = `400` DAC words).
//! - `52` active subcarriers `k in [-26..-1, +1..+26]` with DC (`k = 0`) nulled so
//!   Zero-IF LO leakage never corrupts data or pilots: `48` data subcarriers plus
//!   `4` comb BPSK pilots at `k = {-21, -7, +7, +21}` (`{+1, +1, +1, -1}`).
//! - Frame structure: `2` STF (32-sample periodic Schmidl-Cox plateau) + `4` LTF
//!   (4x coherent channel estimate `H[k]` + fine CFO) + `1` BPSK `K = 7 R1/2`
//!   self-describing `SIG` symbol (`wlen`, `sub_mcs`, `crc6` bound to `net_id`) +
//!   frequency-interleaved QPSK / 16-QAM / 64-QAM data symbols.

mod eq_rx;
mod math;
mod pilots_ltf;
mod qam;
mod sync;
#[cfg(test)]
mod tests;
mod tx;

pub use sync::is_ofdm_burst_iq10;
pub use tx::OfdmTxStream;

use sdr_core::dsp::BurstGateConfig;
use sdr_core::{
    BurstRxModem, CodeRate, Complex32, DspAccel, RxMeta, ScalarDsp, TxModem, ViterbiScratch,
};

use crate::frame::{LinkFrame, LinkKey, Mcs};

/// OFDM FFT size (`64` subcarriers @ `8.0 MS/s` -> `125 kHz` spacing).
pub const OFDM_N: usize = 64;

/// Cyclic prefix length (`16` samples = `2.0 us`).
pub const OFDM_CP: usize = 16;

/// Full OFDM symbol length (`N + CP = 80` samples = `10.0 us` @ `8.0 MS/s`).
pub const OFDM_SYM: usize = OFDM_N + OFDM_CP;

/// Number of active data subcarriers per OFDM symbol.
pub const OFDM_DATA_CARRIERS: usize = 48;

/// Number of Short Training Field symbols (32-sample periodic Schmidl-Cox plateau).
pub(crate) const NUM_STF: usize = 2;

/// Number of Long Training Field symbols (4x coherent channel estimate + fine CFO).
pub(crate) const NUM_LTF: usize = 4;

/// Number of preamble + SIG symbols before data (`2 STF + 4 LTF + 1 SIG = 7`).
pub(crate) const PREAMBLE_SYMS: usize = NUM_STF + NUM_LTF + 1;

/// DAC oversampling ratio (`40.0 MS/s` / `8.0 MS/s` = `5x` linear interpolation).
pub(crate) const TX_OSR: usize = 5;

/// Default OFDM LLR pair capacity (`1,056` pairs = `2,112` coded LLRs, supports `<= 128 B`
/// wire frames across `MCS 5/6/7` in ~`5.5 KiB` `.bss`). Larger-RAM targets can instantiate
/// `OfdmScratch<5_504, 5_504, 680>` for `680 B` frames (2 frames per `1280 B` IP packet) or
/// `OfdmScratch<8_256, 8_256, 1_023>` for the full 10-bit wire ceiling.
pub const DEFAULT_OFDM_VITERBI_BITS: usize = 1_056;

/// Default `OfdmScratch` wire buffer capacity (`256 B`, keeping multi-protocol apps compact).
pub const DEFAULT_OFDM_MAX_WIRE: usize = 256;

/// Burst gate tuned for high-PAPR (`~10 dB`) OFDM waveforms: `stride = 4` (`64`
/// samples/block) halves envelope-dip variance, `min_peak = 2_048` + `2.5x` (`4 dB`)
/// contrast rejects idle-noise false triggers while catching the first STF block,
/// and `hang_blocks = 2` (`48 us`) bridges deep PAPR dips.
pub const OFDM_BURST_GATE: BurstGateConfig = BurstGateConfig {
    stride: 4,
    min_peak: 2_048,
    contrast_num: 5,
    contrast_den: 2,
    hang_blocks: 2,
};

/// OFDM sub-MCS tier (`BPSK R1/2`, `QPSK R1/2`, `16-QAM R1/2`, `64-QAM R2/3`).
///
/// The 2-bit `sub_mcs` field inside every OFDM `SIG` symbol carries this exact code so
/// receivers decode all four tiers automatically without out-of-band negotiation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OfdmMod {
    /// `MCS 5`: QPSK + `K=7` R1/2 (`4.8 Mbps` net).
    QpskR1_2 = 0,
    /// `MCS 6`: 16-QAM + `K=7` R1/2 (`9.6 Mbps` net).
    Qam16R1_2 = 1,
    /// `MCS 7`: 64-QAM + `K=7` R2/3 (`14.4 Mbps` net).
    Qam64R2_3 = 2,
    /// Low-SNR coherent OFDM tier: BPSK + `K=7` R1/2 (`2.4 Mbps` net, `SIG` code `3`).
    BpskR1_2 = 3,
}

impl OfdmMod {
    /// Converts an [`Mcs`] (`OfdmQpsk`, `Ofdm16Qam`, `Ofdm64Qam`) to [`OfdmMod`].
    #[must_use]
    #[inline]
    pub const fn from_mcs(mcs: Mcs) -> Option<Self> {
        match mcs {
            Mcs::OfdmQpsk => Some(Self::QpskR1_2),
            Mcs::Ofdm16Qam => Some(Self::Qam16R1_2),
            Mcs::Ofdm64Qam => Some(Self::Qam64R2_3),
            _ => None,
        }
    }

    /// Converts a 2-bit SIG `sub_mcs` code to [`OfdmMod`].
    #[must_use]
    #[inline]
    pub const fn from_sig(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::QpskR1_2),
            1 => Some(Self::Qam16R1_2),
            2 => Some(Self::Qam64R2_3),
            3 => Some(Self::BpskR1_2),
            _ => None,
        }
    }

    /// Converts back to the closest 3-bit wire [`Mcs`] tag.
    #[must_use]
    #[inline]
    pub const fn to_mcs(self) -> Mcs {
        match self {
            Self::BpskR1_2 | Self::QpskR1_2 => Mcs::OfdmQpsk,
            Self::Qam16R1_2 => Mcs::Ofdm16Qam,
            Self::Qam64R2_3 => Mcs::Ofdm64Qam,
        }
    }

    /// Coded bits per data subcarrier (`1`, `2`, `4`, or `6`).
    #[must_use]
    #[inline]
    pub const fn bits_per_sc(self) -> usize {
        match self {
            Self::BpskR1_2 => 1,
            Self::QpskR1_2 => 2,
            Self::Qam16R1_2 => 4,
            Self::Qam64R2_3 => 6,
        }
    }

    /// Coded bits per 48-subcarrier OFDM symbol (`48`, `96`, `192`, or `288`).
    #[must_use]
    #[inline]
    pub const fn bits_per_sym(self) -> usize {
        self.bits_per_sc() * OFDM_DATA_CARRIERS
    }

    /// Associated `K=7` punctured convolutional code rate.
    #[must_use]
    #[inline]
    pub const fn code_rate(self) -> CodeRate {
        match self {
            Self::BpskR1_2 | Self::QpskR1_2 | Self::Qam16R1_2 => CodeRate::R1_2,
            Self::Qam64R2_3 => CodeRate::R2_3,
        }
    }

    /// Power-of-two shift for CSI-weighted LLR normalization (`64`, `32`, or `16`).
    #[inline]
    pub(crate) const fn llr_shift(self) -> u32 {
        match self {
            Self::BpskR1_2 | Self::QpskR1_2 => 6,
            Self::Qam16R1_2 => 5,
            Self::Qam64R2_3 => 4,
        }
    }
}

/// Profile parameters for [`OfdmModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OfdmProfile {
    /// Target TX OFDM MCS (`OfdmQpsk`, `Ofdm16Qam`, or `Ofdm64Qam`).
    /// On RX, the `SIG` symbol self-describes the exact sub-MCS (`BPSK/QPSK/16-QAM/64-QAM`),
    /// so a single `OfdmModem` decodes all four tiers automatically.
    pub mcs: Mcs,
    /// Optional explicit [`OfdmMod`] override (e.g., `Some(OfdmMod::BpskR1_2)` for the
    /// `2.4 Mbps` BPSK R1/2 tier carried by 2-bit `SIG` code `3`).
    pub ofdm_mod: Option<OfdmMod>,
    /// 16-bit `sdr-link` network identifier (binds `SIG` CRC-6 and PN9 whitening).
    pub net_id: u16,
    /// Burst gate configuration.
    pub gate: BurstGateConfig,
    /// Optional 128-bit AES-CCM key (`None` for cleartext links).
    pub key: Option<LinkKey>,
}

impl OfdmProfile {
    /// Creates an OFDM profile with [`OFDM_BURST_GATE`].
    #[must_use]
    pub const fn new(mcs: Mcs, net_id: u16) -> Self {
        Self {
            mcs,
            ofdm_mod: None,
            net_id,
            gate: OFDM_BURST_GATE,
            key: None,
        }
    }

    /// Creates an OFDM profile targeting an explicit [`OfdmMod`] (including [`OfdmMod::BpskR1_2`]).
    #[must_use]
    pub const fn with_mod(ofdm_mod: OfdmMod, net_id: u16) -> Self {
        Self {
            mcs: ofdm_mod.to_mcs(),
            ofdm_mod: Some(ofdm_mod),
            net_id,
            gate: OFDM_BURST_GATE,
            key: None,
        }
    }

    /// Effective TX modulation tier (`ofdm_mod` if set, otherwise derived from `mcs`).
    #[must_use]
    #[inline]
    pub const fn effective_mod(self) -> Option<OfdmMod> {
        match self.ofdm_mod {
            Some(m) => Some(m),
            None => OfdmMod::from_mcs(self.mcs),
        }
    }
}

/// Caller-owned zero-heap static scratch for [`OfdmModem`] demodulation and
/// soft-LLR Chase-Combining HARQ (`+3 dB` SNR gain on retry via `DspAccel::chase_combine_llrs_i8`).
///
/// Parameterized by `MAX_VITERBI_BITS` (LLR pair count = `2 * MAX_VITERBI_BITS` coded LLRs),
/// `HARQ_BITS` (Chase-Combining LLR pair capacity; `0` disables HARQ storage), and `MAX_WIRE`
/// (wire buffer capacity up to [`crate::MAX_WIRE_LEN`]) so each target controls its `.bss` footprint.
pub struct OfdmScratch<
    const MAX_VITERBI_BITS: usize = DEFAULT_OFDM_VITERBI_BITS,
    const HARQ_BITS: usize = MAX_VITERBI_BITS,
    const MAX_WIRE: usize = DEFAULT_OFDM_MAX_WIRE,
> {
    pub(crate) llrs: [[i8; 2]; MAX_VITERBI_BITS],
    pub(crate) harq_llrs: [[i8; 2]; HARQ_BITS],
    pub(crate) h: [Complex32; OFDM_N],
    pub(crate) fft: [Complex32; OFDM_N],
    pub(crate) wire: [u8; MAX_WIRE],
    pub(crate) viterbi: ViterbiScratch,
    pub(crate) harq_wlen: u16,
    pub(crate) harq_sub_code: u8,
    pub(crate) harq_valid: bool,
    pub(crate) harq_combines: u32,
}

impl<const MAX_VITERBI_BITS: usize, const HARQ_BITS: usize, const MAX_WIRE: usize>
    OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>
{
    /// Creates zero-initialized OFDM demodulator scratch suitable for a `static`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` placement via ConstStaticCell.
    pub const fn new() -> Self {
        Self {
            llrs: [[0; 2]; MAX_VITERBI_BITS],
            harq_llrs: [[0; 2]; HARQ_BITS],
            h: [Complex32::ZERO; OFDM_N],
            fft: [Complex32::ZERO; OFDM_N],
            wire: [0; MAX_WIRE],
            viterbi: ViterbiScratch::new(),
            harq_wlen: 0,
            harq_sub_code: 0,
            harq_valid: false,
            harq_combines: 0,
        }
    }

    /// Clears any cached Chase-Combining HARQ soft LLRs.
    pub fn reset_harq(&mut self) {
        self.harq_valid = false;
    }

    /// Number of frames recovered specifically via soft-LLR Chase-Combining HARQ.
    #[must_use]
    pub const fn harq_combines(&self) -> u32 {
        self.harq_combines
    }
}

impl<const MAX_VITERBI_BITS: usize, const HARQ_BITS: usize, const MAX_WIRE: usize> Default
    for OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>
{
    fn default() -> Self {
        Self::new()
    }
}

/// Diagnostic stage outcome for [`OfdmModem::demod_burst_iq10_diag`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OfdmDiag {
    /// Burst too short (`< 8` OFDM symbols).
    TooShort,
    /// Schmidl-Cox STF autocorrelation below threshold.
    StfFail,
    /// LTF fine search failed or none of the 4 LTF offsets decoded a valid `SIG`.
    SigFail,
    /// Valid `SIG` decoded, but Viterbi / CRC-16 / AES-CCM failed.
    FrameFail,
    /// Full frame decoded cleanly.
    Ok,
}

/// Zero-sized `sdr-link` OFDM PHY modem (`MCS 5` QPSK R1/2, `MCS 6` 16-QAM R1/2,
/// `MCS 7` 64-QAM R2/3) implementing [`BurstRxModem`] and [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct OfdmModem<
    const MAX_VITERBI_BITS: usize = DEFAULT_OFDM_VITERBI_BITS,
    const HARQ_BITS: usize = MAX_VITERBI_BITS,
    const MAX_WIRE: usize = DEFAULT_OFDM_MAX_WIRE,
>;

impl<const MAX_VITERBI_BITS: usize, const HARQ_BITS: usize, const MAX_WIRE: usize>
    OfdmModem<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>
{
    /// Hardware-accelerated streaming TX generator using `accel`.
    #[inline]
    pub fn begin_tx_with<A: DspAccel>(
        &self,
        accel: A,
        profile: OfdmProfile,
        frame: &[u8],
        amp: i16,
    ) -> OfdmTxStream<A> {
        OfdmTxStream::new_with(accel, profile, frame, amp)
    }

    /// Hardware-accelerated variant of [`BurstRxModem::demod_burst_iq10`] using `accel`.
    #[inline]
    pub fn demod_burst_iq10_with<A: DspAccel>(
        &self,
        accel: A,
        profile: OfdmProfile,
        words: &[u32],
        scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        usize::from(
            self.demod_burst_iq10_diag_with(accel, profile, words, scratch, on_frame)
                == OfdmDiag::Ok,
        )
    }

    /// Diagnostic variant of [`BurstRxModem::demod_burst_iq10`] returning the exact
    /// pipeline stage reached for RF troubleshooting.
    #[inline]
    pub fn demod_burst_iq10_diag(
        &self,
        profile: OfdmProfile,
        words: &[u32],
        scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> OfdmDiag {
        self.demod_burst_iq10_diag_with(ScalarDsp, profile, words, scratch, on_frame)
    }

    /// Hardware-accelerated diagnostic variant using `accel`.
    #[inline(never)]
    pub fn demod_burst_iq10_diag_with<A: DspAccel>(
        &self,
        accel: A,
        profile: OfdmProfile,
        words: &[u32],
        scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> OfdmDiag {
        let _ = self;
        Self::demod_burst_iq10_inner::<A, false>(accel, profile, words, scratch, on_frame, |_| {})
    }

    /// Constellation-observing variant that invokes `on_eq_sym` with each equalized
    /// 48-subcarrier Q12 data symbol during demodulation (zero SRAM overhead).
    #[inline(never)]
    pub fn demod_burst_iq10_observe_with<A: DspAccel>(
        &self,
        accel: A,
        profile: OfdmProfile,
        words: &[u32],
        scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
        on_eq_sym: impl FnMut(&[Complex32; OFDM_DATA_CARRIERS]),
    ) -> OfdmDiag {
        let _ = self;
        Self::demod_burst_iq10_inner::<A, true>(accel, profile, words, scratch, on_frame, on_eq_sym)
    }

    fn demod_burst_iq10_inner<A: DspAccel, const OBSERVE: bool>(
        accel: A,
        profile: OfdmProfile,
        words: &[u32],
        scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
        mut on_frame: impl FnMut(&LinkFrame, RxMeta),
        mut on_eq_sym: impl FnMut(&[Complex32; OFDM_DATA_CARRIERS]),
    ) -> OfdmDiag {
        let n8 = words.len() / 2;
        if n8 < (PREAMBLE_SYMS + 1) * OFDM_SYM {
            return OfdmDiag::TooShort;
        }
        let (dc_i, dc_q) = sync::estimate_dc_2x(words);

        let Some((best_d, cfo_coarse)) = sync::find_stf_plateau(words, dc_i, dc_q) else {
            return OfdmDiag::StfFail;
        };
        let Some((peak_pos, best_ltf_idx)) =
            sync::find_ltf_peak(words, dc_i, dc_q, best_d, cfo_coarse)
        else {
            return OfdmDiag::SigFail;
        };

        let mut frame = LinkFrame::empty();
        let mut saw_sig = false;
        for off in 0..NUM_LTF {
            let ltf_idx = (best_ltf_idx + off) % NUM_LTF;
            let Some(cand_raw) = peak_pos.checked_sub(ltf_idx * OFDM_SYM) else {
                continue;
            };
            let cand = cand_raw.saturating_sub(2);
            if cand < 12 {
                continue;
            }
            let lock = eq_rx::SyncLock {
                dc_i,
                dc_q,
                ltf0_start: cand,
                cfo_coarse,
            };
            let res = if OBSERVE {
                eq_rx::try_decode_at_ltf0_observe(
                    accel,
                    profile,
                    words,
                    lock,
                    scratch,
                    &mut frame,
                    &mut on_eq_sym,
                )
            } else {
                eq_rx::try_decode_at_ltf0(accel, profile, words, lock, scratch, &mut frame)
            };
            match res {
                Ok(meta) => {
                    on_frame(&frame, meta);
                    return OfdmDiag::Ok;
                }
                Err(true) => saw_sig = true,
                Err(false) => {}
            }
        }
        if saw_sig {
            OfdmDiag::FrameFail
        } else {
            OfdmDiag::SigFail
        }
    }
}

impl<const MAX_VITERBI_BITS: usize, const HARQ_BITS: usize, const MAX_WIRE: usize> BurstRxModem
    for OfdmModem<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>
{
    type Profile = OfdmProfile;
    type Scratch = OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>;
    type Frame = LinkFrame;

    #[inline]
    fn gate_config(&self, profile: Self::Profile) -> BurstGateConfig {
        profile.gate
    }

    #[inline]
    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        usize::from(self.demod_burst_iq10_diag(profile, words, scratch, on_frame) == OfdmDiag::Ok)
    }
}

impl<const MAX_VITERBI_BITS: usize, const HARQ_BITS: usize, const MAX_WIRE: usize> TxModem
    for OfdmModem<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>
{
    type Profile = OfdmProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = OfdmTxStream;

    fn begin_tx<'a>(&self, profile: Self::Profile, frame: &'a [u8], amp: i16) -> Self::Stream<'a> {
        OfdmTxStream::new(profile, frame, amp)
    }
}
