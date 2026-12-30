//! Pure-integer EN 300 175-2 DECT GFSK receiver (`16 MS/s -> 4 MS/s` decimate-by-4).
//!
//! Ported from `esp-dect` (`components/dect_phy/dect_rx.c`, `GPL-3.0-or-later`).
//!
//! ## Why Low-IF (`±2 MHz`) Instead of Zero-IF?
//!
//! Direct-conversion (Zero-IF) receivers leak a small amount of the local oscillator
//! (LO) back into the mixer, producing a strong static DC spike and low-frequency
//! `1/f` noise right on top of `0 Hz` — the center of a Zero-IF GFSK carrier.
//! By tuning the LO `2 MHz` away from the DECT carrier (`lo_khz = carrier_khz + 2000`
//! for `IF = -2 MHz`), the desired signal sits at `±2 MHz` away from DC, while the
//! unwanted LO/DC spike stays at `0 Hz`. After digital mixing by `∓2 MHz`, the DECT
//! signal moves to baseband (`0 Hz`) and the DC spike moves to `∓2 MHz`, where our
//! 8-tap boxcar filter has an exact spectral null (`fs / 8 = 2 MHz`).

use sdr_core::Sample;
use sdr_core::dsp::{BurstGateConfig, find_burst_window_iq10 as core_burst_gate, fm_discrim_q12};

use crate::afield::{AHeader, afield_crc_ok};

/// Maximum `16 MS/s` input samples per demod call (`1.024 ms`).
pub const MAX_INPUT_SAMPLES: usize = 16_384;
/// Boxcar decimation factor (`16 MS/s -> 4 MS/s`).
const DECIM: usize = 4;
const MAX_DECIM: usize = MAX_INPUT_SAMPLES / DECIM;

/// DECT Fixed Part 32-bit S-field sync word (`MSB` first).
pub const SYNC_FP: u32 = 0xAAAA_E98A;
/// DECT Portable Part 32-bit S-field sync word (bitwise inverse of [`SYNC_FP`]).
pub const SYNC_PP: u32 = 0x5555_1675;

const S_BITS: usize = 32;
const A_BITS: usize = 64;
const P00_BITS: usize = S_BITS + A_BITS;

// Samples per bit at 4 MS/s in Q12 fixed point: (4_000_000 << 12) / 1_152_000 = 14222.22.
const SPB_Q12: i32 = 14_222;
// Minimum decimated samples needed after sync start to cover P00 (96 bits * 3.472 + 2).
const NEED_P00: usize = 336;
// Holdoff window past threshold crossing to locate correlation peak (~2 bits).
const SYNC_HOLDOFF: usize = 7;
// Squared normalized correlation threshold in Q15: 0.65^2 * 32768 = 13844.
// R-CRC16 verifies every candidate, so 0.65 recovers weaker/higher-CFO frames safely.
const THR2_Q15: u32 = 13_844;

const fn make_cks() -> [usize; S_BITS] {
    let mut out = [0usize; S_BITS];
    let mut k = 0;
    while k < S_BITS {
        // round((k + 0.5) * 125 / 36) = ((2*k + 1) * 125 + 36) / 72
        out[k] = ((2 * k + 1) * 125 + 36) / 72;
        k += 1;
    }
    out
}

const fn make_sgn() -> [i8; S_BITS] {
    let mut out = [0i8; S_BITS];
    let mut k = 0;
    while k < S_BITS {
        out[k] = if ((SYNC_FP >> (31 - k)) & 1) != 0 {
            1
        } else {
            -1
        };
        k += 1;
    }
    out
}

const CKS: [usize; S_BITS] = make_cks();
const SGN: [i8; S_BITS] = make_sgn();

/// Caller-owned scratch buffer for zero-heap DECT demodulation (`8 KiB`).
pub struct DectScratch {
    disc: [i16; MAX_DECIM],
}

impl DectScratch {
    /// Creates zero-initialized scratch memory suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            disc: [0; MAX_DECIM],
        }
    }
}

impl Default for DectScratch {
    fn default() -> Self {
        Self::new()
    }
}

/// Decoded DECT packet (S-field + A-field).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DectPacket {
    /// Approximate packet start position in `16 MS/s` input samples.
    pub pos: usize,
    /// Sliced 32-bit S-field sync word.
    pub sync: u32,
    /// `true` if sync matched FP (`0xAAAA_E98A`), `false` for PP (`0x5555_1675`).
    pub fp: bool,
    /// `true` if decoded with inverted frequency polarity.
    pub inverted: bool,
    /// `true` if A-field R-CRC16 verified.
    pub a_crc_ok: bool,
    /// Squared normalized sync correlation in Q15 (`32768` = `1.0`).
    pub corr2_q15: u16,
    /// Estimated carrier frequency offset in Hz.
    pub cfo_hz: i32,
    /// Decoded 8-byte A-field (`header + 5B tail + 2B R-CRC`).
    pub a: [u8; 8],
}

impl DectPacket {
    /// Parses the A-field header.
    #[must_use]
    pub const fn header(&self) -> AHeader {
        AHeader::parse(&self.a)
    }
}

/// Mixes 4 consecutive `16 MS/s` samples by the first half (`n = 0..4`) of an exact
/// `fs / 8 = ±2 MHz` complex NCO (`e^{±j 2π n / 8}`) and sums them into one complex
/// half-boxcar output.
///
/// Because `2 MHz = 16 MS/s / 8`, the NCO steps by `45°` (`π/4`) per sample, visiting
/// only `{1, (1+j)/√2, j, (-1+j)/√2}` on samples `0..4` and their exact negatives on
/// samples `4..8`. Scaling the whole output by `2` turns `1` into `2` (exact shift)
/// and `1/√2` into `√2 ≈ 181 / 128` (`181 >> 7 = 1.4140625`, `< 0.01%` error),
/// requiring only two integer multiplies per 4 samples and no sine table.
#[inline]
fn quad_mix(s: [Sample; 4], dir_pos: bool) -> (i32, i32) {
    let x0i = i32::from(s[0].re);
    let x1i = i32::from(s[1].re);
    let x2i = i32::from(s[2].re);
    let x3i = i32::from(s[3].re);
    // Complex conjugation (`Q -> -Q`) turns a `+2 MHz` mixer into a `-2 MHz` mixer,
    // followed by conjugating the output back at the end.
    let (x0q, x1q, x2q, x3q) = if dir_pos {
        (
            i32::from(s[0].im),
            i32::from(s[1].im),
            i32::from(s[2].im),
            i32::from(s[3].im),
        )
    } else {
        (
            -i32::from(s[0].im),
            -i32::from(s[1].im),
            -i32::from(s[2].im),
            -i32::from(s[3].im),
        )
    };
    // n = 0 (× 1) and n = 2 (× j): pure sign swaps, scaled by 2.
    let ai = 2 * (x0i - x2q);
    let aq = 2 * (x0q + x2i);
    // n = 1 (× (1+j)/√2) and n = 3 (× (-1+j)/√2): combine first, then scale by √2 ≈ 181/128.
    let di = (x1i - x1q) - (x3i + x3q);
    let dq = (x1i + x1q) + (x3i - x3q);
    let qi = ai + ((di * 181) >> 7);
    let qq_pos = aq + ((dq * 181) >> 7);
    (qi, if dir_pos { qq_pos } else { -qq_pos })
}

/// Mixes `IF = ±2 MHz` to baseband, applies a 50%-overlapping 8-tap boxcar filter
/// (decimate-by-4 to `4 MS/s`), and writes Q12 FM discriminator samples into `disc`.
///
/// The second 4-sample half (`blk[4..8]`) uses the exact negation of `quad_mix`
/// because `e^{±j 2π (n+4) / 8} = -e^{±j 2π n / 8}`. Adding two consecutive halves
/// forms an 8-tap boxcar whose first spectral null sits at `16 MHz / 8 = 2 MHz`,
/// completely canceling the shifted DC/LO spike.
#[inline]
fn front_end_4x_with<T: Copy>(
    input: &[T],
    unpack: impl Fn(T) -> Sample,
    dir_pos: bool,
    disc: &mut [i16],
) -> usize {
    let n = input.len().min(MAX_INPUT_SAMPLES) & !7usize;
    let mut pqi = 0i32;
    let mut pqq = 0i32;
    let mut zi = 0i32;
    let mut zq = 0i32;
    let mut m = 0usize;

    for blk in input[..n].as_chunks::<8>().0 {
        let (qi, qq) = quad_mix(
            [
                unpack(blk[0]),
                unpack(blk[1]),
                unpack(blk[2]),
                unpack(blk[3]),
            ],
            dir_pos,
        );
        let si0 = qi + pqi;
        let sq0 = qq + pqq;
        let di0 = si0 * zi + sq0 * zq;
        let dq0 = sq0 * zi - si0 * zq;
        disc[m] = fm_discrim_q12(dq0, di0);
        m += 1;
        zi = si0;
        zq = sq0;

        let (q2_re, q2_im) = quad_mix(
            [
                unpack(blk[4]),
                unpack(blk[5]),
                unpack(blk[6]),
                unpack(blk[7]),
            ],
            dir_pos,
        );
        let ri = -q2_re;
        let rq = -q2_im;
        let si1 = ri + qi;
        let sq1 = rq + qq;
        let di1 = si1 * zi + sq1 * zq;
        let dq1 = sq1 * zi - si1 * zq;
        disc[m] = fm_discrim_q12(dq1, di1);
        m += 1;
        zi = si1;
        zq = sq1;

        pqi = ri;
        pqq = rq;
    }
    m
}

/// Computes `(signed_corr, corr_squared, variance_x32)` over the 32 S-field bit
/// centers at `offset` using pure 32-bit arithmetic (`sample >> 2`, keeping `sum^2`
/// and `corr^2` strictly within `u32`), returning `None` for flat/zero-variance windows.
#[inline]
fn sync_stats(disc: &[i16], offset: usize) -> Option<(i32, u64, u64)> {
    const WIN_LEN: usize = CKS[S_BITS - 1] + 1;
    let win = &disc[offset..offset + WIN_LEN];
    let mut corr = 0i32;
    let mut sum = 0i32;
    let mut energy = 0u32;
    for k in 0..S_BITS {
        let sample = i32::from(win[CKS[k]]) >> 2;
        corr += if SGN[k] > 0 { sample } else { -sample };
        sum += sample;
        energy += (sample * sample) as u32;
    }
    let mean_sq = ((sum * sum) as u32) >> 5;
    if energy <= mean_sq + 1 {
        return None;
    }
    let var = u64::from(energy - mean_sq);
    let c2 = u64::from((corr * corr) as u32);
    Some((corr, c2, var))
}

/// Fast division-free threshold check: `corr^2 >= THR2_Q15 / 32768`.
#[inline]
fn sync_hit(disc: &[i16], offset: usize) -> bool {
    let Some((_, c2, var)) = sync_stats(disc, offset) else {
        return false;
    };
    (c2 << 10) >= u64::from(THR2_Q15) * var
}

/// Returns `(signed_corr, corr_squared_q15)` over the 32 S-field bit centers at `offset`.
#[inline]
fn sync_corr_sq_q15(disc: &[i16], offset: usize) -> (i32, u32) {
    let Some((corr, c2, var)) = sync_stats(disc, offset) else {
        return (0, 0);
    };
    // corr^2 = c^2 / (32 * var); scale by 32768 => (c^2 << 10) / var
    let q15 = ((c2 << 10) / var).min(32_768) as u32;
    (corr, q15)
}

#[inline]
fn disc_at_q12(disc: &[i16], t_q12: i32) -> i32 {
    if t_q12 <= 0 {
        return i32::from(disc[0]);
    }
    let idx = (t_q12 >> 12) as usize;
    if idx + 1 >= disc.len() {
        return i32::from(disc[disc.len() - 1]);
    }
    let frac = t_q12 & 0xFFF;
    let a = i32::from(disc[idx]);
    let b = i32::from(disc[idx + 1]);
    a + (((b - a) * frac) >> 12)
}

fn slice_bytes(
    disc: &[i16],
    t0_q12: i32,
    cfo_q12: i32,
    from_bit: usize,
    nbits: usize,
    inv: bool,
    out: &mut [u8],
) {
    out.fill(0);
    for k in 0..nbits {
        let bit_pos = ((from_bit + k) as i32) * SPB_Q12 + (SPB_Q12 >> 1);
        let v = disc_at_q12(disc, t0_q12 + bit_pos) - cfo_q12;
        if (v > 0) != inv {
            out[k >> 3] |= 0x80u8 >> (k & 7);
        }
    }
}

/// Finds the `[start, end)` sample range containing RF burst energy above the
/// snapshot's noise floor, aligned to 8-sample NCO boundaries.
///
/// Returns `None` if the snapshot is idle noise (zero packets possible).
fn find_burst_window(samples: &[Sample]) -> Option<(usize, usize)> {
    const BLK: usize = 256;
    const MAX_BLKS: usize = MAX_INPUT_SAMPLES / BLK;
    let n = samples.len().min(MAX_INPUT_SAMPLES) & !7usize;
    let nblks = n / BLK;
    if nblks < 16 {
        return Some((0, n));
    }

    // Estimate snapshot DC mean (1 point per 64 samples) so DC bias doesn't mask quiet blocks.
    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut dc_n = 0i32;
    for s in samples[..nblks * BLK].iter().step_by(64) {
        sum_i += i32::from(s.re);
        sum_q += i32::from(s.im);
        dc_n += 1;
    }
    let mi = sum_i / dc_n.max(1);
    let mq = sum_q / dc_n.max(1);

    let mut pwr = [0u32; MAX_BLKS];
    let mut min_p = u32::MAX;
    let mut max_p = 0u32;
    for (b, chunk) in samples[..nblks * BLK]
        .as_chunks::<BLK>()
        .0
        .iter()
        .enumerate()
    {
        // Sample every 4th point (64 points/block) for O(N/4) AC energy estimate.
        let mut acc = 0u32;
        for s in chunk.iter().step_by(4) {
            let re = i32::from(s.re) - mi;
            let im = i32::from(s.im) - mq;
            acc = acc.saturating_add((re * re + im * im) as u32);
        }
        pwr[b] = acc;
        if acc < min_p {
            min_p = acc;
        }
        if acc > max_p {
            max_p = acc;
        }
    }

    // Require >= 3 dB (2x) AC burst-to-floor contrast (a P00/P32 slot is 83..365 us < 1024 us).
    if max_p < 4_096 || max_p < min_p.saturating_mul(2) {
        return None;
    }
    let thr = min_p.saturating_add((max_p - min_p) >> 2);
    let mut lo = nblks;
    let mut hi = 0usize;
    for (b, &p) in pwr[..nblks].iter().enumerate() {
        if p >= thr {
            if b < lo {
                lo = b;
            }
            hi = b + 1;
        }
    }
    if lo >= hi {
        return None;
    }
    // Pad by 1 block on each side for ramp-in / A-field tail, keeping 8-sample NCO alignment.
    let start = lo.saturating_sub(1) * BLK;
    let end = ((hi + 1) * BLK).min(n);
    Some((start, end))
}

/// Zero-copy burst-energy gate operating directly on packed Espressif 10-bit I/Q words.
///
/// Delegates to [`sdr_core::dsp::find_burst_window_iq10`] with [`BurstGateConfig::SENSITIVE`].
#[must_use]
pub fn find_burst_window_iq10(words: &[u32]) -> Option<(usize, usize)> {
    core_burst_gate(words, BurstGateConfig::SENSITIVE)
}

fn demod_disc(disc: &[i16], win_lo: usize, mut on_packet: impl FnMut(&DectPacket)) -> usize {
    let m = disc.len();
    if m <= NEED_P00 + 2 {
        return 0;
    }

    let mut found = 0usize;
    let mut n = 1usize;
    while n + NEED_P00 < m {
        // At 4 MS/s (~3.47 samples/bit), every true sync correlation peak spans >= 3
        // adjacent samples above THR2_Q15, so a stride-2 coarse scan halves Core 1 load
        // while back-checking `n - 1` preserves exact single-sample peak alignment.
        if !sync_hit(disc, n) {
            n += 2;
            continue;
        }
        let mut best = n;
        let mut best_q15 = sync_corr_sq_q15(disc, n).1;
        if n > 1 {
            let prev_q = sync_corr_sq_q15(disc, n - 1).1;
            if prev_q > best_q15 {
                best_q15 = prev_q;
                best = n - 1;
            }
        }

        // Peak search over holdoff window.
        let end = (n + SYNC_HOLDOFF).min(m - NEED_P00 - 1);
        for j in (n + 1)..=end {
            let (_, jq) = sync_corr_sq_q15(disc, j);
            if jq > best_q15 {
                best_q15 = jq;
                best = j;
            }
        }

        // Parabolic refinement in Q12 using corr^2 around peak.
        let mut t0_q12 = (best as i32) << 12;
        if best > 1 && best + NEED_P00 + 1 < m {
            let cm = sync_corr_sq_q15(disc, best - 1).1 as i32;
            let cc = best_q15 as i32;
            let cp = sync_corr_sq_q15(disc, best + 1).1 as i32;
            let den = cm - 2 * cc + cp;
            if den < 0 {
                let d_q12 = (((cm - cp) * 2048) / den).clamp(-2048, 2048);
                t0_q12 += d_q12;
            }
        }

        // CFO from alternating preamble bits 2..16 (14 bits, zero mean).
        let mut cfo_sum = 0i32;
        for k in 2..16usize {
            let pos = t0_q12 + (k as i32) * SPB_Q12 + (SPB_Q12 >> 1);
            cfo_sum += disc_at_q12(disc, pos);
        }
        let cfo_q12 = cfo_sum / 14;

        let mut a = [0u8; 8];
        let mut ok = false;
        let mut inverted = false;
        for inv in [false, true] {
            slice_bytes(disc, t0_q12, cfo_q12, S_BITS, A_BITS, inv, &mut a);
            if afield_crc_ok(&a) {
                ok = true;
                inverted = inv;
                break;
            }
        }

        if ok {
            let mut sb = [0u8; 4];
            slice_bytes(disc, t0_q12, cfo_q12, 0, S_BITS, inverted, &mut sb);
            let sync = u32::from_be_bytes(sb);
            let fp = (sync ^ SYNC_FP).count_ones() <= (sync ^ SYNC_PP).count_ones();
            // Q12 angle in [-4096, 4096] = [-pi, pi] at 4 MS/s => f_hz = cfo * 4e6 / 8192.
            let cfo_hz = (i64::from(cfo_q12) * 4_000_000 / 8_192) as i32;
            let pkt = DectPacket {
                pos: win_lo + best * DECIM,
                sync,
                fp,
                inverted,
                a_crc_ok: true,
                corr2_q15: best_q15 as u16,
                cfo_hz,
                a,
            };
            on_packet(&pkt);
            found += 1;
            n = best + ((P00_BITS * SPB_Q12 as usize) >> 12);
        } else {
            n = best + 3;
        }
    }
    found
}

/// Demodulates an already burst-gated slice of packed Espressif 10-bit `16 MS/s`
/// I/Q words starting at original sample offset `win_lo`.
///
/// Designed for dual-core pipelines where Core 0 runs [`find_burst_window_iq10`]
/// and hands off only the active burst slice to Core 1.
pub fn demod_iq10_window(
    words: &[u32],
    win_lo: usize,
    if_neg_2mhz: bool,
    scratch: &mut DectScratch,
    on_packet: impl FnMut(&DectPacket),
) -> usize {
    let m = front_end_4x_with(words, Sample::from_esp_iq10, if_neg_2mhz, &mut scratch.disc);
    demod_disc(&scratch.disc[..m], win_lo, on_packet)
}

/// Demodulates DECT P00/A-field packets directly from packed Espressif 10-bit
/// `16 MS/s` I/Q words (zero-copy from the hardware dump bank).
pub fn demod_iq10_16msps(
    words: &[u32],
    if_neg_2mhz: bool,
    scratch: &mut DectScratch,
    on_packet: impl FnMut(&DectPacket),
) -> usize {
    let Some((win_lo, win_hi)) = find_burst_window_iq10(words) else {
        return 0;
    };
    demod_iq10_window(
        &words[win_lo..win_hi],
        win_lo,
        if_neg_2mhz,
        scratch,
        on_packet,
    )
}

/// Demodulates DECT P00/A-field packets from a `16 MS/s` baseband slice.
///
/// Set `if_neg_2mhz = true` when the LO is tuned `2 MHz` above the carrier (`IF = -2 MHz`),
/// or `false` when tuned `2 MHz` below (`IF = +2 MHz`).
/// Calls `on_packet` for each CRC-verified packet and returns the number decoded.
pub fn demod_16msps(
    samples: &[Sample],
    if_neg_2mhz: bool,
    scratch: &mut DectScratch,
    on_packet: impl FnMut(&DectPacket),
) -> usize {
    let Some((win_lo, win_hi)) = find_burst_window(samples) else {
        return 0;
    };
    let m = front_end_4x_with(
        &samples[win_lo..win_hi],
        |s| s,
        if_neg_2mhz,
        &mut scratch.disc,
    );
    demod_disc(&scratch.disc[..m], win_lo, on_packet)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::afield::{TailType, afield_seal, afield_tail40};

    #[test]
    fn synthetic_dect_fp_beacon_roundtrip() {
        // Build an Nt beacon with a synthetic 40-bit RFPI (0x00_1234_5678).
        let mut a = [0x6E, 0x00, 0x12, 0x34, 0x56, 0x78, 0x00, 0x00];
        afield_seal(&mut a);
        let mut bits = [0u8; P00_BITS];
        for (i, slot) in bits.iter_mut().enumerate().take(32) {
            *slot = ((SYNC_FP >> (31 - i)) & 1) as u8;
        }
        for i in 0..64 {
            bits[32 + i] = (a[i >> 3] >> (7 - (i & 7))) & 1;
        }

        // Synthesize 2-FSK at 16 MS/s, IF = -2 MHz, dev = 288 kHz, 1.152 Mbps.
        let fs = 16_000_000.0_f64;
        let spb = fs / 1_152_000.0_f64;
        let lead = 256usize;
        let total = 2048usize;
        let mut iq = [Sample::ZERO; 2048];
        let mut phase = 0.0_f64;
        for (n, slot) in iq.iter_mut().enumerate().take(total) {
            let f_dev = if n >= lead {
                let bi = (f64::from((n - lead) as u32) / spb) as usize;
                if bi < P00_BITS {
                    if bits[bi] != 0 { 288_000.0 } else { -288_000.0 }
                } else {
                    0.0
                }
            } else {
                0.0
            };
            phase += 2.0 * core::f64::consts::PI * (-2_000_000.0 + f_dev) / fs;
            *slot = Sample::new((phase.cos() * 300.0) as i16, (phase.sin() * 300.0) as i16);
        }

        let mut scratch = DectScratch::new();
        let mut decoded = None;
        let count = demod_16msps(&iq, true, &mut scratch, |pkt| {
            decoded = Some(*pkt);
        });
        assert_eq!(count, 1);
        let pkt = decoded.expect("decoded packet");
        assert!(pkt.a_crc_ok);
        assert!(pkt.fp);
        assert!(!pkt.inverted);
        assert_eq!(pkt.header().ta, TailType::Nt);
        assert_eq!(afield_tail40(&pkt.a), 0x00_1234_5678);

        // Verify the packed iq10 path decodes identically.
        let mut iq10 = [0u32; 2048];
        for (dst, &s) in iq10.iter_mut().zip(&iq) {
            *dst = s.to_esp_iq10();
        }
        let mut decoded_iq10 = None;
        let c10 = demod_iq10_window(&iq10, 0, true, &mut scratch, |p| {
            decoded_iq10 = Some(*p);
        });
        assert_eq!(c10, 1);
        assert_eq!(afield_tail40(&decoded_iq10.unwrap().a), 0x00_1234_5678);
    }
}
