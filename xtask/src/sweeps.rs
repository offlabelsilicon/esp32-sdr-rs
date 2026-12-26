//! Real fixed-point Monte-Carlo sweeps for `cargo xtask demo`:
//! 1. `sdr-core` `K=7` convolutional Viterbi BER vs `Eb/N0` (Uncoded, Hard `R=1/2`, Soft `R=3/4`, `R=2/3`, `R=1/2`).
//! 2. `sdr-link` `CssDeepModem` sub-noise PDR vs SNR across `SF8`, `SF9`, and `SF10`.

#![allow(clippy::cast_precision_loss)]

use std::fmt::Write as _;

use sdr_core::{
    BurstRxModem, CodeRate, Sample, StreamingRxModem, TxModem, TxStream, ViterbiScratch,
    conv_encode_bytes, viterbi_decode_soft,
};
use sdr_link::{
    CssDeepModem, CssDeepProfile, CssDeepSf, CssDeepState, DEFAULT_MSK_BURST_WORDS,
    DEFAULT_MSK_VITERBI_BITS, FrameFlags, LinkHeader, MAX_CSS_DEEP_SYMS, MAX_MSK_AIR_BYTES,
    MAX_WIRE_LEN, Mcs, MskModem, MskProfile, MskScratch, OfdmMod, OfdmModem, OfdmProfile,
    OfdmScratch, ROOT_ADDR, build_msk_air_bytes, encode_css_deep_symbols, encode_frame,
};

struct Rng64(u64);

impl Rng64 {
    const fn new(seed: u64) -> Self {
        Self(seed ^ 0x9E37_79B9_7F4A_7C15)
    }

    fn next_u01(&mut self) -> f64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        let v = x.wrapping_mul(0x2545_F491_4F6C_DD1D);
        ((v >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    fn next_gauss(&mut self) -> (f64, f64) {
        let u1 = self.next_u01().max(1e-12);
        let u2 = self.next_u01();
        let r = (-2.0 * u1.ln()).sqrt();
        let th = core::f64::consts::TAU * u2;
        (r * th.cos(), r * th.sin())
    }
}

/// Output of the `sdr-core` `K=7` Viterbi BER waterfall sweep.
pub struct FecSweepOut {
    /// Swept `Eb/N0` grid in dB.
    pub ebn0_db: Vec<f64>,
    /// Measured uncoded BPSK bit error rate.
    pub uncoded: Vec<f64>,
    /// Measured hard-decision `K=7, R=1/2` Viterbi BER.
    pub hard_r12: Vec<f64>,
    /// Measured soft-decision `K=7, R=3/4` Viterbi BER.
    pub soft_r34: Vec<f64>,
    /// Measured soft-decision `K=7, R=2/3` Viterbi BER.
    pub soft_r23: Vec<f64>,
    /// Measured soft-decision `K=7, R=1/2` Viterbi BER.
    pub soft_r12: Vec<f64>,
}

fn rate_ratio(rate: CodeRate) -> f64 {
    match rate {
        CodeRate::R1_2 => 0.5,
        CodeRate::R2_3 => 2.0 / 3.0,
        CodeRate::R3_4 => 0.75,
    }
}

fn measure_viterbi_ber(
    rate: CodeRate,
    ebn0_db: f64,
    hard: bool,
    blocks: usize,
    rng: &mut Rng64,
    scratch: &mut ViterbiScratch<512>,
) -> f64 {
    const MSG_LEN: usize = 32;
    let r = rate_ratio(rate);
    let ebn0_lin = 10.0_f64.powf(ebn0_db / 10.0);
    // BPSK with ±1 coded symbols: Es/N0 = R * Eb/N0 -> sigma = 1 / sqrt(2 * R * Eb/N0).
    let sigma = (1.0 / (2.0 * r * ebn0_lin)).sqrt();
    let llr_scale = (24.0 / (sigma * sigma)).clamp(4.0, 48.0);

    let mut msg = [0u8; MSG_LEN];
    let mut coded = [0u8; 600];
    let mut llrs = [0i8; 600];
    let mut decoded = [0u8; MSG_LEN];
    let mut bit_errs: usize = 0;

    for b in 0..blocks {
        for (i, slot) in msg.iter_mut().enumerate() {
            *slot = ((b * 73 + i * 29 + 11) & 0xFF) as u8;
        }
        let n_coded = conv_encode_bytes(&msg, rate, &mut coded);
        let mut idx = 0usize;
        while idx < n_coded {
            let (g0, g1) = rng.next_gauss();
            for (off, g) in [(0usize, g0), (1usize, g1)] {
                let k = idx + off;
                if k >= n_coded {
                    break;
                }
                let tx = if coded[k] != 0 { 1.0 } else { -1.0 };
                let rx = tx + g * sigma;
                llrs[k] = if hard {
                    if rx >= 0.0 { 48 } else { -48 }
                } else {
                    (rx * llr_scale).round().clamp(-120.0, 120.0) as i8
                };
            }
            idx += 2;
        }
        if viterbi_decode_soft(&llrs[..n_coded], rate, MSG_LEN, scratch, &mut decoded).is_some() {
            for (&a, &d) in msg.iter().zip(&decoded) {
                bit_errs += (a ^ d).count_ones() as usize;
            }
        } else {
            bit_errs += MSG_LEN * 4;
        }
    }

    let total_bits = (blocks * MSG_LEN * 8) as f64;
    (bit_errs as f64) / total_bits
}

fn measure_uncoded_ber(ebn0_db: f64, bits: usize, rng: &mut Rng64) -> f64 {
    let ebn0_lin = 10.0_f64.powf(ebn0_db / 10.0);
    let sigma = (1.0 / (2.0 * ebn0_lin)).sqrt();
    let mut errs = 0usize;
    let mut k = 0usize;
    while k < bits {
        let (g0, g1) = rng.next_gauss();
        if 1.0 + g0 * sigma < 0.0 {
            errs += 1;
        }
        if k + 1 < bits && 1.0 + g1 * sigma < 0.0 {
            errs += 1;
        }
        k += 2;
    }
    (errs as f64) / (bits as f64)
}

/// Runs the real `sdr-core` fixed-point `K=7` Viterbi BER waterfall sweep.
pub fn run_viterbi_ber_sweep() -> FecSweepOut {
    let ebn0_db: Vec<f64> = (0..19).map(|i| -1.0 + 0.5 * f64::from(i)).collect();
    let mut rng = Rng64::new(0xFEC7_0001);
    let mut scratch: Box<ViterbiScratch<512>> = Box::new(ViterbiScratch::new());
    let blocks = 1_000usize; // 256,000 information bits per Eb/N0 point

    let mut uncoded = Vec::with_capacity(ebn0_db.len());
    let mut hard_r12 = Vec::with_capacity(ebn0_db.len());
    let mut soft_r34 = Vec::with_capacity(ebn0_db.len());
    let mut soft_r23 = Vec::with_capacity(ebn0_db.len());
    let mut soft_r12 = Vec::with_capacity(ebn0_db.len());

    for &e in &ebn0_db {
        uncoded.push(measure_uncoded_ber(e, blocks * 256, &mut rng));
        hard_r12.push(measure_viterbi_ber(
            CodeRate::R1_2,
            e,
            true,
            blocks,
            &mut rng,
            &mut scratch,
        ));
        soft_r34.push(measure_viterbi_ber(
            CodeRate::R3_4,
            e,
            false,
            blocks,
            &mut rng,
            &mut scratch,
        ));
        soft_r23.push(measure_viterbi_ber(
            CodeRate::R2_3,
            e,
            false,
            blocks,
            &mut rng,
            &mut scratch,
        ));
        soft_r12.push(measure_viterbi_ber(
            CodeRate::R1_2,
            e,
            false,
            blocks,
            &mut rng,
            &mut scratch,
        ));
    }

    FecSweepOut {
        ebn0_db,
        uncoded,
        hard_r12,
        soft_r34,
        soft_r23,
        soft_r12,
    }
}

/// Output of the `sdr-link` sub-noise CSS (`SF8`, `SF9`, `SF10`) PDR waterfall sweep.
pub struct CssSweepOut {
    /// Swept AWGN SNR grid in dB (`-20.0 ..= -9.0`).
    pub snr_db: Vec<f64>,
    /// `SF8` (`M = 256`) packet delivery ratio (`0.0..=1.0`).
    pub sf8_pdr: Vec<f64>,
    /// `SF9` (`M = 512`) packet delivery ratio (`0.0..=1.0`).
    pub sf9_pdr: Vec<f64>,
    /// `SF10` (`M = 1,024`) packet delivery ratio (`0.0..=1.0`).
    pub sf10_pdr: Vec<f64>,
}

fn sweep_one_css_sf(sf: CssDeepSf, snr_grid: &[f64], trials: usize) -> Result<Vec<f64>, String> {
    const RX_OSR: usize = 16;
    const PREAMBLE_SYMS: usize = 8;
    const SFD_SYMS: usize = 3;

    let m = sf.chips();
    let lead_chips = m + 137;
    let payload = b"CSS-SWEEP-01";
    let hdr = LinkHeader {
        net_id: 0xCAFE,
        flags: FrameFlags(0),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 0x0001,
        dst_addr: ROOT_ADDR,
        seq: 7,
        rx_snr_db: -15,
        payload_len: payload.len() as u8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, payload, None, &mut wire)
        .map_err(|e| format!("CSS sweep encode failed: {e:?}"))?;
    let profile = CssDeepProfile::new(sf, 0xCAFE, wlen as u8);
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);

    // Precompute the clean 16 MS/s complex waveform once per SF so multi-trial AWGN sweeps stay fast.
    let total_syms = PREAMBLE_SYMS + SFD_SYMS + n_syms;
    let total_samples = (lead_chips + total_syms * m + m * 3) * RX_OSR;
    let mut clean_re = vec![0.0_f32; total_samples];
    let mut clean_im = vec![0.0_f32; total_samples];
    let amp = 12.0_f64;
    let fs = 16_000_000.0_f64;
    let bw = 1_000_000.0_f64;
    let sym_samps = m * RX_OSR;
    let sig_start = lead_chips * RX_OSR;
    let sig_end = sig_start + total_syms * sym_samps;
    let mut phase = 0.0_f64;

    for n in sig_start..sig_end {
        let rel = n - sig_start;
        let sym_idx = rel / sym_samps;
        let samp = rel % sym_samps;
        let t_chip = (samp as f64) / (RX_OSR as f64);
        let freq = if sym_idx < PREAMBLE_SYMS {
            -0.5 * bw + bw * (t_chip / (m as f64))
        } else if sym_idx < PREAMBLE_SYMS + SFD_SYMS {
            0.5 * bw - bw * (t_chip / (m as f64))
        } else {
            let s = f64::from(syms[sym_idx - PREAMBLE_SYMS - SFD_SYMS]);
            let mut u = t_chip + s;
            if u >= (m as f64) {
                u -= m as f64;
            }
            -0.5 * bw + bw * (u / (m as f64))
        };
        phase += core::f64::consts::TAU * (freq + 300.0) / fs;
        clean_re[n] = (amp * phase.cos()) as f32;
        clean_im[n] = (amp * phase.sin()) as f32;
    }

    let modem: CssDeepModem<65_536, 480> = CssDeepModem;
    let mut state: Box<CssDeepState<65_536, 480>> = Box::new(CssDeepState::new());
    let mut rx = vec![0u32; total_samples];
    let mut rng = Rng64::new(0xC550_0000 ^ (m as u64));
    let mut pdr = Vec::with_capacity(snr_grid.len());

    for &snr_db in snr_grid {
        let snr_lin = 10.0_f64.powf(snr_db / 10.0);
        let sigma_adc = ((amp * amp / (2.0 * snr_lin)).sqrt() * 2.0) as f32;
        let mut ok_count = 0usize;

        for _ in 0..trials {
            add_fast_awgn_iq10(&clean_re, &clean_im, sigma_adc, &mut rng, &mut rx);
            modem.reset(&mut state);
            let mut got = false;
            for chunk in rx.chunks(512) {
                modem.push_iq10(profile, chunk, &mut state, |f, _| {
                    if f.payload_bytes() == payload && f.hdr.seq == 7 {
                        got = true;
                    }
                });
                if got {
                    break;
                }
            }
            if got {
                ok_count += 1;
            }
        }
        pdr.push((ok_count as f64) / (trials as f64));
    }

    Ok(pdr)
}

/// Adds fast zero-mean unit-variance 3-uniform-sum AWGN scaled by `sigma_adc` into `rx`.
fn add_fast_awgn_iq10(
    clean_re: &[f32],
    clean_im: &[f32],
    sigma_adc: f32,
    rng: &mut Rng64,
    rx: &mut [u32],
) {
    let scale = sigma_adc / 512.0;
    for (idx, slot) in rx.iter_mut().enumerate() {
        let mut x = rng.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        rng.0 = x;
        let v = x.wrapping_mul(0x2545_F491_4F6C_DD1D);
        // Sum of 3 Uniform[-512, 511] has exact std = 512.0.
        let u0 = ((v & 0x3FF) as i32) - 512;
        let u1 = (((v >> 10) & 0x3FF) as i32) - 512;
        let u2 = (((v >> 20) & 0x3FF) as i32) - 512;
        let u3 = (((v >> 30) & 0x3FF) as i32) - 512;
        let u4 = (((v >> 40) & 0x3FF) as i32) - 512;
        let u5 = (((v >> 50) & 0x3FF) as i32) - 512;
        let ni = ((u0 + u1 + u2) as f32) * scale;
        let nq = ((u3 + u4 + u5) as f32) * scale;
        let qi = (clean_re[idx] + ni).clamp(-500.0, 500.0) as i16;
        let qq = (clean_im[idx] + nq).clamp(-500.0, 500.0) as i16;
        *slot = Sample::new(qi, qq).to_esp_iq10();
    }
}

/// Runs the real `sdr-link` `CssDeepModem` sub-noise PDR sweep for `SF8`, `SF9`, and `SF10`.
pub fn run_css_pdr_sweep() -> Result<CssSweepOut, String> {
    let snr_db: Vec<f64> = (-20..=-9).map(f64::from).collect();
    let trials = 25usize;
    let sf8_pdr = sweep_one_css_sf(CssDeepSf::Sf8, &snr_db, trials)?;
    let sf9_pdr = sweep_one_css_sf(CssDeepSf::Sf9, &snr_db, trials)?;
    let sf10_pdr = sweep_one_css_sf(CssDeepSf::Sf10, &snr_db, trials)?;
    Ok(CssSweepOut {
        snr_db,
        sf8_pdr,
        sf9_pdr,
        sf10_pdr,
    })
}

/// One measured operating point on the `sdr-link` MCS envelope.
pub struct McsPoint {
    /// Human-readable tier label (e.g., `"CSS SF10"`, `"OFDM-64QAM"`).
    pub name: &'static str,
    /// Waveform family (`"css"`, `"msk"`, or `"ofdm"`).
    pub family: &'static str,
    /// Measured in-band AWGN SNR (dB) at `>= 85-90%` packet delivery ratio.
    pub snr_db: f64,
    /// Exact net coded PHY bitrate in kbps.
    pub bitrate_kbps: f64,
}

fn drain_tx(stream: &mut impl TxStream, max_words: usize) -> Vec<u32> {
    let mut out = vec![0u32; max_words];
    let mut n = 0usize;
    while n < max_words {
        let c = stream.next_chunk(&mut out[n..]);
        n += c.written;
        if c.done || c.written == 0 {
            break;
        }
    }
    out.truncate(n);
    out
}

/// Resamples a `40 MS/s` DAC waveform to `16 MS/s` clean float `(re, im)` with padding,
/// returning `(clean_re, clean_im, sig_power_avg)`.
fn resample_40m_to_16m_clean(tx_40m: &[u32]) -> (Vec<f32>, Vec<f32>, f64) {
    let n_sig = (tx_40m.len() * 2) / 5;
    let lead = 192usize;
    let total = n_sig + 448;
    let mut re = vec![0.0_f32; total];
    let mut im = vec![0.0_f32; total];
    let mut p_acc = 0.0_f64;
    for k in 0..n_sig {
        let idx_2x = k * 5;
        let i0 = idx_2x >> 1;
        let s0 = Sample::from_esp_dac_iq10(tx_40m[i0.min(tx_40m.len() - 1)]);
        let (r, q) = if (idx_2x & 1) == 0 {
            (f64::from(s0.re), f64::from(s0.im))
        } else {
            let s1 = Sample::from_esp_dac_iq10(tx_40m[(i0 + 1).min(tx_40m.len() - 1)]);
            (
                f64::midpoint(f64::from(s0.re), f64::from(s1.re)),
                f64::midpoint(f64::from(s0.im), f64::from(s1.im)),
            )
        };
        re[lead + k] = r as f32;
        im[lead + k] = q as f32;
        p_acc += r * r + q * q;
    }
    (re, im, (p_acc / (n_sig.max(1) as f64)).max(1.0))
}

fn find_msk_threshold_db(
    mcs: Mcs,
    occ_bw_mhz: f64,
    snr_lo: f64,
    snr_hi: f64,
) -> Result<f64, String> {
    let payload = b"SDR-LINK-MCS-16B";
    let hdr = LinkHeader {
        net_id: 0x1337,
        flags: FrameFlags(0),
        current_mcs: mcs,
        peer_mcs_hint: mcs,
        src_addr: 0x0012,
        dst_addr: ROOT_ADDR,
        seq: 11,
        rx_snr_db: 15,
        payload_len: payload.len() as u8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, payload, None, &mut wire)
        .map_err(|e| format!("MSK envelope encode failed: {e:?}"))?;
    let prof = MskProfile::new(mcs, 0x1337);
    let mut air = [0u8; MAX_MSK_AIR_BYTES];
    let n_air = build_msk_air_bytes(prof, &wire[..wlen], &mut air);
    let modem: MskModem<DEFAULT_MSK_BURST_WORDS, DEFAULT_MSK_VITERBI_BITS> = MskModem;
    let mut stream = modem.begin_tx(prof, &air[..n_air], 48);
    let tx_40m = drain_tx(&mut stream, 48_000);
    let (clean_re, clean_im, p_sig) = resample_40m_to_16m_clean(&tx_40m);

    let mut scratch: Box<MskScratch<DEFAULT_MSK_BURST_WORDS, DEFAULT_MSK_VITERBI_BITS>> =
        Box::new(MskScratch::new());
    let mut rx = vec![0u32; clean_re.len()];
    let mut rng = Rng64::new(0x05C0_0000 ^ u64::from(mcs.as_u8()));
    let trials = 20usize;
    let steps = ((snr_hi - snr_lo) * 2.0).round() as usize;

    for step in 0..=steps {
        let snr_db = snr_lo + 0.5 * (step as f64);
        let snr_lin = 10.0_f64.powf(snr_db / 10.0);
        let sigma_adc = ((p_sig / snr_lin) * (16.0 / occ_bw_mhz) * 0.5).sqrt() as f32;
        let mut ok = 0usize;
        for _ in 0..trials {
            add_fast_awgn_iq10(&clean_re, &clean_im, sigma_adc, &mut rng, &mut rx);
            let mut got = false;
            modem.demod_burst_iq10(prof, &rx, &mut scratch, |f, _| {
                if f.payload_bytes() == payload && f.hdr.seq == 11 {
                    got = true;
                }
            });
            if got {
                ok += 1;
            }
        }
        if ok * 10 >= trials * 9 {
            return Ok(snr_db);
        }
    }
    Ok(snr_hi)
}

fn find_ofdm_threshold_db(ofdm_mod: OfdmMod, snr_lo: f64, snr_hi: f64) -> Result<f64, String> {
    let mcs = ofdm_mod.to_mcs();
    let payload = b"SDR-LINK-OFDM-ENVELOPE-SWEEP-64B-PAYLOAD-0123456789ABCDEF012345!";
    let hdr = LinkHeader {
        net_id: 0x1337,
        flags: FrameFlags(0),
        current_mcs: mcs,
        peer_mcs_hint: mcs,
        src_addr: 0x0012,
        dst_addr: ROOT_ADDR,
        seq: 22,
        rx_snr_db: 20,
        payload_len: payload.len() as u8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, payload, None, &mut wire)
        .map_err(|e| format!("OFDM envelope encode failed: {e:?}"))?;
    let prof = OfdmProfile::with_mod(ofdm_mod, 0x1337);
    let modem: OfdmModem<1_056> = OfdmModem;
    let mut stream = modem.begin_tx(prof, &wire[..wlen], 120);
    let tx_40m = drain_tx(&mut stream, 24_576);
    let (clean_re, clean_im, p_sig) = resample_40m_to_16m_clean(&tx_40m);

    let mut scratch: Box<OfdmScratch<1_056>> = Box::new(OfdmScratch::new());
    let mut rx = vec![0u32; clean_re.len()];
    let mut rng = Rng64::new(0x0FD0_0000 ^ u64::from(ofdm_mod as u8));
    let trials = 20usize;
    let steps = ((snr_hi - snr_lo) * 2.0).round() as usize;
    let occ_bw_mhz = 6.5_f64;

    for step in 0..=steps {
        let snr_db = snr_lo + 0.5 * (step as f64);
        let snr_lin = 10.0_f64.powf(snr_db / 10.0);
        let sigma_adc = ((p_sig / snr_lin) * (16.0 / occ_bw_mhz) * 0.5).sqrt() as f32;
        let mut ok = 0usize;
        for _ in 0..trials {
            scratch.reset_harq();
            add_fast_awgn_iq10(&clean_re, &clean_im, sigma_adc, &mut rng, &mut rx);
            let mut got = false;
            modem.demod_burst_iq10(prof, &rx, &mut scratch, |f, _| {
                if f.payload_bytes() == payload && f.hdr.seq == 22 {
                    got = true;
                }
            });
            if got {
                ok += 1;
            }
        }
        if ok * 10 >= trials * 9 {
            return Ok(snr_db);
        }
    }
    Ok(snr_hi)
}

fn interp_css_threshold_db(snr_grid: &[f64], pdr: &[f64], target: f64) -> f64 {
    for i in 1..snr_grid.len() {
        if pdr[i] >= target && pdr[i - 1] < target {
            let t = (target - pdr[i - 1]) / (pdr[i] - pdr[i - 1]).max(1e-6);
            return snr_grid[i - 1] + t * (snr_grid[i] - snr_grid[i - 1]);
        }
    }
    *snr_grid.last().unwrap_or(&-10.0)
}

fn find_css_threshold_db(sf: CssDeepSf, snr_lo: f64, snr_hi: f64) -> Result<f64, String> {
    let grid: Vec<f64> = (0..=((snr_hi - snr_lo) * 2.0).round() as usize)
        .map(|i| snr_lo + 0.5 * (i as f64))
        .collect();
    let pdr = sweep_one_css_sf(sf, &grid, 20)?;
    Ok(interp_css_threshold_db(&grid, &pdr, 0.85))
}

/// Measures the exact 85–90%-PDR AWGN SNR threshold across all 13 `sdr-link` PHY tiers
/// (`CSS SF10..=SF5`, `MSK-1M FEC / 2M / 4M`, `OFDM BPSK / QPSK / 16-QAM / 64-QAM`).
pub fn run_mcs_envelope_sweep(css: &CssSweepOut) -> Result<Vec<McsPoint>, String> {
    Ok(vec![
        McsPoint {
            name: "CSS SF10",
            family: "css",
            snr_db: interp_css_threshold_db(&css.snr_db, &css.sf10_pdr, 0.85),
            bitrate_kbps: 4.88,
        },
        McsPoint {
            name: "CSS SF9",
            family: "css",
            snr_db: interp_css_threshold_db(&css.snr_db, &css.sf9_pdr, 0.85),
            bitrate_kbps: 8.79,
        },
        McsPoint {
            name: "CSS SF8",
            family: "css",
            snr_db: interp_css_threshold_db(&css.snr_db, &css.sf8_pdr, 0.85),
            bitrate_kbps: 15.63,
        },
        McsPoint {
            name: "CSS SF7",
            family: "css",
            snr_db: find_css_threshold_db(CssDeepSf::Sf7, -12.0, -4.0)?,
            bitrate_kbps: 27.34,
        },
        McsPoint {
            name: "CSS SF6",
            family: "css",
            snr_db: find_css_threshold_db(CssDeepSf::Sf6, -9.0, -1.0)?,
            bitrate_kbps: 46.88,
        },
        McsPoint {
            name: "CSS SF5",
            family: "css",
            snr_db: find_css_threshold_db(CssDeepSf::Sf5, -6.0, 2.0)?,
            bitrate_kbps: 78.13,
        },
        McsPoint {
            name: "MSK-1M FEC",
            family: "msk",
            snr_db: find_msk_threshold_db(Mcs::Msk1mFec, 4.0, 0.0, 22.0)?,
            bitrate_kbps: 500.0,
        },
        McsPoint {
            name: "MSK-2M",
            family: "msk",
            snr_db: find_msk_threshold_db(Mcs::Msk2m, 8.0, 2.0, 22.0)?,
            bitrate_kbps: 2_000.0,
        },
        McsPoint {
            name: "MSK-4M",
            family: "msk",
            snr_db: find_msk_threshold_db(Mcs::Msk4m, 16.0, 4.0, 24.0)?,
            bitrate_kbps: 4_000.0,
        },
        McsPoint {
            name: "OFDM-BPSK",
            family: "ofdm",
            snr_db: find_ofdm_threshold_db(OfdmMod::BpskR1_2, 0.0, 12.0)?,
            bitrate_kbps: 2_400.0,
        },
        McsPoint {
            name: "OFDM-QPSK",
            family: "ofdm",
            snr_db: find_ofdm_threshold_db(OfdmMod::QpskR1_2, 2.0, 16.0)?,
            bitrate_kbps: 4_800.0,
        },
        McsPoint {
            name: "OFDM-16QAM",
            family: "ofdm",
            snr_db: find_ofdm_threshold_db(OfdmMod::Qam16R1_2, 8.0, 22.0)?,
            bitrate_kbps: 9_600.0,
        },
        McsPoint {
            name: "OFDM-64QAM",
            family: "ofdm",
            snr_db: find_ofdm_threshold_db(OfdmMod::Qam64R2_3, 14.0, 28.0)?,
            bitrate_kbps: 14_400.0,
        },
    ])
}

fn push_f64_arr(out: &mut String, vals: &[f64], prec: usize) {
    out.push('[');
    for (i, v) in vals.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "{v:.prec$}");
    }
    out.push(']');
}

/// Serializes the FEC, CSS, and MCS envelope sweep results as JSON object fields.
pub fn append_sweeps_json(
    out: &mut String,
    fec: &FecSweepOut,
    css: &CssSweepOut,
    mcs: &[McsPoint],
) {
    out.push_str("  \"fec_sweep\": {\"ebn0_db\": ");
    push_f64_arr(out, &fec.ebn0_db, 2);
    out.push_str(", \"uncoded\": ");
    push_f64_arr(out, &fec.uncoded, 6);
    out.push_str(", \"hard_r12\": ");
    push_f64_arr(out, &fec.hard_r12, 6);
    out.push_str(", \"soft_r34\": ");
    push_f64_arr(out, &fec.soft_r34, 6);
    out.push_str(", \"soft_r23\": ");
    push_f64_arr(out, &fec.soft_r23, 6);
    out.push_str(", \"soft_r12\": ");
    push_f64_arr(out, &fec.soft_r12, 6);
    out.push_str("},\n");

    out.push_str("  \"css_sweep\": {\"snr_db\": ");
    push_f64_arr(out, &css.snr_db, 1);
    out.push_str(", \"sf8_pdr\": ");
    push_f64_arr(out, &css.sf8_pdr, 3);
    out.push_str(", \"sf9_pdr\": ");
    push_f64_arr(out, &css.sf9_pdr, 3);
    out.push_str(", \"sf10_pdr\": ");
    push_f64_arr(out, &css.sf10_pdr, 3);
    out.push_str("},\n");

    out.push_str("  \"mcs_envelope\": [");
    for (i, p) in mcs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"name\":\"{}\",\"family\":\"{}\",\"snr_db\":{:.2},\"bitrate_kbps\":{:.2}}}",
            p.name, p.family, p.snr_db, p.bitrate_kbps
        );
    }
    out.push_str("]\n");
}
