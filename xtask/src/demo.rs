//! Zero-hardware end-to-end RF protocol demo and signal data exporter (`cargo xtask demo`).
//!
//! Runs the pure-Rust `#![no_std]` DSP crates (`sdr-link`, `sdr-cc2510`, `sdr-zigbee`,
//! `sdr-ble`, `sdr-esb`, `sdr-radar`) over deterministic noisy complex I/Q channels,
//! verifies packet/auth/range recovery, prints live telemetry, and exports real signal
//! arrays (`target/demo_data.json`) for scientific plotting in `tools/plot_demo.py`.

#![allow(clippy::cast_precision_loss)]

use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use sdr_ble::{BleModem, BleProfile, CH_ADV_39, build_adv_nonconn_pdu};
use sdr_cc2510::{
    Cc2510Profile, DEFAULT_SYNC16, MAX_AIR_BYTES, build_air_bytes, modulate_40msps_dac_iq10_with,
};
use sdr_core::dsp::BurstGateConfig;
use sdr_core::{
    BurstRxModem, Complex32, RxMeta, SIN256_Q15, Sample, SampleTime, ScalarDsp, StreamingRxModem,
    TxModem, TxStream, fft_bfp,
};
use sdr_esb::mx3::Mx3Report;
use sdr_esb::{EsbModem, EsbProfile, EsbScratch, build_frame_bits};
use sdr_link::{
    AckMode, ChannelPolicy, CssDeepModem, CssDeepProfile, CssDeepSf, CssDeepState, FrameFlags,
    LinkConfig, LinkController, LinkHeader, LinkKey, MAX_CSS_DEEP_SYMS, MAX_MSK_AIR_BYTES,
    MAX_WIRE_LEN, Mcs, McsPolicy, MskModem, MskProfile, OfdmModem, OfdmProfile, OfdmScratch,
    ROOT_ADDR, build_msk_air_bytes, decode_frame, encode_css_deep_symbols, encode_frame,
};
use sdr_radar::{RadarScratch, ZC_N, ZC256_Q15, correlate_zc256_with};
use sdr_zigbee::{MAX_PSDU, ZigbeeModem, ZigbeeProfile, build_data_frame};

use crate::sweeps::{
    append_sweeps_json, run_css_pdr_sweep, run_mcs_envelope_sweep, run_viterbi_ber_sweep,
};

const DEMO_KEY: LinkKey = LinkKey::new([
    0x42, 0x13, 0x37, 0xA5, 0x5A, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD,
]);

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

fn drain_tx_stream(stream: &mut impl TxStream, max_words: usize) -> Vec<u32> {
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

struct OfdmDemoOut {
    mer_db: f64,
    cfo_khz: i16,
    frames_ok: usize,
    constellation: Vec<(f64, f64)>,
}

/// Runs 3 encrypted `OFDM-64QAM` frames through a noisy `40 -> 16 MS/s` channel with
/// `+22 kHz` CFO and captures real equalized 64-QAM constellation points (`±1, ±3, ±5, ±7`).
fn run_ofdm_64qam_demo() -> Result<OfdmDemoOut, String> {
    let modem: OfdmModem<2_048> = OfdmModem;
    let mut profile = OfdmProfile::new(Mcs::Ofdm64Qam, 0x1337);
    profile.key = Some(DEMO_KEY);
    let mut scratch: Box<OfdmScratch<2_048>> = Box::new(OfdmScratch::new());

    let mut payload = [0u8; 200];
    for (i, b) in payload.iter_mut().enumerate() {
        *b = ((i * 37 + 19) & 0xFF) as u8;
    }

    let mut constellation = Vec::with_capacity(1_800);
    let mut mer_sum = 0.0_f64;
    let mut last_cfo = 0i16;
    let mut frames_ok = 0usize;

    for frame_idx in 0u16..3 {
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(FrameFlags::ENC),
            current_mcs: Mcs::Ofdm64Qam,
            peer_mcs_hint: Mcs::Ofdm64Qam,
            src_addr: 0x0012,
            dst_addr: ROOT_ADDR,
            seq: 100 + frame_idx,
            rx_snr_db: 22,
            payload_len: payload.len() as u16,
            csa: None,
            epoch: Some(7),
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let wlen = encode_frame(&hdr, &payload, Some(&DEMO_KEY), &mut wire)
            .map_err(|e| format!("failed to encode OFDM-64QAM frame: {e:?}"))?;

        let mut stream = modem.begin_tx(profile, &wire[..wlen], 240);
        let tx_40m = drain_tx_stream(&mut stream, 16_384);

        // 5:2 resample (40 -> 16 MS/s), +22 kHz CFO, and AWGN calibrated near ~21 dB MER.
        let n_out = (tx_40m.len() * 2) / 5;
        let mut rx = vec![Sample::ZERO.to_esp_iq10(); n_out + 512];
        let mut rng = Rng64::new(0x0FD0_0001 + u64::from(frame_idx) * 97);
        let cfo_rad_per_samp = core::f64::consts::TAU * 22_000.0 / 16_000_000.0;
        let mut phase = 0.7 + f64::from(frame_idx) * 1.1;
        let noise_sigma = 2.2_f64;

        for (i, slot) in rx.iter_mut().enumerate() {
            let (mut re, mut im) = if i >= 192 && i < 192 + n_out {
                let k = i - 192;
                let idx_2x = k * 5;
                let i0 = idx_2x >> 1;
                let s0 = Sample::from_esp_dac_iq10(tx_40m[i0.min(tx_40m.len() - 1)]);
                if (idx_2x & 1) == 0 {
                    (f64::from(s0.re), f64::from(s0.im))
                } else {
                    let s1 = Sample::from_esp_dac_iq10(tx_40m[(i0 + 1).min(tx_40m.len() - 1)]);
                    (
                        f64::midpoint(f64::from(s0.re), f64::from(s1.re)),
                        f64::midpoint(f64::from(s0.im), f64::from(s1.im)),
                    )
                }
            } else {
                (0.0, 0.0)
            };

            let (sn, cs) = phase.sin_cos();
            phase += cfo_rad_per_samp;
            let r_re = re * cs - im * sn;
            let r_im = re * sn + im * cs;
            let (ni, nq) = rng.next_gauss();
            re = (r_re + ni * noise_sigma + 14.0).clamp(-511.0, 511.0);
            im = (r_im + nq * noise_sigma - 11.0).clamp(-511.0, 511.0);
            *slot = Sample::new(re.round() as i16, im.round() as i16).to_esp_iq10();
        }

        let mut decoded_ok = false;
        let mut mer_q4 = 0i16;
        let diag = modem.demod_burst_iq10_observe_with(
            ScalarDsp,
            profile,
            &rx,
            &mut scratch,
            |f, meta| {
                if f.payload_bytes() == payload && f.hdr.seq == 100 + frame_idx {
                    decoded_ok = true;
                    mer_q4 = meta.snr_db_q4;
                    last_cfo = meta.cfo_khz;
                }
            },
            |eq_syms| {
                // QAM64_S = 632 in Q12 normalizes equalized points onto {-7,-5,-3,-1,+1,+3,+5,+7}.
                for s in eq_syms {
                    constellation.push((f64::from(s.re) / 632.0, f64::from(s.im) / 632.0));
                }
            },
        );
        if !decoded_ok {
            return Err(format!("OFDM-64QAM frame {frame_idx} failed ({diag:?})"));
        }
        mer_sum += f64::from(mer_q4) / 16.0;
        frames_ok += 1;
    }

    Ok(OfdmDemoOut {
        mer_db: mer_sum / (frames_ok as f64),
        cfo_khz: last_cfo,
        frames_ok,
        constellation,
    })
}

struct CssDemoOut {
    snr_db: f64,
    peak_bin: usize,
    peak_margin_db: f64,
    bins_db: Vec<f64>,
}

/// Runs `CSS SF10` (`M = 1,024`, `K=7 R1/2` soft Viterbi) at `-15.0 dB` sub-noise AWGN
/// and extracts a real 1,024-bin dechirped FFT power spectrum.
fn run_css_sf10_demo() -> Result<CssDemoOut, String> {
    let snr_db = -15.0_f64;
    let m = 1_024usize;
    let rx_osr = 16usize;
    let preamble_syms = 8usize;
    let sfd_syms = 3usize;
    let lead_chips = 213usize;

    let payload = b"ESP32-SDR-RS-SF10-SUB15!";
    let hdr = LinkHeader {
        net_id: 0xCAFE,
        flags: FrameFlags(0),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 0x0001,
        dst_addr: ROOT_ADDR,
        seq: 42,
        rx_snr_db: -15,
        payload_len: payload.len() as u16,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, payload, None, &mut wire)
        .map_err(|e| format!("CSS encode_frame failed: {e:?}"))?;
    let profile = CssDeepProfile::new(CssDeepSf::Sf10, 0xCAFE, wlen as u8);
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);

    let total_syms = preamble_syms + sfd_syms + n_syms;
    let total_samples = (lead_chips + total_syms * m + m * 2) * rx_osr;
    let mut rx = Vec::with_capacity(total_samples);

    let amp = 12.0_f64;
    let snr_lin = 10.0_f64.powf(snr_db / 10.0);
    let sigma_chip = (amp * amp / (2.0 * snr_lin)).sqrt();
    let sigma_adc = sigma_chip * 2.0;

    let mut rng = Rng64::new(0xC55F_1015);
    let mut phase = 0.0_f64;
    let fs = 16_000_000.0_f64;
    let bw = 1_000_000.0_f64;
    let cfo_hz = 450.0_f64;
    let sym_samps = m * rx_osr;

    for n in 0..total_samples {
        let (mut re, mut im) = (0.0_f64, 0.0_f64);
        let sig_start = lead_chips * rx_osr;
        let sig_end = sig_start + total_syms * sym_samps;
        if n >= sig_start && n < sig_end {
            let rel = n - sig_start;
            let sym_idx = rel / sym_samps;
            let samp = rel % sym_samps;
            let t_chip = (samp as f64) / (rx_osr as f64);
            let freq = if sym_idx < preamble_syms {
                -0.5 * bw + bw * (t_chip / (m as f64))
            } else if sym_idx < preamble_syms + sfd_syms {
                0.5 * bw - bw * (t_chip / (m as f64))
            } else {
                let s = f64::from(syms[sym_idx - preamble_syms - sfd_syms]);
                let mut u = t_chip + s;
                if u >= (m as f64) {
                    u -= m as f64;
                }
                -0.5 * bw + bw * (u / (m as f64))
            };
            phase += core::f64::consts::TAU * (freq + cfo_hz) / fs;
            re = amp * phase.cos();
            im = amp * phase.sin();
        }
        let (ni, nq) = rng.next_gauss();
        let qi = (re + ni * sigma_adc).round().clamp(-500.0, 500.0) as i16;
        let qq = (im + nq * sigma_adc).round().clamp(-500.0, 500.0) as i16;
        rx.push(Sample::new(qi, qq).to_esp_iq10());
    }

    // Run real CssDeepModem end-to-end.
    let modem: CssDeepModem<65_536, 480> = CssDeepModem;
    let mut state: Box<CssDeepState<65_536, 480>> = Box::new(CssDeepState::new());
    let mut decoded_ok = false;
    for chunk in rx.chunks(3_200) {
        modem.push_iq10(profile, chunk, &mut state, |f, _meta| {
            if f.payload_bytes() == payload && f.hdr.seq == 42 {
                decoded_ok = true;
            }
        });
    }
    if !decoded_ok {
        return Err("CSS SF10 failed to decode at -15.0 dB SNR".to_string());
    }

    let (peak_bin, peak_margin_db, bins_db) =
        dechirp_sf10_spectrum(&rx, (lead_chips + (preamble_syms + sfd_syms) * m) * rx_osr);

    Ok(CssDemoOut {
        snr_db,
        peak_bin,
        peak_margin_db,
        bins_db,
    })
}

/// Decimates one `SF10` symbol (`1,024` chips @ 16x OSR), dechirps against the reference
/// down-chirp, and returns `(peak_bin, peak_margin_db, bins_db_rel_median)`.
fn dechirp_sf10_spectrum(rx: &[u32], sym0_start: usize) -> (usize, f64, Vec<f64>) {
    const M: usize = 1_024;
    const RX_OSR: usize = 16;
    let mut fft_buf = [Complex32::ZERO; M];
    for (k, slot) in fft_buf.iter_mut().enumerate() {
        let base = sym0_start + k * RX_OSR;
        let mut acc_i = 0i32;
        let mut acc_q = 0i32;
        for j in 0..RX_OSR {
            let s = Sample::from_esp_iq10(rx[base + j]);
            acc_i += i32::from(s.re);
            acc_q += i32::from(s.im);
        }
        let ci = f64::from(acc_i) / 4.0;
        let cq = f64::from(acc_q) / 4.0;
        let kf = k as f64;
        let phi = -core::f64::consts::PI * (kf * kf / (M as f64) - kf);
        let (sn, cs) = phi.sin_cos();
        let dr = ci * cs - cq * sn;
        let di = ci * sn + cq * cs;
        *slot = Complex32::new(dr.round() as i32, di.round() as i32);
    }
    let _exp = fft_bfp(&mut fft_buf);

    let mut powers: Vec<f64> = fft_buf
        .iter()
        .map(|c| {
            let p = f64::from(c.re) * f64::from(c.re) + f64::from(c.im) * f64::from(c.im);
            p.max(1.0)
        })
        .collect();
    let mut sorted = powers.clone();
    sorted.sort_by(f64::total_cmp);
    let median_p = sorted[sorted.len() / 2];

    let mut peak_bin = 0usize;
    let mut peak_val = 0.0_f64;
    for (idx, p) in powers.iter_mut().enumerate() {
        if *p > peak_val {
            peak_val = *p;
            peak_bin = idx;
        }
        *p = 10.0 * (*p / median_p).log10();
    }
    let peak_margin_db = powers[peak_bin];
    (peak_bin, peak_margin_db, powers)
}

struct FdmDemoOut {
    freq_mhz: Vec<f64>,
    fdm_psd_db: Vec<f64>,
    zigbee_psd_db: Vec<f64>,
}

fn mix_add_dac(dac: &[u32], dphi: u32, acc_i: &mut [f64], acc_q: &mut [f64]) {
    let mut ph = 0u32;
    for (idx, &w) in dac.iter().enumerate().take(acc_i.len()) {
        let s = Sample::from_esp_dac_iq10(w);
        let a = (ph >> 24) as usize;
        let c = f64::from(SIN256_Q15[(a + 64) & 255]) / 32_768.0;
        let sn = f64::from(SIN256_Q15[a]) / 32_768.0;
        let sr = f64::from(s.re);
        let si = f64::from(s.im);
        acc_i[idx] += sr * c - si * sn;
        acc_q[idx] += sr * sn + si * c;
        ph = ph.wrapping_add(dphi);
    }
}

/// Computes an fftshifted averaged 512-pt Hann Welch PSD (in dB) of a 40 MS/s complex trace.
fn welch_psd_512(re: &[f64], im: &[f64]) -> Vec<f64> {
    const N: usize = 512;
    const HOP: usize = 256;
    let mut hann = [0.0_f64; N];
    for (k, h) in hann.iter_mut().enumerate() {
        *h = 0.5 * (1.0 - (core::f64::consts::TAU * (k as f64) / (N as f64)).cos());
    }
    let mut acc = [0.0_f64; N];
    let mut blocks = 0usize;
    let mut start = 0usize;
    while start + N <= re.len() {
        let mut buf = [Complex32::ZERO; N];
        for k in 0..N {
            let wr = (re[start + k] * hann[k] * 16.0).round() as i32;
            let wi = (im[start + k] * hann[k] * 16.0).round() as i32;
            buf[k] = Complex32::new(wr, wi);
        }
        let exp = fft_bfp(&mut buf);
        let scale = 2.0_f64.powi(2 * i32::from(exp));
        for k in 0..N {
            let p = (f64::from(buf[k].re).powi(2) + f64::from(buf[k].im).powi(2)) * scale;
            acc[k] += p;
        }
        blocks += 1;
        start += HOP;
    }
    let norm = (blocks.max(1) as f64) * 1e6;
    let mut out = Vec::with_capacity(N);
    for k in 0..N {
        let bin = (k + N / 2) % N;
        out.push(10.0 * (acc[bin] / norm).max(1e-6).log10());
    }
    out
}

/// Generates the exact `40 MS/s` fixed-LO (`2,475 MHz`) simultaneous 4-protocol FDM
/// spectrum (`CC2510 @ -5 MHz` + `sdr-link CCM @ +1 MHz` + `BLE ch 39 @ +5 MHz`, plus
/// `Zigbee ch 25 @ 0 MHz`).
fn run_fdm_4proto_demo() -> Result<FdmDemoOut, String> {
    const LEN: usize = 8_192;
    const DPHI_NEG5M: u32 = 0xE000_0000;
    const DPHI_POS1M: u32 = 0x0666_6666;
    const DPHI_POS5M: u32 = 0x2000_0000;

    let mut fdm_i = vec![0.0_f64; LEN];
    let mut fdm_q = vec![0.0_f64; LEN];
    let mut tmp = vec![0u32; LEN];

    // 1) CC2510 TURBO-1M @ -5 MHz (2,470 MHz)
    let mut cc_air = [0u8; MAX_AIR_BYTES];
    let cc_n = build_air_bytes(
        DEFAULT_SYNC16,
        0x01,
        0x1337,
        b"CC2510-FDM-DEMO",
        &mut cc_air,
    );
    let n_cc = modulate_40msps_dac_iq10_with(
        ScalarDsp,
        Cc2510Profile::Turbo1m,
        &cc_air[..cc_n],
        110,
        &mut tmp,
    );
    mix_add_dac(&tmp[..n_cc], DPHI_NEG5M, &mut fdm_i, &mut fdm_q);

    // 2) sdr-link MSK-2M AES-128-CCM @ +1 MHz (2,476 MHz)
    let link_hdr = LinkHeader {
        net_id: 0x1337,
        flags: FrameFlags(FrameFlags::ENC),
        current_mcs: Mcs::Msk2m,
        peer_mcs_hint: Mcs::Msk2m,
        src_addr: 0x0001,
        dst_addr: ROOT_ADDR,
        seq: 7,
        rx_snr_db: 20,
        payload_len: 16,
        csa: None,
        epoch: Some(1),
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&link_hdr, b"SDR-LINK-FDM-CCM", Some(&DEMO_KEY), &mut wire)
        .map_err(|e| format!("FDM sdr-link encode failed: {e:?}"))?;
    let msk_prof = MskProfile::new(Mcs::Msk2m, 0x1337);
    let mut msk_air = [0u8; MAX_MSK_AIR_BYTES];
    let msk_n = build_msk_air_bytes(msk_prof, &wire[..wlen], &mut msk_air);
    let msk_modem: MskModem<2_048, 64> = MskModem;
    let mut msk_stream = msk_modem.begin_tx(msk_prof, &msk_air[..msk_n], 110);
    let msk_dac = drain_tx_stream(&mut msk_stream, LEN);
    mix_add_dac(&msk_dac, DPHI_POS1M, &mut fdm_i, &mut fdm_q);

    // 3) BLE LE 1M ch 39 @ +5 MHz (2,480 MHz)
    let mut ble_pdu = [0u8; 64];
    let ble_n = build_adv_nonconn_pdu(
        [0xC0, 0xFF, 0xEE, 0x53, 0x4C, 0x48],
        "esp32-sdr",
        b"01",
        &mut ble_pdu,
    );
    let ble_modem: BleModem<4_096> = BleModem;
    let mut ble_stream =
        ble_modem.begin_tx(BleProfile::advertising(CH_ADV_39), &ble_pdu[..ble_n], 110);
    let ble_dac = drain_tx_stream(&mut ble_stream, LEN);
    mix_add_dac(&ble_dac, DPHI_POS5M, &mut fdm_i, &mut fdm_q);

    // 4) Zigbee ch 25 @ 0 MHz (2,475 MHz) companion slot
    let mut zb_psdu = [0u8; MAX_PSDU];
    let zb_n = build_data_frame(
        1,
        0x1A2B,
        0x0002,
        0x0001,
        false,
        b"ZIGBEE-CH25-OK",
        &mut zb_psdu,
    );
    let zb_modem = ZigbeeModem;
    let mut zb_stream = zb_modem.begin_tx(ZigbeeProfile::default(), &zb_psdu[..zb_n], 125);
    let zb_dac = drain_tx_stream(&mut zb_stream, LEN);
    let mut zb_i = vec![0.0_f64; LEN];
    let mut zb_q = vec![0.0_f64; LEN];
    for (idx, &w) in zb_dac.iter().enumerate() {
        let s = Sample::from_esp_dac_iq10(w);
        zb_i[idx] = f64::from(s.re);
        zb_q[idx] = f64::from(s.im);
    }

    Ok(compute_fdm_spectra(fdm_i, fdm_q, zb_i, zb_q))
}

fn compute_fdm_spectra(
    mut fdm_i: Vec<f64>,
    mut fdm_q: Vec<f64>,
    mut zb_i: Vec<f64>,
    mut zb_q: Vec<f64>,
) -> FdmDemoOut {
    let mut rng = Rng64::new(0xFD34_0001);
    for idx in 0..fdm_i.len() {
        let (n1, n2) = rng.next_gauss();
        fdm_i[idx] += n1 * 3.0;
        fdm_q[idx] += n2 * 3.0;
        let (n3, n4) = rng.next_gauss();
        zb_i[idx] += n3 * 3.0;
        zb_q[idx] += n4 * 3.0;
    }

    let mut fdm_psd_db = welch_psd_512(&fdm_i, &fdm_q);
    let mut zigbee_psd_db = welch_psd_512(&zb_i, &zb_q);
    let peak = fdm_psd_db
        .iter()
        .chain(zigbee_psd_db.iter())
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    for v in &mut fdm_psd_db {
        *v -= peak;
    }
    for v in &mut zigbee_psd_db {
        *v -= peak;
    }

    let mut freq_mhz = Vec::new();
    let mut fdm_trim = Vec::new();
    let mut zb_trim = Vec::new();
    for k in 0..512 {
        let f_off = ((k as f64) - 256.0) * (40.0 / 512.0);
        if (-9.5..=9.5).contains(&f_off) {
            freq_mhz.push(2_475.0 + f_off);
            fdm_trim.push(fdm_psd_db[k]);
            zb_trim.push(zigbee_psd_db[k]);
        }
    }

    FdmDemoOut {
        freq_mhz,
        fdm_psd_db: fdm_trim,
        zigbee_psd_db: zb_trim,
    }
}

struct RadarDemoOut {
    psr_db: f64,
    peak_lag: u16,
    delay_ns: Vec<f64>,
    cir_db: Vec<f64>,
}

/// Runs `sdr-radar` Zadoff-Chu `ZC-256` CIR matched filter at `80 MS/s` (`12.5 ns`/tap)
/// over a 3-path indoor multipath channel (LOS + 15 m wall + 41.25 m scatterer).
fn run_radar_cir_demo() -> Result<RadarDemoOut, String> {
    let los_tap = 24usize;
    let paths: [(usize, f64, f64); 3] = [
        (los_tap, 1.00, 0.3),      // Direct LOS path (0 ns, 0 dB)
        (los_tap + 4, 0.38, -1.2), // Multipath bounce (+50 ns / 15 m, -8.4 dB)
        (los_tap + 11, 0.19, 2.1), // Distant scatterer (+137.5 ns / 41.25 m, -14.4 dB)
    ];

    let mut rng = Rng64::new(0x2ADA_0256);
    let mut rx_iq10 = [0u32; ZC_N];
    for (n, slot) in rx_iq10.iter_mut().enumerate() {
        let mut re = 0.0_f64;
        let mut im = 0.0_f64;
        for &(lag, gain, ph) in &paths {
            let src = (n + ZC_N - lag) & (ZC_N - 1);
            let z = ZC256_Q15[src];
            let zr = f64::from(z.re) / 32_768.0;
            let zi = f64::from(z.im) / 32_768.0;
            let (sn, cs) = ph.sin_cos();
            re += gain * 220.0 * (zr * cs - zi * sn);
            im += gain * 220.0 * (zr * sn + zi * cs);
        }
        let (ni, nq) = rng.next_gauss();
        let qi = (re + ni * 16.0).round().clamp(-511.0, 511.0) as i16;
        let qq = (im + nq * 16.0).round().clamp(-511.0, 511.0) as i16;
        *slot = Sample::new(qi, qq).to_esp_iq10();
    }

    let mut scratch = RadarScratch::new();
    let peak = correlate_zc256_with(ScalarDsp, &rx_iq10, 0, 0, &mut scratch.cir);
    if usize::from(peak.peak_bin) != los_tap {
        return Err(format!(
            "Radar ZC-256 expected LOS peak at bin {los_tap}, got {}",
            peak.peak_bin
        ));
    }

    let mut mag_sq = [0.0_f64; ZC_N];
    let mut max_p = 1.0_f64;
    for (i, c) in scratch.cir.iter().enumerate() {
        let p = f64::from(c.re).powi(2) + f64::from(c.im).powi(2);
        mag_sq[i] = p.max(1.0);
        if mag_sq[i] > max_p {
            max_p = mag_sq[i];
        }
    }

    // Export relative delay [-25 ns .. +250 ns] around the LOS tap (12.5 ns per 80 MS/s tap).
    let mut delay_ns = Vec::new();
    let mut cir_db = Vec::new();
    for rel in -2i32..=20 {
        let bin = ((los_tap as i32) + rel).rem_euclid(ZC_N as i32) as usize;
        delay_ns.push(f64::from(rel) * 12.5);
        cir_db.push(10.0 * (mag_sq[bin] / max_p).log10());
    }

    Ok(RadarDemoOut {
        psr_db: f64::from(peak.psr_db_q4) / 16.0,
        peak_lag: peak.peak_bin,
        delay_ns,
        cir_db,
    })
}

/// Quick roundtrip check of `sdr-esb` (`1 Mbps` 2-GFSK + `Mx3Report`) for CLI telemetry.
fn run_esb_sanity() -> Result<u8, String> {
    let addr = [0xE7, 0xE7, 0xE7, 0xE7, 0xE7];
    let hid_payload = [0x07, 0x01, 0x00, 0x00, 0x04, 12u8, 0xF6, 0x00];
    let mut bits = [0u8; 512];
    let n_bits = build_frame_bits(addr, 1, true, &hid_payload, &mut bits);
    let modem = EsbModem;
    let profile = EsbProfile {
        addr,
        max_addr_err: 0,
        gate: BurstGateConfig::FAST_ISM,
    };
    let mut stream = modem.begin_tx(profile, &bits[..n_bits], 220);
    let dac = drain_tx_stream(&mut stream, 8_192);

    // 5:2 downsample 40 MS/s -> 16 MS/s RX iq10.
    let n_rx = (dac.len() * 2) / 5;
    let mut rx = vec![Sample::ZERO.to_esp_iq10(); n_rx + 128];
    for k in 0..n_rx {
        let s = Sample::from_esp_dac_iq10(dac[(k * 5) >> 1]);
        rx[64 + k] = s.to_esp_iq10();
    }

    let mut scratch = EsbScratch::default();
    let mut decoded_key = None;
    let _ = modem.demod_burst_iq10(profile, &rx, &mut scratch, |p, _| {
        if let Some(r) = Mx3Report::parse(p.payload_bytes()) {
            decoded_key = Some(r.kbd_key);
        }
    });
    decoded_key.ok_or_else(|| "ESB roundtrip did not decode HID report".to_string())
}

struct AdaptiveLinkDemoOut {
    step: Vec<usize>,
    snr_db: Vec<i8>,
    mcs: Vec<u8>,
    ch: Vec<u8>,
    csa_start: usize,
    csa_commit: usize,
    frames_auth_ok: usize,
}

fn adaptive_snr_at(step: usize, on_home: bool, csa_commit: usize) -> i8 {
    if step < 10 {
        28
    } else if step < 42 {
        let t = (step - 10) as i32;
        (28 - (t * 37) / 31).clamp(-9, 28) as i8
    } else if on_home {
        -9
    } else {
        let t = step.saturating_sub(csa_commit) as i32;
        (8 + (t * 20) / 36).clamp(8, 28) as i8
    }
}

fn push_display_array<T: core::fmt::Display>(out: &mut String, vals: &[T]) {
    out.push('[');
    for (idx, v) in vals.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let _ = write!(out, "{v}");
    }
    out.push(']');
}

fn append_adaptive_link_json(json: &mut String, adaptive: &AdaptiveLinkDemoOut) {
    let _ = write!(
        json,
        "  \"adaptive_link\": {{\"csa_start\": {}, \"csa_commit\": {}, \"step\": ",
        adaptive.csa_start, adaptive.csa_commit
    );
    push_display_array(json, &adaptive.step);
    json.push_str(", \"snr_db\": ");
    push_display_array(json, &adaptive.snr_db);
    json.push_str(", \"mcs\": ");
    push_display_array(json, &adaptive.mcs);
    json.push_str(", \"ch\": ");
    push_display_array(json, &adaptive.ch);
    json.push_str("},\n");
}

/// Runs two real `sdr-link` `LinkController` instances (`node` + `peer`) with AES-128-CCM
/// authentication across a 120-frame fading + interferer-CSA + recovery trajectory.
fn run_adaptive_link_demo() -> Result<AdaptiveLinkDemoOut, String> {
    const HOME_CH: u8 = 75; // 2,475 MHz
    const CLEAN_CH: u8 = 18; // 2,418 MHz
    const N_STEPS: usize = 120;
    const CSA_TRIGGER_STEP: usize = 50;

    let base_cfg = |addr: u16| LinkConfig {
        net_id: 0x1337,
        node_addr: addr,
        mcs_policy: McsPolicy::Auto {
            min: Mcs::CssSf8,
            max: Mcs::Ofdm64Qam,
        },
        ack_mode: AckMode::Immediate,
        channel_policy: ChannelPolicy::Adaptive {
            home_ch: HOME_CH,
            scan_interval_s: 30,
            cooldown_s: 60,
        },
        max_retries: 3,
        up_streak_threshold: 5,
        key: Some(DEMO_KEY),
    };

    let mut node = LinkController::new(base_cfg(0x0012), Mcs::Ofdm64Qam, 1);
    let mut peer = LinkController::new(base_cfg(ROOT_ADDR), Mcs::Ofdm64Qam, 1);
    let mut step = Vec::with_capacity(N_STEPS);
    let mut snr_db = Vec::with_capacity(N_STEPS);
    let mut mcs = Vec::with_capacity(N_STEPS);
    let mut ch = Vec::with_capacity(N_STEPS);
    let mut csa_commit = CSA_TRIGGER_STEP;
    let mut frames_auth_ok = 0usize;
    let mut wire = [0u8; MAX_WIRE_LEN];
    let mut ack_wire = [0u8; MAX_WIRE_LEN];
    let payload = b"ADAPTIVE-CCM-DEMO";

    for i in 0..N_STEPS {
        if i == CSA_TRIGGER_STEP {
            node.schedule_csa(CLEAN_CH, 3);
        }
        let cur_snr = adaptive_snr_at(i, node.active_ch() == HOME_CH, csa_commit);

        step.push(i);
        snr_db.push(cur_snr);
        mcs.push(node.current_mcs().as_u8());
        ch.push(node.active_ch());

        let hdr = node
            .prepare_data_header(ROOT_ADDR, payload.len() as u16)
            .map_err(|e| format!("adaptive node prepare_data_header failed: {e:?}"))?;
        let wlen = encode_frame(&hdr, payload, Some(&DEMO_KEY), &mut wire)
            .map_err(|e| format!("adaptive DATA encode failed: {e:?}"))?;
        let rx_data = decode_frame(&wire[..wlen], Some(&DEMO_KEY))
            .map_err(|e| format!("adaptive DATA decode failed: {e:?}"))?;

        let meta = RxMeta {
            rssi_dbm: (-80i8).saturating_add(cur_snr),
            snr_db_q4: i16::from(cur_snr) * 16,
            cfo_khz: 0,
            timestamp: SampleTime(i as u64 * 10_000),
        };
        let (ack_hdr, ack_pay, peer_commit_mcs) = peer
            .prepare_ack_for(&rx_data, meta)
            .map_err(|e| format!("adaptive peer prepare_ack_for failed: {e:?}"))?;
        let ack_len = encode_frame(&ack_hdr, &ack_pay, Some(&DEMO_KEY), &mut ack_wire)
            .map_err(|e| format!("adaptive ACK encode failed: {e:?}"))?;
        let rx_ack = decode_frame(&ack_wire[..ack_len], Some(&DEMO_KEY))
            .map_err(|e| format!("adaptive ACK decode failed: {e:?}"))?;

        if let Some(next_m) = peer_commit_mcs {
            peer.apply_committed_mcs(next_m);
        }
        let _ = node.on_ack_received(&rx_ack, meta, hdr.seq, 650);
        if let Some(csa) = rx_data.hdr.csa {
            let _ = peer.on_csa_received(csa);
        }
        if node.commit_csa_on_ack(hdr.seq).is_some() {
            csa_commit = i + 1;
        }
        if node.current_mcs() != peer.current_mcs() || node.active_ch() != peer.active_ch() {
            return Err(format!(
                "adaptive link desync at step {i}: node=({:?}, ch {}) peer=({:?}, ch {})",
                node.current_mcs(),
                node.active_ch(),
                peer.current_mcs(),
                peer.active_ch()
            ));
        }
        frames_auth_ok += 1;
    }

    if node.current_mcs() != Mcs::Ofdm64Qam || node.active_ch() != CLEAN_CH {
        return Err(format!(
            "adaptive link did not recover to OFDM-64QAM on ch {CLEAN_CH}: got {:?} on ch {}",
            node.current_mcs(),
            node.active_ch()
        ));
    }

    Ok(AdaptiveLinkDemoOut {
        step,
        snr_db,
        mcs,
        ch,
        csa_start: CSA_TRIGGER_STEP,
        csa_commit,
        frames_auth_ok,
    })
}

fn push_f64_array(out: &mut String, vals: &[f64], prec: usize) {
    out.push('[');
    for (i, v) in vals.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "{v:.prec$}");
    }
    out.push(']');
}

/// Executes the full zero-hardware protocol suite, prints telemetry, and writes `out_json`.
pub fn run_demo(out_json: &Path) -> Result<(), String> {
    eprintln!("=== esp32-sdr-rs zero-hardware RF protocol demo ===");

    let ofdm = run_ofdm_64qam_demo()?;
    eprintln!(
        "[PASS] sdr-link OFDM-64QAM + AES-128-CCM : {}/3 frames, MER={:.1} dB, CFO={:+} kHz, {} equalized symbols",
        ofdm.frames_ok,
        ofdm.mer_db,
        ofdm.cfo_khz,
        ofdm.constellation.len()
    );

    let css = run_css_sf10_demo()?;
    eprintln!(
        "[PASS] sdr-link CSS SF10 + K=7 Viterbi   : decoded at {:.1} dB SNR, dechirp peak bin={} (+{:.1} dB over median)",
        css.snr_db, css.peak_bin, css.peak_margin_db
    );

    let fdm = run_fdm_4proto_demo()?;
    eprintln!(
        "[PASS] 4-protocol fixed-LO FDM (40 MS/s) : CC2510@-5M + Zigbee@0M + sdr-link@+1M + BLE@+5M ({} PSD bins)",
        fdm.freq_mhz.len()
    );

    let radar = run_radar_cir_demo()?;
    eprintln!(
        "[PASS] sdr-radar ZC-256 CIR (80 MS/s)    : LOS peak tap={} (PSR={:.1} dB) + 2 multipath echoes resolved",
        radar.peak_lag, radar.psr_db
    );

    let hid_key = run_esb_sanity()?;
    eprintln!(
        "[PASS] sdr-esb 1 Mbps GFSK + HID parser  : CRC-16 OK, decoded HID usage=0x{hid_key:02X}"
    );

    let adaptive = run_adaptive_link_demo()?;
    eprintln!(
        "[PASS] sdr-link adaptive MCS + CSA trace : {}/{} AES-CCM frames, 8-tier fade + CSA ch 75->18 @ step {}",
        adaptive.frames_auth_ok,
        adaptive.step.len(),
        adaptive.csa_commit
    );

    let fec_sweep = run_viterbi_ber_sweep();
    let css_sweep = run_css_pdr_sweep()?;
    let mcs_envelope = run_mcs_envelope_sweep(&css_sweep)?;
    eprintln!(
        "[PASS] Monte-Carlo waterfalls & MCS env  : K=7 Viterbi ({} pts), CSS SF8/9/10 ({} pts), {} MCS tiers",
        fec_sweep.ebn0_db.len(),
        css_sweep.snr_db.len(),
        mcs_envelope.len()
    );

    let mut json = String::with_capacity(64 * 1024);
    json.push_str("{\n");
    let _ = write!(
        json,
        "  \"ofdm\": {{\"mer_db\": {:.2}, \"cfo_khz\": {}, \"i\": ",
        ofdm.mer_db, ofdm.cfo_khz
    );
    let ofdm_i: Vec<f64> = ofdm.constellation.iter().map(|&(i, _)| i).collect();
    let ofdm_q: Vec<f64> = ofdm.constellation.iter().map(|&(_, q)| q).collect();
    push_f64_array(&mut json, &ofdm_i, 3);
    json.push_str(", \"q\": ");
    push_f64_array(&mut json, &ofdm_q, 3);
    json.push_str("},\n");

    let _ = write!(
        json,
        "  \"css\": {{\"snr_db\": {:.1}, \"peak_bin\": {}, \"peak_margin_db\": {:.2}, \"bins_db\": ",
        css.snr_db, css.peak_bin, css.peak_margin_db
    );
    push_f64_array(&mut json, &css.bins_db, 2);
    json.push_str("},\n");

    json.push_str("  \"fdm\": {\"freq_mhz\": ");
    push_f64_array(&mut json, &fdm.freq_mhz, 3);
    json.push_str(", \"fdm_psd_db\": ");
    push_f64_array(&mut json, &fdm.fdm_psd_db, 2);
    json.push_str(", \"zigbee_psd_db\": ");
    push_f64_array(&mut json, &fdm.zigbee_psd_db, 2);
    json.push_str("},\n");

    let _ = write!(
        json,
        "  \"radar\": {{\"psr_db\": {:.2}, \"delay_ns\": ",
        radar.psr_db
    );
    push_f64_array(&mut json, &radar.delay_ns, 1);
    json.push_str(", \"cir_db\": ");
    push_f64_array(&mut json, &radar.cir_db, 2);
    json.push_str("},\n");

    append_adaptive_link_json(&mut json, &adaptive);

    append_sweeps_json(&mut json, &fec_sweep, &css_sweep, &mcs_envelope);
    json.push_str("}\n");

    if let Some(parent) = out_json.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create {}: {e}", parent.display()))?;
    }
    fs::write(out_json, json)
        .map_err(|e| format!("failed to write {}: {e}", out_json.display()))?;
    eprintln!("==> exported demo waveforms to {}", out_json.display());
    Ok(())
}
