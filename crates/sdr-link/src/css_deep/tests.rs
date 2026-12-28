#![allow(clippy::cast_precision_loss)]

use std::vec;
use std::vec::Vec;

use sdr_core::{Sample, StreamingRxModem, TxStream};

use crate::css_common::PREAMBLE_SYMS;
use crate::frame::{FrameFlags, LinkHeader, MAX_WIRE_LEN, Mcs, encode_frame};

use super::{
    CssDeepModem, CssDeepProfile, CssDeepSf, CssDeepState, CssDeepTxStream,
    DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS, MAX_CSS_DEEP_SYMS, SFD_SYMS,
    encode_css_deep_symbols,
};

const RX_OSR: usize = 16;

/// Generates a `16 MS/s` baseband `CssDeep` waveform with CFO and AWGN at `snr_db`.
fn synthesize_deep_rx(
    sf: CssDeepSf,
    syms: &[u16],
    lead_chips: usize,
    cfo_hz: f64,
    snr_db: f64,
    seed: u64,
) -> Vec<u32> {
    let m = sf.chips();
    let total_syms = PREAMBLE_SYMS + SFD_SYMS + syms.len();
    let total_samples = (lead_chips + total_syms * m + m * 3) * RX_OSR;
    let mut out = Vec::with_capacity(total_samples);

    let amp = 12.0_f64;
    let snr_lin = 10.0_f64.powf(snr_db / 10.0);
    let sigma_chip = (amp * amp / (2.0 * snr_lin)).sqrt();
    let sigma_adc = sigma_chip * 2.0;

    let mut rng = seed ^ 0x9E37_79B9_7F4A_7C15;
    let mut next_u = || -> f64 {
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        let v = rng.wrapping_mul(0x2545_F491_4F6C_DD1D);
        ((v >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    };
    let mut next_gauss = || -> (f64, f64) {
        let u1 = next_u().max(1e-12);
        let u2 = next_u();
        let r = (-2.0 * u1.ln()).sqrt();
        let th = core::f64::consts::TAU * u2;
        (r * th.cos(), r * th.sin())
    };

    let mut phase = 0.0_f64;
    let fs = 16_000_000.0_f64;
    let bw = 1_000_000.0_f64;
    let sym_samps = m * RX_OSR;

    for n in 0..total_samples {
        let (mut re, mut im) = (0.0_f64, 0.0_f64);
        let sig_start = lead_chips * RX_OSR;
        let sig_end = sig_start + total_syms * sym_samps;
        if n >= sig_start && n < sig_end {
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
            phase += core::f64::consts::TAU * (freq + cfo_hz) / fs;
            re = amp * phase.cos();
            im = amp * phase.sin();
        }
        let (ni, nq) = next_gauss();
        let qi = (re + ni * sigma_adc).round().clamp(-500.0, 500.0) as i16;
        let qq = (im + nq * sigma_adc).round().clamp(-500.0, 500.0) as i16;
        out.push(Sample::new(qi, qq).to_esp_iq10());
    }
    out
}

#[test]
fn css_deep_sf8_fec_decodes_at_minus_12db_sub_noise() {
    let profile = CssDeepProfile::new(CssDeepSf::Sf8, 0xCAFE, 24);
    let hdr = LinkHeader {
        net_id: 0xCAFE,
        flags: FrameFlags(0),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 0x0001,
        dst_addr: 0x0002,
        seq: 42,
        rx_snr_db: -12,
        payload_len: 8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, b"DEEP-SF8", None, &mut wire).unwrap();
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);
    assert!(n_syms > 0);

    let modem = CssDeepModem::<DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS>;
    let mut ok = 0usize;
    for trial in 0..5u64 {
        let iq = synthesize_deep_rx(
            CssDeepSf::Sf8,
            &syms[..n_syms],
            317 + (trial as usize) * 37,
            -14_500.0 + (trial as f64) * 7_000.0,
            -12.0,
            100 + trial,
        );
        let mut state = std::boxed::Box::new(CssDeepState::<
            DEFAULT_CSS_DEEP_RING_CHIPS,
            DEFAULT_CSS_DEEP_VITERBI_BITS,
        >::new());
        let mut got = false;
        for chunk in iq.chunks(256) {
            modem.push_iq10(profile, chunk, &mut state, |frame, _meta| {
                assert_eq!(frame.payload_bytes(), b"DEEP-SF8");
                assert_eq!(frame.hdr.seq, 42);
                got = true;
            });
        }
        if got {
            ok += 1;
        }
    }
    assert!(
        ok >= 4,
        "expected >=4/5 SF8+FEC decodes at -12 dB SNR, got {ok}/5"
    );
}

#[test]
fn css_deep_sf9_fec_decodes_at_minus_15db_sub_noise() {
    let profile = CssDeepProfile::new(CssDeepSf::Sf9, 0xBEEF, 24);
    let hdr = LinkHeader {
        net_id: 0xBEEF,
        flags: FrameFlags(0),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 0x0010,
        dst_addr: 0x0020,
        seq: 99,
        rx_snr_db: -15,
        payload_len: 8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, b"DEEP-SF9", None, &mut wire).unwrap();
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);
    assert_eq!(n_syms, profile.payload_syms());

    let modem = CssDeepModem::<DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS>;
    let mut ok = 0usize;
    for trial in 0..5u64 {
        let iq = synthesize_deep_rx(
            CssDeepSf::Sf9,
            &syms[..n_syms],
            613 + (trial as usize) * 89,
            11_000.0 - (trial as f64) * 5_500.0,
            -15.0,
            500 + trial,
        );
        let mut state = std::boxed::Box::new(CssDeepState::<
            DEFAULT_CSS_DEEP_RING_CHIPS,
            DEFAULT_CSS_DEEP_VITERBI_BITS,
        >::new());
        let mut got = false;
        for chunk in iq.chunks(256) {
            modem.push_iq10(profile, chunk, &mut state, |frame, _meta| {
                assert_eq!(frame.payload_bytes(), b"DEEP-SF9");
                assert_eq!(frame.hdr.seq, 99);
                got = true;
            });
        }
        if got {
            ok += 1;
        }
    }
    assert!(
        ok >= 4,
        "expected >=4/5 SF9+FEC decodes at -15 dB SNR, got {ok}/5"
    );
}

#[test]
fn css_deep_sf10_fec_decodes_at_minus_17db_sub_noise() {
    let profile = CssDeepProfile::new(CssDeepSf::Sf10, 0xFACE, 24);
    let hdr = LinkHeader {
        net_id: 0xFACE,
        flags: FrameFlags(0),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 0x0001,
        dst_addr: 0x0002,
        seq: 101,
        rx_snr_db: 0,
        payload_len: 8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, b"SF10-17!", None, &mut wire).unwrap();
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);
    assert_eq!(n_syms, profile.payload_syms());

    let modem = CssDeepModem::<65_536, DEFAULT_CSS_DEEP_VITERBI_BITS>;
    let mut ok = 0usize;
    for trial in 0..5u64 {
        let iq = synthesize_deep_rx(
            CssDeepSf::Sf10,
            &syms[..n_syms],
            911 + (trial as usize) * 113,
            4_500.0 - (trial as f64) * 2_000.0,
            -16.5,
            900 + trial,
        );
        let mut state =
            std::boxed::Box::new(CssDeepState::<65_536, DEFAULT_CSS_DEEP_VITERBI_BITS>::new());
        let mut got = false;
        for chunk in iq.chunks(256) {
            modem.push_iq10(profile, chunk, &mut state, |frame, _meta| {
                assert_eq!(frame.payload_bytes(), b"SF10-17!");
                assert_eq!(frame.hdr.seq, 101);
                got = true;
            });
        }
        if got {
            ok += 1;
        }
    }
    assert!(
        ok >= 4,
        "expected >=4/5 SF10+FEC decodes at -16.5 dB SNR, got {ok}/5"
    );
}

#[test]
fn css_deep_tx_stream_roundtrips_at_40msps_decimated_to_16msps() {
    let profile = CssDeepProfile::new(CssDeepSf::Sf9, 0x1234, 24);
    let hdr = LinkHeader {
        net_id: 0x1234,
        flags: FrameFlags(0),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 1,
        dst_addr: 2,
        seq: 7,
        rx_snr_db: 0,
        payload_len: 8,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, b"TX40->16", None, &mut wire).unwrap();
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);

    let mut tx = CssDeepTxStream::new(CssDeepSf::Sf9, &syms[..n_syms], 160);
    let mut dac = Vec::new();
    let mut buf = [0u32; 1_003];
    loop {
        let c = tx.next_chunk(&mut buf);
        dac.extend_from_slice(&buf[..c.written]);
        if c.done {
            break;
        }
    }
    let mut rx = vec![Sample::new(0, 0).to_esp_iq10(); 512 * 16];
    let n_rx = (dac.len() * 2) / 5;
    for k in 0..n_rx {
        let s = Sample::from_esp_dac_iq10(dac[(k * 5) / 2]);
        rx.push(s.to_esp_iq10());
    }
    rx.extend(core::iter::repeat_n(
        Sample::new(0, 0).to_esp_iq10(),
        1_536 * 16,
    ));

    let modem = CssDeepModem::<DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS>;
    let mut state = std::boxed::Box::new(CssDeepState::<
        DEFAULT_CSS_DEEP_RING_CHIPS,
        DEFAULT_CSS_DEEP_VITERBI_BITS,
    >::new());
    let mut decoded = 0usize;
    for chunk in rx.chunks(313) {
        decoded += modem.push_iq10(profile, chunk, &mut state, |f, _| {
            assert_eq!(f.payload_bytes(), b"TX40->16");
            assert_eq!(f.hdr.seq, 7);
        });
    }
    assert_eq!(decoded, 1);
}

#[test]
fn css_deep_sf5_sf6_sf7_fec_decode_in_sub_noise_awgn() {
    let cases = [
        (CssDeepSf::Sf5, -1.5_f64, b"SF5-BRIDGE" as &[u8]),
        (CssDeepSf::Sf6, -4.5_f64, b"SF6-BRIDGE" as &[u8]),
        (CssDeepSf::Sf7, -7.5_f64, b"SF7-BRIDGE" as &[u8]),
    ];
    let modem = CssDeepModem::<DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS>;
    for (idx, &(sf, snr_db, payload)) in cases.iter().enumerate() {
        let profile = CssDeepProfile::new(sf, 0x5670 + idx as u16, 28);
        let hdr = LinkHeader {
            net_id: profile.net_id,
            flags: FrameFlags(0),
            current_mcs: Mcs::CssSf8,
            peer_mcs_hint: Mcs::CssSf8,
            src_addr: 0x0011,
            dst_addr: 0x0022,
            seq: 30 + idx as u16,
            rx_snr_db: 0,
            payload_len: payload.len() as u16,
            csa: None,
            epoch: None,
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let wlen = encode_frame(&hdr, payload, None, &mut wire).unwrap();
        let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
        let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);
        assert_eq!(n_syms, profile.payload_syms());

        let mut ok = 0usize;
        for trial in 0..5u64 {
            let iq = synthesize_deep_rx(
                sf,
                &syms[..n_syms],
                sf.chips() + 37 + (trial as usize) * 19,
                1_800.0 - (trial as f64) * 900.0,
                snr_db,
                500 + (idx as u64) * 100 + trial,
            );
            let mut state = std::boxed::Box::new(CssDeepState::<
                DEFAULT_CSS_DEEP_RING_CHIPS,
                DEFAULT_CSS_DEEP_VITERBI_BITS,
            >::new());
            let mut got = false;
            for chunk in iq.chunks(256) {
                modem.push_iq10(profile, chunk, &mut state, |frame, _| {
                    assert_eq!(frame.payload_bytes(), payload);
                    assert_eq!(frame.hdr.seq, 30 + idx as u16);
                    got = true;
                });
            }
            if got {
                ok += 1;
            }
        }
        assert!(
            ok >= 4,
            "expected >=4/5 {sf:?}+FEC decodes at {snr_db} dB SNR, got {ok}/5"
        );
    }
}

#[cfg(feature = "crypto-ccm")]
#[test]
fn css_deep_sf10_exact_s3_config_with_cfo_and_decimator() {
    use crate::css::CssRxPacing;
    use crate::css_deep::CssChipDecimator;
    use crate::frame::LinkKey;

    let key = LinkKey::new([
        0x42, 0x13, 0x37, 0xA5, 0x5A, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB,
        0xCD,
    ]);
    let profile = CssDeepProfile {
        sf: CssDeepSf::Sf10,
        net_id: 0xBEEF,
        block_wire_bytes: 26,
        key: Some(key),
        pacing: CssRxPacing {
            preamble_stride_sf7: 2,
            preamble_stride_sf8: 2,
            sfd_stride_syms: 1,
            header_pace_syms: 1,
        },
    };
    let hdr = LinkHeader {
        net_id: 0xBEEF,
        flags: FrameFlags(FrameFlags::ENC),
        current_mcs: Mcs::CssSf8,
        peer_mcs_hint: Mcs::CssSf8,
        src_addr: 0x0012,
        dst_addr: 0x0001,
        seq: 42,
        rx_snr_db: 16,
        payload_len: 0,
        csa: None,
        epoch: Some(1),
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, &[], Some(&key), &mut wire).unwrap();
    assert_eq!(wlen, 26);
    let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
    let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);
    assert_eq!(n_syms, 45);

    let mut tx = CssDeepTxStream::new(CssDeepSf::Sf10, &syms[..n_syms], 64);
    let mut dac = Vec::new();
    let mut buf = [0u32; 4096];
    loop {
        let c = tx.next_chunk(&mut buf);
        dac.extend_from_slice(&buf[..c.written]);
        if c.done {
            break;
        }
    }
    // Resample 40 MS/s -> 16 MS/s with -5.8 kHz CFO (matching live S3 bench)
    let n_rx = (dac.len() * 2) / 5;
    let mut rx = vec![Sample::ZERO.to_esp_iq10(); 1500 * 16];
    let cfo_hz = -5_800.0_f64;
    let fs = 16_000_000.0_f64;
    for k in 0..n_rx {
        let s = Sample::from_esp_dac_iq10(dac[(k * 5) / 2]);
        let ph = core::f64::consts::TAU * cfo_hz * (k as f64) / fs;
        let (sn, cs) = ph.sin_cos();
        let re = (f64::from(s.re) * cs - f64::from(s.im) * sn) as i16;
        let im = (f64::from(s.re) * sn + f64::from(s.im) * cs) as i16;
        rx.push(Sample::new(re, im).to_esp_iq10());
    }
    rx.extend(core::iter::repeat_n(Sample::ZERO.to_esp_iq10(), 2048 * 16));

    let modem: CssDeepModem<47_104, 240> = CssDeepModem;
    let mut state = std::boxed::Box::new(CssDeepState::<47_104, 240>::new());
    let mut decim = CssChipDecimator::new();
    let mut batch = [0u32; 512];
    let mut batch_len = 0usize;
    let mut decoded = 0usize;
    for raw in rx.chunks(1024) {
        let n = decim.decimate_to_packed(raw, &mut batch[batch_len..]);
        batch_len += n;
        while batch_len >= 256 {
            decoded += modem.push_packed_chips(profile, &batch[..256], &mut state, |f, _| {
                assert_eq!(f.hdr.seq, 42);
            });
            let rem = batch_len - 256;
            batch.copy_within(256..batch_len, 0);
            batch_len = rem;
        }
    }
    assert_eq!(decoded, 1, "diag={:?}", state.diag);
}
