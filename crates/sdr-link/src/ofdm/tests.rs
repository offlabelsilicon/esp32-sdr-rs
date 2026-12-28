use std::boxed::Box;
use std::vec;
use std::vec::Vec;

use sdr_core::{
    BurstAdapter, BurstAdapterState, BurstRxModem, RxMeta, Sample, StreamingRxModem, TxModem,
    TxStream,
};

use crate::frame::{
    FrameFlags, LinkFrame, LinkHeader, LinkKey, MAX_WIRE_LEN, Mcs, ROOT_ADDR, encode_frame,
};
use crate::msk::{MskModem, MskProfile, build_msk_air_bytes};

use super::math::atan2_u32;
use super::{OfdmModem, OfdmProfile, OfdmScratch, is_ofdm_burst_iq10};

/// Resamples a `40 MS/s` TX DAC waveform to `16 MS/s` RX `iq10` (5:2 decimation),
/// injecting deterministic carrier frequency offset `cfo_khz`, fractional timing shift,
/// and approximate Gaussian noise `noise_sigma`.
fn channel_40m_to_16m_iq10(tx_40m: &[u32], cfo_khz: i32, noise_sigma: i32, seed: u32) -> Vec<u32> {
    let mut rx = vec![Sample::ZERO.to_esp_iq10(); 8_192];
    let mut rng = seed;
    let cfo_step = (((i64::from(cfo_khz)) << 32) / 16_000) as u32;
    let mut phase = 0x1357_9BDFu32;

    let n_out = ((tx_40m.len() * 2) / 5).min(8_192 - 384);
    for (i, slot) in rx.iter_mut().enumerate() {
        let (mut re, mut im) = if i >= 192 && i < 192 + n_out {
            let k = i - 192;
            let idx_2x = k * 5;
            let i0 = idx_2x >> 1;
            let s0 = Sample::from_esp_dac_iq10(tx_40m[i0.min(tx_40m.len() - 1)]);
            if (idx_2x & 1) == 0 {
                (i32::from(s0.re), i32::from(s0.im))
            } else {
                let s1 = Sample::from_esp_dac_iq10(tx_40m[(i0 + 1).min(tx_40m.len() - 1)]);
                (
                    (i32::from(s0.re) + i32::from(s1.re)) >> 1,
                    (i32::from(s0.im) + i32::from(s1.im)) >> 1,
                )
            }
        } else {
            (0, 0)
        };

        let (sn, c) = sdr_core::sincos_interp_q15(phase);
        phase = phase.wrapping_add(cfo_step);
        let rot_re = (re * c - im * sn + 16_384) >> 15;
        let rot_im = (re * sn + im * c + 16_384) >> 15;
        re = rot_re;
        im = rot_im;

        if noise_sigma > 0 {
            let mut nr = 0i32;
            let mut ni = 0i32;
            for _ in 0..4 {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                nr += ((rng >> 26) as i32) - 32;
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                ni += ((rng >> 26) as i32) - 32;
            }
            re += (nr * noise_sigma) >> 5;
            im += (ni * noise_sigma) >> 5;
        }
        re = (re + 18).clamp(-511, 511);
        im = (im - 14).clamp(-511, 511);
        *slot = Sample::new(re as i16, im as i16).to_esp_iq10();
    }
    rx
}

#[test]
fn cordic_atan2_and_sincos_are_accurate() {
    for deg in (-175i32..=175).step_by(13) {
        let phase = ((i64::from(deg) << 32) / 360) as u32;
        let (s, c) = sdr_core::sincos_interp_q15(phase);
        let got = atan2_u32(i64::from(s), i64::from(c));
        let err = got.wrapping_sub(phase as i32).abs();
        assert!(
            err < 600_000,
            "deg={deg} expected={} got={got} err={err}",
            phase as i32
        );
    }
}

#[test]
fn ofdm_all_three_tiers_roundtrip_with_cfo_noise_and_high_mer() {
    let key = LinkKey::new([0x42u8; 16]);
    let payload = b"OFDM-MCS567-PURE-INT-BFP-VITERBI-PAYLOAD-0123456789ABCDEF!!";

    for (mcs, cfo_khz, noise_sigma, min_mer_db) in [
        (Mcs::OfdmQpsk, 35, 3, 15),
        (Mcs::Ofdm16Qam, -28, 2, 18),
        (Mcs::Ofdm64Qam, 22, 0, 26),
        (Mcs::Ofdm64Qam, -31, 1, 23),
    ] {
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(if cfg!(feature = "crypto-ccm") {
                FrameFlags::ENC
            } else {
                0
            }),
            current_mcs: mcs,
            peer_mcs_hint: mcs,
            src_addr: 0x0012,
            dst_addr: ROOT_ADDR,
            seq: 777 + u16::from(mcs.as_u8()),
            rx_snr_db: 24,
            payload_len: payload.len() as u16,
            csa: None,
            epoch: if cfg!(feature = "crypto-ccm") {
                Some(3)
            } else {
                None
            },
        };
        let key_opt = if cfg!(feature = "crypto-ccm") {
            Some(key)
        } else {
            None
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let wlen = encode_frame(&hdr, payload, key_opt.as_ref(), &mut wire).expect("enc");

        let mut tx_prof = OfdmProfile::new(mcs, 0x1337);
        tx_prof.key = key_opt;
        let modem: OfdmModem = OfdmModem;
        let mut stream = modem.begin_tx(tx_prof, &wire[..wlen], 192);
        let mut dac = vec![0u32; 16_384];
        let chunk = stream.next_chunk(&mut dac);
        assert!(chunk.done, "short OFDM frame should finish in 1 bank");
        assert!(chunk.written > 2_800);

        let rx_iq = channel_40m_to_16m_iq10(
            &dac[..chunk.written],
            cfo_khz,
            noise_sigma,
            0xBEEF_0000 + u32::from(mcs.as_u8()),
        );

        assert!(
            is_ofdm_burst_iq10(&rx_iq[128..1_600]),
            "classifier rejected {}",
            mcs.name()
        );

        // Use a different rx_prof.mcs to prove the SIG symbol self-selects MCS 5/6/7.
        let mut rx_prof = OfdmProfile::new(Mcs::OfdmQpsk, 0x1337);
        rx_prof.key = key_opt;
        let adapter: BurstAdapter<OfdmModem, 8_192> = BurstAdapter::new(modem);
        let mut state = Box::new(BurstAdapterState::new(OfdmScratch::new()));
        let mut decoded: Option<(LinkFrame, RxMeta)> = None;
        for blk in rx_iq.chunks(256) {
            adapter.push_iq10(rx_prof, blk, &mut state, |f, meta| {
                decoded = Some((*f, meta));
            });
        }

        let (got_frame, meta) = decoded
            .unwrap_or_else(|| panic!("failed to decode {} at cfo={cfo_khz}kHz", mcs.name()));
        assert_eq!(got_frame.hdr.current_mcs, mcs);
        assert_eq!(got_frame.hdr.seq, hdr.seq);
        assert_eq!(got_frame.payload_bytes(), payload);
        let mer_db = meta.snr_db_q4 >> 4;
        assert!(
            mer_db >= min_mer_db,
            "{} MER too low: got {mer_db} dB (expected >= {min_mer_db} dB)",
            mcs.name()
        );
        assert!(
            (i32::from(meta.cfo_khz) - cfo_khz).abs() <= 2,
            "{} CFO error: expected {cfo_khz} kHz got {} kHz",
            mcs.name(),
            meta.cfo_khz
        );
    }
}

#[test]
fn classifier_rejects_all_msk_bursts() {
    for mcs in [Mcs::Msk1mFec, Mcs::Msk2m, Mcs::Msk4m] {
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(0),
            current_mcs: mcs,
            peer_mcs_hint: mcs,
            src_addr: 0x0012,
            dst_addr: ROOT_ADDR,
            seq: 1,
            rx_snr_db: 20,
            payload_len: 32,
            csa: None,
            epoch: None,
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let wlen = encode_frame(&hdr, &[0xA5; 32], None, &mut wire).expect("enc");
        let prof = MskProfile::new(mcs, 0x1337);
        let mut air = [0u8; crate::msk::MAX_MSK_AIR_BYTES];
        let n_air = build_msk_air_bytes(prof, &wire[..wlen], &mut air);
        let msk: MskModem = MskModem;
        let mut stream = msk.begin_tx(prof, &air[..n_air], 192);
        let mut dac = vec![0u32; 16_384];
        let ch = stream.next_chunk(&mut dac);
        let rx_iq = channel_40m_to_16m_iq10(&dac[..ch.written], 10, 2, 0x1234_5678);
        assert!(
            !is_ofdm_burst_iq10(&rx_iq[128..1_600]),
            "OFDM classifier falsely triggered on {} burst",
            mcs.name()
        );
    }
}

#[test]
fn ofdm_chase_combining_harq_recovers_sub_threshold_retransmissions() {
    let payload = b"CHASE-HARQ-64QAM-SOFT-LLR-COMBINING-PROOF-32B";
    let hdr = LinkHeader {
        net_id: 0x1337,
        flags: FrameFlags(0),
        current_mcs: Mcs::Ofdm64Qam,
        peer_mcs_hint: Mcs::Ofdm64Qam,
        src_addr: 0x0012,
        dst_addr: ROOT_ADDR,
        seq: 99,
        rx_snr_db: 12,
        payload_len: payload.len() as u16,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, payload, None, &mut wire).expect("enc");
    let prof = OfdmProfile::new(Mcs::Ofdm64Qam, 0x1337);
    let modem: OfdmModem = OfdmModem;
    let mut stream = modem.begin_tx(prof, &wire[..wlen], 192);
    let mut dac = vec![0u32; 16_384];
    let ch = stream.next_chunk(&mut dac);

    let mut scratch = Box::new(OfdmScratch::new());
    let mut recovered = false;
    for noise_sigma in [6i32, 8, 10, 12, 14, 16] {
        scratch.reset_harq();
        let mut single_ok = 0u32;
        for trial in 0..8u32 {
            let rx_iq = channel_40m_to_16m_iq10(
                &dac[..ch.written],
                6,
                noise_sigma,
                0x55AA_0001 + trial * 997,
            );
            let mut solo = Box::new(OfdmScratch::new());
            let mut got_solo = false;
            let _ = modem.demod_burst_iq10(prof, &rx_iq, &mut solo, |_, _| got_solo = true);
            if got_solo {
                single_ok += 1;
                continue;
            }
            let mut got_harq = false;
            let _ = modem.demod_burst_iq10(prof, &rx_iq, &mut scratch, |f, _| {
                if f.payload_bytes() == payload {
                    got_harq = true;
                }
            });
            if got_harq && scratch.harq_combines() > 0 {
                recovered = true;
                break;
            }
        }
        if recovered {
            assert!(single_ok < 8);
            break;
        }
    }
    assert!(
        recovered,
        "Chase-Combining HARQ failed to recover any sub-threshold 64-QAM retransmission"
    );
}

#[test]
fn ofdm_bpsk_r12_self_describes_via_sig_code_3() {
    let payload = b"OFDM-BPSK-R12-2.4MBPS-LOW-SNR-BRIDGE-FRAME-48B!!";
    let hdr = LinkHeader {
        net_id: 0x1337,
        flags: FrameFlags(0),
        current_mcs: Mcs::OfdmQpsk,
        peer_mcs_hint: Mcs::OfdmQpsk,
        src_addr: 0x0012,
        dst_addr: ROOT_ADDR,
        seq: 77,
        rx_snr_db: 4,
        payload_len: payload.len() as u16,
        csa: None,
        epoch: None,
    };
    let mut wire = [0u8; MAX_WIRE_LEN];
    let wlen = encode_frame(&hdr, payload, None, &mut wire).expect("enc");
    let tx_prof = OfdmProfile::with_mod(super::OfdmMod::BpskR1_2, 0x1337);
    let rx_prof = OfdmProfile::new(Mcs::Ofdm64Qam, 0x1337);
    let modem: OfdmModem = OfdmModem;

    let mut stream = modem.begin_tx(tx_prof, &wire[..wlen], 192);
    let mut dac = vec![0u32; 24_576];
    let ch = stream.next_chunk(&mut dac);
    assert!(ch.done);

    let rx_iq = channel_40m_to_16m_iq10(&dac[..ch.written], 18, 6, 0xB954_0001);
    let mut scratch = Box::new(OfdmScratch::new());
    let mut got = false;
    let n = modem.demod_burst_iq10(rx_prof, &rx_iq, &mut scratch, |f, _| {
        assert_eq!(f.payload_bytes(), payload);
        assert_eq!(f.hdr.seq, 77);
        got = true;
    });
    assert_eq!(n, 1);
    assert!(got);
}
