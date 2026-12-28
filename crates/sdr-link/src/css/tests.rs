use sdr_core::{RxMeta, SIN256_Q15, Sample, StreamingRxModem, TxModem, TxStream};

use crate::frame::{FrameFlags, LinkFrame, LinkHeader, MAX_WIRE_LEN, ROOT_ADDR, encode_frame};

use super::{
    CssModem, CssProfile, CssRxPacing, CssSf, CssState, DEFAULT_CSS_RING_CHIPS, MAX_CSS_SYMS,
    encode_css_symbols,
};

const RX_OSR: usize = 16;

fn run_css_case(
    sf: CssSf,
    lead_chips: usize,
    cfo_hz: i32,
    noise_amp: i32,
    pacing: CssRxPacing,
) -> (LinkFrame, RxMeta) {
    run_css_case_samples(sf, lead_chips * RX_OSR, cfo_hz, noise_amp, pacing)
}

fn run_css_case_samples(
    sf: CssSf,
    lead_samples: usize,
    cfo_hz: i32,
    noise_amp: i32,
    pacing: CssRxPacing,
) -> (LinkFrame, RxMeta) {
    let mut wire = [0u8; MAX_WIRE_LEN];
    let mut syms = [0u8; MAX_CSS_SYMS];
    let mut state = std::boxed::Box::new(CssState::<DEFAULT_CSS_RING_CHIPS>::new());
    let modem: CssModem<DEFAULT_CSS_RING_CHIPS> = CssModem;

    let mut profile = CssProfile::new(sf, 0x1337);
    profile.pacing = pacing;
    let hdr = LinkHeader {
        net_id: 0x1337,
        flags: FrameFlags(0),
        current_mcs: sf.mcs(),
        peer_mcs_hint: sf.mcs(),
        src_addr: 0x0012,
        dst_addr: ROOT_ADDR,
        seq: 303,
        rx_snr_db: -5,
        payload_len: 14,
        csa: None,
        epoch: None,
    };
    let wn = encode_frame(&hdr, b"SubNoiseCSS-OK", None, &mut wire).expect("encode");
    let ns = encode_css_symbols(profile, &wire[..wn], &mut syms);
    assert!(ns > 0);

    let mut tx = modem.begin_tx(profile, &syms[..ns], 48);
    let mut rx_chunk = std::vec![0u32; 4_096];
    let mut dac_chunk = std::vec![0u32; 4_096];
    let mut got = None;
    let mut rng = 0xDEAD_BEEFu32 ^ (lead_samples as u32);
    let mut cfo_ph: u32 = 0;
    let cfo_step = ((i64::from(cfo_hz) << 32) / 16_000_000) as i32 as u32;

    modem.reset(&mut state);

    let mut lead_rem = lead_samples;
    while lead_rem > 0 {
        let take = lead_rem.min(rx_chunk.len());
        for slot in &mut rx_chunk[..take] {
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let nr = ((((rng >> 24) as i32) - 128) * noise_amp) >> 7;
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let ni = ((((rng >> 24) as i32) - 128) * noise_amp) >> 7;
            *slot = Sample::new(nr as i16, ni as i16).to_esp_iq10();
        }
        modem.push_iq10(profile, &rx_chunk[..take], &mut state, |f, m| {
            got = Some((*f, m));
        });
        lead_rem -= take;
    }

    let mut frac_num: usize = 0;
    loop {
        let c = tx.next_chunk(&mut dac_chunk);
        let mut rx_n = 0usize;
        for &dac_w in &dac_chunk[..c.written] {
            let take_this = frac_num == 0 || frac_num == 2;
            frac_num += 1;
            if frac_num == 5 {
                frac_num = 0;
            }
            if !take_this {
                continue;
            }
            let s_dac = Sample::from_esp_dac_iq10(dac_w);
            let bi = i32::from(s_dac.re);
            let bq = i32::from(s_dac.im);
            cfo_ph = cfo_ph.wrapping_add(cfo_step);
            let idx = (cfo_ph >> 24) as usize;
            let cr = i32::from(SIN256_Q15[(idx + 64) & 255]);
            let ci = i32::from(SIN256_Q15[idx]);
            let ri = (bi * cr - bq * ci) >> 15;
            let rq = (bi * ci + bq * cr) >> 15;

            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let nr = ((((rng >> 24) as i32) - 128) * noise_amp) >> 7;
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let ni = ((((rng >> 24) as i32) - 128) * noise_amp) >> 7;
            rx_chunk[rx_n] = Sample::new(
                (ri + nr).clamp(-511, 511) as i16,
                (rq + ni).clamp(-511, 511) as i16,
            )
            .to_esp_iq10();
            rx_n += 1;
        }
        modem.push_iq10(profile, &rx_chunk[..rx_n], &mut state, |f, m| {
            got = Some((*f, m));
        });
        if c.done {
            break;
        }
    }

    rx_chunk.fill(Sample::ZERO.to_esp_iq10());
    modem.push_iq10(profile, &rx_chunk, &mut state, |f, m| {
        got = Some((*f, m));
    });

    got.unwrap_or_else(|| {
        panic!(
            "CSS {sf:?} failed: phase={:?} up_streak={} last_up={} cfo_q8={} read_pos={} wr={}",
            state.rx_phase,
            state.up_streak,
            state.last_up_pk,
            state.cfo_q8,
            state.payload_read_pos,
            state.chip_wr,
        )
    })
}

#[test]
fn css_sf7_and_sf8_roundtrip_with_arbitrary_offset_cfo_and_sub_noise_awgn() {
    for (sf, lead_chips, cfo_hz, noise_amp, pacing) in [
        (CssSf::Sf7, 0usize, 0i32, 0i32, CssRxPacing::FULL_RATE),
        (
            CssSf::Sf7,
            37usize,
            18_000i32,
            85i32,
            CssRxPacing::CONSTRAINED_SINGLE_CORE,
        ),
        (
            CssSf::Sf8,
            173usize,
            -22_000i32,
            110i32,
            CssRxPacing::CONSTRAINED_SINGLE_CORE,
        ),
        (
            CssSf::Sf8,
            91usize,
            14_000i32,
            95i32,
            CssRxPacing::FULL_RATE,
        ),
    ] {
        let (frame, meta) = run_css_case(sf, lead_chips, cfo_hz, noise_amp, pacing);
        assert_eq!(frame.hdr.seq, 303);
        assert_eq!(frame.payload_bytes(), b"SubNoiseCSS-OK");
        assert!(
            (i32::from(meta.cfo_khz) * 1_000 - cfo_hz).abs() <= 12_000,
            "{sf:?} expected cfo~{cfo_hz}Hz got {}kHz",
            meta.cfo_khz
        );
    }
}

#[test]
fn css_sf7_and_sf8_decode_across_all_16_arrival_phases() {
    for sf in [CssSf::Sf7, CssSf::Sf8] {
        let m = sf.chips();
        for phase in 0..16usize {
            let lead = (phase * m) / 16;
            let (frame, _) = run_css_case(sf, lead, -2_000, 30, CssRxPacing::FULL_RATE);
            assert_eq!(frame.hdr.seq, 303, "{sf:?} failed at lead={lead}/{m}");
        }
        // Also sweep all 8 sub-chip arrival offsets (0..16 samples @ 16 MS/s = 0..1 chip),
        // including the worst-case dt = 0.50 chip (`+8` samples) that previously nulled s = M/2.
        for sub_samp in (0..RX_OSR).step_by(2) {
            let (frame, _) = run_css_case_samples(
                sf,
                37 * RX_OSR + sub_samp,
                -2_000,
                30,
                CssRxPacing::FULL_RATE,
            );
            assert_eq!(
                frame.hdr.seq, 303,
                "{sf:?} failed at sub-chip offset={sub_samp}/{RX_OSR}"
            );
        }
    }
}

#[test]
fn css_sf7_decodes_cleanly_across_u32_ring_counter_wrap() {
    for start_half in [u32::MAX - 31, u32::MAX - 30] {
        let mut wire = [0u8; MAX_WIRE_LEN];
        let mut syms = [0u8; MAX_CSS_SYMS];
        let mut state = std::boxed::Box::new(CssState::<DEFAULT_CSS_RING_CHIPS>::new());
        let modem: CssModem<DEFAULT_CSS_RING_CHIPS> = CssModem;
        let profile = CssProfile::new(CssSf::Sf7, 0x1337);
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(0),
            current_mcs: CssSf::Sf7.mcs(),
            peer_mcs_hint: CssSf::Sf7.mcs(),
            src_addr: 0x0012,
            dst_addr: ROOT_ADDR,
            seq: 404,
            rx_snr_db: 0,
            payload_len: 10,
            csa: None,
            epoch: None,
        };
        let wn = encode_frame(&hdr, b"Wrap32-OK!", None, &mut wire).expect("encode");
        let ns = encode_css_symbols(profile, &wire[..wn], &mut syms);
        let mut tx = modem.begin_tx(profile, &syms[..ns], 48);
        let mut rx_chunk = std::vec![0u32; 4_096];
        let mut dac_chunk = std::vec![0u32; 4_096];
        let mut got = None;
        modem.reset(&mut state);
        // Seed half-chip and chip counters just below 32-bit wrap (~36 min @ 2 MS/s).
        state.half_wr = start_half;
        state.chip_wr = start_half >> 1;

        let mut frac_num = 0usize;
        loop {
            let c = tx.next_chunk(&mut dac_chunk);
            let mut rx_n = 0usize;
            for &dac_w in &dac_chunk[..c.written] {
                let take_this = frac_num == 0 || frac_num == 2;
                frac_num += 1;
                if frac_num == 5 {
                    frac_num = 0;
                }
                if !take_this {
                    continue;
                }
                let s = Sample::from_esp_dac_iq10(dac_w);
                rx_chunk[rx_n] = s.to_esp_iq10();
                rx_n += 1;
            }
            modem.push_iq10(profile, &rx_chunk[..rx_n], &mut state, |f, _| {
                got = Some(*f);
            });
            if c.done {
                break;
            }
        }
        rx_chunk.fill(Sample::ZERO.to_esp_iq10());
        modem.push_iq10(profile, &rx_chunk, &mut state, |f, _| {
            got = Some(*f);
        });
        let frame = got.expect("CSS SF7 frame must decode cleanly across u32 wraparound");
        assert_eq!(frame.hdr.seq, 404);
        assert_eq!(frame.payload_bytes(), b"Wrap32-OK!");
    }
}

#[test]
fn css_sf7_full_mtu_fits_max_css_syms() {
    let profile = CssProfile::new(CssSf::Sf7, 0x1337);
    let wire = [0xA5u8; super::MAX_CSS_WIRE_LEN];
    let mut syms = [0u8; MAX_CSS_SYMS];
    let n = encode_css_symbols(profile, &wire, &mut syms);
    assert_eq!(n, ((super::MAX_CSS_WIRE_LEN + 2) * 8).div_ceil(7));
    assert!(n <= MAX_CSS_SYMS);
}
