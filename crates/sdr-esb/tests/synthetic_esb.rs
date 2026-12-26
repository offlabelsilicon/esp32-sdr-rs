//! Synthetic integration tests for the Nordic Enhanced `ShockBurst` (ESB) modem
//! and MX3 Air Mouse HID report decoder.
//!
//! Uses a clearly synthetic 5-byte address (`A5:5A:12:34:56`) and deterministic
//! fixed-point channel impairments (DC offset, CFO, AWGN, inverted polarity,
//! 1-bit address errors, idle noise, and full 32-byte payloads) instead of
//! real over-the-air captures.

use sdr_core::{SIN256_Q15, Sample, ScalarDsp};
use sdr_esb::mx3::Mx3Report;
use sdr_esb::{
    EsbScratch, MAX_FRAME_BITS, MAX_PAYLOAD, build_frame_bits, demod_16msps, demod_iq10_16msps,
    demod_iq10_window_with, modulate_40msps, modulate_bits_40msps_dac_iq10_with,
};

/// Clearly synthetic 5-byte ESB address used across all tests.
const SYNTH_ADDR: [u8; 5] = [0xA5, 0x5A, 0x12, 0x34, 0x56];

/// Channel impairments applied to a resampled `16 MS/s` baseband burst.
#[derive(Clone, Copy)]
struct ChannelImpairments {
    cfo_khz: i32,
    dc_re: i32,
    dc_im: i32,
    noise_amp: i32,
    invert_q: bool,
    seed: u32,
}

/// Resamples a `40 MS/s` sample buffer to `16 MS/s` (`2.5x` decimation), pads it
/// with quiet noise floor on both sides, and applies CFO, DC offset, AWGN, and
/// optional Q-inversion (frequency polarity flip).
fn channelize_40_to_16msps(
    tx_40m: &[Sample],
    lead_pad: usize,
    tail_pad: usize,
    imp: ChannelImpairments,
) -> Vec<Sample> {
    let n_burst = (tx_40m.len() * 2) / 5;
    let total = lead_pad + n_burst + tail_pad;
    let mut rx = Vec::with_capacity(total);

    let cfo_step = (((i64::from(imp.cfo_khz)) << 32) / 16_000) as u32;
    let mut ph = 0x2468_ACE1u32;
    let mut rng = imp.seed;

    for i in 0..total {
        let (mut re, mut im) = if i >= lead_pad && i < lead_pad + n_burst {
            let k = i - lead_pad;
            let s = tx_40m[((k * 5) / 2).min(tx_40m.len() - 1)];
            (i32::from(s.re), i32::from(s.im))
        } else {
            (0, 0)
        };

        if imp.invert_q {
            im = -im;
        }

        // Apply carrier frequency offset via complex rotation.
        let idx = (ph >> 24) as usize;
        let c = i32::from(SIN256_Q15[(idx + 64) & 255]);
        let s = i32::from(SIN256_Q15[idx]);
        ph = ph.wrapping_add(cfo_step);
        let rr = (re * c - im * s + 16_384) >> 15;
        let ri = (re * s + im * c + 16_384) >> 15;
        re = rr;
        im = ri;

        // Add bounded pseudo-Gaussian noise (sum of 2 uniform draws) + DC offset.
        if imp.noise_amp > 0 {
            let mut next_u = || -> i32 {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                ((rng >> 24) as i32) - 128
            };
            let n_re = (next_u() + next_u()) * imp.noise_amp / 256;
            let n_im = (next_u() + next_u()) * imp.noise_amp / 256;
            re += n_re;
            im += n_im;
        }

        re = (re + imp.dc_re).clamp(-511, 511);
        im = (im + imp.dc_im).clamp(-511, 511);
        rx.push(Sample::new(re as i16, im as i16));
    }

    rx
}

#[test]
fn synthetic_mx3_keystrokes_both_modulators_and_demods() {
    // 8-byte MX3 HID reports for SPACE (0x2C), A (0x04), and ENTER (0x28).
    let cases: &[([u8; 8], u8, u8, i32, &str)] = &[
        (
            [0x11, 0x00, 0x00, 0x00, 0x2C, 0x00, 0x00, 0x00],
            0x2C,
            1,
            35,
            "SPACE",
        ),
        (
            [0x22, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00],
            0x04,
            2,
            -40,
            "A",
        ),
        (
            [0x33, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00],
            0x28,
            3,
            25,
            "ENTER",
        ),
    ];

    let mut scratch = EsbScratch::new();
    let mut bits = [0u8; MAX_FRAME_BITS];
    let mut tx_samples = vec![Sample::ZERO; MAX_FRAME_BITS * 40];
    let mut tx_dac = vec![0u32; MAX_FRAME_BITS * 40];

    for &(payload, expected_key, pid, cfo_khz, name) in cases {
        let n_bits = build_frame_bits(SYNTH_ADDR, pid, true, &payload, &mut bits);
        assert!(n_bits > 80, "{name}: build_frame_bits failed");

        // Path 1: ±325 kHz NCO modulator (`modulate_40msps`).
        let n_tx_nco = modulate_40msps(&bits[..n_bits], 220, &mut tx_samples);
        assert_eq!(n_tx_nco, n_bits * 40);

        // Path 2: ±250 kHz quarter-turn MSK table modulator (`modulate_bits_40msps_dac_iq10_with`).
        let n_tx_msk =
            modulate_bits_40msps_dac_iq10_with(ScalarDsp, &bits[..n_bits], 220, &mut tx_dac);
        assert!(n_tx_msk >= n_bits * 40);
        let tx_msk_samples: Vec<Sample> = tx_dac[..n_tx_msk]
            .iter()
            .map(|&w| Sample::from_esp_dac_iq10(w))
            .collect();

        for (mod_name, tx_slice) in [
            ("nco_325khz", &tx_samples[..n_tx_nco]),
            ("msk_250khz", &tx_msk_samples[..]),
        ] {
            let iq = channelize_40_to_16msps(
                tx_slice,
                1_024,
                1_024,
                ChannelImpairments {
                    cfo_khz,
                    dc_re: 18,
                    dc_im: -14,
                    noise_amp: 18,
                    invert_q: false,
                    seed: 0xDEAD_0000 ^ u32::from(expected_key),
                },
            );

            // Verify `demod_16msps` + `Mx3Report::parse`.
            let mut decoded = Vec::new();
            let c1 = demod_16msps(&iq, SYNTH_ADDR, 0, &mut scratch, |pkt| {
                decoded.push(*pkt);
            });
            assert_eq!(c1, 1, "{name} ({mod_name}): demod_16msps failed");
            let pkt = decoded[0];
            assert_eq!(pkt.len, 8);
            assert_eq!(pkt.pid, pid);
            assert!(pkt.no_ack);
            assert_eq!(pkt.payload_bytes(), &payload);
            let rep = Mx3Report::parse(pkt.payload_bytes()).expect("8-byte MX3 report");
            assert_eq!(rep.kbd_key, expected_key, "{name} ({mod_name}): keycode");
            assert!(!rep.is_idle());

            // Verify zero-copy `demod_iq10_16msps` decodes identically.
            let packed: Vec<u32> = iq.iter().map(|s| s.to_esp_iq10()).collect();
            let mut decoded_iq10 = Vec::new();
            let c2 = demod_iq10_16msps(&packed, SYNTH_ADDR, 0, &mut scratch, |pkt| {
                decoded_iq10.push(*pkt);
            });
            assert_eq!(c2, 1, "{name} ({mod_name}): demod_iq10_16msps failed");
            assert_eq!(decoded_iq10[0].crc, pkt.crc);
            assert_eq!(decoded_iq10[0].payload_bytes(), &payload);
        }
    }
}

#[test]
fn one_bit_address_error_tolerated_only_when_enabled() {
    // Transmit using an address at Hamming distance 1 from `SYNTH_ADDR` so the frame's
    // CRC-16-CCITT stays valid over the transmitted address + PCF + payload bits while
    // exercising the `max_addr_err == 1` vs `0` matcher branch.
    let mut tx_addr = SYNTH_ADDR;
    tx_addr[2] ^= 0x08; // single flipped bit

    let payload = [0x44, 0x00, 0x00, 0x00, 0x2C, 0x00, 0x00, 0x00];
    let mut bits = [0u8; MAX_FRAME_BITS];
    let n_bits = build_frame_bits(tx_addr, 1, true, &payload, &mut bits);
    let mut tx = vec![Sample::ZERO; n_bits * 40];
    let n_tx = modulate_40msps(&bits[..n_bits], 220, &mut tx);

    let iq = channelize_40_to_16msps(
        &tx[..n_tx],
        768,
        768,
        ChannelImpairments {
            cfo_khz: 10,
            dc_re: 5,
            dc_im: -5,
            noise_amp: 10,
            invert_q: false,
            seed: 0x1122_3344,
        },
    );

    let mut scratch = EsbScratch::new();
    let rejected = demod_16msps(&iq, SYNTH_ADDR, 0, &mut scratch, |_| {});
    assert_eq!(rejected, 0, "max_addr_err=0 must reject 1-bit address diff");

    let mut decoded = None;
    let accepted = demod_16msps(&iq, SYNTH_ADDR, 1, &mut scratch, |pkt| {
        decoded = Some(*pkt);
    });
    assert_eq!(accepted, 1, "max_addr_err=1 must accept 1-bit address diff");
    assert_eq!(decoded.unwrap().payload_bytes(), &payload);
}

#[test]
fn inverted_frequency_polarity_decodes_via_inv_branch() {
    let payload = [0x55, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00];
    let mut bits = [0u8; MAX_FRAME_BITS];
    let n_bits = build_frame_bits(SYNTH_ADDR, 3, false, &payload, &mut bits);
    let mut tx = vec![Sample::ZERO; n_bits * 40];
    let n_tx = modulate_40msps(&bits[..n_bits], 220, &mut tx);

    // Negating Q conjugates the complex baseband and flips +df <-> -df (inv == 1 path).
    let iq = channelize_40_to_16msps(
        &tx[..n_tx],
        768,
        768,
        ChannelImpairments {
            cfo_khz: -20,
            dc_re: -10,
            dc_im: 12,
            noise_amp: 12,
            invert_q: true,
            seed: 0x5566_7788,
        },
    );

    let mut scratch = EsbScratch::new();
    let mut decoded = None;
    let count = demod_16msps(&iq, SYNTH_ADDR, 0, &mut scratch, |pkt| {
        decoded = Some(*pkt);
    });
    assert_eq!(count, 1, "inverted polarity frame must decode");
    let pkt = decoded.unwrap();
    assert_eq!(pkt.pid, 3);
    assert!(!pkt.no_ack);
    assert_eq!(pkt.payload_bytes(), &payload);
}

#[test]
fn idle_noise_only_buffer_returns_zero() {
    let iq = channelize_40_to_16msps(
        &[],
        2_048,
        2_048,
        ChannelImpairments {
            cfo_khz: 0,
            dc_re: 20,
            dc_im: -15,
            noise_amp: 24,
            invert_q: false,
            seed: 0x99AA_BBCC,
        },
    );
    let packed: Vec<u32> = iq.iter().map(|s| s.to_esp_iq10()).collect();
    let mut scratch = EsbScratch::new();

    assert_eq!(demod_16msps(&iq, SYNTH_ADDR, 1, &mut scratch, |_| {}), 0);
    assert_eq!(
        demod_iq10_16msps(&packed, SYNTH_ADDR, 1, &mut scratch, |_| {}),
        0
    );
}

#[test]
fn max_32_byte_payload_roundtrip_and_iq10_window_with() {
    let mut payload = [0u8; MAX_PAYLOAD];
    for (i, slot) in payload.iter_mut().enumerate() {
        *slot = (i as u8).wrapping_mul(11).wrapping_add(0x31);
    }

    let mut bits = [0u8; MAX_FRAME_BITS];
    let n_bits = build_frame_bits(SYNTH_ADDR, 2, false, &payload, &mut bits);
    assert_eq!(n_bits, MAX_FRAME_BITS);

    let mut tx_dac = vec![0u32; (n_bits.div_ceil(8) * 8) * 40];
    let n_tx = modulate_bits_40msps_dac_iq10_with(ScalarDsp, &bits[..n_bits], 210, &mut tx_dac);
    let tx_samples: Vec<Sample> = tx_dac[..n_tx]
        .iter()
        .map(|&w| Sample::from_esp_dac_iq10(w))
        .collect();

    let iq = channelize_40_to_16msps(
        &tx_samples,
        256,
        256,
        ChannelImpairments {
            cfo_khz: 15,
            dc_re: 8,
            dc_im: -6,
            noise_amp: 14,
            invert_q: false,
            seed: 0xCAFE_F00D,
        },
    );
    let packed: Vec<u32> = iq.iter().map(|s| s.to_esp_iq10()).collect();

    let mut scratch = EsbScratch::new();
    let mut decoded = None;
    let count = demod_iq10_window_with(ScalarDsp, &packed, SYNTH_ADDR, 0, &mut scratch, |pkt| {
        decoded = Some(*pkt);
    });
    assert_eq!(count, 1, "32-byte payload via demod_iq10_window_with");
    let pkt = decoded.unwrap();
    assert_eq!(pkt.len, MAX_PAYLOAD as u8);
    assert_eq!(pkt.pid, 2);
    assert!(!pkt.no_ack);
    assert_eq!(pkt.payload_bytes(), &payload);
}
