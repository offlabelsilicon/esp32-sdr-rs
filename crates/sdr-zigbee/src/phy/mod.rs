//! Pure-integer IEEE 802.15.4-2015 2.4 GHz `250 kbps` O-QPSK DSSS PHY:
//! - Standard 16 cyclic-shift 32-chip PN sequences (`2.0 Mcps`, `62.5 ksym/s`, `+9 dB` DSSS gain)
//! - Half-sine pulse-shaped O-QPSK `40.0 MS/s` streaming DAC TX ([`ZigbeeTxStream`])
//! - Continuous streaming non-coherent differential-MSK chip correlator (`16 MS/s -> 4 MS/s`,
//!   `2` samples/chip, `< 1.5 KiB` RAM supporting full `127 B` PSDUs), tolerant of arbitrary
//!   carrier phase and `±100 kHz` CFO ([`ZigbeeModem`])

mod rx;
mod tables;
mod tx;

pub use rx::{ZigbeeModem, ZigbeeProfile, ZigbeeRxState};
pub use tables::{CH_MAX, CH_MIN, SFD_BYTE, channel_khz};
pub use tx::ZigbeeTxStream;

#[cfg(test)]
mod tests {
    use sdr_core::{RxMeta, Sample, StreamingRxModem, TxModem, TxStream, sincos_interp_q15};

    use super::*;
    use crate::mac::{
        FrameType, MAX_MAC_PAYLOAD, MAX_PSDU, MacFrame, build_ack_frame, build_data_frame,
    };

    struct TestChannel {
        cfo_step: u32,
        phase: u32,
        noise_amp: i32,
        rng: u32,
    }

    impl TestChannel {
        fn new(cfo_khz: i32, noise_amp: i32) -> Self {
            Self {
                cfo_step: (((i64::from(cfo_khz)) << 32) / 16_000) as u32,
                phase: 0x2468_ACE0,
                noise_amp,
                rng: 0xDEAD_BEEFu32 ^ (cfo_khz as u32),
            }
        }

        fn next_rx_word(&mut self, mut re: i32, mut im: i32) -> u32 {
            let (s, c) = sincos_interp_q15(self.phase);
            self.phase = self.phase.wrapping_add(self.cfo_step);
            let rr = (re * c - im * s + 16_384) >> 15;
            let ri = (re * s + im * c + 16_384) >> 15;
            re = rr;
            im = ri;
            if self.noise_amp > 0 {
                self.rng = self.rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                re += (((self.rng >> 24) as i32) - 128) * self.noise_amp / 128;
                self.rng = self.rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                im += (((self.rng >> 24) as i32) - 128) * self.noise_amp / 128;
            }
            Sample::new(
                (re + 15).clamp(-511, 511) as i16,
                (im - 11).clamp(-511, 511) as i16,
            )
            .to_esp_iq10()
        }
    }

    /// Feeds one 256-word block in odd non-multiple-of-4 sub-slices (`129` + `127`) to
    /// exercise sample-accurate decimation across arbitrary DMA slice lengths.
    fn feed_test_block(
        modem: ZigbeeModem,
        prof: ZigbeeProfile,
        rx_blk: &[u32; 256],
        state: &mut ZigbeeRxState,
        got: &mut Option<(MacFrame, RxMeta)>,
    ) {
        modem.push_iq10(prof, &rx_blk[..129], state, |f, m| *got = Some((*f, m)));
        modem.push_iq10(prof, &rx_blk[129..], state, |f, m| *got = Some((*f, m)));
    }

    fn run_roundtrip(
        prof: ZigbeeProfile,
        frame_bytes: &[u8],
        cfo_khz: i32,
        noise_amp: i32,
    ) -> (MacFrame, RxMeta) {
        let modem = ZigbeeModem;
        let mut stream = modem.begin_tx(prof, frame_bytes, 192);
        let mut state = ZigbeeRxState::new();
        let mut chan = TestChannel::new(cfo_khz, noise_amp);
        let mut got = None;
        let mut rx_blk = [0u32; 256];

        // 4 quiet lead-in blocks (1024 samples = 64 us).
        for _ in 0..4 {
            for slot in &mut rx_blk {
                *slot = chan.next_rx_word(0, 0);
            }
            feed_test_block(modem, prof, &rx_blk, &mut state, &mut got);
        }

        // Stream TX in 640-word chunks -> 256 RX words (5:2 sample-rate ratio).
        let mut tx_chunk = [0u32; 640];
        loop {
            let ch = stream.next_chunk(&mut tx_chunk);
            if ch.written == 0 {
                break;
            }
            let n_rx = (ch.written * 2) / 5;
            for (k, slot) in rx_blk[..n_rx].iter_mut().enumerate() {
                let s = Sample::from_esp_dac_iq10(tx_chunk[(k * 5) >> 1]);
                *slot = chan.next_rx_word(i32::from(s.re), i32::from(s.im));
            }
            for slot in &mut rx_blk[n_rx..] {
                *slot = chan.next_rx_word(0, 0);
            }
            feed_test_block(modem, prof, &rx_blk, &mut state, &mut got);
            if ch.done {
                break;
            }
        }

        // 4 quiet tail blocks so the final symbol drains cleanly.
        for _ in 0..4 {
            for slot in &mut rx_blk {
                *slot = chan.next_rx_word(0, 0);
            }
            feed_test_block(modem, prof, &rx_blk, &mut state, &mut got);
        }

        got.unwrap_or_else(|| {
            panic!(
                "failed 802.15.4 decode len={} cfo={cfo_khz}kHz noise={noise_amp}",
                frame_bytes.len()
            )
        })
    }

    #[test]
    fn zigbee_oqpsk_dsss_streaming_roundtrip_cfo_noise_and_max_127b_frame() {
        let mut psdu_med = [0u8; MAX_PSDU];
        let payload_med = b"802.15.4-THREAD-ZIGBEE!";
        let n_med = build_data_frame(
            0x7A,
            0x1A2B,
            0x0001,
            0xBEEF,
            true,
            payload_med,
            &mut psdu_med,
        );

        let mut psdu_max = [0u8; MAX_PSDU];
        let mut payload_max = [0u8; MAX_MAC_PAYLOAD];
        for (i, b) in payload_max.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(37).wrapping_add(11);
        }
        let n_max = build_data_frame(
            0xC3,
            0x1A2B,
            0x0001,
            0xBEEF,
            true,
            &payload_max,
            &mut psdu_max,
        );
        assert_eq!(n_max, MAX_PSDU);

        let ack = build_ack_frame(0x7A);
        let prof = ZigbeeProfile::with_pan(0x1A2B);

        for (frame_bytes, expect_seq, cfo_khz, noise_amp) in [
            (&psdu_med[..n_med], 0x7Au8, 0i32, 0i32),
            (&psdu_med[..n_med], 0x7Au8, 65i32, 48i32),
            (&psdu_med[..n_med], 0x7Au8, -75i32, 56i32),
            (&ack[..], 0x7Au8, 40i32, 40i32),
            (&psdu_max[..n_max], 0xC3u8, -50i32, 32i32),
        ] {
            let (dec, meta) = run_roundtrip(prof, frame_bytes, cfo_khz, noise_amp);
            assert_eq!(dec.hdr.seq, expect_seq);
            if frame_bytes.len() == 5 {
                assert_eq!(dec.hdr.frame_type, FrameType::Ack);
            } else if frame_bytes.len() == n_max {
                assert_eq!(dec.hdr.frame_type, FrameType::Data);
                assert_eq!(dec.payload_bytes(), &payload_max[..]);
            } else {
                assert_eq!(dec.hdr.frame_type, FrameType::Data);
                assert_eq!(dec.payload_bytes(), payload_med);
            }
            assert!(
                (i32::from(meta.cfo_khz) - cfo_khz).abs() <= 15,
                "CFO estimate off: expected {cfo_khz} got {}",
                meta.cfo_khz
            );
        }
    }
}
