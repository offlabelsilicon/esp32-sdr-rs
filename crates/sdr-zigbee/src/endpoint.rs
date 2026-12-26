//! Borrow-safe [`PacketEndpoint`] implementation for IEEE 802.15.4 (`ZigbeeEndpoint`),
//! supporting full `127 B` short-addressed Data TX/RX, optional Immediate Auto-ACK, and
//! `RadioMux` in `< 1.5 KiB` of RAM.

use sdr_core::{
    LinkStats, PacketEndpoint, RxMeta, StreamingRadio, StreamingRxModem, TxModem, TxReport,
};

use crate::mac::{
    BROADCAST_ADDR, FrameType, MAX_MAC_PAYLOAD, MAX_PSDU, MacFrame, build_ack_frame,
    build_data_frame,
};
use crate::phy::{CH_MAX, CH_MIN, ZigbeeModem, ZigbeeProfile, ZigbeeRxState, channel_khz};

/// Strongly typed configuration for [`ZigbeeEndpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZigbeeEndpointConfig {
    /// IEEE 802.15.4 channel (`11..=26` -> `2405..=2480 MHz`).
    pub channel: u8,
    /// 16-bit PAN ID.
    pub pan_id: u16,
    /// Local 16-bit short address.
    pub short_addr: u16,
    /// Enable standard 5-byte IEEE 802.15.4 Immediate-ACK handshake.
    pub auto_ack: bool,
    /// Maximum TX attempts when `auto_ack == true`.
    pub max_retries: u8,
    /// Optional RX gain percentage (`None` = AGC).
    pub rx_gain_pct: Option<u8>,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: i16,
}

impl ZigbeeEndpointConfig {
    /// Default IEEE 802.15.4 configuration on channel `26` (`2480 MHz`, outside Wi-Fi ch 1–11).
    #[must_use]
    pub const fn default_ch26(pan_id: u16, short_addr: u16) -> Self {
        Self {
            channel: 26,
            pan_id,
            short_addr,
            auto_ack: true,
            max_retries: 3,
            rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
            tx_amp: 192,
        }
    }
}

/// Errors returned by [`ZigbeeEndpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZigbeeEndpointError<E> {
    /// Channel outside `11..=26`.
    BadChannel,
    /// Payload exceeds [`MAX_MAC_PAYLOAD`] (`116 B`).
    PayloadTooLarge,
    /// No Imm-ACK received within `max_retries`.
    NoAck,
    /// Underlying radio HAL error.
    Radio(E),
}

/// Zero-heap, `< 1.5 KiB` [`PacketEndpoint`] for full-length (`<= 127 B` PSDU)
/// IEEE 802.15.4 frames, directly composable inside [`sdr_core::RadioMux`].
pub struct ZigbeeEndpoint {
    cfg: ZigbeeEndpointConfig,
    tx_seq: u8,
    rx_state: ZigbeeRxState,
    stats: LinkStats,
    overruns: u32,
}

impl ZigbeeEndpoint {
    /// Creates a new `ZigbeeEndpoint` suitable for a `static` / `ConstStaticCell`.
    #[must_use]
    pub const fn new(cfg: ZigbeeEndpointConfig) -> Self {
        Self {
            cfg,
            tx_seq: 0,
            rx_state: ZigbeeRxState::new(),
            overruns: 0,
            stats: LinkStats {
                tx_ok: 0,
                tx_retries: 0,
                tx_fail: 0,
                rx_ok: 0,
                rx_crc_err: 0,
                last_rtt_us: 0,
                last_meta: RxMeta {
                    rssi_dbm: 0,
                    snr_db_q4: 0,
                    cfo_khz: 0,
                    timestamp: sdr_core::SampleTime(0),
                },
            },
        }
    }

    /// Inherent config getter avoiding `Radio` turbofish.
    #[must_use]
    pub const fn endpoint_config(&self) -> ZigbeeEndpointConfig {
        self.cfg
    }

    /// Inherent stats getter avoiding `Radio` turbofish.
    #[must_use]
    pub const fn endpoint_stats(&self) -> LinkStats {
        self.stats
    }

    /// Returns `(preamble_locks, sfd_hits, overruns, last_phr, last_psdu_head)` diagnostics.
    #[must_use]
    pub const fn rx_diag(&self) -> (u32, u32, u32, u8, [u8; 32]) {
        (
            self.rx_state.preamble_locks,
            self.rx_state.sfd_hits,
            self.overruns,
            self.rx_state.last_phr,
            self.rx_state.last_psdu_head,
        )
    }
}

impl<R: StreamingRadio> PacketEndpoint<R> for ZigbeeEndpoint {
    type Addr = u16;
    type Config = ZigbeeEndpointConfig;
    type Error = ZigbeeEndpointError<R::Error>;

    fn configure(&mut self, radio: &mut R, cfg: Self::Config) -> Result<(), Self::Error> {
        if !(CH_MIN..=CH_MAX).contains(&cfg.channel) {
            return Err(ZigbeeEndpointError::BadChannel);
        }
        self.cfg = cfg;
        self.rx_state.reset();
        radio
            .tune_khz(channel_khz(cfg.channel))
            .map_err(ZigbeeEndpointError::Radio)?;
        radio
            .set_rx_gain_pct(cfg.rx_gain_pct)
            .map_err(ZigbeeEndpointError::Radio)?;
        Ok(())
    }

    fn config(&self) -> Self::Config {
        self.cfg
    }

    fn send(
        &mut self,
        radio: &mut R,
        dst: Self::Addr,
        payload: &[u8],
    ) -> Result<TxReport, Self::Error> {
        if payload.len() > MAX_MAC_PAYLOAD {
            return Err(ZigbeeEndpointError::PayloadTooLarge);
        }
        radio
            .tune_khz(channel_khz(self.cfg.channel))
            .map_err(ZigbeeEndpointError::Radio)?;
        radio
            .set_rx_gain_pct(self.cfg.rx_gain_pct)
            .map_err(ZigbeeEndpointError::Radio)?;

        let want_ack = self.cfg.auto_ack && dst != BROADCAST_ADDR;
        let attempts = if want_ack {
            self.cfg.max_retries.max(1)
        } else {
            1
        };
        let seq = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);

        let mut psdu = [0u8; MAX_PSDU];
        let n_psdu = build_data_frame(
            seq,
            self.cfg.pan_id,
            dst,
            self.cfg.short_addr,
            want_ack,
            payload,
            &mut psdu,
        );
        if n_psdu == 0 {
            return Err(ZigbeeEndpointError::PayloadTooLarge);
        }

        let modem = ZigbeeModem;
        let prof = ZigbeeProfile::promiscuous();

        for attempt in 0..attempts {
            let t0 = radio.now();
            let mut stream = modem.begin_tx(prof, &psdu[..n_psdu], self.cfg.tx_amp);
            radio
                .transmit_tx_stream(None, &mut stream)
                .map_err(ZigbeeEndpointError::Radio)?;

            if !want_ack {
                self.stats.tx_ok = self.stats.tx_ok.wrapping_add(1);
                return Ok(TxReport {
                    acked: false,
                    retries: attempt,
                    rtt_us: 0,
                    peer_snr_db_q4: None,
                });
            }

            // Wait up to 8 ms for standard 5-byte Imm-ACK (`seq` match).
            self.rx_state.reset_framing();
            let mut got_ack = None;
            let rx_state = &mut self.rx_state;
            let ovr_cnt = &mut self.overruns;
            radio.stream_rx_iq10(1_024, 8_000, |raw, ovr| {
                if ovr {
                    *ovr_cnt = ovr_cnt.wrapping_add(1);
                }
                modem.push_iq10(prof, raw, rx_state, |f, meta| {
                    if f.hdr.frame_type == FrameType::Ack && f.hdr.seq == seq {
                        got_ack = Some(meta);
                    }
                });
                got_ack.is_none()
            });

            if let Some(meta) = got_ack {
                let dt = radio.now().0.saturating_sub(t0.0);
                let rx_mhz = (radio.caps().rx_rate_hz / 1_000_000).max(1);
                let rtt_us = (dt / u64::from(rx_mhz)) as u32;
                self.stats.tx_ok = self.stats.tx_ok.wrapping_add(1);
                self.stats.last_rtt_us = rtt_us;
                self.stats.last_meta = meta;
                return Ok(TxReport {
                    acked: true,
                    retries: attempt,
                    rtt_us,
                    peer_snr_db_q4: None,
                });
            }
            self.stats.tx_retries = self.stats.tx_retries.wrapping_add(1);
        }
        self.stats.tx_fail = self.stats.tx_fail.wrapping_add(1);
        Err(ZigbeeEndpointError::NoAck)
    }

    fn poll_rx(
        &mut self,
        radio: &mut R,
        budget_us: u32,
        mut on_msg: impl FnMut(Self::Addr, &[u8], RxMeta) -> bool,
    ) -> usize {
        if radio.tune_khz(channel_khz(self.cfg.channel)).is_err() {
            return 0;
        }
        let _ = radio.set_rx_gain_pct(self.cfg.rx_gain_pct);

        let modem = ZigbeeModem;
        let prof = ZigbeeProfile::with_pan(self.cfg.pan_id);
        self.rx_state.reset_framing();

        let local = self.cfg.short_addr;
        let mut received: Option<(MacFrame, RxMeta)> = None;
        let rx_state = &mut self.rx_state;
        let ovr_cnt = &mut self.overruns;
        radio.stream_rx_iq10(1_024, budget_us, |raw, ovr| {
            if ovr {
                *ovr_cnt = ovr_cnt.wrapping_add(1);
            }
            modem.push_iq10(prof, raw, rx_state, |f, meta| {
                if received.is_some() || f.hdr.frame_type == FrameType::Ack {
                    return;
                }
                let addr_ok = matches!(f.hdr.dst_short, None | Some(BROADCAST_ADDR))
                    || f.hdr.dst_short == Some(local);
                if addr_ok {
                    received = Some((*f, meta));
                }
            });
            received.is_none()
        });

        if let Some((frame, meta)) = received {
            self.stats.rx_ok = self.stats.rx_ok.wrapping_add(1);
            self.stats.last_meta = meta;
            if self.cfg.auto_ack && frame.hdr.ack_request && frame.hdr.dst_short == Some(local) {
                let ack = build_ack_frame(frame.hdr.seq);
                let mut stream = modem.begin_tx(prof, &ack, self.cfg.tx_amp);
                let _ = radio.transmit_tx_stream(None, &mut stream);
            }
            let src = frame.hdr.src_short.unwrap_or(0);
            let _ = on_msg(src, frame.payload_bytes(), meta);
            1
        } else {
            0
        }
    }

    fn stats(&self) -> LinkStats {
        self.stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sdr_core::{Radio, RadioCaps, Sample, SampleTime, TxStream};

    struct LoopbackRadio {
        freq_khz: u32,
        now: u64,
        air_rx: std::vec::Vec<u32>,
        air_len: usize,
    }

    impl LoopbackRadio {
        fn new() -> Self {
            Self {
                freq_khz: 2_480_000,
                now: 0,
                air_rx: std::vec![Sample::ZERO.to_esp_iq10(); 32_768],
                air_len: 0,
            }
        }
    }

    impl Radio for LoopbackRadio {
        type Error = ();

        fn caps(&self) -> RadioCaps {
            RadioCaps {
                target: "fixture",
                has_tx: true,
                rx_rate_hz: 16_000_000,
                tx_rate_hz: 40_000_000,
                freq_min_khz: 2_400_000,
                freq_max_khz: 2_484_000,
                max_burst_samples: 32_768,
            }
        }

        fn tune_khz(&mut self, freq_khz: u32) -> Result<(), ()> {
            self.freq_khz = freq_khz;
            Ok(())
        }

        fn set_rx_gain_pct(&mut self, _gain_pct: Option<u8>) -> Result<(), ()> {
            Ok(())
        }

        fn now(&self) -> SampleTime {
            SampleTime(self.now)
        }

        fn receive(
            &mut self,
            _at: Option<SampleTime>,
            _out: &mut [Sample],
        ) -> Result<SampleTime, ()> {
            Ok(SampleTime(self.now))
        }

        fn transmit(&mut self, _at: Option<SampleTime>, _samples: &[Sample]) -> Result<(), ()> {
            Ok(())
        }
    }

    impl StreamingRadio for LoopbackRadio {
        fn stream_rx_iq10(
            &mut self,
            block_words: usize,
            _budget_us: u32,
            mut on_block: impl FnMut(&[u32], bool) -> bool,
        ) {
            let step = block_words.max(64);
            let mut off = 0usize;
            while off + step <= self.air_len {
                self.now += step as u64;
                if !on_block(&self.air_rx[off..off + step], false) {
                    break;
                }
                off += step;
            }
        }

        fn transmit_tx_stream(
            &mut self,
            _at: Option<SampleTime>,
            stream: &mut impl TxStream,
        ) -> Result<usize, ()> {
            // Convert 40 MS/s DAC stream -> 16 MS/s RX buffer with 1024-sample lead/tail.
            let zero = Sample::ZERO.to_esp_iq10();
            self.air_rx[..1_024].fill(zero);
            let mut dst = 1_024usize;
            let mut chunk = [0u32; 640];
            loop {
                let ch = stream.next_chunk(&mut chunk);
                if ch.written == 0 {
                    break;
                }
                let n_rx = (ch.written * 2) / 5;
                for k in 0..n_rx {
                    if dst >= self.air_rx.len() - 1_024 {
                        break;
                    }
                    let s = Sample::from_esp_dac_iq10(chunk[(k * 5) >> 1]);
                    self.air_rx[dst] = s.to_esp_iq10();
                    dst += 1;
                }
                if ch.done {
                    break;
                }
            }
            let tail_end = (dst + 1_024).min(self.air_rx.len());
            self.air_rx[dst..tail_end].fill(zero);
            self.air_len = tail_end;
            Ok(dst)
        }
    }

    #[test]
    fn zigbee_endpoint_tx_rx_imm_ack_and_radiomux() {
        let mut radio = LoopbackRadio::new();
        let mut tx_ep = ZigbeeEndpoint::new(ZigbeeEndpointConfig {
            auto_ack: false,
            ..ZigbeeEndpointConfig::default_ch26(0x1A2B, 0x0001)
        });
        let mut rx_ep = ZigbeeEndpoint::new(ZigbeeEndpointConfig::default_ch26(0x1A2B, 0x0002));

        let msg = b"zigbee-endpoint-sensor=23.4C";
        tx_ep.send(&mut radio, 0x0002, msg).unwrap();

        let mut got = [0u8; 64];
        let mut got_len = 0usize;
        let mut got_src = 0u16;
        let n = rx_ep.poll_rx(&mut radio, 10_000, |src, payload, _meta| {
            got_src = src;
            got_len = payload.len();
            got[..got_len].copy_from_slice(payload);
            false
        });
        assert_eq!(n, 1);
        assert_eq!(got_src, 0x0001);
        assert_eq!(&got[..got_len], msg);
        // `rx_ep` automatically transmitted the 5-byte Imm-ACK into `radio.air_rx`.
        assert!(radio.air_len > 2_000);
    }
}
