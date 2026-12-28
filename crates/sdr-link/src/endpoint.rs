//! Borrow-safe [`PacketEndpoint`] implementation for `sdr-link` (`MCS 2..=7`
//! MSK + 64-pt BFP OFDM + optional RFC 3610 AES-128-CCM + Immediate Auto-ACK).
//!
//! Shares a single [`sdr_core::dsp::BurstExtractor`] across `MskModem` and `OfdmModem`
//! so multi-protocol `RadioMux` deployments stay within tight static SRAM budgets.

use sdr_core::dsp::BurstExtractor;
use sdr_core::{
    BurstRxModem, DspAccel, LinkStats, PacketEndpoint, RxMeta, ScalarDsp, StreamingRadio, TxModem,
    TxReport,
};

use crate::frame::{
    BASE_HDR_LEN, CRC_LEN, FrameFlags, LinkFrame, LinkHeader, MAX_WIRE_LEN, MIC_LEN, Mcs,
    encode_frame_with,
};
use crate::link::{AckMode, ChannelPolicy, LinkConfig, LinkController, LinkNonceError};
use crate::msk::{
    DEFAULT_MSK_MAX_WIRE, DEFAULT_MSK_VITERBI_BITS, MAX_MSK_AIR_BYTES, MskModem, MskProfile,
    MskScratch, build_msk_air_bytes,
};
use crate::ofdm::{
    DEFAULT_OFDM_MAX_WIRE, DEFAULT_OFDM_VITERBI_BITS, OfdmMod, OfdmModem, OfdmProfile, OfdmScratch,
};

/// Strongly typed configuration for [`SdrLinkEndpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdrLinkEndpointConfig {
    /// Core `sdr-link` MAC, MCS, ACK, channel, and optional AES-128-CCM settings.
    pub link: LinkConfig,
    /// Initial MCS tier (`Mcs::Msk1mFec..=Mcs::Ofdm64Qam` supported by burst endpoint).
    pub initial_mcs: Mcs,
    /// Initial persisted AES-CCM session/reboot epoch.
    pub initial_epoch: u32,
    /// Optional RX gain percentage (`None` = AGC).
    pub rx_gain_pct: Option<u8>,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: i16,
    /// Circular RX chunk size in `16 MS/s` words (`256` recommended for low-latency ACK).
    pub rx_chunk_words: usize,
}

impl SdrLinkEndpointConfig {
    /// Returns the active RF frequency in kHz from `link.channel_policy`.
    #[must_use]
    pub const fn freq_khz(&self) -> u32 {
        match self.link.channel_policy {
            ChannelPolicy::Fixed(f) => f,
            ChannelPolicy::Adaptive { home_ch, .. } => 2_400_000 + (home_ch as u32) * 1_000,
        }
    }

    /// Default `MCS 3` (`MSK-2M`) endpoint configuration on `ch 75 / 2475 MHz`.
    #[must_use]
    pub const fn default_fast(net_id: u16, node_addr: u16, mcs: Mcs, freq_khz: u32) -> Self {
        Self {
            link: LinkConfig::fixed(net_id, node_addr, mcs, freq_khz),
            initial_mcs: mcs,
            initial_epoch: 1,
            rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
            tx_amp: 184,
            rx_chunk_words: 256,
        }
    }
}

/// Errors returned by [`SdrLinkEndpoint`] operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SdrLinkEndpointError<E> {
    /// Payload exceeds [`SdrLinkEndpoint::max_payload_for_mcs`] or frame encoding failed.
    FrameEncode,
    /// Selected MCS requires streaming CSS (`MCS 0/1`); use `CssModem` directly.
    UnsupportedMcs,
    /// Encrypted TX refused because the next nonce epoch has not been reserved or is exhausted.
    Nonce(LinkNonceError),
    /// No ACK received within `max_retries`.
    NoAck,
    /// Underlying radio HAL error.
    Radio(E),
}

/// Zero-heap [`PacketEndpoint`] for `sdr-link` (`MCS 2..=7` MSK + OFDM + AES-CCM).
///
/// Shares one `BurstExtractor<BURST_WORDS>` between `MskModem` and `OfdmModem` and
/// parameterizes scratch buffers via const generics so each target controls its `.bss`.
pub struct SdrLinkEndpoint<
    const BURST_WORDS: usize = 8_192,
    const MSK_VITERBI: usize = DEFAULT_MSK_VITERBI_BITS,
    const OFDM_VITERBI: usize = DEFAULT_OFDM_VITERBI_BITS,
> {
    cfg: SdrLinkEndpointConfig,
    ctrl: LinkController,
    extractor: BurstExtractor<BURST_WORDS>,
    msk_scratch: MskScratch<BURST_WORDS, MSK_VITERBI>,
    ofdm_scratch: OfdmScratch<OFDM_VITERBI>,
}

impl<const BURST_WORDS: usize, const MSK_VITERBI: usize, const OFDM_VITERBI: usize>
    SdrLinkEndpoint<BURST_WORDS, MSK_VITERBI, OFDM_VITERBI>
{
    /// Creates a new `SdrLinkEndpoint` suitable for a `static` / `ConstStaticCell`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` placement via ConstStaticCell.
    pub const fn new(cfg: SdrLinkEndpointConfig) -> Self {
        Self {
            ctrl: LinkController::new(cfg.link, cfg.initial_mcs, cfg.initial_epoch),
            cfg,
            extractor: BurstExtractor::new(),
            msk_scratch: MskScratch::new(),
            ofdm_scratch: OfdmScratch::new(),
        }
    }

    /// Returns a reference to the underlying [`LinkController`].
    #[must_use]
    pub const fn controller(&self) -> &LinkController {
        &self.ctrl
    }

    /// Returns a mutable reference to the underlying [`LinkController`].
    pub fn controller_mut(&mut self) -> &mut LinkController {
        &mut self.ctrl
    }

    /// Returns mutable access to the shared [`BurstExtractor`] (e.g. for boot warmup).
    pub fn extractor_mut(&mut self) -> &mut BurstExtractor<BURST_WORDS> {
        &mut self.extractor
    }

    /// Returns the active endpoint configuration (inherent helper avoiding `Radio` turbofish).
    #[must_use]
    pub const fn endpoint_config(&self) -> SdrLinkEndpointConfig {
        self.cfg
    }

    /// Returns cumulative link statistics (inherent helper avoiding `Radio` turbofish).
    #[must_use]
    pub const fn endpoint_stats(&self) -> LinkStats {
        self.ctrl.stats()
    }

    /// Returns `true` when a serialized `wlen`-byte wire frame fits this endpoint's
    /// scratch wire buffer (`DEFAULT_*_MAX_WIRE`) and Viterbi LLR capacity for `mcs`.
    #[must_use]
    pub const fn wire_fits_mcs(mcs: Mcs, wlen: usize) -> bool {
        if wlen < BASE_HDR_LEN + CRC_LEN || wlen > MAX_WIRE_LEN {
            return false;
        }
        if mcs.is_ofdm() {
            if wlen > DEFAULT_OFDM_MAX_WIRE {
                return false;
            }
            let Some(ofdm_mod) = OfdmMod::from_mcs(mcs) else {
                return false;
            };
            let raw_coded = ofdm_mod.code_rate().coded_len(wlen * 8);
            let bps = ofdm_mod.bits_per_sym();
            let n_coded = raw_coded.div_ceil(bps) * bps;
            n_coded <= OFDM_VITERBI * 2
        } else if mcs.is_msk() {
            if wlen > DEFAULT_MSK_MAX_WIRE {
                return false;
            }
            if matches!(mcs, Mcs::Msk1mFec) {
                sdr_core::CodeRate::R1_2.coded_len(wlen * 8) <= MSK_VITERBI * 2
            } else {
                true
            }
        } else {
            false
        }
    }

    /// Returns the maximum payload length (in bytes) this endpoint can safely transmit
    /// and a peer with identical scratch generics can decode at `mcs`.
    #[must_use]
    pub const fn max_payload_for_mcs(&self, mcs: Mcs) -> usize {
        let overhead = BASE_HDR_LEN
            + if self.cfg.link.key.is_some() {
                4 + MIC_LEN
            } else {
                0
            }
            + CRC_LEN;
        let max_wire = if mcs.is_ofdm() {
            DEFAULT_OFDM_MAX_WIRE
        } else if mcs.is_msk() {
            DEFAULT_MSK_MAX_WIRE
        } else {
            return 0;
        };
        let mut w = max_wire;
        while w >= overhead {
            if Self::wire_fits_mcs(mcs, w) {
                return w - overhead;
            }
            w -= 1;
        }
        0
    }

    fn transmit_frame_with<R: StreamingRadio, A: DspAccel>(
        &self,
        accel: A,
        radio: &mut R,
        mcs: Mcs,
        hdr: &LinkHeader,
        payload: &[u8],
    ) -> Result<(), SdrLinkEndpointError<R::Error>> {
        let mut wire = [0u8; MAX_WIRE_LEN];
        let wlen = encode_frame_with(accel, hdr, payload, self.cfg.link.key.as_ref(), &mut wire)
            .map_err(|_| SdrLinkEndpointError::FrameEncode)?;
        if !Self::wire_fits_mcs(mcs, wlen) {
            return Err(SdrLinkEndpointError::FrameEncode);
        }

        if mcs.is_ofdm() {
            let mut prof = OfdmProfile::new(mcs, self.cfg.link.net_id);
            prof.key = self.cfg.link.key;
            let modem: OfdmModem<OFDM_VITERBI> = OfdmModem;
            let mut stream = modem.begin_tx(prof, &wire[..wlen], self.cfg.tx_amp);
            radio
                .transmit_tx_stream(None, &mut stream)
                .map_err(SdrLinkEndpointError::Radio)?;
            Ok(())
        } else if mcs.is_msk() {
            let mut prof = MskProfile::new(mcs, self.cfg.link.net_id);
            prof.key = self.cfg.link.key;
            let mut air = [0u8; MAX_MSK_AIR_BYTES];
            let n_air = build_msk_air_bytes(prof, &wire[..wlen], &mut air);
            if n_air == 0 {
                return Err(SdrLinkEndpointError::FrameEncode);
            }
            let modem: MskModem<BURST_WORDS, MSK_VITERBI> = MskModem;
            let mut stream = modem.begin_tx(prof, &air[..n_air], self.cfg.tx_amp);
            radio
                .transmit_tx_stream(None, &mut stream)
                .map_err(SdrLinkEndpointError::Radio)?;
            Ok(())
        } else {
            Err(SdrLinkEndpointError::UnsupportedMcs)
        }
    }

    fn listen_raw_with<R: StreamingRadio, A: DspAccel>(
        &mut self,
        accel: A,
        radio: &mut R,
        mcs: Mcs,
        budget_us: u32,
        mut on_frame: impl FnMut(&LinkFrame, RxMeta) -> bool,
    ) -> usize {
        self.extractor.reset_burst();
        let mut decoded = 0usize;
        let mut keep_going = true;
        let chunk_words = self.cfg.rx_chunk_words.max(256);

        if mcs.is_ofdm() {
            let mut prof = OfdmProfile::new(mcs, self.cfg.link.net_id);
            prof.key = self.cfg.link.key;
            let modem: OfdmModem<OFDM_VITERBI> = OfdmModem;
            let gate = modem.gate_config(prof);
            let ext = &mut self.extractor;
            let scratch = &mut self.ofdm_scratch;
            radio.stream_rx_iq10(chunk_words, budget_us, |raw, _ovr| {
                ext.push_chunk(raw, gate, |burst| {
                    if !keep_going {
                        return;
                    }
                    modem.demod_burst_iq10_with(accel, prof, burst, scratch, |frame, meta| {
                        if !keep_going {
                            return;
                        }
                        decoded += 1;
                        if !on_frame(frame, meta) {
                            keep_going = false;
                        }
                    });
                });
                keep_going
            });
        } else if mcs.is_msk() {
            let mut prof = MskProfile::new(mcs, self.cfg.link.net_id);
            prof.key = self.cfg.link.key;
            let modem: MskModem<BURST_WORDS, MSK_VITERBI> = MskModem;
            let gate = modem.gate_config(prof);
            let ext = &mut self.extractor;
            let scratch = &mut self.msk_scratch;
            radio.stream_rx_iq10(chunk_words, budget_us, |raw, _ovr| {
                ext.push_chunk(raw, gate, |burst| {
                    if !keep_going {
                        return;
                    }
                    modem.demod_burst_iq10_with(accel, prof, burst, scratch, |frame, meta| {
                        if !keep_going {
                            return;
                        }
                        decoded += 1;
                        if !on_frame(frame, meta) {
                            keep_going = false;
                        }
                    });
                });
                keep_going
            });
        }
        decoded
    }

    /// Hardware-accelerated variant of [`PacketEndpoint::send`] using `accel`
    /// (enables hardware AES-128 and PIE DSP on `ESP32-S3`).
    ///
    /// # Errors
    /// Returns [`SdrLinkEndpointError`] on oversized payload, nonce/epoch exhaustion,
    /// radio error, or missing ACK.
    pub fn send_with<R: StreamingRadio, A: DspAccel>(
        &mut self,
        accel: A,
        radio: &mut R,
        dst: u16,
        payload: &[u8],
    ) -> Result<TxReport, SdrLinkEndpointError<R::Error>> {
        let init_mcs = self.ctrl.current_mcs();
        if !init_mcs.is_ofdm() && !init_mcs.is_msk() {
            return Err(SdrLinkEndpointError::UnsupportedMcs);
        }
        if payload.len() > self.max_payload_for_mcs(init_mcs) {
            return Err(SdrLinkEndpointError::FrameEncode);
        }
        radio
            .tune_khz(self.cfg.freq_khz())
            .map_err(SdrLinkEndpointError::Radio)?;
        radio
            .set_rx_gain_pct(self.cfg.rx_gain_pct)
            .map_err(SdrLinkEndpointError::Radio)?;

        let attempts = match self.cfg.link.ack_mode {
            AckMode::None => 1u8,
            AckMode::Immediate | AckMode::SackWindow(_) => self.cfg.link.max_retries.max(1),
        };
        let local_addr = self.cfg.link.node_addr;

        for attempt in 0..attempts {
            let cur_mcs = self.ctrl.current_mcs();
            if !cur_mcs.is_ofdm() && !cur_mcs.is_msk() {
                return Err(SdrLinkEndpointError::UnsupportedMcs);
            }
            if payload.len() > self.max_payload_for_mcs(cur_mcs) {
                return Err(SdrLinkEndpointError::FrameEncode);
            }
            let hdr = self
                .ctrl
                .prepare_data_header(dst, payload.len() as u16)
                .map_err(SdrLinkEndpointError::Nonce)?;
            let t0 = radio.now();
            self.transmit_frame_with(accel, radio, cur_mcs, &hdr, payload)?;

            if self.cfg.link.ack_mode == AckMode::None {
                self.ctrl.record_unacked_tx();
                return Ok(TxReport {
                    acked: false,
                    retries: attempt,
                    rtt_us: 0,
                    peer_snr_db_q4: None,
                });
            }

            let ack_budget_us = match cur_mcs {
                Mcs::OfdmQpsk | Mcs::Ofdm16Qam | Mcs::Ofdm64Qam => 28_000,
                Mcs::Msk1mFec => 15_000,
                _ => 6_000,
            };
            let mut got_ack: Option<(LinkFrame, RxMeta)> = None;
            let _ = self.listen_raw_with(accel, radio, cur_mcs, ack_budget_us, |f, meta| {
                if f.hdr.dst_addr == local_addr && f.acked_seq() == Some(hdr.seq) {
                    got_ack = Some((*f, meta));
                    false
                } else {
                    true
                }
            });

            if let Some((ack, meta)) = got_ack {
                if self.cfg.link.key.is_some() && !self.ctrl.accept_replay_window(&ack.hdr) {
                    continue;
                }
                let dt_ticks = radio.now().0.saturating_sub(t0.0);
                let rx_mhz = (radio.caps().rx_rate_hz / 1_000_000).max(1);
                let rtt_us = (dt_ticks / u64::from(rx_mhz)) as u32;
                let _ = self.ctrl.on_ack_received(&ack, meta, hdr.seq, rtt_us);
                return Ok(TxReport {
                    acked: true,
                    retries: attempt,
                    rtt_us,
                    peer_snr_db_q4: Some(i16::from(ack.hdr.rx_snr_db) * 16),
                });
            }
            let _ = self.ctrl.on_tx_timeout();
        }
        Err(SdrLinkEndpointError::NoAck)
    }

    /// Hardware-accelerated variant of [`PacketEndpoint::poll_rx`] using `accel`
    /// with sliding-window anti-replay enforced on encrypted frames.
    pub fn poll_rx_with<R: StreamingRadio, A: DspAccel>(
        &mut self,
        accel: A,
        radio: &mut R,
        budget_us: u32,
        mut on_msg: impl FnMut(u16, &[u8], RxMeta) -> bool,
    ) -> usize {
        if radio.tune_khz(self.cfg.freq_khz()).is_err() {
            return 0;
        }
        let _ = radio.set_rx_gain_pct(self.cfg.rx_gain_pct);
        let cur_mcs = self.ctrl.current_mcs();
        let local_addr = self.cfg.link.node_addr;
        let auto_ack = self.cfg.link.ack_mode == AckMode::Immediate;

        let mut received: Option<(LinkFrame, RxMeta)> = None;
        let _ = self.listen_raw_with(accel, radio, cur_mcs, budget_us, |f, meta| {
            let for_me =
                f.hdr.dst_addr == local_addr || f.hdr.dst_addr == crate::frame::BROADCAST_ADDR;
            if for_me && !f.hdr.flags.has(FrameFlags::ACK) {
                received = Some((*f, meta));
                false
            } else {
                true
            }
        });

        if let Some((frame, meta)) = received {
            if self.cfg.link.key.is_some() && !self.ctrl.accept_replay_window(&frame.hdr) {
                return 0;
            }
            if auto_ack
                && frame.hdr.dst_addr == local_addr
                && let Ok((ack_hdr, ack_pay, commit_next)) = self.ctrl.prepare_ack_for(&frame, meta)
            {
                let _ = self.transmit_frame_with(accel, radio, cur_mcs, &ack_hdr, &ack_pay);
                if let Some(next_mcs) = commit_next {
                    self.ctrl.apply_committed_mcs(next_mcs);
                }
            }
            let _ = on_msg(frame.hdr.src_addr, frame.payload_bytes(), meta);
            1
        } else {
            0
        }
    }
}

impl<
    R: StreamingRadio,
    const BURST_WORDS: usize,
    const MSK_VITERBI: usize,
    const OFDM_VITERBI: usize,
> PacketEndpoint<R> for SdrLinkEndpoint<BURST_WORDS, MSK_VITERBI, OFDM_VITERBI>
{
    type Addr = u16;
    type Config = SdrLinkEndpointConfig;
    type Error = SdrLinkEndpointError<R::Error>;

    fn configure(&mut self, radio: &mut R, cfg: Self::Config) -> Result<(), Self::Error> {
        if cfg.initial_mcs.is_css() {
            return Err(SdrLinkEndpointError::UnsupportedMcs);
        }
        self.cfg = cfg;
        self.ctrl = LinkController::new(cfg.link, cfg.initial_mcs, cfg.initial_epoch);
        radio
            .tune_khz(cfg.freq_khz())
            .map_err(SdrLinkEndpointError::Radio)?;
        radio
            .set_rx_gain_pct(cfg.rx_gain_pct)
            .map_err(SdrLinkEndpointError::Radio)?;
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
        self.send_with(ScalarDsp, radio, dst, payload)
    }

    fn poll_rx(
        &mut self,
        radio: &mut R,
        budget_us: u32,
        on_msg: impl FnMut(Self::Addr, &[u8], RxMeta) -> bool,
    ) -> usize {
        self.poll_rx_with(ScalarDsp, radio, budget_us, on_msg)
    }

    fn stats(&self) -> LinkStats {
        self.ctrl.stats()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "crypto-ccm")]
    use crate::frame::LinkKey;
    use sdr_core::{Radio, RadioCaps, Sample, SampleTime, StandaloneLink, TxStream};

    /// Software loopback `StreamingRadio`: captures transmitted `40 MS/s` DAC words,
    /// downsamples `5:2` into `16 MS/s` RX `iq10` (with pre/post quiet padding), and
    /// replays them on the next `stream_rx_iq10` call.
    struct LoopbackRadio {
        freq_khz: u32,
        rx_buf: std::vec::Vec<u32>,
        rx_len: usize,
        ticks: u64,
    }

    impl LoopbackRadio {
        fn new() -> Self {
            Self {
                freq_khz: 2_475_000,
                rx_buf: std::vec![0; 8_192],
                rx_len: 0,
                ticks: 0,
            }
        }
    }

    impl Radio for LoopbackRadio {
        type Error = ();
        fn caps(&self) -> RadioCaps {
            RadioCaps {
                target: "loopback",
                has_tx: true,
                freq_min_khz: 2_400_000,
                freq_max_khz: 2_483_000,
                rx_rate_hz: 16_000_000,
                tx_rate_hz: 40_000_000,
                max_burst_samples: 8_192,
            }
        }
        fn now(&self) -> SampleTime {
            SampleTime(self.ticks)
        }
        fn tune_khz(&mut self, freq_khz: u32) -> Result<(), ()> {
            self.freq_khz = freq_khz;
            Ok(())
        }
        fn set_rx_gain_pct(&mut self, _: Option<u8>) -> Result<(), ()> {
            Ok(())
        }
        fn receive(&mut self, _: Option<SampleTime>, _: &mut [Sample]) -> Result<SampleTime, ()> {
            Ok(SampleTime(self.ticks))
        }
        fn transmit(&mut self, _: Option<SampleTime>, _: &[Sample]) -> Result<(), ()> {
            Ok(())
        }
    }

    impl StreamingRadio for LoopbackRadio {
        fn stream_rx_iq10(
            &mut self,
            chunk_words: usize,
            _budget_us: u32,
            mut on_chunk: impl FnMut(&[u32], bool) -> bool,
        ) {
            let step = chunk_words.max(256);
            let n = self.rx_len;
            self.rx_len = 0;
            for blk in self.rx_buf[..n].chunks(step) {
                self.ticks += blk.len() as u64;
                if !on_chunk(blk, false) {
                    break;
                }
            }
        }

        fn transmit_tx_stream(
            &mut self,
            _at: Option<SampleTime>,
            stream: &mut impl TxStream,
        ) -> Result<usize, ()> {
            let mut dac = std::vec![0u32; 16_384];
            let chunk = stream.next_chunk(&mut dac);
            let quiet = Sample::ZERO.to_esp_iq10();
            let n_sig = ((chunk.written * 2) / 5).min(self.rx_buf.len() - 1_792);
            let pre = 512usize;
            let total = (pre + n_sig + 1_280).min(self.rx_buf.len());
            self.rx_buf[..total].fill(quiet);
            for k in 0..n_sig {
                let i0 = (k * 5) >> 1;
                let s = Sample::from_esp_dac_iq10(dac[i0.min(chunk.written - 1)]);
                self.rx_buf[pre + k] = s.to_esp_iq10();
            }
            self.rx_len = total;
            self.ticks += n_sig as u64;
            Ok(chunk.written)
        }
    }

    #[test]
    fn standalone_link_endpoint_roundtrip_msk_and_ofdm() {
        for mcs in [Mcs::Msk2m, Mcs::Ofdm16Qam] {
            let mut cfg_tx = SdrLinkEndpointConfig::default_fast(0x1337, 0x0012, mcs, 2_475_000);
            cfg_tx.link.ack_mode = AckMode::None;
            let mut cfg_rx = SdrLinkEndpointConfig::default_fast(0x1337, 0x0000, mcs, 2_475_000);
            cfg_rx.link.ack_mode = AckMode::None;
            #[cfg(feature = "crypto-ccm")]
            {
                let key = LinkKey::new([0x42u8; 16]);
                cfg_tx.link.key = Some(key);
                cfg_rx.link.key = Some(key);
            }

            let mut link = std::boxed::Box::new(StandaloneLink::new(
                LoopbackRadio::new(),
                SdrLinkEndpoint::<8_192>::new(cfg_tx),
            ));
            link.configure(cfg_tx).expect("cfg tx");
            let rep = link.send(0x0000, b"ENDPOINT-OK").expect("send");
            assert!(!rep.acked);

            // Capture replay copy to verify anti-replay rejects exact duplicate when encrypted.
            let captured_buf = link.radio.rx_buf.clone();
            let captured_len = link.radio.rx_len;

            let mut rx_ep = std::boxed::Box::new(SdrLinkEndpoint::<8_192>::new(cfg_rx));
            let mut got = [0u8; 32];
            let mut got_len = 0usize;
            let mut got_src = 0u16;
            let n = rx_ep.poll_rx(&mut link.radio, 10_000, |src, pay, _meta| {
                got_src = src;
                got_len = pay.len();
                got[..got_len].copy_from_slice(pay);
                false
            });
            assert_eq!(n, 1, "failed endpoint roundtrip for {}", mcs.name());
            assert_eq!(got_src, 0x0012);
            assert_eq!(&got[..got_len], b"ENDPOINT-OK");

            #[cfg(feature = "crypto-ccm")]
            {
                link.radio.rx_buf = captured_buf;
                link.radio.rx_len = captured_len;
                let replay_n = rx_ep.poll_rx(&mut link.radio, 10_000, |_, _, _| false);
                assert_eq!(replay_n, 0, "encrypted endpoint must reject replayed frame");
            }
            #[cfg(not(feature = "crypto-ccm"))]
            {
                let _ = (captured_buf, captured_len);
            }
        }
    }

    #[test]
    fn send_rejects_oversized_payload_without_transmitting() {
        for mcs in [Mcs::Msk1mFec, Mcs::Msk2m, Mcs::Ofdm16Qam, Mcs::Ofdm64Qam] {
            let mut cfg = SdrLinkEndpointConfig::default_fast(0x1337, 0x0012, mcs, 2_475_000);
            cfg.link.ack_mode = AckMode::None;
            #[cfg(feature = "crypto-ccm")]
            {
                cfg.link.key = Some(LinkKey::new([0x42u8; 16]));
            }
            let mut link = std::boxed::Box::new(StandaloneLink::new(
                LoopbackRadio::new(),
                SdrLinkEndpoint::<8_192>::new(cfg),
            ));
            let max_pay = link.endpoint.max_payload_for_mcs(mcs);
            assert!(
                max_pay < 245,
                "{}: expected max_pay < 245, got {max_pay}",
                mcs.name()
            );

            // One byte over the endpoint's RX wire/Viterbi capacity must fail fast
            // without touching the radio or advancing TX sequence counters.
            let oversized = std::vec![0x5Au8; max_pay + 1];
            let err = link.send(0x0000, &oversized);
            assert_eq!(err, Err(SdrLinkEndpointError::FrameEncode));
            assert_eq!(link.radio.rx_len, 0, "{}: must not transmit", mcs.name());
            assert_eq!(link.radio.ticks, 0, "{}: must not touch radio", mcs.name());
            let st = link.endpoint.endpoint_stats();
            assert_eq!((st.tx_ok, st.tx_fail), (0, 0));

            // Exact max_pay must fit and transmit cleanly.
            let exact = std::vec![0xA5u8; max_pay];
            link.send(0x0000, &exact)
                .expect("exact max_payload_for_mcs must transmit");
            assert!(link.radio.rx_len > 0);
        }
    }
}
