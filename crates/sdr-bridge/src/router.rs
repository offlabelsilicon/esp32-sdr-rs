//! Zero-heap RPC dispatcher routing [`HostTransport`] requests onto radio ports
//! (`RadioMux`, `StandaloneLink`, or custom `BridgeHandler` implementations).

use sdr_core::{ISM_BINS, LinkStats, RadioCaps, RxMeta, TxReport};

use crate::protocol::{
    BridgeStatus, GLOBAL_PORT, MAX_RPC_FRAME, Opcode, ProtoId, decode_rpc_header, encode_caps_resp,
    encode_err_resp, encode_ok_resp, encode_rx_event, encode_send_resp, encode_spectrum_resp,
    encode_stats_resp,
};
use crate::transport::HostTransport;

/// Radio-level backend for [`BridgeRouter`] owning the shared radio + 1..N logical ports.
pub trait BridgeHandler {
    /// Static radio capabilities.
    fn caps(&self) -> RadioCaps;

    /// Number of exposed protocol ports (`1` for standalone, `2` for `RadioMux`).
    fn num_ports(&self) -> u8;

    /// Tunes the shared radio LO to `freq_khz`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::RadioError`] on invalid frequency or hardware failure.
    fn tune_khz(&mut self, freq_khz: u32) -> Result<(), BridgeStatus>;

    /// Sets the shared radio RX gain (`None` = AGC).
    ///
    /// # Errors
    /// Returns [`BridgeStatus::RadioError`] on hardware failure.
    fn set_rx_gain_pct(&mut self, pct: Option<u8>) -> Result<(), BridgeStatus>;

    /// Runs an 83-bin (`2400..=2482 MHz`) ISM spectrum sweep into `out_q4`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::UnsupportedOpcode`] if scanning is disabled.
    fn scan_spectrum(&mut self, out_q4: &mut [i16; ISM_BINS]) -> Result<(), BridgeStatus>;

    /// Sends on `port_id` to `dst_bytes`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::BadPort`], [`BridgeStatus::BadPayload`], or [`BridgeStatus::LinkFailed`].
    fn port_send(
        &mut self,
        port_id: u8,
        dst_bytes: &[u8],
        payload: &[u8],
    ) -> Result<TxReport, BridgeStatus>;

    /// Polls `port_id` for up to `budget_us`, copying one decoded packet into `(src_out, pay_out)`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::BadPort`] if `port_id >= self.num_ports()`.
    fn port_poll_rx(
        &mut self,
        port_id: u8,
        budget_us: u32,
        src_out: &mut [u8],
        pay_out: &mut [u8],
    ) -> Result<Option<(usize, usize, RxMeta)>, BridgeStatus>;

    /// Returns [`LinkStats`] for `port_id`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::BadPort`] if `port_id` is invalid.
    fn port_stats(&self, port_id: u8) -> Result<LinkStats, BridgeStatus>;

    /// Applies protocol config to `port_id`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::BadPort`], [`BridgeStatus::WrongProto`], or [`BridgeStatus::BadPayload`].
    fn port_set_config(
        &mut self,
        port_id: u8,
        proto: ProtoId,
        cfg_bytes: &[u8],
    ) -> Result<(), BridgeStatus>;

    /// Reads protocol config from `port_id`, returning `(proto_id, written_len)`.
    ///
    /// # Errors
    /// Returns [`BridgeStatus::BadPort`] if `port_id` is invalid.
    fn port_get_config(
        &self,
        port_id: u8,
        out: &mut [u8],
    ) -> Result<(ProtoId, usize), BridgeStatus>;
}

/// Zero-heap RPC dispatcher with fixed inline RX/TX frame buffers (`~500 B`).
pub struct BridgeRouter {
    rx_buf: [u8; MAX_RPC_FRAME],
    tx_buf: [u8; MAX_RPC_FRAME],
}

impl BridgeRouter {
    /// Creates a new `BridgeRouter` suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            rx_buf: [0; MAX_RPC_FRAME],
            tx_buf: [0; MAX_RPC_FRAME],
        }
    }

    /// Polls `transport` for one command frame, dispatches it to `handler`, and
    /// transmits the framed response. Returns `Ok(true)` if a command was handled,
    /// `Ok(false)` if idle.
    ///
    /// # Errors
    /// Propagates transport read/write errors.
    pub fn poll_once<T: HostTransport, H: BridgeHandler>(
        &mut self,
        transport: &mut T,
        handler: &mut H,
    ) -> Result<bool, T::Error> {
        let Some(req) = transport.try_read_frame(&mut self.rx_buf)? else {
            return Ok(false);
        };
        let resp_len = dispatch_one(req, handler, &mut self.tx_buf);
        if resp_len > 0 {
            transport.write_frame(&self.tx_buf[..resp_len])?;
        }
        Ok(true)
    }

    /// Emits an unsolicited asynchronous `RxEvent` frame to the host.
    ///
    /// # Errors
    /// Propagates transport write errors.
    pub fn emit_rx_event<T: HostTransport>(
        &mut self,
        transport: &mut T,
        port_id: u8,
        seq: u8,
        src_bytes: &[u8],
        meta: RxMeta,
        payload: &[u8],
    ) -> Result<(), T::Error> {
        let n = encode_rx_event(port_id, seq, src_bytes, meta, payload, &mut self.tx_buf);
        if n > 0 {
            transport.write_frame(&self.tx_buf[..n])?;
        }
        Ok(())
    }
}

impl Default for BridgeRouter {
    fn default() -> Self {
        Self::new()
    }
}

fn handle_send<H: BridgeHandler>(
    port_id: u8,
    seq: u8,
    pay: &[u8],
    handler: &mut H,
    resp_out: &mut [u8],
) -> usize {
    if pay.is_empty() {
        return encode_err_resp(port_id, seq, BridgeStatus::BadPayload, resp_out);
    }
    let dst_len = usize::from(pay[0]);
    if 1 + dst_len > pay.len() {
        return encode_err_resp(port_id, seq, BridgeStatus::BadPayload, resp_out);
    }
    let dst = &pay[1..=dst_len];
    let data = &pay[1 + dst_len..];
    match handler.port_send(port_id, dst, data) {
        Ok(rep) => encode_send_resp(port_id, seq, rep, resp_out),
        Err(st) => encode_err_resp(port_id, seq, st, resp_out),
    }
}

fn handle_poll_rx<H: BridgeHandler>(
    port_id: u8,
    seq: u8,
    pay: &[u8],
    handler: &mut H,
    resp_out: &mut [u8],
) -> usize {
    if pay.len() < 4 {
        return encode_err_resp(port_id, seq, BridgeStatus::BadPayload, resp_out);
    }
    let budget_us = u32::from_le_bytes([pay[0], pay[1], pay[2], pay[3]]);
    let mut src = [0u8; 16];
    let mut body = [0u8; 200];
    match handler.port_poll_rx(port_id, budget_us, &mut src, &mut body) {
        Ok(Some((sn, pn, meta))) => {
            encode_rx_event(port_id, seq, &src[..sn], meta, &body[..pn], resp_out)
        }
        Ok(None) => encode_ok_resp(port_id, seq, &[], resp_out),
        Err(st) => encode_err_resp(port_id, seq, st, resp_out),
    }
}

fn handle_get_proto_config<H: BridgeHandler>(
    port_id: u8,
    seq: u8,
    handler: &H,
    resp_out: &mut [u8],
) -> usize {
    let mut cfg_buf = [0u8; 64];
    match handler.port_get_config(port_id, &mut cfg_buf) {
        Ok((proto, len)) => {
            let total = 4 + len;
            if resp_out.len() < total {
                return encode_err_resp(port_id, seq, BridgeStatus::BufferTooSmall, resp_out);
            }
            resp_out[0] = Opcode::ProtoConfigResp as u8;
            resp_out[1] = port_id;
            resp_out[2] = seq;
            resp_out[3] = proto as u8;
            resp_out[4..total].copy_from_slice(&cfg_buf[..len]);
            total
        }
        Err(st) => encode_err_resp(port_id, seq, st, resp_out),
    }
}

/// Pure function dispatching one decoded RPC request `req` to `handler` and
/// encoding the response into `resp_out`. Returns the response length in bytes.
pub fn dispatch_one<H: BridgeHandler>(req: &[u8], handler: &mut H, resp_out: &mut [u8]) -> usize {
    let Some((hdr, pay)) = decode_rpc_header(req) else {
        return encode_err_resp(GLOBAL_PORT, 0, BridgeStatus::UnsupportedOpcode, resp_out);
    };

    match hdr.opcode {
        Opcode::Ping => encode_ok_resp(hdr.port_id, hdr.seq, pay, resp_out),
        Opcode::Caps => encode_caps_resp(hdr.seq, handler.caps(), handler.num_ports(), resp_out),
        Opcode::Tune => {
            if pay.len() < 4 {
                return encode_err_resp(hdr.port_id, hdr.seq, BridgeStatus::BadPayload, resp_out);
            }
            let freq_khz = u32::from_le_bytes([pay[0], pay[1], pay[2], pay[3]]);
            match handler.tune_khz(freq_khz) {
                Ok(()) => encode_ok_resp(hdr.port_id, hdr.seq, &[], resp_out),
                Err(st) => encode_err_resp(hdr.port_id, hdr.seq, st, resp_out),
            }
        }
        Opcode::SetGain => {
            if pay.is_empty() {
                return encode_err_resp(hdr.port_id, hdr.seq, BridgeStatus::BadPayload, resp_out);
            }
            let pct = if pay[0] == 0xFF { None } else { Some(pay[0]) };
            match handler.set_rx_gain_pct(pct) {
                Ok(()) => encode_ok_resp(hdr.port_id, hdr.seq, &[], resp_out),
                Err(st) => encode_err_resp(hdr.port_id, hdr.seq, st, resp_out),
            }
        }
        Opcode::Send => handle_send(hdr.port_id, hdr.seq, pay, handler, resp_out),
        Opcode::PollRx => handle_poll_rx(hdr.port_id, hdr.seq, pay, handler, resp_out),
        Opcode::GetStats => match handler.port_stats(hdr.port_id) {
            Ok(stats) => encode_stats_resp(hdr.port_id, hdr.seq, stats, resp_out),
            Err(st) => encode_err_resp(hdr.port_id, hdr.seq, st, resp_out),
        },
        Opcode::SetProtoConfig => {
            if pay.is_empty() {
                return encode_err_resp(hdr.port_id, hdr.seq, BridgeStatus::BadPayload, resp_out);
            }
            let Some(proto) = ProtoId::from_u8(pay[0]) else {
                return encode_err_resp(hdr.port_id, hdr.seq, BridgeStatus::WrongProto, resp_out);
            };
            match handler.port_set_config(hdr.port_id, proto, &pay[1..]) {
                Ok(()) => encode_ok_resp(hdr.port_id, hdr.seq, &[], resp_out),
                Err(st) => encode_err_resp(hdr.port_id, hdr.seq, st, resp_out),
            }
        }
        Opcode::GetProtoConfig => handle_get_proto_config(hdr.port_id, hdr.seq, handler, resp_out),
        Opcode::ScanSpectrum => {
            let mut bins = [-1_600i16; ISM_BINS];
            match handler.scan_spectrum(&mut bins) {
                Ok(()) => encode_spectrum_resp(hdr.seq, &bins, resp_out),
                Err(st) => encode_err_resp(hdr.port_id, hdr.seq, st, resp_out),
            }
        }
        _ => encode_err_resp(
            hdr.port_id,
            hdr.seq,
            BridgeStatus::UnsupportedOpcode,
            resp_out,
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cobs::{decode_framed_packet, encode_framed_packet};
    use crate::protocol::SdrLinkWireCfg;
    use crate::transport::{ByteStream, CobsTransport, SpiFrameHeader};

    struct MemPipe {
        in_buf: [u8; 512],
        in_len: usize,
        in_pos: usize,
        out_buf: [u8; 512],
        out_len: usize,
    }

    impl MemPipe {
        const fn new() -> Self {
            Self {
                in_buf: [0; 512],
                in_len: 0,
                in_pos: 0,
                out_buf: [0; 512],
                out_len: 0,
            }
        }
        fn push_host_frame(&mut self, rpc: &[u8]) {
            let n = encode_framed_packet(rpc, &mut self.in_buf[self.in_len..]).expect("enc");
            self.in_len += n;
        }
        fn take_resp_frame(&mut self, out: &mut [u8]) -> usize {
            let n = decode_framed_packet(&self.out_buf[..self.out_len], out).expect("dec");
            self.out_len = 0;
            n
        }
    }

    impl ByteStream for MemPipe {
        type Error = ();
        fn try_read_byte(&mut self) -> Result<Option<u8>, ()> {
            if self.in_pos < self.in_len {
                let b = self.in_buf[self.in_pos];
                self.in_pos += 1;
                Ok(Some(b))
            } else {
                Ok(None)
            }
        }
        fn write_all(&mut self, data: &[u8]) -> Result<(), ()> {
            self.out_buf[self.out_len..self.out_len + data.len()].copy_from_slice(data);
            self.out_len += data.len();
            Ok(())
        }
    }

    struct MockBridge {
        freq_khz: u32,
        last_sent: [u8; 32],
        last_sent_len: usize,
        sl_cfg: SdrLinkWireCfg,
    }

    impl BridgeHandler for MockBridge {
        fn caps(&self) -> RadioCaps {
            RadioCaps {
                target: "esp32s3-mock",
                has_tx: true,
                freq_min_khz: 2_400_000,
                freq_max_khz: 2_483_000,
                rx_rate_hz: 16_000_000,
                tx_rate_hz: 40_000_000,
                max_burst_samples: 16_383,
            }
        }
        fn num_ports(&self) -> u8 {
            2
        }
        fn tune_khz(&mut self, freq_khz: u32) -> Result<(), BridgeStatus> {
            self.freq_khz = freq_khz;
            Ok(())
        }
        fn set_rx_gain_pct(&mut self, _: Option<u8>) -> Result<(), BridgeStatus> {
            Ok(())
        }
        fn scan_spectrum(&mut self, out_q4: &mut [i16; ISM_BINS]) -> Result<(), BridgeStatus> {
            out_q4.fill(-1_200);
            out_q4[75] = -320;
            Ok(())
        }
        fn port_send(
            &mut self,
            port_id: u8,
            _dst: &[u8],
            payload: &[u8],
        ) -> Result<TxReport, BridgeStatus> {
            if port_id >= 2 {
                return Err(BridgeStatus::BadPort);
            }
            self.last_sent[..payload.len()].copy_from_slice(payload);
            self.last_sent_len = payload.len();
            Ok(TxReport {
                acked: true,
                retries: 0,
                rtt_us: 1_250,
                peer_snr_db_q4: Some(288),
            })
        }
        fn port_poll_rx(
            &mut self,
            port_id: u8,
            _budget_us: u32,
            src_out: &mut [u8],
            pay_out: &mut [u8],
        ) -> Result<Option<(usize, usize, RxMeta)>, BridgeStatus> {
            if port_id != 0 {
                return Ok(None);
            }
            src_out[0] = 0x42;
            pay_out[..5].copy_from_slice(b"HELLO");
            Ok(Some((
                1,
                5,
                RxMeta {
                    rssi_dbm: -45,
                    snr_db_q4: 240,
                    cfo_khz: -2,
                    timestamp: sdr_core::SampleTime(0),
                },
            )))
        }
        fn port_stats(&self, port_id: u8) -> Result<LinkStats, BridgeStatus> {
            if port_id >= 2 {
                return Err(BridgeStatus::BadPort);
            }
            Ok(LinkStats {
                tx_ok: 7,
                rx_ok: 3,
                ..LinkStats::default()
            })
        }
        fn port_set_config(
            &mut self,
            port_id: u8,
            proto: ProtoId,
            cfg_bytes: &[u8],
        ) -> Result<(), BridgeStatus> {
            if port_id != 1 || proto != ProtoId::SdrLink {
                return Err(BridgeStatus::WrongProto);
            }
            self.sl_cfg = SdrLinkWireCfg::from_bytes(cfg_bytes).ok_or(BridgeStatus::BadPayload)?;
            Ok(())
        }
        fn port_get_config(
            &self,
            port_id: u8,
            out: &mut [u8],
        ) -> Result<(ProtoId, usize), BridgeStatus> {
            if port_id != 1 {
                return Err(BridgeStatus::BadPort);
            }
            let b = self.sl_cfg.to_bytes();
            out[..b.len()].copy_from_slice(&b);
            Ok((ProtoId::SdrLink, b.len()))
        }
    }

    #[test]
    fn router_dispatches_full_rpc_suite_over_cobs_transport() {
        let mut transport: CobsTransport<MemPipe> = CobsTransport::new(MemPipe::new());
        let mut router = BridgeRouter::new();
        let mut handler = MockBridge {
            freq_khz: 2_475_000,
            last_sent: [0; 32],
            last_sent_len: 0,
            sl_cfg: SdrLinkWireCfg {
                freq_khz: 2_475_000,
                net_id: 0x1337,
                node_addr: 0x0012,
                mcs: 3,
                ack_mode: 1,
                rx_gain: 50,
                tx_amp: 192,
            },
        };
        let mut resp = [0u8; MAX_RPC_FRAME];

        // 1. Caps
        transport
            .stream
            .push_host_frame(&[Opcode::Caps as u8, GLOBAL_PORT, 1]);
        assert!(
            router
                .poll_once(&mut transport, &mut handler)
                .expect("caps")
        );
        let n = transport.stream.take_resp_frame(&mut resp);
        let (hdr, pay) = decode_rpc_header(&resp[..n]).expect("hdr");
        assert_eq!(hdr.opcode, Opcode::CapsResp);
        assert_eq!(pay[1], 2);
        assert_eq!(&pay[18..], b"esp32s3-mock");

        // 2. Send on Port 1
        let mut send_req = [0u8; 16];
        send_req[0] = Opcode::Send as u8;
        send_req[1] = 1;
        send_req[2] = 2;
        send_req[3] = 2; // 2-byte u16 dst
        send_req[4..6].copy_from_slice(&0x0000u16.to_le_bytes());
        send_req[6..10].copy_from_slice(b"DATA");
        transport.stream.push_host_frame(&send_req[..10]);
        assert!(
            router
                .poll_once(&mut transport, &mut handler)
                .expect("send")
        );
        let n = transport.stream.take_resp_frame(&mut resp);
        let (hdr, pay) = decode_rpc_header(&resp[..n]).expect("send resp");
        assert_eq!(hdr.opcode, Opcode::SendResp);
        assert_eq!(pay[0], 1); // acked
        assert_eq!(&handler.last_sent[..handler.last_sent_len], b"DATA");

        // 3. PollRx on Port 0 -> RxEvent
        let mut poll_req = [0u8; 7];
        poll_req[0] = Opcode::PollRx as u8;
        poll_req[1] = 0;
        poll_req[2] = 3;
        poll_req[3..7].copy_from_slice(&10_000u32.to_le_bytes());
        transport.stream.push_host_frame(&poll_req);
        assert!(
            router
                .poll_once(&mut transport, &mut handler)
                .expect("poll")
        );
        let n = transport.stream.take_resp_frame(&mut resp);
        let (hdr, pay) = decode_rpc_header(&resp[..n]).expect("rx ev");
        assert_eq!(hdr.opcode, Opcode::RxEvent);
        assert_eq!(pay[0], 1);
        assert_eq!(pay[1], 0x42);
        assert_eq!(&pay[7..], b"HELLO");

        // 4. ScanSpectrum -> 83 bins
        transport
            .stream
            .push_host_frame(&[Opcode::ScanSpectrum as u8, GLOBAL_PORT, 4]);
        assert!(
            router
                .poll_once(&mut transport, &mut handler)
                .expect("scan")
        );
        let n = transport.stream.take_resp_frame(&mut resp);
        let (hdr, pay) = decode_rpc_header(&resp[..n]).expect("spec");
        assert_eq!(hdr.opcode, Opcode::SpectrumResp);
        assert_eq!(i16::from_le_bytes([pay[75 * 2], pay[75 * 2 + 1]]), -320);

        // 5. SPI 2-phase fixed header roundtrip
        let spi = SpiFrameHeader {
            flags: SpiFrameHeader::FLAG_SLAVE_DATA,
            payload_len: 170,
        };
        assert_eq!(SpiFrameHeader::from_bytes(&spi.to_bytes()), Some(spi));
    }
}
