//! Host-controlled `sdr-bridge` tri-port `RadioMux` binary (`ESP32-S3`).
//!
//! Exposes a zero-heap COBS + CRC-16 binary RPC modem pipe over `UART0` (`921,600` baud
//! by default, or native `USB-Serial-JTAG` when built with `--features bridge-usb-jtag`)
//! driving one shared [`SocRadio`] across three protocol ports:
//! - **Port 0 (`ProtoId::Cc2510`):** TI CC2510 (`250k`, `500k`, `TURBO-1M/2M/4M/10M/20M`)
//! - **Port 1 (`ProtoId::SdrLink`):** Unified `sdr-link` (`MCS 2..=7` MSK + OFDM + AES-128-CCM)
//! - **Port 2 (`ProtoId::Zigbee`):** Full `127 B` IEEE 802.15.4 `250 kbps` O-QPSK DSSS + Imm-ACK
//! - **Global (`ScanSpectrum`):** Real-time 83-bin (`2400..=2482 MHz`) ISM spectrum sweep
//!
//! Works in RX + spectrum-scan mode by default; pass `--features tx` to enable port transmit.

#![no_std]
#![no_main]

#[cfg(not(feature = "bridge-usb-jtag"))]
use esp_hal::uart::Uart;
#[cfg(feature = "bridge-usb-jtag")]
use esp_hal::usb::usb_serial_jtag::{Config as UsbConfig, UsbSerialJtag};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::SocRadio;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_bridge::{
    BridgeHandler, BridgeRouter, BridgeStatus, ByteStream, Cc2510WireCfg, CobsTransport, ProtoId,
    SdrLinkWireCfg, ZigbeeWireCfg,
};
use sdr_cc2510::{Cc2510Endpoint, Cc2510EndpointConfig, Cc2510Profile};
use sdr_core::{
    Complex32, ISM_BINS, ISM_SCAN_HOPS_KHZ, LinkStats, PacketEndpoint, Radio, RadioCaps, RadioMux,
    RxMeta, Spectrum83, TxReport,
};
use sdr_link::{AckMode, ChannelPolicy, LinkConfig, Mcs, SdrLinkEndpoint, SdrLinkEndpointConfig};
use sdr_zigbee::{ZigbeeEndpoint, ZigbeeEndpointConfig};
use static_cell::ConstStaticCell;

// SRAM sizing keeps total `.bss` strictly below hardware `BANK0` (`0x3FCB_0000`).
const CC2510_BURST_WORDS: usize = 6_144;
const LINK_BURST_WORDS: usize = 8_192;
const LINK_MSK_VITERBI: usize = 1_040;
const LINK_OFDM_VITERBI: usize = 1_056;

type PortCc2510 = Cc2510Endpoint<CC2510_BURST_WORDS>;
type PortSdrLink = SdrLinkEndpoint<LINK_BURST_WORDS, LINK_MSK_VITERBI, LINK_OFDM_VITERBI>;

const DEFAULT_NET_ID: u16 = 0x1337;
const DEFAULT_NODE_ADDR: u16 = 0x0012;
const DEFAULT_ZIGBEE_PAN: u16 = 0x1A2B;
const DEFAULT_ZIGBEE_ADDR: u16 = 0x0001;

const fn default_link_cfg() -> SdrLinkEndpointConfig {
    let mut link = LinkConfig::fixed(DEFAULT_NET_ID, DEFAULT_NODE_ADDR, Mcs::Msk2m, 2_475_000);
    link.key = Some(INSECURE_EXAMPLE_AES128_KEY);
    SdrLinkEndpointConfig {
        link,
        initial_mcs: Mcs::Msk2m,
        initial_epoch: 1,
        rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
        tx_amp: 184,
        rx_chunk_words: 256,
    }
}

static PORT0_CC2510: ConstStaticCell<PortCc2510> = ConstStaticCell::new(Cc2510Endpoint::new(
    Cc2510EndpointConfig::default_rf4(DEFAULT_NET_ID),
));
static PORT1_SDR_LINK: ConstStaticCell<PortSdrLink> =
    ConstStaticCell::new(SdrLinkEndpoint::new(default_link_cfg()));
static PORT2_ZIGBEE: ConstStaticCell<ZigbeeEndpoint> = ConstStaticCell::new(ZigbeeEndpoint::new(
    ZigbeeEndpointConfig::default_ch26(DEFAULT_ZIGBEE_PAN, DEFAULT_ZIGBEE_ADDR),
));
static ROUTER: ConstStaticCell<BridgeRouter> = ConstStaticCell::new(BridgeRouter::new());

#[cfg(not(feature = "bridge-usb-jtag"))]
struct UartByteStream<'a, 'd> {
    uart: &'a mut Uart<'d, esp_hal::Blocking>,
}

#[cfg(not(feature = "bridge-usb-jtag"))]
impl ByteStream for UartByteStream<'_, '_> {
    type Error = ();

    fn try_read_byte(&mut self) -> Result<Option<u8>, Self::Error> {
        if !self.uart.read_ready() {
            return Ok(None);
        }
        let mut b = [0u8; 1];
        match self.uart.read(&mut b) {
            Ok(1) => Ok(Some(b[0])),
            _ => Ok(None),
        }
    }

    fn write_all(&mut self, mut data: &[u8]) -> Result<(), Self::Error> {
        while !data.is_empty() {
            match self.uart.write(data) {
                Ok(n) if n > 0 => data = &data[n..],
                _ => return Err(()),
            }
        }
        Ok(())
    }
}

#[cfg(feature = "bridge-usb-jtag")]
struct UsbJtagByteStream<'d> {
    usb: UsbSerialJtag<'d, esp_hal::Blocking>,
}

#[cfg(feature = "bridge-usb-jtag")]
impl ByteStream for UsbJtagByteStream<'_> {
    type Error = ();

    fn try_read_byte(&mut self) -> Result<Option<u8>, Self::Error> {
        if !self.usb.read_ready() {
            return Ok(None);
        }
        let mut b = [0u8; 1];
        match self.usb.read_buffered(&mut b) {
            Ok(1) => Ok(Some(b[0])),
            _ => Ok(None),
        }
    }

    fn write_all(&mut self, mut data: &[u8]) -> Result<(), Self::Error> {
        while !data.is_empty() {
            match self.usb.write(data) {
                Ok(n) if n > 0 => data = &data[n..],
                _ => return Err(()),
            }
        }
        self.usb.flush().map_err(|_| ())
    }
}

fn cc2510_profile_from_id(id: u8) -> Option<Cc2510Profile> {
    match id {
        0 => Some(Cc2510Profile::Gfsk250k),
        1 => Some(Cc2510Profile::Msk500k),
        2 => Some(Cc2510Profile::Turbo1m),
        3 => Some(Cc2510Profile::Turbo2m),
        4 => Some(Cc2510Profile::Turbo4m),
        5 => Some(Cc2510Profile::Turbo10m),
        6 => Some(Cc2510Profile::Turbo20m),
        _ => None,
    }
}

const fn cc2510_profile_to_id(p: Cc2510Profile) -> u8 {
    match p {
        Cc2510Profile::Gfsk250k => 0,
        Cc2510Profile::Msk500k => 1,
        Cc2510Profile::Turbo1m => 2,
        Cc2510Profile::Turbo2m => 3,
        Cc2510Profile::Turbo4m => 4,
        Cc2510Profile::Turbo10m => 5,
        Cc2510Profile::Turbo20m => 6,
    }
}

struct MuxBridgeHandler<'a> {
    mux: RadioMux<SocRadio, &'a mut PortCc2510, &'a mut PortSdrLink>,
    port_c: &'a mut ZigbeeEndpoint,
    spec: Spectrum83,
}

impl BridgeHandler for MuxBridgeHandler<'_> {
    fn caps(&self) -> RadioCaps {
        self.mux.radio.caps()
    }

    fn num_ports(&self) -> u8 {
        3
    }

    fn tune_khz(&mut self, freq_khz: u32) -> Result<(), BridgeStatus> {
        self.mux
            .radio
            .tune_khz(freq_khz)
            .map_err(|_| BridgeStatus::RadioError)
    }

    fn set_rx_gain_pct(&mut self, pct: Option<u8>) -> Result<(), BridgeStatus> {
        self.mux
            .radio
            .set_rx_gain_pct(pct)
            .map_err(|_| BridgeStatus::RadioError)
    }

    fn scan_spectrum(&mut self, out_q4: &mut [i16; ISM_BINS]) -> Result<(), BridgeStatus> {
        self.spec.clear();
        let mut fft_buf = [Complex32::ZERO; 64];
        for &lo_khz in &ISM_SCAN_HOPS_KHZ {
            let _ = self.mux.radio.fast_tune_khz(lo_khz);
            if let Ok(raw) = self.mux.radio.capture_raw(1_024) {
                self.spec
                    .accumulate_capture_iq10_with(Esp32S3Pie, lo_khz, raw, &mut fft_buf);
            }
        }
        *out_q4 = self.spec.power_db_q4;
        let _ = self
            .mux
            .radio
            .tune_khz(self.mux.port_b.endpoint_config().freq_khz());
        Ok(())
    }

    fn port_send(
        &mut self,
        port_id: u8,
        dst_bytes: &[u8],
        payload: &[u8],
    ) -> Result<TxReport, BridgeStatus> {
        match port_id {
            0 => {
                if dst_bytes.len() != 1 {
                    return Err(BridgeStatus::BadPayload);
                }
                self.mux
                    .send_a(dst_bytes[0], payload)
                    .map_err(|_| BridgeStatus::LinkFailed)
            }
            1 => {
                if dst_bytes.len() != 2 {
                    return Err(BridgeStatus::BadPayload);
                }
                let dst = u16::from_le_bytes([dst_bytes[0], dst_bytes[1]]);
                self.mux
                    .port_b
                    .send_with(Esp32S3Pie, &mut self.mux.radio, dst, payload)
                    .map_err(|_| BridgeStatus::LinkFailed)
            }
            2 => {
                if dst_bytes.len() != 2 {
                    return Err(BridgeStatus::BadPayload);
                }
                let dst = u16::from_le_bytes([dst_bytes[0], dst_bytes[1]]);
                self.port_c
                    .send(&mut self.mux.radio, dst, payload)
                    .map_err(|_| BridgeStatus::LinkFailed)
            }
            _ => Err(BridgeStatus::BadPort),
        }
    }

    fn port_poll_rx(
        &mut self,
        port_id: u8,
        budget_us: u32,
        src_out: &mut [u8],
        pay_out: &mut [u8],
    ) -> Result<Option<(usize, usize, RxMeta)>, BridgeStatus> {
        match port_id {
            0 => Ok(self.mux.recv_a(budget_us, pay_out).map(|(addr, n, meta)| {
                src_out[0] = addr;
                (1, n, meta)
            })),
            1 => {
                let mut found: Option<(u16, usize, RxMeta)> = None;
                self.mux.port_b.poll_rx_with(
                    Esp32S3Pie,
                    &mut self.mux.radio,
                    budget_us,
                    |src, pay, meta| {
                        let n = pay.len().min(pay_out.len());
                        pay_out[..n].copy_from_slice(&pay[..n]);
                        found = Some((src, n, meta));
                        false
                    },
                );
                Ok(found.map(|(addr, n, meta)| {
                    src_out[0..2].copy_from_slice(&addr.to_le_bytes());
                    (2, n, meta)
                }))
            }
            2 => {
                let mut found: Option<(u16, usize, RxMeta)> = None;
                self.port_c
                    .poll_rx(&mut self.mux.radio, budget_us, |src, pay, meta| {
                        let n = pay.len().min(pay_out.len());
                        pay_out[..n].copy_from_slice(&pay[..n]);
                        found = Some((src, n, meta));
                        false
                    });
                Ok(found.map(|(addr, n, meta)| {
                    src_out[0..2].copy_from_slice(&addr.to_le_bytes());
                    (2, n, meta)
                }))
            }
            _ => Err(BridgeStatus::BadPort),
        }
    }

    fn port_stats(&self, port_id: u8) -> Result<LinkStats, BridgeStatus> {
        match port_id {
            0 => Ok(self.mux.port_a.endpoint_stats()),
            1 => Ok(self.mux.port_b.endpoint_stats()),
            2 => Ok(self.port_c.endpoint_stats()),
            _ => Err(BridgeStatus::BadPort),
        }
    }

    fn port_set_config(
        &mut self,
        port_id: u8,
        proto: ProtoId,
        cfg_bytes: &[u8],
    ) -> Result<(), BridgeStatus> {
        match (port_id, proto) {
            (0, ProtoId::Cc2510) => {
                let w = Cc2510WireCfg::from_bytes(cfg_bytes).ok_or(BridgeStatus::BadPayload)?;
                let profile =
                    cc2510_profile_from_id(w.profile_id).ok_or(BridgeStatus::BadPayload)?;
                let cfg = Cc2510EndpointConfig {
                    channel: w.channel,
                    profile,
                    sync16: w.sync16,
                    network_id: w.net_id,
                    rx_gain_pct: if w.rx_gain == 0xFF {
                        None
                    } else {
                        Some(w.rx_gain)
                    },
                    tx_amp: i16::from(w.tx_amp),
                    rx_chunk_words: 256,
                };
                self.mux
                    .port_a
                    .configure(&mut self.mux.radio, cfg)
                    .map_err(|_| BridgeStatus::RadioError)
            }
            (1, ProtoId::SdrLink) => {
                let w = SdrLinkWireCfg::from_bytes(cfg_bytes).ok_or(BridgeStatus::BadPayload)?;
                let mcs = Mcs::from_u8(w.mcs);
                if mcs.is_css() {
                    return Err(BridgeStatus::BadPayload);
                }
                let mut cur = self.mux.port_b.endpoint_config();
                cur.link.net_id = w.net_id;
                cur.link.node_addr = w.node_addr;
                cur.link.channel_policy = ChannelPolicy::Fixed(w.freq_khz);
                cur.link.mcs_policy = sdr_link::McsPolicy::Fixed(mcs);
                cur.link.ack_mode = match w.ack_mode {
                    0 => AckMode::None,
                    1 => AckMode::Immediate,
                    n => AckMode::SackWindow(n.min(16)),
                };
                cur.initial_mcs = mcs;
                cur.rx_gain_pct = if w.rx_gain == 0xFF {
                    None
                } else {
                    Some(w.rx_gain)
                };
                cur.tx_amp = i16::from(w.tx_amp);
                self.mux
                    .port_b
                    .configure(&mut self.mux.radio, cur)
                    .map_err(|_| BridgeStatus::RadioError)
            }
            (2, ProtoId::Zigbee) => {
                let w = ZigbeeWireCfg::from_bytes(cfg_bytes).ok_or(BridgeStatus::BadPayload)?;
                let cfg = ZigbeeEndpointConfig {
                    channel: w.channel,
                    pan_id: w.pan_id,
                    short_addr: w.short_addr,
                    auto_ack: cfg!(feature = "tx") && w.auto_ack != 0,
                    max_retries: 3,
                    rx_gain_pct: if w.rx_gain == 0xFF {
                        None
                    } else {
                        Some(w.rx_gain)
                    },
                    tx_amp: i16::from(w.tx_amp),
                };
                self.port_c
                    .configure(&mut self.mux.radio, cfg)
                    .map_err(|_| BridgeStatus::RadioError)
            }
            (0..=2, _) => Err(BridgeStatus::WrongProto),
            _ => Err(BridgeStatus::BadPort),
        }
    }

    fn port_get_config(
        &self,
        port_id: u8,
        out: &mut [u8],
    ) -> Result<(ProtoId, usize), BridgeStatus> {
        match port_id {
            0 => {
                let c = self.mux.port_a.endpoint_config();
                let w = Cc2510WireCfg {
                    channel: c.channel,
                    profile_id: cc2510_profile_to_id(c.profile),
                    sync16: c.sync16,
                    net_id: c.network_id,
                    rx_gain: c.rx_gain_pct.unwrap_or(0xFF),
                    tx_amp: c.tx_amp.clamp(1, 240) as u8,
                };
                let b = w.to_bytes();
                out[..b.len()].copy_from_slice(&b);
                Ok((ProtoId::Cc2510, b.len()))
            }
            1 => {
                let c = self.mux.port_b.endpoint_config();
                let w = SdrLinkWireCfg {
                    freq_khz: c.freq_khz(),
                    net_id: c.link.net_id,
                    node_addr: c.link.node_addr,
                    mcs: self.mux.port_b.controller().current_mcs().as_u8(),
                    ack_mode: match c.link.ack_mode {
                        AckMode::None => 0,
                        AckMode::Immediate => 1,
                        AckMode::SackWindow(n) => n,
                    },
                    rx_gain: c.rx_gain_pct.unwrap_or(0xFF),
                    tx_amp: c.tx_amp.clamp(1, 240) as u8,
                };
                let b = w.to_bytes();
                out[..b.len()].copy_from_slice(&b);
                Ok((ProtoId::SdrLink, b.len()))
            }
            2 => {
                let c = self.port_c.endpoint_config();
                let w = ZigbeeWireCfg {
                    channel: c.channel,
                    pan_id: c.pan_id,
                    short_addr: c.short_addr,
                    auto_ack: u8::from(c.auto_ack),
                    rx_gain: c.rx_gain_pct.unwrap_or(0xFF),
                    tx_amp: c.tx_amp.clamp(1, 240) as u8,
                };
                let b = w.to_bytes();
                out[..b.len()].copy_from_slice(&b);
                Ok((ProtoId::Zigbee, b.len()))
            }
            _ => Err(BridgeStatus::BadPort),
        }
    }
}

fn serve_bridge<S: ByteStream>(mut radio: SocRadio, mut stream: S) -> ! {
    let port0 = PORT0_CC2510.take();
    let port1 = PORT1_SDR_LINK.take();
    let port2 = PORT2_ZIGBEE.take();
    let router = ROUTER.take();

    // Warm up shared BurstExtractor noise floors (~1 ms).
    let mut warm_chunks = 0u32;
    radio.stream_gapless(256, |raw, _| {
        port0.rx_state_mut().extractor.push_chunk(
            raw,
            sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM,
            |_| {},
        );
        port1.extractor_mut().push_chunk(
            raw,
            sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM,
            |_| {},
        );
        warm_chunks += 1;
        warm_chunks < 64
    });

    // Emit a single `0x00` COBS delimiter so the host syncs cleanly after boot text.
    let _ = stream.write_all(&[0x00]);

    let mut handler = MuxBridgeHandler {
        mux: RadioMux::new(radio, port0, port1),
        port_c: port2,
        spec: Spectrum83::new(),
    };
    let mut transport: CobsTransport<S> = CobsTransport::new(stream);

    loop {
        let _ = router.poll_once(&mut transport, &mut handler);
    }
}

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig {
        app_name: "bridge",
        freq_khz: 2_475_000,
        rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
        uart_baud: if cfg!(feature = "bridge-usb-jtag") {
            115_200
        } else {
            921_600
        },
        enable_uart_rx: !cfg!(feature = "bridge-usb-jtag"),
    });
    warn_example_key(&mut ctx.uart);

    #[cfg(not(feature = "bridge-usb-jtag"))]
    serve_bridge(
        ctx.radio,
        UartByteStream {
            uart: &mut ctx.uart,
        },
    );

    #[cfg(feature = "bridge-usb-jtag")]
    {
        let usb = UsbSerialJtag::new(ctx.usb_device, ctx.gpio20, ctx.gpio19, UsbConfig::default())
            .expect("USB-JTAG init");
        serve_bridge(ctx.radio, UsbJtagByteStream { usb });
    }
}
