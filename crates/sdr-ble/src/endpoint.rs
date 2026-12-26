//! Borrow-safe [`PacketEndpoint`] implementation for BLE (`BleEndpoint`),
//! supporting raw BLE 1M/2M advertising & custom PDU TX/RX inside [`sdr_core::RadioMux`].

use sdr_core::{
    BurstAdapter, BurstAdapterState, LinkStats, PacketEndpoint, RxMeta, StreamingRadio,
    StreamingRxModem, TxModem, TxReport,
};

use crate::pdu::{
    ADV_ACCESS_ADDR, ADV_CRC_INIT, AdvPduType, BlePacket, MAX_BLE_PDU_PAYLOAD, build_adv_pdu,
};
use crate::phy::{
    BleModem, BlePhyMode, BleProfile, BleScratch, CH_ADV_37, DEFAULT_BLE_BURST_WORDS,
    ble_channel_khz,
};

/// Strongly typed configuration for [`BleEndpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BleEndpointConfig {
    /// BLE channel index (`0..=39`, e.g. `37=2402`, `38=2426`, `39=2480 MHz`).
    pub channel: u8,
    /// PHY rate (`LE 1M` or `LE 2M`).
    pub phy: BlePhyMode,
    /// 32-bit Access Address (`ADV_ACCESS_ADDR = 0x8E89BED6`).
    pub access_addr: u32,
    /// 24-bit CRC init (`ADV_CRC_INIT = 0x555555`).
    pub crc_init: u32,
    /// Optional RX gain percentage (`None` = AGC).
    pub rx_gain_pct: Option<u8>,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: i16,
}

impl BleEndpointConfig {
    /// Default BLE `LE 1M` advertising configuration on channel `37` (`2402 MHz`).
    #[must_use]
    pub const fn default_adv37() -> Self {
        Self {
            channel: CH_ADV_37,
            phy: BlePhyMode::Le1m,
            access_addr: ADV_ACCESS_ADDR,
            crc_init: ADV_CRC_INIT,
            rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
            tx_amp: 192,
        }
    }

    /// Converts to a [`BleProfile`].
    #[must_use]
    pub const fn to_profile(self) -> BleProfile {
        BleProfile {
            channel: self.channel,
            phy: self.phy,
            access_addr: self.access_addr,
            crc_init: self.crc_init,
            gate: sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM,
        }
    }
}

/// Errors returned by [`BleEndpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BleEndpointError<E> {
    /// Channel outside `0..=39`.
    BadChannel,
    /// Payload exceeds [`MAX_BLE_PDU_PAYLOAD`].
    PayloadTooLarge,
    /// Underlying radio HAL error.
    Radio(E),
}

/// Zero-heap [`PacketEndpoint`] for BLE `LE 1M` / `LE 2M` (`RadioMux`-compatible).
pub struct BleEndpoint<
    const BURST_WORDS: usize = DEFAULT_BLE_BURST_WORDS,
    const MAX_FM: usize = { DEFAULT_BLE_BURST_WORDS / 2 },
> {
    cfg: BleEndpointConfig,
    rx_state: BurstAdapterState<BleScratch<MAX_FM>, BURST_WORDS>,
    stats: LinkStats,
}

impl<const BURST_WORDS: usize, const MAX_FM: usize> BleEndpoint<BURST_WORDS, MAX_FM> {
    /// Creates a new `BleEndpoint` suitable for a `static` / `ConstStaticCell`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)]
    pub const fn new(cfg: BleEndpointConfig) -> Self {
        Self {
            cfg,
            rx_state: BurstAdapterState::new(BleScratch::new()),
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

    /// Mutable access to `BurstAdapterState` (e.g. for noise-floor warmup).
    pub fn rx_state_mut(&mut self) -> &mut BurstAdapterState<BleScratch<MAX_FM>, BURST_WORDS> {
        &mut self.rx_state
    }

    /// Inherent config getter avoiding `Radio` turbofish.
    #[must_use]
    pub const fn endpoint_config(&self) -> BleEndpointConfig {
        self.cfg
    }

    /// Inherent stats getter avoiding `Radio` turbofish.
    #[must_use]
    pub const fn endpoint_stats(&self) -> LinkStats {
        self.stats
    }

    /// Polls for full decoded [`BlePacket`]s (preserving header type, MAC, AD structures).
    pub fn poll_packets<R: StreamingRadio>(
        &mut self,
        radio: &mut R,
        budget_us: u32,
        mut on_pkt: impl FnMut(&BlePacket, RxMeta) -> bool,
    ) -> usize {
        if radio.tune_khz(ble_channel_khz(self.cfg.channel)).is_err() {
            return 0;
        }
        let _ = radio.set_rx_gain_pct(self.cfg.rx_gain_pct);
        let modem: BleModem<MAX_FM> = BleModem;
        let prof = self.cfg.to_profile();
        let adapter: BurstAdapter<BleModem<MAX_FM>, BURST_WORDS> = BurstAdapter::new(modem);
        adapter.reset(&mut self.rx_state);

        let mut count = 0usize;
        let mut keep = true;
        let rx_state = &mut self.rx_state;
        let stats = &mut self.stats;
        radio.stream_rx_iq10(256, budget_us, |raw, _ovr| {
            adapter.push_iq10(prof, raw, rx_state, |pkt, meta| {
                stats.rx_ok = stats.rx_ok.wrapping_add(1);
                stats.last_meta = meta;
                count += 1;
                if keep {
                    keep = on_pkt(pkt, meta);
                }
            });
            keep
        });
        count
    }
}

impl<R: StreamingRadio, const BURST_WORDS: usize, const MAX_FM: usize> PacketEndpoint<R>
    for BleEndpoint<BURST_WORDS, MAX_FM>
{
    /// 6-byte advertiser MAC address (`MSB..LSB`).
    type Addr = [u8; 6];
    type Config = BleEndpointConfig;
    type Error = BleEndpointError<R::Error>;

    fn configure(&mut self, radio: &mut R, cfg: Self::Config) -> Result<(), Self::Error> {
        if cfg.channel > 39 {
            return Err(BleEndpointError::BadChannel);
        }
        self.cfg = cfg;
        radio
            .tune_khz(ble_channel_khz(cfg.channel))
            .map_err(BleEndpointError::Radio)?;
        radio
            .set_rx_gain_pct(cfg.rx_gain_pct)
            .map_err(BleEndpointError::Radio)?;
        Ok(())
    }

    fn config(&self) -> Self::Config {
        self.cfg
    }

    /// Transmits an `ADV_NONCONN_IND` PDU with `dst` as the 6-byte advertiser MAC
    /// and `payload` as raw `AdvData` bytes (legacy BLE advertising limits this to
    /// `<= 31 B`; the endpoint buffer accepts up to `MAX_BLE_PDU_PAYLOAD - 6` = `58 B`).
    fn send(
        &mut self,
        radio: &mut R,
        dst: Self::Addr,
        payload: &[u8],
    ) -> Result<TxReport, Self::Error> {
        if 6 + payload.len() > MAX_BLE_PDU_PAYLOAD {
            return Err(BleEndpointError::PayloadTooLarge);
        }
        radio
            .tune_khz(ble_channel_khz(self.cfg.channel))
            .map_err(BleEndpointError::Radio)?;

        let mut pdu_pay = [0u8; MAX_BLE_PDU_PAYLOAD];
        for i in 0..6 {
            pdu_pay[i] = dst[5 - i];
        }
        pdu_pay[6..6 + payload.len()].copy_from_slice(payload);

        let mut pdu_crc = [0u8; 2 + MAX_BLE_PDU_PAYLOAD + 3];
        let n = build_adv_pdu(
            AdvPduType::AdvNonconnInd,
            true,
            &pdu_pay[..6 + payload.len()],
            self.cfg.crc_init,
            &mut pdu_crc,
        );
        let modem: BleModem<MAX_FM> = BleModem;
        let mut stream = modem.begin_tx(self.cfg.to_profile(), &pdu_crc[..n], self.cfg.tx_amp);
        radio
            .transmit_tx_stream(None, &mut stream)
            .map_err(BleEndpointError::Radio)?;
        self.stats.tx_ok = self.stats.tx_ok.wrapping_add(1);
        Ok(TxReport {
            acked: false,
            retries: 0,
            rtt_us: 0,
            peer_snr_db_q4: None,
        })
    }

    fn poll_rx(
        &mut self,
        radio: &mut R,
        budget_us: u32,
        mut on_msg: impl FnMut(Self::Addr, &[u8], RxMeta) -> bool,
    ) -> usize {
        self.poll_packets(radio, budget_us, |pkt, meta| {
            let mac = pkt.adv_mac().unwrap_or([0; 6]);
            on_msg(mac, pkt.adv_data(), meta)
        })
    }

    fn stats(&self) -> LinkStats {
        self.stats
    }
}
