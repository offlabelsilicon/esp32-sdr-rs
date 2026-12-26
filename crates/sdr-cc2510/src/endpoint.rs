//! Borrow-safe [`PacketEndpoint`] implementation for TI CC2510 / RF4 packet radio,
//! compatible with [`sdr_core::RadioMux`].

use sdr_core::dsp::BurstGateConfig;
use sdr_core::{
    BurstAdapter, BurstAdapterState, LinkStats, PacketEndpoint, RxMeta, StreamingRadio,
    StreamingRxModem, TxModem, TxReport,
};

use crate::phy::{
    Cc2510Modem, Cc2510ModemProfile, Cc2510Profile, Cc2510Scratch, DEFAULT_CH, DEFAULT_SYNC16,
    MAX_AIR_BYTES, MAX_PAYLOAD, build_air_bytes,
};

/// Strongly typed configuration for [`Cc2510Endpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cc2510EndpointConfig {
    /// 1 MHz ISM channel index (`0..=81` -> `2400..=2481 MHz`).
    pub channel: u8,
    /// Modulation rate profile (`Gfsk250k`, `Msk500k`, `Turbo1m`, `Turbo2m`, `Turbo4m`).
    pub profile: Cc2510Profile,
    /// 16-bit sync word (default `0xD391`).
    pub sync16: u16,
    /// 16-bit little-endian network ID.
    pub network_id: u16,
    /// Optional RX gain percentage (`None` = AGC).
    pub rx_gain_pct: Option<u8>,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: i16,
    /// Circular RX chunk size in `16 MS/s` words (`256` low-latency, `1_024` bulk).
    pub rx_chunk_words: usize,
}

impl Cc2510EndpointConfig {
    /// Default RF4 `TURBO-1M` configuration on channel `75` (`2475 MHz`).
    #[must_use]
    pub const fn default_rf4(network_id: u16) -> Self {
        Self {
            channel: DEFAULT_CH,
            profile: Cc2510Profile::Turbo1m,
            sync16: DEFAULT_SYNC16,
            network_id,
            rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
            tx_amp: 192,
            rx_chunk_words: 256,
        }
    }
}

/// Errors returned by [`Cc2510Endpoint`] operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cc2510EndpointError<E> {
    /// Payload exceeds [`MAX_PAYLOAD`] (`64 B`).
    PayloadTooLarge,
    /// Underlying radio HAL error.
    Radio(E),
}

/// Zero-heap [`PacketEndpoint`] for TI CC2510 / RF4 (`RadioMux`-compatible).
///
/// Parameterized by `BURST_WORDS` (default `8_192` = `32 KiB`) so each firmware
/// target controls its exact `.bss` footprint.
pub struct Cc2510Endpoint<const BURST_WORDS: usize = 8_192> {
    cfg: Cc2510EndpointConfig,
    rx_state: BurstAdapterState<Cc2510Scratch, BURST_WORDS>,
    stats: LinkStats,
}

impl<const BURST_WORDS: usize> Cc2510Endpoint<BURST_WORDS> {
    /// Creates a new `Cc2510Endpoint` suitable for a `static` / `ConstStaticCell`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` placement via ConstStaticCell.
    pub const fn new(cfg: Cc2510EndpointConfig) -> Self {
        Self {
            cfg,
            rx_state: BurstAdapterState::new(Cc2510Scratch::new()),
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

    /// Returns the underlying `BurstAdapterState` for noise-floor warmup if desired.
    pub fn rx_state_mut(&mut self) -> &mut BurstAdapterState<Cc2510Scratch, BURST_WORDS> {
        &mut self.rx_state
    }

    /// Returns the active endpoint configuration (inherent helper avoiding `Radio` turbofish).
    #[must_use]
    pub const fn endpoint_config(&self) -> Cc2510EndpointConfig {
        self.cfg
    }

    /// Returns cumulative link statistics (inherent helper avoiding `Radio` turbofish).
    #[must_use]
    pub const fn endpoint_stats(&self) -> LinkStats {
        self.stats
    }
}

impl<R: StreamingRadio, const BURST_WORDS: usize> PacketEndpoint<R>
    for Cc2510Endpoint<BURST_WORDS>
{
    type Addr = u8;
    type Config = Cc2510EndpointConfig;
    type Error = Cc2510EndpointError<R::Error>;

    fn configure(&mut self, radio: &mut R, cfg: Self::Config) -> Result<(), Self::Error> {
        self.cfg = cfg;
        radio
            .tune_khz(Cc2510Profile::channel_khz(cfg.channel))
            .map_err(Cc2510EndpointError::Radio)?;
        radio
            .set_rx_gain_pct(cfg.rx_gain_pct)
            .map_err(Cc2510EndpointError::Radio)?;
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
        if payload.len() > MAX_PAYLOAD {
            return Err(Cc2510EndpointError::PayloadTooLarge);
        }
        radio
            .tune_khz(Cc2510Profile::channel_khz(self.cfg.channel))
            .map_err(Cc2510EndpointError::Radio)?;
        let mut air = [0u8; MAX_AIR_BYTES];
        let n_air = build_air_bytes(self.cfg.sync16, dst, self.cfg.network_id, payload, &mut air);
        if n_air == 0 {
            return Err(Cc2510EndpointError::PayloadTooLarge);
        }
        let prof = Cc2510ModemProfile {
            phy: self.cfg.profile,
            sync16: self.cfg.sync16,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        };
        let mut stream = Cc2510Modem.begin_tx(prof, &air[..n_air], self.cfg.tx_amp);
        radio
            .transmit_tx_stream(None, &mut stream)
            .map_err(Cc2510EndpointError::Radio)?;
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
        if radio
            .tune_khz(Cc2510Profile::channel_khz(self.cfg.channel))
            .is_err()
        {
            return 0;
        }
        let _ = radio.set_rx_gain_pct(self.cfg.rx_gain_pct);
        let prof = Cc2510ModemProfile {
            phy: self.cfg.profile,
            sync16: self.cfg.sync16,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        };
        let adapter: BurstAdapter<Cc2510Modem, BURST_WORDS> = BurstAdapter::new(Cc2510Modem);
        adapter.reset(&mut self.rx_state);

        let mut decoded = 0usize;
        let mut keep_going = true;
        let net_id = self.cfg.network_id;
        let rx_state = &mut self.rx_state;
        let stats = &mut self.stats;
        radio.stream_rx_iq10(self.cfg.rx_chunk_words.max(256), budget_us, |raw, _ovr| {
            adapter.push_iq10(prof, raw, rx_state, |pkt, meta| {
                if !keep_going {
                    return;
                }
                if net_id == 0 || pkt.network_id == net_id {
                    decoded += 1;
                    stats.rx_ok = stats.rx_ok.wrapping_add(1);
                    stats.last_meta = meta;
                    if !on_msg(pkt.addr, pkt.payload_bytes(), meta) {
                        keep_going = false;
                    }
                }
            });
            keep_going
        });
        decoded
    }

    fn stats(&self) -> LinkStats {
        self.stats
    }
}
