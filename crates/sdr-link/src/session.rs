//! Split-phase, symmetric, `#![no_std]` full-duplex packet-radio session engine
//! ([`LinkSession`]) built on top of [`LinkController`], [`SackTxWindow`], and [`SackRxWindow`].
//!
//! Decouples MAC state (CSMA backoff, SACK TXOP burst coalescing, selective ARQ,
//! bilateral negotiated `McsPolicy::Auto` + CSA, `T_lost` anchor fallback, and idle
//! keepalive probes) from any specific radio HAL, core layout, or transport:
//! - Dual-core firmware runs RF DMA/CCA/TX on Core 0 and [`LinkSession`] + PIE DSP +
//!   HW AES on Core 1.
//! - Single-core firmware or deterministic host RF simulators drive the exact same
//!   [`LinkSession::on_rx_frame`] / [`LinkSession::poll_action`] loop.

use sdr_core::{DspAccel, RxMeta, ScalarDsp};

use crate::frame::{
    BASE_HDR_LEN, BROADCAST_ADDR, CRC_LEN, CsaExt, FrameFlags, LinkFrame, LinkHeader, MAX_WIRE_LEN,
    MIC_LEN, Mcs, SNR_UNKNOWN, encode_frame_with,
};
use crate::link::{
    AckMode, LinkConfig, LinkController, LinkNonceError, SackRxWindow, SackTxWindow,
};

/// Default per-slot wire capacity for [`LinkSession`] (`680 B`, fitting `1280 B` IP + 6 B SAR
/// in exactly 2 encrypted OFDM-64QAM/16QAM frames while staying within one 16,384-word TX bank).
pub const DEFAULT_SESSION_MAX_WIRE: usize = 680;

/// Default queued TX frame slots inside [`LinkSession`].
pub const DEFAULT_SESSION_TX_SLOTS: usize = 8;

/// Errors returned by [`LinkSession::enqueue_tx`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SessionTxError {
    /// TX queue has no free slots.
    QueueFull,
    /// Payload exceeds the session's static wire capacity or current active MCS budget.
    PayloadTooLarge,
}

/// Runtime policy & target-buffer sizing passed by higher layers into [`LinkSession`].
///
/// Separates **PHY wire ceiling** (`1,023 B`), **target static `.bss` capacity**
/// (`MAX_WIRE` / `TX_SLOTS` const generics), and **higher-layer runtime policy**
/// (`max_airtime_us`, `rx_burst_cap_words`, `max_payload_cap`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkSessionConfig {
    /// Core `sdr-link` MAC, MCS, ACK, channel, and optional AES-128-CCM settings.
    pub link: LinkConfig,
    /// Remote peer 16-bit node address (`ROOT_ADDR` or peer node ID).
    pub peer_addr: u16,
    /// Initial MCS tier (clamped to `link.mcs_bounds()`; start at anchor `min_mcs` for Auto).
    pub initial_mcs: Mcs,
    /// Initial monotonic AES-CCM session/reboot epoch.
    pub initial_epoch: u32,
    /// Caller-chosen per-frame airtime budget in microseconds (`0` = uncapped by airtime).
    pub max_airtime_us: u32,
    /// Peer's RX burst capture buffer length in baseband words (`0` = uncapped).
    /// When `predecimated_rx` is `true`, words are at the tier's decimated baseband rate
    /// (`16 / mcs.rx_decim()` MS/s); otherwise at raw `16 MS/s`.
    pub rx_burst_cap_words: usize,
    /// Whether the receiver pre-decimates `Msk1mFec` (`4:1`) / `Msk2m` (`2:1`) before buffering.
    pub predecimated_rx: bool,
    /// Optional explicit higher-layer payload byte cap (`0` = uncapped).
    pub max_payload_cap: usize,
    /// Maximum frames coalesced into a single SACK TXOP burst (`1..=TX_SLOTS`, clamped to `<= 16`).
    pub tx_burst_max: u8,
    /// Minimum inter-frame gap in microseconds between back-to-back burst frames (`0` = derive).
    pub burst_ifg_us: u32,
    /// Whether this target runs dual-core overlapped RX (shortens derived burst IFG and timeouts).
    pub dual_core_rx: bool,
}

impl LinkSessionConfig {
    /// Returns a sensible default dual-core adaptive packet-radio configuration
    /// (`MCS 2..=7` `Msk1mFec..=Ofdm64Qam`, SACK window 4, caller-bounded airtime).
    #[must_use]
    pub const fn dual_core_adaptive(
        net_id: u16,
        node_addr: u16,
        peer_addr: u16,
        initial_epoch: u32,
    ) -> Self {
        let mut link = LinkConfig::auto_full(net_id, node_addr);
        link.mcs_policy = crate::link::McsPolicy::Auto {
            min: Mcs::Msk1mFec,
            max: Mcs::Ofdm64Qam,
        };
        link.ack_mode = AckMode::SackWindow(4);
        link.max_retries = 3;
        link.up_streak_threshold = 4;
        Self {
            link,
            peer_addr,
            initial_mcs: Mcs::Msk1mFec,
            initial_epoch,
            // 1,600 us airtime allows ~660 B wire on OFDM-64QAM/16QAM (~360/620 us),
            // ~340 B on MSK-4M, ~250 B on MSK-2M, and ~100 B on MSK-1M-FEC.
            max_airtime_us: 1_600,
            rx_burst_cap_words: 16_384,
            predecimated_rx: false,
            max_payload_cap: 0,
            tx_burst_max: 4,
            burst_ifg_us: 0,
            dual_core_rx: true,
        }
    }
}

/// Snapshot of live radio/MAC telemetry exported to hosts or diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkTelemetry {
    /// Currently negotiated active MCS tier.
    pub current_mcs: Mcs,
    /// Active 1 MHz ISM channel index (`0..=82`).
    pub active_ch: u8,
    /// Active LO frequency in kHz.
    pub active_freq_khz: u32,
    /// Last measured local RX SNR in whole dB (`SNR_UNKNOWN` if none).
    pub local_snr_db: i8,
    /// Last peer-reported RX SNR in whole dB (`SNR_UNKNOWN` if none).
    pub peer_snr_db: i8,
    /// Maximum safe user payload bytes for the current MCS and configured budgets.
    pub active_max_payload: u16,
    /// Free TX queue slots currently available (`0..=TX_SLOTS`).
    pub tx_credits: u8,
    /// Cumulative acknowledged TX frames.
    pub tx_ok: u32,
    /// Cumulative TX retransmissions.
    pub tx_retries: u32,
    /// Cumulative dropped TX frames after exhausting `max_retries`.
    pub tx_fail: u32,
    /// Cumulative valid RX frames.
    pub rx_ok: u32,
    /// Last measured round-trip time in microseconds.
    pub last_rtt_us: u32,
    /// Count of committed MCS transitions.
    pub mcs_shifts: u32,
    /// Count of bilateral anchor/home-channel fallbacks triggered by timeout or `T_lost`.
    pub anchor_fallbacks: u32,
    /// Count of CSMA channel-busy TX deferrals.
    pub csma_defers: u32,
}

/// Action returned by [`LinkSession::poll_action`] for the radio driver to execute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SessionAction {
    /// Nothing to transmit or retune right now; keep listening.
    Idle,
    /// Frequency or MCS changed (`MCS_COMMIT`, `CSA`, or `T_lost` fallback); reconfigure RF/RX.
    Retune {
        /// New LO frequency in kHz.
        freq_khz: u32,
        /// New active MCS tier.
        mcs: Mcs,
    },
    /// Transmit the serialized wire frame stored in `wire_out[..len]` on `mcs`.
    TxFrame {
        /// Wire frame length in bytes written into `wire_out`.
        len: usize,
        /// MCS to modulate with.
        mcs: Mcs,
        /// `true` for immediate ACK/SACK replies (bypass CSMA backoff).
        is_ack: bool,
        /// `true` when additional frames follow immediately in this SACK burst.
        more_in_burst: bool,
        /// Inter-frame gap in microseconds to wait after TX before the next burst frame.
        ifg_us: u32,
    },
    /// Nonce epoch needs durable reservation before encrypted TX can continue.
    NonceError(LinkNonceError),
}

struct TxQueueSlot<const MAX_WIRE: usize> {
    len: u16,
    data: [u8; MAX_WIRE],
}

impl<const MAX_WIRE: usize> TxQueueSlot<MAX_WIRE> {
    const fn new() -> Self {
        Self {
            len: 0,
            data: [0; MAX_WIRE],
        }
    }
}

#[derive(Clone, Copy)]
enum PendingReply {
    Ack {
        hdr: LinkHeader,
        payload: [u8; 2],
        commit_mcs: Option<Mcs>,
        commit_csa: Option<CsaExt>,
    },
    Sack {
        hdr: LinkHeader,
        payload: [u8; 4],
        commit_mcs: Option<Mcs>,
        commit_csa: Option<CsaExt>,
    },
}

#[derive(Clone, Copy)]
enum TxInFlight {
    None,
    Single {
        hdr: LinkHeader,
        /// `true` for 0-byte internal keepalive probe (not popped from user queue).
        is_keepalive: bool,
        tx_sent_us: u64,
        deadline_us: u64,
        retries_used: u8,
        need_tx: bool,
    },
    SackBurst {
        win: SackTxWindow,
        pending_tx_mask: u16,
        tx_sent_us: u64,
        deadline_us: u64,
        retries_used: u8,
    },
}

/// Zero-heap, `#![no_std]` split-phase symmetric packet-radio MAC/link session.
pub struct LinkSession<
    const MAX_WIRE: usize = DEFAULT_SESSION_MAX_WIRE,
    const TX_SLOTS: usize = DEFAULT_SESSION_TX_SLOTS,
> {
    cfg: LinkSessionConfig,
    ctrl: LinkController,
    tx_ring: [TxQueueSlot<MAX_WIRE>; TX_SLOTS],
    tx_head: usize,
    tx_count: usize,
    in_flight: TxInFlight,
    pending_reply: Option<PendingReply>,
    pending_retune: bool,
    sack_rx: SackRxWindow,
    in_rx_sack_burst: bool,
    rx_sack_peer: u16,
    rx_sack_last_meta: RxMeta,
    rx_sack_last_hint: Option<Mcs>,
    rx_sack_last_peer_snr: i8,
    rx_sack_last_csa: Option<CsaExt>,
    rx_sack_flush_us: u64,
    ever_heard_peer: bool,
    last_rx_us: u64,
    last_tx_us: u64,
    csma_ready_us: u64,
    csma_backoff_exp: u8,
    consec_tx_fails: u8,
    prng: u32,
    mcs_shifts: u32,
    anchor_fallbacks: u32,
    csma_defers: u32,
}

impl<const MAX_WIRE: usize, const TX_SLOTS: usize> LinkSession<MAX_WIRE, TX_SLOTS> {
    /// Creates a new `LinkSession` suitable for a `static` / `ConstStaticCell` (`.bss`).
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` or host-boxed daemon.
    pub const fn new(cfg: LinkSessionConfig) -> Self {
        const {
            assert!(
                MAX_WIRE >= BASE_HDR_LEN + 6 + MIC_LEN + CRC_LEN + 16 && MAX_WIRE <= MAX_WIRE_LEN,
                "LinkSession MAX_WIRE must be within protocol bounds"
            );
            assert!(
                TX_SLOTS >= 1 && TX_SLOTS <= 16,
                "LinkSession TX_SLOTS must be in 1..=16"
            );
        }
        let seed = ((cfg.link.node_addr as u32) << 16) ^ (cfg.link.net_id as u32) ^ 0xA53C_91E7;
        Self {
            ctrl: LinkController::new(cfg.link, cfg.initial_mcs, cfg.initial_epoch),
            cfg,
            tx_ring: [const { TxQueueSlot::new() }; TX_SLOTS],
            tx_head: 0,
            tx_count: 0,
            in_flight: TxInFlight::None,
            pending_reply: None,
            pending_retune: false,
            sack_rx: SackRxWindow::new(),
            in_rx_sack_burst: false,
            rx_sack_peer: 0,
            rx_sack_last_meta: RxMeta {
                rssi_dbm: 0,
                snr_db_q4: 0,
                cfo_khz: 0,
                timestamp: sdr_core::SampleTime(0),
            },
            rx_sack_last_hint: None,
            rx_sack_last_peer_snr: SNR_UNKNOWN,
            rx_sack_last_csa: None,
            rx_sack_flush_us: 0,
            ever_heard_peer: false,
            last_rx_us: 0,
            last_tx_us: 0,
            csma_ready_us: 0,
            csma_backoff_exp: 0,
            consec_tx_fails: 0,
            prng: if seed == 0 { 0x1337_BEEF } else { seed },
            mcs_shifts: 0,
            anchor_fallbacks: 0,
            csma_defers: 0,
        }
    }

    /// Reinitializes this session in place with `cfg` (zero stack allocation of `LinkSession`).
    pub fn reset(&mut self, cfg: LinkSessionConfig) {
        let seed = (u32::from(cfg.link.node_addr) << 16) ^ u32::from(cfg.link.net_id) ^ 0xA53C_91E7;
        self.ctrl = LinkController::new(cfg.link, cfg.initial_mcs, cfg.initial_epoch);
        self.cfg = cfg;
        self.tx_head = 0;
        self.tx_count = 0;
        self.in_flight = TxInFlight::None;
        self.pending_reply = None;
        self.pending_retune = false;
        self.sack_rx.clear();
        self.in_rx_sack_burst = false;
        self.rx_sack_peer = 0;
        self.rx_sack_last_hint = None;
        self.rx_sack_last_peer_snr = SNR_UNKNOWN;
        self.rx_sack_last_csa = None;
        self.rx_sack_flush_us = 0;
        self.ever_heard_peer = false;
        self.last_rx_us = 0;
        self.last_tx_us = 0;
        self.csma_ready_us = 0;
        self.csma_backoff_exp = 0;
        self.consec_tx_fails = 0;
        self.prng = if seed == 0 { 0x1337_BEEF } else { seed };
        self.mcs_shifts = 0;
        self.anchor_fallbacks = 0;
        self.csma_defers = 0;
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

    /// Returns the active MCS tier.
    #[must_use]
    pub const fn current_mcs(&self) -> Mcs {
        self.ctrl.current_mcs()
    }

    /// Returns the active LO frequency in kHz.
    #[must_use]
    pub const fn active_freq_khz(&self) -> u32 {
        self.ctrl.active_freq_khz()
    }

    /// Returns the number of free TX queue slots (`0..=TX_SLOTS`).
    #[must_use]
    pub const fn tx_credits(&self) -> usize {
        TX_SLOTS - self.tx_count
    }

    /// Returns the number of currently queued TX frames (`0..=TX_SLOTS`).
    #[must_use]
    pub const fn tx_queued(&self) -> usize {
        self.tx_count
    }

    /// Computes the maximum safe user payload length (in bytes) for `mcs` given the
    /// session's compile-time `MAX_WIRE`, peer RX capture buffer size, and runtime
    /// `max_airtime_us` / `max_payload_cap` budgets.
    #[must_use]
    pub const fn max_payload_for_mcs(&self, mcs: Mcs) -> usize {
        // Reserve 512 words (2 blocks) for pre-roll + burst-gate tail margins.
        let buf_air_us: u32 = if self.cfg.rx_burst_cap_words == 0 {
            0
        } else {
            // Reserve 4 blocks (1,024 words) for pre-roll + hang tail + ring alignment.
            let usable = self.cfg.rx_burst_cap_words.saturating_sub(1_024);
            let mult = if self.cfg.predecimated_rx && mcs.is_msk() {
                mcs.rx_decim()
            } else {
                1
            };
            ((usable * mult) / 16) as u32
        };
        let mut eff_air_us = match (self.cfg.max_airtime_us, buf_air_us) {
            (0, b) => b,
            (a, 0) => a,
            (a, b) => {
                if a < b {
                    a
                } else {
                    b
                }
            }
        };
        // Keep `MSK-4M` inside one 16,384-word 40 MS/s TX DMA bank (~405 us -> 202 air bytes
        // = 16,160 DAC words <= 16,384, and 6,464 + 512 <= 7,168 FM scratch words), preserving
        // strictly monotonic `rf_mtu` across `MSK-2M -> MSK-4M -> OFDM`.
        if matches!(mcs, Mcs::Msk4m) && (eff_air_us == 0 || eff_air_us > 405) {
            eff_air_us = 405;
        }
        let mut lim = mcs.max_payload_for_budget(
            eff_air_us,
            MAX_WIRE,
            self.cfg.link.key.is_some(),
            self.ctrl.has_pending_csa(),
        );
        if self.cfg.max_payload_cap > 0 && lim > self.cfg.max_payload_cap {
            lim = self.cfg.max_payload_cap;
        }
        // Static slot buffer itself holds up to `MAX_WIRE` bytes.
        if lim > MAX_WIRE {
            lim = MAX_WIRE;
        }
        lim
    }

    /// Returns the maximum safe user payload length (in bytes) for the currently active MCS.
    #[must_use]
    pub const fn active_max_payload(&self) -> usize {
        self.max_payload_for_mcs(self.ctrl.current_mcs())
    }

    /// Returns a live telemetry snapshot.
    ///
    /// Note: `tx_ok` excludes partially-acknowledged slots of an active in-flight SACK
    /// window that has not yet been popped from `tx_ring`, preserving the exact monotonic
    /// flow-control invariant `tx_ok + tx_fail == retired_user_frames`.
    #[must_use]
    pub const fn telemetry(&self) -> LinkTelemetry {
        let stats = self.ctrl.stats();
        let unretired_acked = match self.in_flight {
            TxInFlight::SackBurst { win, .. } => win.acked_count() as u32,
            TxInFlight::Single { .. } | TxInFlight::None => 0,
        };
        LinkTelemetry {
            current_mcs: self.ctrl.current_mcs(),
            active_ch: self.ctrl.active_ch(),
            active_freq_khz: self.ctrl.active_freq_khz(),
            local_snr_db: self.ctrl.last_rx_snr_db(),
            peer_snr_db: self.ctrl.last_peer_snr_db(),
            active_max_payload: self.active_max_payload() as u16,
            tx_credits: self.tx_credits() as u8,
            tx_ok: stats.tx_ok.wrapping_sub(unretired_acked),
            tx_retries: stats.tx_retries,
            tx_fail: stats.tx_fail,
            rx_ok: stats.rx_ok,
            last_rtt_us: stats.last_rtt_us,
            mcs_shifts: self.mcs_shifts,
            anchor_fallbacks: self.anchor_fallbacks,
            csma_defers: self.csma_defers,
        }
    }

    /// Enqueues a user payload for reliable TX to `cfg.peer_addr`.
    ///
    /// # Errors
    /// Returns [`SessionTxError::QueueFull`] if all `TX_SLOTS` are occupied, or
    /// [`SessionTxError::PayloadTooLarge`] if `payload.len() > self.active_max_payload()`.
    pub fn enqueue_tx(&mut self, payload: &[u8]) -> Result<(), SessionTxError> {
        if self.tx_count >= TX_SLOTS {
            return Err(SessionTxError::QueueFull);
        }
        if payload.len() > self.active_max_payload() {
            return Err(SessionTxError::PayloadTooLarge);
        }
        let idx = (self.tx_head + self.tx_count) % TX_SLOTS;
        self.tx_ring[idx].len = payload.len() as u16;
        self.tx_ring[idx].data[..payload.len()].copy_from_slice(payload);
        self.tx_count += 1;
        Ok(())
    }

    /// Schedules a coordinated CSA channel switch on the next outgoing frames.
    pub fn schedule_csa(&mut self, ch_next: u8, count: u8) {
        self.ctrl.schedule_csa(ch_next, count);
    }

    /// Acknowledges durable reservation of `new_reserved_epoch` for AES-CCM nonce safety.
    pub fn acknowledge_epoch_reserved(&mut self, new_reserved_epoch: u32) {
        self.ctrl.acknowledge_epoch_reserved(new_reserved_epoch);
    }

    /// Notifies the session that the most recently emitted [`SessionAction::TxFrame`]
    /// has physically finished transmitting on the radio at `now_us`.
    ///
    /// Re-anchors the in-flight ACK/SACK timeout and RTT clock to the actual end of TX
    /// so dual-core TX pipelines never expire an ACK/SACK wait while the RF core is still
    /// modulating or transmitting the frame.
    pub fn on_tx_complete(&mut self, now_us: u64) {
        self.last_tx_us = now_us;
        let wait_us = match self.in_flight {
            TxInFlight::Single {
                hdr,
                need_tx: false,
                ..
            } => Some(self.ack_wait_us(hdr.current_mcs, usize::from(hdr.payload_len))),
            TxInFlight::SackBurst {
                pending_tx_mask: 0, ..
            } => Some(self.sack_wait_us(self.ctrl.current_mcs(), self.active_max_payload())),
            _ => None,
        };
        if let Some(wait_us) = wait_us {
            match &mut self.in_flight {
                TxInFlight::Single {
                    tx_sent_us,
                    deadline_us,
                    ..
                }
                | TxInFlight::SackBurst {
                    tx_sent_us,
                    deadline_us,
                    ..
                } => {
                    *tx_sent_us = now_us;
                    *deadline_us = now_us.saturating_add(wait_us);
                }
                TxInFlight::None => {}
            }
        }
    }

    /// Processes a freshly demodulated, authenticated [`LinkFrame`] arriving at `now_us`.
    ///
    /// Invokes `on_data(payload, meta)` for every unique non-empty DATA payload addressed
    /// to this node. Queues any immediate ACK/SACK reply internally so the next
    /// [`Self::poll_action`] transmits it with `< 1 ms` turnaround.
    pub fn on_rx_frame(
        &mut self,
        frame: &LinkFrame,
        meta: RxMeta,
        now_us: u64,
        mut on_data: impl FnMut(&[u8], RxMeta),
    ) {
        if frame.hdr.net_id != self.cfg.link.net_id {
            return;
        }
        let dst = frame.hdr.dst_addr;
        if dst != self.cfg.link.node_addr && dst != BROADCAST_ADDR {
            return;
        }
        if frame.hdr.src_addr == self.cfg.link.node_addr {
            return;
        }

        self.ever_heard_peer = true;
        self.last_rx_us = now_us;
        self.consec_tx_fails = 0;

        if frame.hdr.flags.has(FrameFlags::SACK) {
            self.handle_rx_sack(frame, meta, now_us);
            return;
        }
        if frame.hdr.flags.has(FrameFlags::ACK) {
            self.handle_rx_ack(frame, meta, now_us);
            return;
        }

        // DATA frame path: anti-replay & deduplication (still ACK duplicates so lost ACKs heal!).
        let is_new = self.ctrl.accept_replay_window(&frame.hdr);
        let mcs = self.ctrl.current_mcs();
        let is_frag = frame.hdr.flags.has(FrameFlags::FRAG);
        let use_sack = is_frag
            || self.in_rx_sack_burst
            || matches!(self.cfg.link.ack_mode, AckMode::SackWindow(_));

        if use_sack {
            let _ = self.sack_rx.record_rx(frame.hdr.seq);
            self.ctrl.record_rx_data(meta);
            if is_new && !frame.payload_bytes().is_empty() {
                on_data(frame.payload_bytes(), meta);
            }
            self.rx_sack_peer = frame.hdr.src_addr;
            self.rx_sack_last_meta = meta;
            self.rx_sack_last_hint = Some(frame.hdr.peer_mcs_hint);
            self.rx_sack_last_peer_snr = frame.hdr.rx_snr_db;
            if frame.hdr.csa.is_some() {
                self.rx_sack_last_csa = frame.hdr.csa;
            }
            if is_frag {
                self.in_rx_sack_burst = true;
                // Flush SACK automatically if the final non-FRAG frame is lost.
                let flush_delay_us = u64::from(self.burst_tail_flush_us(mcs));
                self.rx_sack_flush_us = now_us.saturating_add(flush_delay_us);
            } else {
                self.in_rx_sack_burst = false;
                self.queue_sack_reply();
            }
        } else {
            self.sack_rx.clear();
            if is_new && !frame.payload_bytes().is_empty() {
                on_data(frame.payload_bytes(), meta);
            }
            if let Ok((ack_hdr, ack_pay, commit_mcs)) = self.ctrl.prepare_ack_for(frame, meta) {
                self.pending_reply = Some(PendingReply::Ack {
                    hdr: ack_hdr,
                    payload: ack_pay,
                    commit_mcs,
                    commit_csa: frame.hdr.csa,
                });
            }
        }
    }

    /// Advances timers, CSMA backoff, `T_lost` anchor fallback, keepalive probes, and TX
    /// scheduling at `now_us` using `accel` for AES-128-CCM frame encoding.
    #[allow(clippy::too_many_lines)]
    pub fn poll_action_with<A: DspAccel>(
        &mut self,
        accel: A,
        now_us: u64,
        channel_busy: bool,
        wire_out: &mut [u8],
    ) -> SessionAction {
        // 0. Pending retune takes precedence over new TX so radio matches `ctrl` state.
        if self.pending_retune {
            self.pending_retune = false;
            return SessionAction::Retune {
                freq_khz: self.ctrl.active_freq_khz(),
                mcs: self.ctrl.current_mcs(),
            };
        }

        // 1. Immediate ACK / SACK reply (bypasses CSMA backoff for < 1 ms turnaround).
        if let Some(reply) = self.pending_reply.take() {
            return self.emit_pending_reply(accel, reply, now_us, wire_out);
        }

        // 2. Delayed SACK flush if the final non-FRAG frame of a peer's burst was lost.
        if self.in_rx_sack_burst && now_us >= self.rx_sack_flush_us {
            self.in_rx_sack_burst = false;
            self.queue_sack_reply();
            if let Some(reply) = self.pending_reply.take() {
                return self.emit_pending_reply(accel, reply, now_us, wire_out);
            }
        }

        // 3. In-flight TX burst continuation, retry, or timeout -> anchor convergence.
        match self.in_flight {
            TxInFlight::Single {
                hdr,
                is_keepalive,
                deadline_us,
                retries_used,
                need_tx,
                ..
            } => {
                if need_tx {
                    if channel_busy {
                        self.defer_csma(now_us);
                        return SessionAction::Idle;
                    }
                    let pay = if is_keepalive {
                        &[][..]
                    } else {
                        let slot = &self.tx_ring[self.tx_head];
                        &slot.data[..usize::from(slot.len)]
                    };
                    let mcs = hdr.current_mcs;
                    let Ok(wlen) =
                        encode_frame_with(accel, &hdr, pay, self.cfg.link.key.as_ref(), wire_out)
                    else {
                        self.in_flight = TxInFlight::None;
                        if !is_keepalive {
                            self.ctrl.record_tx_fail(1);
                            self.pop_tx_slots(1);
                        }
                        return SessionAction::Idle;
                    };
                    let wait_us = self.ack_wait_us(mcs, pay.len());
                    self.in_flight = TxInFlight::Single {
                        hdr,
                        is_keepalive,
                        tx_sent_us: now_us,
                        deadline_us: now_us.saturating_add(wait_us),
                        retries_used,
                        need_tx: false,
                    };
                    self.last_tx_us = now_us;
                    return SessionAction::TxFrame {
                        len: wlen,
                        mcs,
                        is_ack: false,
                        more_in_burst: false,
                        ifg_us: 0,
                    };
                }
                if now_us >= deadline_us {
                    let max_ret = self.cfg.link.max_retries.max(1);
                    if retries_used < max_ret {
                        if !is_keepalive {
                            self.ctrl.record_tx_retry();
                        }
                        self.in_flight = TxInFlight::Single {
                            hdr,
                            is_keepalive,
                            tx_sent_us: now_us,
                            deadline_us,
                            retries_used: retries_used + 1,
                            need_tx: true,
                        };
                        self.schedule_backoff(now_us, false);
                    } else {
                        self.in_flight = TxInFlight::None;
                        if is_keepalive {
                            self.trigger_anchor_fallback(now_us);
                        } else {
                            self.ctrl.record_tx_fail(1);
                            self.pop_tx_slots(1);
                            self.consec_tx_fails = self.consec_tx_fails.saturating_add(1);
                            if self.consec_tx_fails >= 2 {
                                self.trigger_anchor_fallback(now_us);
                            }
                        }
                    }
                }
                return SessionAction::Idle;
            }
            TxInFlight::SackBurst {
                win,
                pending_tx_mask,
                deadline_us,
                retries_used,
                ..
            } => {
                if pending_tx_mask != 0 {
                    let slot_idx = pending_tx_mask.trailing_zeros() as u8;
                    let rem_mask = pending_tx_mask & !(1u16 << slot_idx);
                    let ring_idx = (self.tx_head + usize::from(slot_idx)) % TX_SLOTS;
                    let pay_len = self.tx_ring[ring_idx].len;
                    let hdr = win.header_for_slot(slot_idx, pay_len);
                    let mcs = hdr.current_mcs;
                    let Ok(wlen) = encode_frame_with(
                        accel,
                        &hdr,
                        &self.tx_ring[ring_idx].data[..usize::from(pay_len)],
                        self.cfg.link.key.as_ref(),
                        wire_out,
                    ) else {
                        let unacked = win.missing_mask().count_ones();
                        self.ctrl.record_tx_fail(unacked);
                        self.in_flight = TxInFlight::None;
                        self.pop_tx_slots(usize::from(win.len()));
                        return SessionAction::Idle;
                    };
                    let more = rem_mask != 0;
                    let ifg_us = if more {
                        self.derived_ifg_us(mcs, usize::from(pay_len))
                    } else {
                        0
                    };
                    let wait_us = self.sack_wait_us(mcs, usize::from(pay_len));
                    self.in_flight = TxInFlight::SackBurst {
                        win,
                        pending_tx_mask: rem_mask,
                        tx_sent_us: now_us,
                        deadline_us: now_us.saturating_add(wait_us),
                        retries_used,
                    };
                    self.last_tx_us = now_us;
                    return SessionAction::TxFrame {
                        len: wlen,
                        mcs,
                        is_ack: false,
                        more_in_burst: more,
                        ifg_us,
                    };
                }
                if now_us >= deadline_us {
                    let max_ret = self.cfg.link.max_retries.max(1);
                    let missing = win.missing_mask();
                    if missing == 0 {
                        self.in_flight = TxInFlight::None;
                        self.pop_tx_slots(usize::from(win.len()));
                        self.csma_backoff_exp = 0;
                    } else if retries_used < max_ret {
                        self.ctrl.record_tx_retry();
                        self.in_flight = TxInFlight::SackBurst {
                            win,
                            pending_tx_mask: missing,
                            tx_sent_us: now_us,
                            deadline_us,
                            retries_used: retries_used + 1,
                        };
                        self.schedule_backoff(now_us, false);
                    } else {
                        let unacked = missing.count_ones();
                        self.ctrl.record_tx_fail(unacked);
                        self.in_flight = TxInFlight::None;
                        self.pop_tx_slots(usize::from(win.len()));
                        self.consec_tx_fails = self.consec_tx_fails.saturating_add(1);
                        if self.consec_tx_fails >= 2 {
                            self.trigger_anchor_fallback(now_us);
                        }
                    }
                }
                return SessionAction::Idle;
            }
            TxInFlight::None => {}
        }

        // 4. `T_lost` silence fallback when operating above anchor MCS or off home channel.
        if self.ever_heard_peer && self.is_above_anchor_or_off_home() {
            let t_lost_us = u64::from(self.ctrl.silence_fallback_ms(self.active_max_payload()))
                .saturating_mul(1_000);
            if now_us.saturating_sub(self.last_rx_us) >= t_lost_us {
                self.trigger_anchor_fallback(now_us);
                if self.pending_retune {
                    self.pending_retune = false;
                    return SessionAction::Retune {
                        freq_khz: self.ctrl.active_freq_khz(),
                        mcs: self.ctrl.current_mcs(),
                    };
                }
            }
        }

        // 5. Start a new TXOP burst (or single DATA frame) if queue non-empty.
        if self.tx_count > 0 {
            if now_us < self.csma_ready_us {
                return SessionAction::Idle;
            }
            if channel_busy {
                self.defer_csma(now_us);
                return SessionAction::Idle;
            }
            // Drop head frame if an MCS downshift made it physically too large to capture.
            let max_pay = self.active_max_payload();
            while self.tx_count > 0 && usize::from(self.tx_ring[self.tx_head].len) > max_pay {
                self.ctrl.record_tx_fail(1);
                self.pop_tx_slots(1);
            }
            if self.tx_count == 0 {
                return SessionAction::Idle;
            }
            return self.start_new_tx(accel, now_us, wire_out);
        }

        // 6. Gentle idle keepalive probe when above anchor MCS / off home channel so quiet
        // links stay locked at high MCS and broken links converge to anchor quickly.
        if self.ever_heard_peer && self.is_above_anchor_or_off_home() && !channel_busy {
            let ka_us = u64::from(self.ctrl.keepalive_interval_ms(self.active_max_payload()))
                .saturating_mul(1_000);
            let last_act = self.last_rx_us.max(self.last_tx_us);
            if now_us >= self.csma_ready_us && now_us.saturating_sub(last_act) >= ka_us {
                match self.ctrl.prepare_data_header(self.cfg.peer_addr, 0) {
                    Ok(hdr) => {
                        let mcs = hdr.current_mcs;
                        if let Ok(wlen) = encode_frame_with(
                            accel,
                            &hdr,
                            &[],
                            self.cfg.link.key.as_ref(),
                            wire_out,
                        ) {
                            let wait_us = self.ack_wait_us(mcs, 0);
                            self.in_flight = TxInFlight::Single {
                                hdr,
                                is_keepalive: true,
                                tx_sent_us: now_us,
                                deadline_us: now_us.saturating_add(wait_us),
                                retries_used: 0,
                                need_tx: false,
                            };
                            self.last_tx_us = now_us;
                            return SessionAction::TxFrame {
                                len: wlen,
                                mcs,
                                is_ack: false,
                                more_in_burst: false,
                                ifg_us: 0,
                            };
                        }
                    }
                    Err(e) => return SessionAction::NonceError(e),
                }
            }
        }

        SessionAction::Idle
    }

    /// Scalar convenience wrapper around [`Self::poll_action_with`].
    #[inline]
    pub fn poll_action(
        &mut self,
        now_us: u64,
        channel_busy: bool,
        wire_out: &mut [u8],
    ) -> SessionAction {
        self.poll_action_with(ScalarDsp, now_us, channel_busy, wire_out)
    }

    fn emit_pending_reply<A: DspAccel>(
        &mut self,
        accel: A,
        reply: PendingReply,
        now_us: u64,
        wire_out: &mut [u8],
    ) -> SessionAction {
        let (hdr, pay_slice, commit_mcs, commit_csa) = match &reply {
            PendingReply::Ack {
                hdr,
                payload,
                commit_mcs,
                commit_csa,
            } => (*hdr, &payload[..], *commit_mcs, *commit_csa),
            PendingReply::Sack {
                hdr,
                payload,
                commit_mcs,
                commit_csa,
            } => (*hdr, &payload[..], *commit_mcs, *commit_csa),
        };
        let tx_mcs = hdr.current_mcs;
        let Ok(wlen) =
            encode_frame_with(accel, &hdr, pay_slice, self.cfg.link.key.as_ref(), wire_out)
        else {
            return SessionAction::Idle;
        };

        // Commit MCS / CSA *after* building the reply on the old MCS/channel so the caller
        // transmits `wire_out[..wlen]` first, then gets `Retune` on the next `poll_action`.
        if let Some(csa) = commit_csa
            && self.ctrl.on_csa_received(csa).is_some()
        {
            self.pending_retune = true;
        }
        if let Some(next_mcs) = commit_mcs
            && next_mcs != self.ctrl.current_mcs()
        {
            self.ctrl.apply_committed_mcs(next_mcs);
            self.mcs_shifts = self.mcs_shifts.wrapping_add(1);
            self.pending_retune = true;
        }
        self.last_tx_us = now_us;
        SessionAction::TxFrame {
            len: wlen,
            mcs: tx_mcs,
            is_ack: true,
            more_in_burst: false,
            ifg_us: 0,
        }
    }

    /// Counts how many consecutive queued frames fit both `max_pay` and the peer's
    /// zero-copy RX burst ring capacity so TXOP bursts never drop frames mid-demod.
    fn count_eligible_burst(&self, max_pay: usize, sack_cap: usize) -> usize {
        let cur_mcs = self.ctrl.current_mcs();
        let overhead = BASE_HDR_LEN + if self.cfg.link.key.is_some() { 14 } else { 2 };
        let decim = if self.cfg.predecimated_rx && cur_mcs.is_msk() {
            cur_mcs.rx_decim()
        } else {
            1
        };
        let mut eligible = 0usize;
        let mut acc_ring_words = 0usize;
        while eligible < self.tx_count && eligible < sack_cap {
            let idx = (self.tx_head + eligible) % TX_SLOTS;
            let plen = usize::from(self.tx_ring[idx].len);
            if plen > max_pay {
                break;
            }
            if self.cfg.rx_burst_cap_words > 0 {
                let air_us = cur_mcs.frame_airtime_us(plen + overhead) as usize;
                // 256 pre-roll + burst words + 1,024 hang/partial-block/wrap margin.
                let burst_w = (air_us * 16) / decim + 1_280;
                if eligible > 0 && acc_ring_words + burst_w > self.cfg.rx_burst_cap_words {
                    break;
                }
                acc_ring_words += burst_w;
            }
            eligible += 1;
        }
        eligible
    }

    fn start_new_tx<A: DspAccel>(
        &mut self,
        accel: A,
        now_us: u64,
        wire_out: &mut [u8],
    ) -> SessionAction {
        let max_pay = self.active_max_payload();
        let sack_cap = match self.cfg.link.ack_mode {
            AckMode::SackWindow(n) => usize::from(n.clamp(1, 16))
                .min(usize::from(self.cfg.tx_burst_max.max(1)))
                .min(TX_SLOTS),
            AckMode::Immediate | AckMode::None => 1,
        };
        let eligible = self.count_eligible_burst(max_pay, sack_cap);
        if eligible == 0 {
            return SessionAction::Idle;
        }

        if eligible == 1 || !matches!(self.cfg.link.ack_mode, AckMode::SackWindow(_)) {
            let slot = &self.tx_ring[self.tx_head];
            let pay_len = slot.len;
            let hdr = match self.ctrl.prepare_data_header(self.cfg.peer_addr, pay_len) {
                Ok(h) => h,
                Err(e) => return SessionAction::NonceError(e),
            };
            let mcs = hdr.current_mcs;
            let Ok(wlen) = encode_frame_with(
                accel,
                &hdr,
                &slot.data[..usize::from(pay_len)],
                self.cfg.link.key.as_ref(),
                wire_out,
            ) else {
                self.ctrl.record_tx_fail(1);
                self.pop_tx_slots(1);
                return SessionAction::Idle;
            };
            if matches!(self.cfg.link.ack_mode, AckMode::None) {
                self.ctrl.record_unacked_tx();
                self.pop_tx_slots(1);
            } else {
                let wait_us = self.ack_wait_us(mcs, usize::from(pay_len));
                self.in_flight = TxInFlight::Single {
                    hdr,
                    is_keepalive: false,
                    tx_sent_us: now_us,
                    deadline_us: now_us.saturating_add(wait_us),
                    retries_used: 0,
                    need_tx: false,
                };
            }
            self.last_tx_us = now_us;
            return SessionAction::TxFrame {
                len: wlen,
                mcs,
                is_ack: false,
                more_in_burst: false,
                ifg_us: 0,
            };
        }

        // Coalesce `2..=eligible` frames into one SACK TXOP burst!
        let win = match self
            .ctrl
            .begin_sack_burst(self.cfg.peer_addr, eligible as u8)
        {
            Ok(w) => w,
            Err(e) => return SessionAction::NonceError(e),
        };
        let pay_len = self.tx_ring[self.tx_head].len;
        let hdr = win.header_for_slot(0, pay_len);
        let mcs = hdr.current_mcs;
        let Ok(wlen) = encode_frame_with(
            accel,
            &hdr,
            &self.tx_ring[self.tx_head].data[..usize::from(pay_len)],
            self.cfg.link.key.as_ref(),
            wire_out,
        ) else {
            self.ctrl.record_tx_fail(eligible as u32);
            self.pop_tx_slots(eligible);
            return SessionAction::Idle;
        };
        let full_mask = ((1u32 << eligible) - 1) as u16;
        let rem_mask = full_mask & !1u16;
        let ifg_us = self.derived_ifg_us(mcs, usize::from(pay_len));
        let wait_us = self.sack_wait_us(mcs, usize::from(pay_len));
        self.in_flight = TxInFlight::SackBurst {
            win,
            pending_tx_mask: rem_mask,
            tx_sent_us: now_us,
            deadline_us: now_us.saturating_add(wait_us),
            retries_used: 0,
        };
        self.last_tx_us = now_us;
        SessionAction::TxFrame {
            len: wlen,
            mcs,
            is_ack: false,
            more_in_burst: rem_mask != 0,
            ifg_us,
        }
    }

    fn handle_rx_ack(&mut self, frame: &LinkFrame, meta: RxMeta, now_us: u64) {
        let Some(acked_seq) = frame.acked_seq() else {
            return;
        };
        match self.in_flight {
            TxInFlight::Single {
                hdr,
                is_keepalive,
                tx_sent_us,
                ..
            } => {
                if acked_seq != hdr.seq {
                    return;
                }
                let rtt_us = now_us.saturating_sub(tx_sent_us).min(u64::from(u32::MAX)) as u32;
                let committed_mcs = self.ctrl.on_ack_received(frame, meta, hdr.seq, rtt_us);
                let committed_csa = self.ctrl.commit_csa_on_ack(hdr.seq);
                self.in_flight = TxInFlight::None;
                if is_keepalive {
                    // Keepalive probes are internal and do not retire a user TX queue slot;
                    // roll back `tx_ok` increment so `tx_ok + tx_fail` strictly tracks user frames.
                    self.ctrl.undo_internal_tx_ok();
                } else {
                    self.pop_tx_slots(1);
                }
                self.csma_backoff_exp = 0;
                if committed_mcs.is_some() {
                    self.mcs_shifts = self.mcs_shifts.wrapping_add(1);
                    self.pending_retune = true;
                }
                if committed_csa.is_some() {
                    self.pending_retune = true;
                }
            }
            TxInFlight::SackBurst {
                mut win,
                tx_sent_us,
                retries_used,
                ..
            } => {
                let newly = win.apply_sack(acked_seq, 1);
                if newly == 0 {
                    return;
                }
                let rtt_us = now_us.saturating_sub(tx_sent_us).min(u64::from(u32::MAX)) as u32;
                let committed_mcs = self.ctrl.on_ack_received(frame, meta, acked_seq, rtt_us);
                let committed_csa = self.ctrl.commit_csa_on_ack(acked_seq);
                if committed_mcs.is_some() {
                    self.mcs_shifts = self.mcs_shifts.wrapping_add(1);
                    self.pending_retune = true;
                }
                if committed_csa.is_some() {
                    self.pending_retune = true;
                }
                if win.is_complete() {
                    self.in_flight = TxInFlight::None;
                    self.pop_tx_slots(usize::from(win.len()));
                    self.csma_backoff_exp = 0;
                } else {
                    self.in_flight = TxInFlight::SackBurst {
                        win,
                        pending_tx_mask: win.missing_mask(),
                        tx_sent_us: now_us,
                        deadline_us: now_us,
                        retries_used,
                    };
                }
            }
            TxInFlight::None => {}
        }
    }

    fn handle_rx_sack(&mut self, frame: &LinkFrame, meta: RxMeta, now_us: u64) {
        let Some((sack_base, sack_bitmap)) = frame.sack_window() else {
            return;
        };
        if let TxInFlight::Single {
            hdr,
            is_keepalive,
            tx_sent_us,
            ..
        } = self.in_flight
        {
            // Peer running in SackWindow mode replied with SACK to our single DATA/keepalive frame.
            let delta = hdr.seq.wrapping_sub(sack_base) as i16;
            let acked =
                delta < 0 || ((delta as u16) < 16 && (sack_bitmap & (1u16 << (delta as u16))) != 0);
            if !acked {
                return;
            }
            let rtt_us = now_us.saturating_sub(tx_sent_us).min(u64::from(u32::MAX)) as u32;
            let mut single_win = SackTxWindow::new(
                hdr.net_id,
                hdr.src_addr,
                hdr.dst_addr,
                hdr.current_mcs,
                hdr.peer_mcs_hint,
                hdr.csa,
                hdr.epoch.is_some(),
                hdr.rx_snr_db,
                hdr.seq,
                hdr.epoch.unwrap_or(0),
                1,
            );
            let (_, committed_mcs, committed_csa) =
                self.ctrl
                    .on_sack_received(frame, meta, &mut single_win, rtt_us);
            self.in_flight = TxInFlight::None;
            if is_keepalive {
                self.ctrl.undo_internal_tx_ok();
            } else {
                self.pop_tx_slots(1);
            }
            self.csma_backoff_exp = 0;
            if committed_mcs.is_some() {
                self.mcs_shifts = self.mcs_shifts.wrapping_add(1);
                self.pending_retune = true;
            }
            if committed_csa.is_some() {
                self.pending_retune = true;
            }
            return;
        }
        let TxInFlight::SackBurst {
            mut win,
            tx_sent_us,
            retries_used,
            ..
        } = self.in_flight
        else {
            return;
        };
        let rtt_us = now_us.saturating_sub(tx_sent_us).min(u64::from(u32::MAX)) as u32;
        let (newly_acked, committed_mcs, committed_csa) =
            self.ctrl.on_sack_received(frame, meta, &mut win, rtt_us);
        if committed_mcs.is_some() {
            self.mcs_shifts = self.mcs_shifts.wrapping_add(1);
            self.pending_retune = true;
        }
        if committed_csa.is_some() {
            self.pending_retune = true;
        }
        if win.is_complete() {
            self.in_flight = TxInFlight::None;
            self.pop_tx_slots(usize::from(win.len()));
            self.csma_backoff_exp = 0;
        } else if newly_acked > 0 {
            // Immediately retransmit only the missing slots in the same TXOP!
            self.in_flight = TxInFlight::SackBurst {
                win,
                pending_tx_mask: win.missing_mask(),
                tx_sent_us: now_us,
                deadline_us: now_us,
                retries_used,
            };
        }
    }

    fn queue_sack_reply(&mut self) {
        if let Ok((sack_hdr, sack_pay, commit_mcs)) = self.ctrl.prepare_sack_for(
            self.rx_sack_peer,
            &self.sack_rx,
            self.rx_sack_last_meta,
            self.rx_sack_last_hint,
            self.rx_sack_last_peer_snr,
        ) {
            self.pending_reply = Some(PendingReply::Sack {
                hdr: sack_hdr,
                payload: sack_pay,
                commit_mcs,
                commit_csa: self.rx_sack_last_csa.take(),
            });
        }
    }

    fn trigger_anchor_fallback(&mut self, now_us: u64) {
        let mcs_changed = self.ctrl.fallback_to_anchor().is_some();
        let ch_changed = self.ctrl.rescue_home_channel().is_some();
        if mcs_changed || ch_changed {
            self.anchor_fallbacks = self.anchor_fallbacks.wrapping_add(1);
            self.pending_retune = true;
        }
        self.last_rx_us = now_us;
        self.csma_backoff_exp = 0;
        self.consec_tx_fails = 0;
    }

    fn is_above_anchor_or_off_home(&self) -> bool {
        let (min_m, _) = self.cfg.link.mcs_bounds();
        self.ctrl.current_mcs() != min_m || self.ctrl.active_freq_khz() != self.ctrl.home_freq_khz()
    }

    fn pop_tx_slots(&mut self, count: usize) {
        let drop_n = count.min(self.tx_count);
        self.tx_head = (self.tx_head + drop_n) % TX_SLOTS;
        self.tx_count -= drop_n;
    }

    fn next_rand(&mut self) -> u32 {
        let mut x = self.prng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.prng = x;
        x
    }

    fn defer_csma(&mut self, now_us: u64) {
        self.schedule_backoff(now_us, true);
    }

    fn schedule_backoff(&mut self, now_us: u64, count_cca_defer: bool) {
        if count_cca_defer {
            self.csma_defers = self.csma_defers.wrapping_add(1);
        }
        let mcs = self.ctrl.current_mcs();
        // Base backoff slot derived from one short control frame's physical air time.
        let slot_us = u64::from(mcs.frame_airtime_us(48).max(160));
        let exp = self.csma_backoff_exp.min(4);
        let max_slots = 1u32 << (exp + 1);
        let pick = (self.next_rand() % max_slots) + 1;
        self.csma_backoff_exp = self.csma_backoff_exp.saturating_add(1).min(4);
        self.csma_ready_us = now_us.saturating_add(slot_us.saturating_mul(u64::from(pick)));
    }

    fn derived_ifg_us(&self, mcs: Mcs, payload_len: usize) -> u32 {
        if self.cfg.burst_ifg_us > 0 {
            return self.cfg.burst_ifg_us;
        }
        if self.cfg.dual_core_rx {
            // Dual-core receiver overlaps Core 0 capture with Core 1 PIE decode: scale IFG
            // with frame air time so multi-frame bursts never overrun the RX ring.
            let air = mcs.frame_airtime_us(BASE_HDR_LEN + 14 + payload_len);
            match mcs {
                Mcs::Ofdm64Qam | Mcs::Ofdm16Qam | Mcs::OfdmQpsk => air.max(300),
                Mcs::Msk4m | Mcs::Msk2m => 200u32.max(air / 2),
                Mcs::Msk1mFec => 500u32.max(air / 2),
                Mcs::CssSf7 | Mcs::CssSf8 => 1_000,
            }
        } else {
            mcs.single_core_ifg_us(payload_len)
        }
    }

    fn ack_wait_us(&self, mcs: Mcs, payload_len: usize) -> u64 {
        let base_ms = u64::from(mcs.ack_timeout_ms(payload_len));
        if self.cfg.dual_core_rx {
            base_ms.max(4) * 1_000
        } else {
            base_ms * 1_000
        }
    }

    fn sack_wait_us(&self, mcs: Mcs, payload_len: usize) -> u64 {
        if self.cfg.dual_core_rx {
            u64::from(mcs.ack_timeout_ms(payload_len)).saturating_mul(2_000)
        } else {
            u64::from(mcs.sack_timeout_ms(payload_len)).saturating_mul(1_000)
        }
    }

    fn burst_tail_flush_us(&self, mcs: Mcs) -> u32 {
        // Must strictly exceed both peer TX inter-frame cadence and local per-frame
        // demod time so a healthy multi-frame burst never fires a premature mid-burst SACK.
        let pay = self.active_max_payload();
        let air = mcs.frame_airtime_us(BASE_HDR_LEN + 14 + pay);
        let ifg = self.derived_ifg_us(mcs, pay);
        let p = pay as u32;
        let frame_proc_us: u32 = match mcs {
            Mcs::Ofdm64Qam | Mcs::Ofdm16Qam | Mcs::OfdmQpsk => 3_000 + p.saturating_mul(12),
            Mcs::Msk4m => 1_200 + p.saturating_mul(6),
            Mcs::Msk2m => 2_200 + p.saturating_mul(12),
            Mcs::Msk1mFec => 3_000 + p.saturating_mul(16),
            Mcs::CssSf7 | Mcs::CssSf8 => 5_000,
        };
        (frame_proc_us + air + ifg).saturating_mul(2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{LinkKey, ROOT_ADDR, decode_frame, encode_frame};
    use crate::link::{ChannelPolicy, McsPolicy};
    use crate::ofdm::{OfdmModem, OfdmProfile, OfdmScratch};
    use sdr_core::{Sample, TxModem, TxStream};

    fn make_pair(with_key: bool) -> (LinkSession<680, 8>, LinkSession<680, 8>) {
        let mut cfg_a = LinkSessionConfig::dual_core_adaptive(0x1337, 0x0012, ROOT_ADDR, 1);
        let mut cfg_b = LinkSessionConfig::dual_core_adaptive(0x1337, ROOT_ADDR, 0x0012, 1);
        cfg_a.link.channel_policy = ChannelPolicy::Adaptive {
            home_ch: 75,
            scan_interval_s: 30,
            cooldown_s: 60,
        };
        cfg_b.link.channel_policy = cfg_a.link.channel_policy;
        if with_key && cfg!(feature = "crypto-ccm") {
            let k = LinkKey::new([0x42; 16]);
            cfg_a.link.key = Some(k);
            cfg_b.link.key = Some(k);
        }
        (LinkSession::new(cfg_a), LinkSession::new(cfg_b))
    }

    /// Drives a deterministic 2-node RF exchange between `a` and `b`, stepping `now_us`
    /// and optionally dropping specific frames or forcing channel busy / SNR levels.
    fn step_exchange(
        a: &mut LinkSession<680, 8>,
        b: &mut LinkSession<680, 8>,
        now_us: &mut u64,
        snr_db: i8,
        drop_ack: bool,
        rx_a: &mut std::vec::Vec<std::vec::Vec<u8>>,
        rx_b: &mut std::vec::Vec<std::vec::Vec<u8>>,
    ) {
        let mut wire = [0u8; MAX_WIRE_LEN];
        let meta = RxMeta {
            snr_db_q4: i16::from(snr_db) * 16,
            ..RxMeta::default()
        };
        let key_a = a.controller().config().key;
        let key_b = b.controller().config().key;

        match a.poll_action(*now_us, false, &mut wire) {
            SessionAction::TxFrame {
                len, mcs, is_ack, ..
            } => {
                let same_rf = a.active_freq_khz() == b.active_freq_khz() && mcs == b.current_mcs();
                if same_rf && !(drop_ack && is_ack) {
                    let dec = decode_frame(&wire[..len], key_b.as_ref()).expect("decode a->b");
                    b.on_rx_frame(&dec, meta, *now_us + 200, |p, _| rx_b.push(p.to_vec()));
                }
            }
            SessionAction::Retune { .. } | SessionAction::Idle => {}
            SessionAction::NonceError(e) => panic!("unexpected nonce error on a: {e:?}"),
        }

        match b.poll_action(*now_us + 300, false, &mut wire) {
            SessionAction::TxFrame {
                len, mcs, is_ack, ..
            } => {
                let same_rf = a.active_freq_khz() == b.active_freq_khz() && mcs == a.current_mcs();
                if same_rf && !(drop_ack && is_ack) {
                    let dec = decode_frame(&wire[..len], key_a.as_ref()).expect("decode b->a");
                    a.on_rx_frame(&dec, meta, *now_us + 500, |p, _| rx_a.push(p.to_vec()));
                }
            }
            SessionAction::Retune { .. } | SessionAction::Idle => {}
            SessionAction::NonceError(e) => panic!("unexpected nonce error on b: {e:?}"),
        }
        *now_us += 1_000;
    }

    #[test]
    fn adaptive_climb_sack_burst_and_lost_mcs_commit_reconvergence() {
        let (mut a, mut b) = make_pair(true);
        let mut now = 0u64;
        let mut rx_a = std::vec::Vec::new();
        let mut rx_b = std::vec::Vec::new();

        // Climb from anchor (MSK-1M-FEC) all the way up to OFDM-64QAM under +27 dB SNR.
        for i in 0..40u32 {
            let pay = i.to_le_bytes();
            let _ = a.enqueue_tx(&pay);
            for _ in 0..4 {
                step_exchange(&mut a, &mut b, &mut now, 27, false, &mut rx_a, &mut rx_b);
            }
        }
        assert_eq!(a.current_mcs(), Mcs::Ofdm64Qam);
        assert_eq!(b.current_mcs(), Mcs::Ofdm64Qam);
        assert!(a.active_max_payload() >= 646); // fits 1280 B IP + 6 B SAR in 2 frames!

        // Coalesced 4-frame SACK burst of 646 B payloads at OFDM-64QAM.
        let before = rx_b.len();
        for k in 0..4u8 {
            let mut big = [0u8; 646];
            big[0] = k;
            big[645] = !k;
            a.enqueue_tx(&big).expect("enqueue 646 B");
        }
        for _ in 0..12 {
            step_exchange(&mut a, &mut b, &mut now, 27, false, &mut rx_a, &mut rx_b);
        }
        assert_eq!(rx_b.len(), before + 4);
        assert_eq!(rx_b[before].len(), 646);
        assert_eq!(rx_b[before + 3][0], 3);

        // Simulate sudden fade / lost MCS_COMMIT ACK: force B onto Ofdm16Qam while A is on Ofdm64Qam.
        b.controller_mut().apply_committed_mcs(Mcs::Ofdm16Qam);
        assert_ne!(a.current_mcs(), b.current_mcs());

        // Enqueue a frame on A; A exhausts retries -> falls to anchor; B hits T_lost -> falls to anchor!
        let _ = a.enqueue_tx(b"RESYNC");
        for _ in 0..3_000 {
            step_exchange(&mut a, &mut b, &mut now, 27, false, &mut rx_a, &mut rx_b);
            if a.current_mcs() == b.current_mcs() && a.current_mcs() == Mcs::Msk1mFec {
                break;
            }
        }
        assert_eq!(a.current_mcs(), Mcs::Msk1mFec);
        assert_eq!(b.current_mcs(), Mcs::Msk1mFec);
        assert!(a.telemetry().anchor_fallbacks >= 1);
        assert!(b.telemetry().anchor_fallbacks >= 1);

        // Once re-converged at anchor, traffic flows immediately again.
        let before_re = rx_b.len();
        a.enqueue_tx(b"RECOVERED").expect("re-enqueue");
        for _ in 0..10 {
            step_exchange(&mut a, &mut b, &mut now, 27, false, &mut rx_a, &mut rx_b);
        }
        assert_eq!(rx_b.len(), before_re + 1);
        assert_eq!(rx_b.last().unwrap().as_slice(), b"RECOVERED");
    }

    #[test]
    fn symmetric_bidirectional_csma_and_646b_ofdm_64qam_phy_roundtrip() {
        let (mut a, mut b) = make_pair(true);
        // Test symmetric bidirectional traffic (both sides enqueuing concurrently).
        let mut now = 0u64;
        let mut rx_a = std::vec::Vec::new();
        let mut rx_b = std::vec::Vec::new();
        for i in 0..6u8 {
            a.enqueue_tx(&[0xA0, i]).expect("a tx");
            b.enqueue_tx(&[0xB0, i]).expect("b tx");
            for _ in 0..10 {
                step_exchange(&mut a, &mut b, &mut now, 24, false, &mut rx_a, &mut rx_b);
            }
        }
        assert_eq!(rx_a.len(), 6);
        assert_eq!(rx_b.len(), 6);

        // Full PHY roundtrip of a 646 B encrypted OFDM-64QAM frame through OfdmModem
        // (verifying 10-bit SIG, sliding-window Viterbi, and single-bank TX length!).
        let key = if cfg!(feature = "crypto-ccm") {
            Some(LinkKey::new([0x77; 16]))
        } else {
            None
        };
        let mut cfg = LinkConfig::fixed(0x1337, 0x0012, Mcs::Ofdm64Qam, 2_475_000);
        cfg.key = key;
        let mut ctrl = LinkController::new(cfg, Mcs::Ofdm64Qam, 1);
        let hdr = ctrl.prepare_data_header(ROOT_ADDR, 646).expect("hdr");
        let mut payload = [0u8; 646];
        for (i, byte) in payload.iter_mut().enumerate() {
            *byte = ((i * 53) ^ 0xA5) as u8;
        }
        let mut wire = [0u8; MAX_WIRE_LEN];
        let wlen = encode_frame(&hdr, &payload, key.as_ref(), &mut wire).expect("enc");
        assert!(wlen <= 674);

        let mut prof = OfdmProfile::new(Mcs::Ofdm64Qam, 0x1337);
        prof.key = key;
        let modem: OfdmModem<5_504, 5_504, 680> = OfdmModem;
        let mut stream = modem.begin_tx(prof, &wire[..wlen], 200);
        let mut raw40 = std::vec![0u32; 20_000];
        let ch = stream.next_chunk(&mut raw40);
        assert!(
            ch.done,
            "646 B OFDM-64QAM stream should complete within 20k words"
        );
        let n40 = ch.written;
        // Confirm a 646 B encrypted OFDM-64QAM burst fits in ONE 16,384-word 40 MS/s TX bank!
        assert!(
            n40 <= 16_384,
            "646 B OFDM-64QAM frame ({n40} words @ 40 MS/s) must fit in one 16,384-word TX bank"
        );
        // Convert 40 MS/s DAC words -> 16 MS/s RX IQ10 words (2.5x decimation).
        let n16 = (n40 * 2) / 5;
        let mut tx_iq = std::vec![0u32; 256];
        for i in 0..n16 {
            let s = Sample::from_esp_dac_iq10(raw40[(i * 5) / 2]);
            tx_iq.push(Sample::new(s.re, s.im).to_esp_iq10());
        }
        tx_iq.extend_from_slice(&[0u32; 256]);

        let mut scratch = std::boxed::Box::new(OfdmScratch::<5_504, 5_504, 680>::new());
        let mut got = false;
        let diag = modem.demod_burst_iq10_diag(prof, &tx_iq, &mut scratch, |f, _| {
            assert_eq!(f.payload_bytes(), &payload);
            got = true;
        });
        assert_eq!(diag, crate::ofdm::OfdmDiag::Ok);
        assert!(got);
    }

    #[test]
    fn csma_defers_when_channel_busy() {
        let (mut a, _) = make_pair(false);
        a.enqueue_tx(b"HELLO").expect("enq");
        let mut wire = [0u8; MAX_WIRE_LEN];
        // While channel_busy=true, session must defer instead of transmitting.
        assert_eq!(a.poll_action(1_000, true, &mut wire), SessionAction::Idle);
        assert_eq!(a.telemetry().csma_defers, 1);
        // Once backoff elapses and channel clears, frame transmits cleanly.
        let act = a.poll_action(100_000, false, &mut wire);
        assert!(matches!(act, SessionAction::TxFrame { is_ack: false, .. }));
    }

    #[test]
    fn fixed_policy_never_triggers_keepalive_or_anchor_fallback() {
        let mut cfg = LinkSessionConfig::dual_core_adaptive(0x1337, 0x0012, ROOT_ADDR, 1);
        cfg.link.mcs_policy = McsPolicy::Fixed(Mcs::Ofdm64Qam);
        cfg.initial_mcs = Mcs::Ofdm64Qam;
        let mut a: LinkSession<680, 8> = LinkSession::new(cfg);
        let mut wire = [0u8; MAX_WIRE_LEN];
        assert_eq!(
            a.poll_action(60_000_000, false, &mut wire),
            SessionAction::Idle
        );
        assert_eq!(a.current_mcs(), Mcs::Ofdm64Qam);
    }

    #[test]
    fn count_eligible_burst_respects_rx_ring_capacity() {
        let mut cfg = LinkSessionConfig::dual_core_adaptive(0x1337, 0x0012, ROOT_ADDR, 1);
        cfg.link.mcs_policy = McsPolicy::Fixed(Mcs::Ofdm64Qam);
        cfg.initial_mcs = Mcs::Ofdm64Qam;
        cfg.link.ack_mode = AckMode::SackWindow(4);
        cfg.tx_burst_max = 4;
        cfg.rx_burst_cap_words = 14_080;
        if cfg!(feature = "crypto-ccm") {
            cfg.link.key = Some(LinkKey::new([0x42; 16]));
        }
        let mut s: LinkSession<680, 4> = LinkSession::new(cfg);
        let max_pay = s.active_max_payload();
        assert!(max_pay >= 646);
        let big = [0xAAu8; 680];
        for _ in 0..4 {
            s.enqueue_tx(&big[..max_pay]).expect("enqueue big");
        }
        // Two full-MTU OFDM-64QAM bursts fit in 14,080 words; a third must be refused.
        assert_eq!(s.count_eligible_burst(max_pay, 4), 2);

        // Four small 64 B bursts easily fit in 14,080 words.
        s.reset(cfg);
        let small = [0x55u8; 64];
        for _ in 0..4 {
            s.enqueue_tx(&small).expect("enqueue small");
        }
        assert_eq!(s.count_eligible_burst(max_pay, 4), 4);
    }

    #[test]
    fn two_consecutive_txop_failures_gate_anchor_fallback() {
        let mut cfg = LinkSessionConfig::dual_core_adaptive(0x1337, 0x0012, ROOT_ADDR, 1);
        cfg.link.mcs_policy = McsPolicy::Auto {
            min: Mcs::Msk2m,
            max: Mcs::Ofdm64Qam,
        };
        cfg.initial_mcs = Mcs::Ofdm64Qam;
        cfg.link.ack_mode = AckMode::Immediate;
        cfg.link.max_retries = 2;
        let mut s: LinkSession<680, 4> = LinkSession::new(cfg);
        let mut wire = [0u8; MAX_WIRE_LEN];
        let mut now = 0u64;

        // Enqueue two frames; drop all ACKs so both exhaust retries.
        s.enqueue_tx(b"PKT1").expect("enq 1");
        s.enqueue_tx(b"PKT2").expect("enq 2");

        // Drive frame 1 through initial TX + 2 retries -> 1st TXOP failure must keep OFDM-64QAM.
        while s.telemetry().tx_fail < 1 {
            if matches!(
                s.poll_action(now, false, &mut wire),
                SessionAction::TxFrame { .. }
            ) {
                s.on_tx_complete(now + 200);
            }
            now += 10_000;
        }
        assert_eq!(s.current_mcs(), Mcs::Ofdm64Qam);
        assert_eq!(s.telemetry().anchor_fallbacks, 0);

        // Drive frame 2 through retries -> 2nd consecutive TXOP failure triggers anchor fallback.
        while s.telemetry().tx_fail < 2 {
            if matches!(
                s.poll_action(now, false, &mut wire),
                SessionAction::TxFrame { .. }
            ) {
                s.on_tx_complete(now + 200);
            }
            now += 10_000;
        }
        assert_eq!(s.current_mcs(), Mcs::Msk2m);
        assert_eq!(s.telemetry().anchor_fallbacks, 1);
    }
}
