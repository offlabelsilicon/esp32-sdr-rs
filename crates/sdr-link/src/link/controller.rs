//! Stateful `sdr-link` MAC, negotiated MCS, CSA, nonce-epoch safety, and
//! 64-bit sliding-window anti-replay controller.

use sdr_core::{ISM_BINS, LinkStats, RxMeta};

use crate::frame::{CsaExt, FrameFlags, LinkFrame, LinkHeader, Mcs, ROOT_ADDR, SNR_UNKNOWN};

use super::channel::{ism_ch_to_khz, khz_to_ism_ch};
use super::sack::{SackRxWindow, SackTxWindow};
use super::{ChannelPolicy, LinkConfig};

/// Errors preventing safe AES-128-CCM nonce allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkNonceError {
    /// Wrapping `tx_seq` into `tx_epoch + 1` requires the caller to persist and
    /// acknowledge `tx_epoch + 1` via [`LinkController::acknowledge_epoch_reserved`]
    /// first so a sudden reboot cannot roll back the epoch and reuse nonces.
    EpochNotReserved,
    /// `tx_epoch` reached `u32::MAX` and cannot advance without rekeying.
    EpochExhausted,
}

/// Stateful, zero-heap `sdr-link` MAC and negotiated MCS controller.
pub struct LinkController {
    cfg: LinkConfig,
    current_mcs: Mcs,
    active_ch: u8,
    tx_seq: u16,
    tx_epoch: u32,
    /// Highest epoch durably reserved in non-volatile storage (prevents rollback on reboot).
    reserved_epoch: u32,
    /// Set once `tx_seq` has wrapped from `0xFFFF` and the next TX must enter `tx_epoch + 1`.
    epoch_wrap_pending: bool,
    snr_local_q4: i16,
    snr_peer_q4: i16,
    last_rx_snr_db: i8,
    last_peer_snr_db: i8,
    up_streak: u8,
    fail_streak: u8,
    /// Highest accepted 48-bit monotonic counter `(epoch << 16) | seq`.
    rx_max_counter: u64,
    /// 64-bit sliding anti-replay bitmap (bit `k` set => `rx_max_counter - k` was seen).
    rx_replay_bitmap: u64,
    rx_replay_init: bool,
    pending_csa: Option<CsaExt>,
    /// `(seq_of_final_csa_frame, ch_next)` committed once the peer ACKs `csa_count == 1`.
    pending_csa_commit: Option<(u16, u8)>,
    stats: LinkStats,
}

impl LinkController {
    /// Creates a new `LinkController` starting at `initial_mcs` (clamped to `cfg.mcs_bounds()`)
    /// and persisted `initial_epoch` (incremented on boot when `crypto-ccm` is enabled).
    #[must_use]
    pub const fn new(cfg: LinkConfig, initial_mcs: Mcs, initial_epoch: u32) -> Self {
        let (min_m, max_m) = cfg.mcs_bounds();
        let clamped = if (initial_mcs as u8) < (min_m as u8) {
            min_m
        } else if (initial_mcs as u8) > (max_m as u8) {
            max_m
        } else {
            initial_mcs
        };
        let active_ch = match cfg.channel_policy {
            ChannelPolicy::Fixed(freq_khz) => khz_to_ism_ch(freq_khz),
            ChannelPolicy::Adaptive { home_ch, .. } => {
                if home_ch >= ISM_BINS as u8 {
                    (ISM_BINS - 1) as u8
                } else {
                    home_ch
                }
            }
        };
        Self {
            cfg,
            current_mcs: clamped,
            active_ch,
            tx_seq: 0,
            tx_epoch: initial_epoch,
            reserved_epoch: initial_epoch,
            epoch_wrap_pending: false,
            snr_local_q4: i16::MIN,
            snr_peer_q4: i16::MIN,
            last_rx_snr_db: SNR_UNKNOWN,
            last_peer_snr_db: SNR_UNKNOWN,
            up_streak: 0,
            fail_streak: 0,
            rx_max_counter: 0,
            rx_replay_bitmap: 0,
            rx_replay_init: false,
            pending_csa: None,
            pending_csa_commit: None,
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

    /// Returns the currently active 1 MHz ISM channel (`0..=82`).
    #[must_use]
    pub const fn active_ch(&self) -> u8 {
        self.active_ch
    }

    /// Returns the currently active LO frequency in kHz.
    #[must_use]
    pub const fn active_freq_khz(&self) -> u32 {
        ism_ch_to_khz(self.active_ch)
    }

    /// Returns the configured home/fixed LO frequency in kHz.
    #[must_use]
    pub const fn home_freq_khz(&self) -> u32 {
        match self.cfg.channel_policy {
            ChannelPolicy::Fixed(f) => f,
            ChannelPolicy::Adaptive { home_ch, .. } => ism_ch_to_khz(home_ch),
        }
    }

    /// Explicitly sets the active 1 MHz ISM channel (`0..=82`).
    pub fn set_active_ch(&mut self, ch: u8) {
        if (ch as usize) < ISM_BINS {
            self.active_ch = ch;
        }
    }

    /// Applies an incoming peer CSA extension (call after transmitting the ACK on the
    /// old channel). Returns `Some(new_ch)` when `csa_count <= 1` and the radio must retune.
    pub fn on_csa_received(&mut self, csa: CsaExt) -> Option<u8> {
        if csa.csa_count <= 1 && (csa.ch_next as usize) < ISM_BINS {
            self.active_ch = csa.ch_next;
            Some(csa.ch_next)
        } else {
            None
        }
    }

    /// Checks whether the ACK for `acked_seq` completed our scheduled `CSA` countdown;
    /// if so, updates `active_ch` and returns `Some(new_ch)` so the caller retunes.
    pub fn commit_csa_on_ack(&mut self, acked_seq: u16) -> Option<u8> {
        if let Some((final_seq, ch_next)) = self.pending_csa_commit
            && final_seq == acked_seq
        {
            self.pending_csa_commit = None;
            self.active_ch = ch_next;
            return Some(ch_next);
        }
        None
    }

    /// Returns `true` if a scheduled CSA countdown is still in flight or awaiting final ACK.
    #[must_use]
    pub const fn has_pending_csa(&self) -> bool {
        self.pending_csa.is_some() || self.pending_csa_commit.is_some()
    }

    /// Rescue fallback for `ChannelPolicy::Adaptive`: returns `Some(home_ch)` and resets
    /// `active_ch` to `home_ch` if the link is currently off the home channel.
    pub fn rescue_home_channel(&mut self) -> Option<u8> {
        if let ChannelPolicy::Adaptive { home_ch, .. } = self.cfg.channel_policy {
            let clamped = home_ch.min((ISM_BINS - 1) as u8);
            self.pending_csa = None;
            self.pending_csa_commit = None;
            if self.active_ch != clamped {
                self.active_ch = clamped;
                return Some(clamped);
            }
        }
        None
    }

    /// Returns the active configuration.
    #[must_use]
    pub const fn config(&self) -> LinkConfig {
        self.cfg
    }

    /// Returns the currently negotiated MCS.
    #[must_use]
    pub const fn current_mcs(&self) -> Mcs {
        self.current_mcs
    }

    /// Returns the current link statistics snapshot.
    #[must_use]
    pub const fn stats(&self) -> LinkStats {
        self.stats
    }

    /// Returns the last measured local RX SNR in whole dB (`SNR_UNKNOWN` if none).
    #[must_use]
    pub const fn last_rx_snr_db(&self) -> i8 {
        self.last_rx_snr_db
    }

    /// Returns the last SNR reported by the remote peer in whole dB (`SNR_UNKNOWN` if none).
    #[must_use]
    pub const fn last_peer_snr_db(&self) -> i8 {
        self.last_peer_snr_db
    }

    /// Derived keepalive probe cadence in milliseconds when operating above anchor MCS
    /// or off the home channel, scaled from the active tier's SACK timeout (`>= 400 ms`).
    #[must_use]
    pub const fn keepalive_interval_ms(&self, active_payload: usize) -> u32 {
        let base = self
            .current_mcs
            .sack_timeout_ms(active_payload)
            .saturating_mul(16);
        if base < 400 { 400 } else { base }
    }

    /// Derived silence deadline (`T_lost`) in milliseconds after which an unresponsive
    /// peer falls back to `(min_mcs, home_ch)` to guarantee bilateral convergence.
    #[must_use]
    pub const fn silence_fallback_ms(&self, active_payload: usize) -> u32 {
        let ka = self.keepalive_interval_ms(active_payload);
        let retries = if self.cfg.max_retries < 2 {
            2u32
        } else {
            self.cfg.max_retries as u32
        };
        ka.saturating_mul(retries + 1)
    }

    /// Returns the current TX epoch counter.
    #[must_use]
    pub const fn tx_epoch(&self) -> u32 {
        self.tx_epoch
    }

    /// Returns `true` when `tx_seq` is approaching wrap (`>= 0xFF00`) and the caller
    /// should persist `tx_epoch + 1` to non-volatile storage via
    /// [`Self::acknowledge_epoch_reserved`] before wrapping.
    #[must_use]
    pub const fn needs_epoch_reservation(&self) -> bool {
        self.cfg.key.is_some()
            && (self.epoch_wrap_pending || self.tx_seq >= 0xFF00)
            && self.reserved_epoch <= self.tx_epoch
    }

    /// Marks `new_reserved_epoch` as durably persisted in non-volatile storage.
    pub fn acknowledge_epoch_reserved(&mut self, new_reserved_epoch: u32) {
        if new_reserved_epoch > self.reserved_epoch {
            self.reserved_epoch = new_reserved_epoch;
        }
    }

    /// Schedules a coordinated Channel Switch Announcement (`CSA`) across the next `count` frames.
    pub fn schedule_csa(&mut self, ch_next: u8, count: u8) {
        if ch_next < 83 && count > 0 {
            self.pending_csa = Some(CsaExt {
                ch_next,
                csa_count: count,
            });
        }
    }

    /// Advances `tx_epoch` safely when wrapping `tx_seq`, enforcing durable epoch reservation
    /// and refusing `u32::MAX` rollover on encrypted links.
    fn advance_epoch_if_pending(&mut self) -> Result<(), LinkNonceError> {
        if !self.epoch_wrap_pending {
            return Ok(());
        }
        if self.cfg.key.is_some() {
            let next_epoch = self
                .tx_epoch
                .checked_add(1)
                .ok_or(LinkNonceError::EpochExhausted)?;
            if next_epoch > self.reserved_epoch {
                return Err(LinkNonceError::EpochNotReserved);
            }
            self.tx_epoch = next_epoch;
        } else {
            self.tx_epoch = self.tx_epoch.wrapping_add(1);
        }
        self.epoch_wrap_pending = false;
        Ok(())
    }

    /// Allocates the next strictly monotonic `(epoch, seq)` pair for any outgoing frame
    /// (DATA, ACK, or SACK — never echoing a peer's `seq` in the header).
    fn next_tx_nonce_seq(&mut self) -> Result<(Option<u32>, u16), LinkNonceError> {
        self.advance_epoch_if_pending()?;
        let seq = self.tx_seq;
        let (next_seq, wrapped) = self.tx_seq.overflowing_add(1);
        self.tx_seq = next_seq;
        if wrapped {
            self.epoch_wrap_pending = true;
        }
        let epoch = if self.cfg.key.is_some() {
            Some(self.tx_epoch)
        } else {
            None
        };
        Ok((epoch, seq))
    }

    /// Symmetric-rounded integer divide by 4 (zero downward truncation bias).
    #[inline]
    const fn div_round_4(v: i32) -> i32 {
        if v >= 0 { (v + 2) / 4 } else { (v - 2) / 4 }
    }

    /// Rounds a Q4 (`1/16 dB`) SNR value symmetrically to whole dB.
    #[inline]
    fn q4_to_db(q4: i16) -> i8 {
        let v = i32::from(q4);
        let db = if v >= 0 {
            (v + 8) >> 4
        } else {
            -((-v + 8) >> 4)
        };
        if db < -40 {
            -40
        } else if db > 60 {
            60
        } else {
            db as i8
        }
    }

    /// Smooths an incoming Q4 (`1/16 dB`) SNR measurement (`alpha = 1/4` for normal
    /// per-packet jitter, fast-attack `alpha = 3/4` on genuine `>= 8 dB` fades) with
    /// symmetric rounding so zero-mean jitter never ratchets the estimate low.
    #[inline]
    fn smooth_snr_q4(prev_q4: i16, sample_q4: i16) -> i16 {
        let clamped = sample_q4.clamp(-640, 960);
        if prev_q4 == i16::MIN {
            return clamped;
        }
        let p = i32::from(prev_q4);
        let s = i32::from(clamped);
        let next = if p - s >= 128 {
            Self::div_round_4(p + s * 3)
        } else {
            Self::div_round_4(p * 3 + s)
        };
        next.clamp(-640, 960) as i16
    }

    #[inline]
    fn update_local_snr_q4(&mut self, snr_db_q4: i16) {
        self.snr_local_q4 = Self::smooth_snr_q4(self.snr_local_q4, snr_db_q4);
        self.last_rx_snr_db = Self::q4_to_db(self.snr_local_q4);
    }

    #[inline]
    fn update_peer_snr(&mut self, peer_snr_db: i8) {
        if peer_snr_db != SNR_UNKNOWN {
            let sample_q4 = i16::from(peer_snr_db.clamp(-40, 60)) * 16;
            self.snr_peer_q4 = Self::smooth_snr_q4(self.snr_peer_q4, sample_q4);
            self.last_peer_snr_db = Self::q4_to_db(self.snr_peer_q4);
        }
    }

    /// Computes the desired next MCS based on smoothed bidirectional SNR and policy.
    #[must_use]
    pub fn desired_mcs(&self) -> Mcs {
        let (min_m, max_m) = self.cfg.mcs_bounds();
        if min_m == max_m {
            return self.current_mcs;
        }
        let eff_snr = match (self.last_rx_snr_db, self.last_peer_snr_db) {
            (SNR_UNKNOWN, SNR_UNKNOWN) => return self.current_mcs,
            (a, SNR_UNKNOWN) => a,
            (SNR_UNKNOWN, b) => b,
            (a, b) => a.min(b),
        };

        // Fast step-down if smoothed effective SNR drops below current MCS floor.
        // When stepping down from coded `OfdmQpsk` (12 dB floor), skip uncoded `Msk4m`
        // (14 dB floor) straight to `Msk2m` (9 dB floor) if `Msk2m` is allowed.
        if eff_snr < self.current_mcs.min_snr_db()
            && let Some(mut lower) = self.current_mcs.step_down(min_m)
        {
            if lower == Mcs::Msk4m
                && self.current_mcs == Mcs::OfdmQpsk
                && (min_m as u8) <= (Mcs::Msk2m as u8)
            {
                lower = Mcs::Msk2m;
            }
            return lower;
        }

        // Conservative step-up: require `up_streak` clean ACKs + `>= 3 dB` hysteresis above
        // next tier's operational floor (3 dB deadband prevents tier oscillation).
        // When OFDM tiers are enabled (`max_m >= OfdmQpsk`), step from `Msk2m` directly into
        // coded `OfdmQpsk` (4.8 Mbps + K=7 R1/2 + HARQ, 12 dB floor) rather than stopping on
        // uncoded `Msk4m` (4.0 Mbps, 14 dB floor).
        if self.up_streak >= self.cfg.up_streak_threshold
            && let Some(mut higher) = self.current_mcs.step_up(max_m)
        {
            if higher == Mcs::Msk4m && (max_m as u8) >= (Mcs::OfdmQpsk as u8) {
                higher = Mcs::OfdmQpsk;
            }
            if eff_snr >= higher.min_snr_db().saturating_add(3) {
                return higher;
            }
        }

        self.current_mcs
    }

    /// Builds the next outgoing DATA header (including `peer_mcs_hint` and optional `CSA`/`ENC`).
    ///
    /// # Errors
    /// Returns [`LinkNonceError`] if an encrypted link would wrap into an unreserved
    /// or exhausted epoch.
    pub fn prepare_data_header(
        &mut self,
        dst_addr: u16,
        payload_len: u16,
    ) -> Result<LinkHeader, LinkNonceError> {
        let (epoch, seq) = self.next_tx_nonce_seq()?;
        let mut flags = 0u8;
        if epoch.is_some() {
            flags |= FrameFlags::ENC;
        }
        let hint = self.desired_mcs();
        let csa = self.pending_csa;
        if let Some(ext) = &mut self.pending_csa {
            flags |= FrameFlags::CSA;
            if ext.csa_count <= 1 {
                self.pending_csa_commit = Some((seq, ext.ch_next));
                self.pending_csa = None;
            } else {
                ext.csa_count -= 1;
            }
        }
        Ok(LinkHeader {
            net_id: self.cfg.net_id,
            flags: FrameFlags(flags),
            current_mcs: self.current_mcs,
            peer_mcs_hint: hint,
            src_addr: self.cfg.node_addr,
            dst_addr,
            seq,
            rx_snr_db: self.last_rx_snr_db,
            payload_len,
            csa,
            epoch,
        })
    }

    /// Builds an immediate ACK header in response to a received DATA frame `rx_frame`,
    /// echoing agreement (`MCS_COMMIT`) if the peer requested a valid MCS shift.
    ///
    /// Returns `(ack_header, ack_payload_2b, commit_mcs_after_tx)`. The caller must
    /// transmit the ACK using `self.current_mcs` first, and only then call
    /// [`Self::apply_committed_mcs`] if `commit_mcs_after_tx` is `Some(next)`.
    ///
    /// # Errors
    /// Returns [`LinkNonceError`] if an encrypted link would wrap into an unreserved
    /// or exhausted epoch.
    pub fn prepare_ack_for(
        &mut self,
        rx_frame: &LinkFrame,
        rx_meta: RxMeta,
    ) -> Result<(LinkHeader, [u8; 2], Option<Mcs>), LinkNonceError> {
        let (epoch, seq) = self.next_tx_nonce_seq()?;

        self.update_local_snr_q4(rx_meta.snr_db_q4);
        self.update_peer_snr(rx_frame.hdr.rx_snr_db);
        let snr_db = self.last_rx_snr_db;
        self.stats.rx_ok = self.stats.rx_ok.wrapping_add(1);
        self.stats.last_meta = rx_meta;

        let (min_m, max_m) = self.cfg.mcs_bounds();
        let req = rx_frame.hdr.peer_mcs_hint;
        let req_valid = (req as u8) >= (min_m as u8) && (req as u8) <= (max_m as u8);

        let mut flags = FrameFlags::ACK;
        let mut commit_next = None;
        let reply_hint = if req != self.current_mcs && req_valid {
            flags |= FrameFlags::MCS_COMMIT;
            commit_next = Some(req);
            req
        } else {
            self.current_mcs
        };

        if epoch.is_some() {
            flags |= FrameFlags::ENC;
        }

        let hdr = LinkHeader {
            net_id: self.cfg.net_id,
            flags: FrameFlags(flags),
            current_mcs: self.current_mcs,
            peer_mcs_hint: reply_hint,
            src_addr: self.cfg.node_addr,
            dst_addr: rx_frame.hdr.src_addr,
            seq,
            rx_snr_db: snr_db,
            payload_len: 2,
            csa: None,
            epoch,
        };
        let ack_pay = rx_frame.hdr.seq.to_le_bytes();
        Ok((hdr, ack_pay, commit_next))
    }

    /// Records a completed unacknowledged (`AckMode::None`) transmission in [`LinkStats`].
    pub fn record_unacked_tx(&mut self) {
        self.stats.tx_ok = self.stats.tx_ok.wrapping_add(1);
    }

    /// Records a TX retransmission attempt without altering `tx_fail` or MCS state.
    pub fn record_tx_retry(&mut self) {
        self.stats.tx_retries = self.stats.tx_retries.wrapping_add(1);
        self.up_streak = 0;
    }

    /// Records `count` permanently failed/dropped user TX frames in [`LinkStats`].
    pub fn record_tx_fail(&mut self, count: u32) {
        self.stats.tx_fail = self.stats.tx_fail.wrapping_add(count);
        self.up_streak = 0;
        self.fail_streak = 0;
    }

    /// Reverts one `tx_ok` increment for an internal 0-byte keepalive probe so
    /// `tx_ok + tx_fail` strictly equals retired user frames for monotonic flow control.
    pub fn undo_internal_tx_ok(&mut self) {
        self.stats.tx_ok = self.stats.tx_ok.wrapping_sub(1);
    }

    /// Records one valid received DATA frame in [`LinkStats`] (used for SACK burst RX).
    pub fn record_rx_data(&mut self, rx_meta: RxMeta) {
        self.stats.rx_ok = self.stats.rx_ok.wrapping_add(1);
        self.stats.last_meta = rx_meta;
        self.update_local_snr_q4(rx_meta.snr_db_q4);
    }

    /// Commits a negotiated MCS transition (called immediately after transmitting the
    /// agreeing ACK or receiving an `MCS_COMMIT` ACK from the peer).
    pub fn apply_committed_mcs(&mut self, next: Mcs) {
        let (min_m, max_m) = self.cfg.mcs_bounds();
        if (next as u8) >= (min_m as u8) && (next as u8) <= (max_m as u8) {
            self.current_mcs = next;
            self.up_streak = 0;
            self.fail_streak = 0;
        }
    }

    /// Processes a received ACK frame matching `expected_seq`, updating SNR telemetry,
    /// stats, and negotiated MCS state. Returns `Some(new_mcs)` if an MCS transition
    /// was committed on this ACK.
    pub fn on_ack_received(
        &mut self,
        ack_frame: &LinkFrame,
        ack_meta: RxMeta,
        expected_seq: u16,
        rtt_us: u32,
    ) -> Option<Mcs> {
        if ack_frame.acked_seq() != Some(expected_seq) {
            return None;
        }
        self.stats.tx_ok = self.stats.tx_ok.wrapping_add(1);
        self.stats.last_rtt_us = rtt_us;
        self.stats.last_meta = ack_meta;

        self.update_local_snr_q4(ack_meta.snr_db_q4);
        self.update_peer_snr(ack_frame.hdr.rx_snr_db);
        self.fail_streak = 0;
        self.up_streak = self.up_streak.saturating_add(1);

        if ack_frame.hdr.flags.has(FrameFlags::MCS_COMMIT) {
            let next = ack_frame.hdr.peer_mcs_hint;
            if next != self.current_mcs {
                self.apply_committed_mcs(next);
                return Some(next);
            }
        }
        None
    }

    /// Records a missed ACK / timeout. After `max_retries` consecutive misses, drops
    /// back to the lower MCS (or anchor `min_mcs`) and returns `Some(new_mcs)`.
    pub fn on_tx_timeout(&mut self) -> Option<Mcs> {
        self.stats.tx_retries = self.stats.tx_retries.wrapping_add(1);
        self.up_streak = 0;
        self.fail_streak = self.fail_streak.saturating_add(1);
        if self.fail_streak >= self.cfg.max_retries {
            self.stats.tx_fail = self.stats.tx_fail.wrapping_add(1);
            self.fail_streak = 0;
            let (min_m, _) = self.cfg.mcs_bounds();
            if let Some(lower) = self.current_mcs.step_down(min_m) {
                self.current_mcs = lower;
                return Some(lower);
            }
        }
        None
    }

    /// Forces fallback to the configured anchor (`min_mcs`, e.g. `MCS 0` CSS SF8)
    /// when a responder has heard no frames for `T_lost`.
    pub fn fallback_to_anchor(&mut self) -> Option<Mcs> {
        let (min_m, _) = self.cfg.mcs_bounds();
        if self.current_mcs == min_m {
            None
        } else {
            self.current_mcs = min_m;
            self.up_streak = 0;
            self.fail_streak = 0;
            Some(min_m)
        }
    }

    /// Returns the highest accepted 48-bit `(epoch << 16) | seq` counter from the peer,
    /// or `None` before the first data frame is received.
    #[must_use]
    pub const fn rx_max_counter(&self) -> Option<u64> {
        if self.rx_replay_init {
            Some(self.rx_max_counter)
        } else {
            None
        }
    }

    /// Checks and updates the 64-entry sliding `(epoch, seq)` anti-replay window.
    ///
    /// Accepts strictly newer frames and unseen out-of-order frames within the last
    /// 64 sequence numbers (so 16-packet SACK bursts and selective retransmits pass
    /// cleanly), while rejecting exact duplicates and frames older than 64 behind
    /// the highest received counter.
    pub fn accept_replay_window(&mut self, hdr: &LinkHeader) -> bool {
        let ctr = (u64::from(hdr.epoch.unwrap_or(0)) << 16) | u64::from(hdr.seq);
        if !self.rx_replay_init {
            self.rx_max_counter = ctr;
            self.rx_replay_bitmap = 1;
            self.rx_replay_init = true;
            return true;
        }
        if ctr > self.rx_max_counter {
            let shift = ctr - self.rx_max_counter;
            self.rx_replay_bitmap = if shift >= 64 {
                1
            } else {
                (self.rx_replay_bitmap << shift) | 1
            };
            self.rx_max_counter = ctr;
            true
        } else {
            let age = self.rx_max_counter - ctr;
            if age >= 64 {
                return false;
            }
            let bit = 1u64 << age;
            if (self.rx_replay_bitmap & bit) != 0 {
                return false;
            }
            self.rx_replay_bitmap |= bit;
            true
        }
    }

    /// Helper returning the default destination address (`ROOT_ADDR`).
    #[must_use]
    pub const fn root_addr() -> u16 {
        ROOT_ADDR
    }

    /// Starts a Selective ACK (`SACK`) burst window of `count` (`1..=16`) consecutive
    /// frames to `dst_addr` on `self.current_mcs`.
    ///
    /// Reserves `count` monotonic TX sequence numbers and snapshots immutable header
    /// fields so selective retransmission of dropped slots reproduces byte-for-byte
    /// identical RFC 3610 AES-128-CCM frames.
    ///
    /// # Errors
    /// Returns [`LinkNonceError`] if any slot in the burst would cross into an
    /// unreserved or exhausted epoch on an encrypted link.
    pub fn begin_sack_burst(
        &mut self,
        dst_addr: u16,
        count: u8,
    ) -> Result<SackTxWindow, LinkNonceError> {
        self.advance_epoch_if_pending()?;
        let len = count.clamp(1, 16);
        let base_seq = self.tx_seq;
        let base_epoch = self.tx_epoch;
        let (end_seq, wrapped) = self.tx_seq.overflowing_add(u16::from(len));
        // If any slot within `0..len` wraps `u16` (i.e. `wrapped && end_seq > 0`), validate
        // that `base_epoch + 1` is already reserved before issuing those slot headers.
        if wrapped && end_seq > 0 && self.cfg.key.is_some() {
            let next_epoch = base_epoch
                .checked_add(1)
                .ok_or(LinkNonceError::EpochExhausted)?;
            if next_epoch > self.reserved_epoch {
                return Err(LinkNonceError::EpochNotReserved);
            }
            self.tx_epoch = next_epoch;
            self.tx_seq = end_seq;
        } else {
            self.tx_seq = end_seq;
            if wrapped {
                // Exactly landed on `end_seq == 0` -> defer epoch bump until next TX.
                self.epoch_wrap_pending = true;
            }
        }
        let hint = self.desired_mcs();
        let last_seq = base_seq.wrapping_add(u16::from(len - 1));
        let csa = self.pending_csa;
        if let Some(ext) = &mut self.pending_csa {
            if ext.csa_count <= 1 {
                self.pending_csa_commit = Some((last_seq, ext.ch_next));
                self.pending_csa = None;
            } else {
                ext.csa_count -= 1;
            }
        }
        Ok(SackTxWindow::new(
            self.cfg.net_id,
            self.cfg.node_addr,
            dst_addr,
            self.current_mcs,
            hint,
            csa,
            self.cfg.key.is_some(),
            self.last_rx_snr_db,
            base_seq,
            base_epoch,
            len,
        ))
    }

    /// Builds a Selective ACK (`SACK`) response frame from `rx_win`, carrying the
    /// responder's own strictly monotonic TX sequence number in the header (for RFC 3610
    /// AES-CCM nonce safety), `[base_seq: u16 LE, bitmap: u16 LE]` in the 4-byte payload,
    /// and echoing `MCS_COMMIT` when `peer_mcs_hint` requests a valid rate shift.
    ///
    /// Returns `(sack_header, sack_payload_4b, commit_mcs_after_tx)`. Transmit the SACK
    /// on `self.current_mcs` first, then call [`Self::apply_committed_mcs`] if `Some`.
    ///
    /// # Errors
    /// Returns [`LinkNonceError`] if an encrypted link would wrap into an unreserved
    /// or exhausted epoch.
    pub fn prepare_sack_for(
        &mut self,
        dst_addr: u16,
        rx_win: &SackRxWindow,
        rx_meta: RxMeta,
        peer_mcs_hint: Option<Mcs>,
        peer_snr_db: i8,
    ) -> Result<(LinkHeader, [u8; 4], Option<Mcs>), LinkNonceError> {
        let (epoch, seq) = self.next_tx_nonce_seq()?;
        self.update_local_snr_q4(rx_meta.snr_db_q4);
        self.update_peer_snr(peer_snr_db);
        let snr_db = self.last_rx_snr_db;
        self.stats.last_meta = rx_meta;

        let (min_m, max_m) = self.cfg.mcs_bounds();
        let mut flags = FrameFlags::ACK | FrameFlags::SACK;
        let mut commit_next = None;
        let reply_hint = if let Some(req) = peer_mcs_hint
            && req != self.current_mcs
            && (req as u8) >= (min_m as u8)
            && (req as u8) <= (max_m as u8)
        {
            flags |= FrameFlags::MCS_COMMIT;
            commit_next = Some(req);
            req
        } else {
            self.current_mcs
        };

        if epoch.is_some() {
            flags |= FrameFlags::ENC;
        }
        let hdr = LinkHeader {
            net_id: self.cfg.net_id,
            flags: FrameFlags(flags),
            current_mcs: self.current_mcs,
            peer_mcs_hint: reply_hint,
            src_addr: self.cfg.node_addr,
            dst_addr,
            seq,
            rx_snr_db: snr_db,
            payload_len: 4,
            csa: None,
            epoch,
        };
        Ok((hdr, rx_win.encode_payload(), commit_next))
    }

    /// Processes a received `SACK` frame against an active [`SackTxWindow`], updating
    /// `tx_win`, SNR telemetry, negotiated MCS, and pending CSA state.
    ///
    /// Returns `(newly_acked_slots, committed_mcs, committed_csa_ch)`.
    pub fn on_sack_received(
        &mut self,
        sack_frame: &LinkFrame,
        sack_meta: RxMeta,
        tx_win: &mut SackTxWindow,
        rtt_us: u32,
    ) -> (u8, Option<Mcs>, Option<u8>) {
        let Some((sack_base, sack_bitmap)) = sack_frame.sack_window() else {
            return (0, None, None);
        };
        let newly_acked = tx_win.apply_sack(sack_base, sack_bitmap);
        self.stats.tx_ok = self.stats.tx_ok.wrapping_add(u32::from(newly_acked));
        self.stats.last_rtt_us = rtt_us;
        self.stats.last_meta = sack_meta;
        self.update_local_snr_q4(sack_meta.snr_db_q4);
        self.update_peer_snr(sack_frame.hdr.rx_snr_db);
        if newly_acked > 0 {
            self.fail_streak = 0;
            self.up_streak = self.up_streak.saturating_add(1);
        }

        let mut committed_csa = None;
        if let Some((final_seq, ch_next)) = self.pending_csa_commit {
            let slot_off = final_seq.wrapping_sub(tx_win.base_seq());
            if usize::from(slot_off) < usize::from(tx_win.len())
                && (tx_win.acked_mask() & (1u16 << slot_off)) != 0
            {
                self.pending_csa_commit = None;
                self.active_ch = ch_next;
                committed_csa = Some(ch_next);
            }
        }

        let mut committed_mcs = None;
        if sack_frame.hdr.flags.has(FrameFlags::MCS_COMMIT) {
            let next = sack_frame.hdr.peer_mcs_hint;
            if next != self.current_mcs {
                self.apply_committed_mcs(next);
                committed_mcs = Some(next);
            }
        }
        (newly_acked, committed_mcs, committed_csa)
    }

    #[cfg(test)]
    pub(crate) fn set_tx_seq_for_test(&mut self, seq: u16) {
        self.tx_seq = seq;
    }
}
