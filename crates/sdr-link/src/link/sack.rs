//! Sender and receiver 16-packet Selective ACK (`SACK`) window trackers.

use crate::frame::{CsaExt, FrameFlags, LinkHeader, Mcs};

/// Sender-side 16-packet Selective ACK (`SACK`) burst window.
///
/// Tracks `len` (`1..=16`) frames starting at `base_seq`. Each non-final frame sets
/// `FrameFlags::FRAG`, while the final slot clears `FRAG` to signal the peer to reply
/// with a single `SACK` bitmap. Retransmitting any missing slot via
/// [`Self::header_for_slot`] reproduces identical header fields so RFC 3610 AES-CCM
/// nonces and AAD remain bit-for-bit identical on retry (provided the caller supplies
/// the exact same payload bytes and length).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SackTxWindow {
    net_id: u16,
    src_addr: u16,
    dst_addr: u16,
    mcs: Mcs,
    peer_mcs_hint: Mcs,
    csa: Option<CsaExt>,
    encrypted: bool,
    rx_snr_db: i8,
    base_seq: u16,
    base_epoch: u32,
    len: u8,
    acked_mask: u16,
}

impl SackTxWindow {
    #[allow(clippy::too_many_arguments)]
    pub(crate) const fn new(
        net_id: u16,
        src_addr: u16,
        dst_addr: u16,
        mcs: Mcs,
        peer_mcs_hint: Mcs,
        csa: Option<CsaExt>,
        encrypted: bool,
        rx_snr_db: i8,
        base_seq: u16,
        base_epoch: u32,
        len: u8,
    ) -> Self {
        Self {
            net_id,
            src_addr,
            dst_addr,
            mcs,
            peer_mcs_hint,
            csa,
            encrypted,
            rx_snr_db,
            base_seq,
            base_epoch,
            len,
            acked_mask: 0,
        }
    }

    /// Starting sequence number of this burst window.
    #[must_use]
    pub const fn base_seq(&self) -> u16 {
        self.base_seq
    }

    /// Number of frames in this burst (`1..=16`).
    #[must_use]
    pub const fn len(&self) -> u8 {
        self.len
    }

    /// Returns `true` when `len == 0` (never true for windows from `begin_sack_burst`).
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns the bitmask of slots (`0..len`) already acknowledged.
    #[must_use]
    pub const fn acked_mask(&self) -> u16 {
        self.acked_mask
    }

    /// Returns the bitmask of slots (`0..len`) still awaiting acknowledgement.
    #[must_use]
    pub const fn missing_mask(&self) -> u16 {
        let full = ((1u32 << self.len) - 1) as u16;
        full & !self.acked_mask
    }

    /// Returns `true` when every slot in `0..len` has been acknowledged.
    #[must_use]
    pub const fn is_complete(&self) -> bool {
        self.missing_mask() == 0
    }

    /// Returns the number of acknowledged frames in this burst.
    #[must_use]
    pub const fn acked_count(&self) -> u8 {
        self.acked_mask.count_ones() as u8
    }

    /// Returns the `peer_mcs_hint` advertised on every frame in this burst.
    #[must_use]
    pub(crate) const fn peer_mcs_hint(&self) -> Mcs {
        self.peer_mcs_hint
    }

    /// Overrides `peer_mcs_hint` before the burst is transmitted (used to defer a voluntary
    /// MCS step-down until queued frames larger than the target MCS MTU have drained).
    pub(crate) fn set_peer_mcs_hint(&mut self, mcs: Mcs) {
        self.peer_mcs_hint = mcs;
    }

    /// Returns the deterministic [`LinkHeader`] for burst slot `slot` (`0..len`).
    ///
    /// Sets `FrameFlags::FRAG` deterministically to `slot + 1 < self.len` so
    /// selective retransmissions produce bit-for-bit identical headers under
    /// AES-128-CCM. Callers must pass the exact same `payload_len` and payload
    /// bytes when retransmitting a slot to avoid nonce reuse.
    #[must_use]
    pub const fn header_for_slot(&self, slot: u8, payload_len: u16) -> LinkHeader {
        let seq = self.base_seq.wrapping_add(slot as u16);
        let epoch = if self.encrypted {
            let ep = if seq < self.base_seq {
                self.base_epoch.wrapping_add(1)
            } else {
                self.base_epoch
            };
            Some(ep)
        } else {
            None
        };
        let mut flags = 0u8;
        if self.encrypted {
            flags |= FrameFlags::ENC;
        }
        if slot + 1 < self.len {
            flags |= FrameFlags::FRAG;
        }
        let csa = if slot + 1 == self.len { self.csa } else { None };
        if csa.is_some() {
            flags |= FrameFlags::CSA;
        }
        LinkHeader {
            net_id: self.net_id,
            flags: FrameFlags(flags),
            current_mcs: self.mcs,
            peer_mcs_hint: self.peer_mcs_hint,
            src_addr: self.src_addr,
            dst_addr: self.dst_addr,
            seq,
            rx_snr_db: self.rx_snr_db,
            payload_len,
            csa,
            epoch,
        }
    }

    /// Applies an incoming `(sack_base, sack_bitmap)` SACK report to this window.
    /// Returns the number of newly acknowledged slots.
    pub fn apply_sack(&mut self, sack_base: u16, sack_bitmap: u16) -> u8 {
        // Stop-and-wait TXOP windows never transmit past `base_seq + len - 1`, so a
        // peer's cumulative `sack_base` cannot legitimately exceed `base_seq + len`.
        // Reject impossible future bases (e.g. a stale pre-reboot SACK) rather than
        // falsely acknowledging unreceived slots.
        let advance = sack_base.wrapping_sub(self.base_seq) as i16;
        if advance > i16::from(self.len) {
            return 0;
        }
        let prev = self.acked_mask;
        for slot in 0..self.len {
            let seq = self.base_seq.wrapping_add(u16::from(slot));
            let delta = seq.wrapping_sub(sack_base) as i16;
            if delta < 0 || ((delta as u16) < 16 && (sack_bitmap & (1u16 << (delta as u16))) != 0) {
                self.acked_mask |= 1u16 << slot;
            }
        }
        (self.acked_mask & !prev).count_ones() as u8
    }
}

/// Receiver-side 16-packet Selective ACK (`SACK`) reordering and bitmap tracker.
///
/// Tracks `base_seq` (the lowest sequence number not yet received) and a 16-bit
/// out-of-order `bitmap` where bit `k` corresponds to `base_seq.wrapping_add(k)`.
/// Automatically advances `base_seq` across contiguous received runs so a clean
/// 8-packet burst replies with `(base_seq = start + 8, bitmap = 0x0000)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SackRxWindow {
    initialized: bool,
    base_seq: u16,
    bitmap: u16,
}

impl SackRxWindow {
    /// Creates an uninitialized SACK RX tracker (synchronizes on first frame's `seq`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            initialized: false,
            base_seq: 0,
            bitmap: 0,
        }
    }

    /// Resets the RX tracker for a fresh session or burst starting at `expected_base`.
    pub fn reset_to(&mut self, expected_base: u16) {
        self.initialized = true;
        self.base_seq = expected_base;
        self.bitmap = 0;
    }

    /// Clears initialization so the next received frame anchors `base_seq`.
    pub fn clear(&mut self) {
        self.initialized = false;
        self.base_seq = 0;
        self.bitmap = 0;
    }

    /// Returns the lowest unreceived sequence number (`base_seq`).
    #[must_use]
    pub const fn base_seq(&self) -> u16 {
        self.base_seq
    }

    /// Returns the 16-bit out-of-order received bitmap relative to `base_seq`.
    #[must_use]
    pub const fn bitmap(&self) -> u16 {
        self.bitmap
    }

    /// Records reception of frame `seq`. Returns `true` if `seq` is a fresh,
    /// previously unseen frame within the active window, or `false` if duplicate/stale.
    pub fn record_rx(&mut self, seq: u16) -> bool {
        if !self.initialized {
            self.initialized = true;
            self.base_seq = seq.wrapping_add(1);
            self.bitmap = 0;
            return true;
        }
        let delta = seq.wrapping_sub(self.base_seq) as i16;
        if delta < 0 {
            return false;
        }
        let off = delta as u16;
        if off >= 16 {
            self.base_seq = seq.wrapping_add(1);
            self.bitmap = 0;
            return true;
        }
        let bit = 1u16 << off;
        if (self.bitmap & bit) != 0 {
            return false;
        }
        self.bitmap |= bit;
        while (self.bitmap & 1) != 0 {
            self.base_seq = self.base_seq.wrapping_add(1);
            self.bitmap >>= 1;
        }
        true
    }

    /// Encodes `[base_seq: u16 LE, bitmap: u16 LE]` into the 4-byte `SACK` payload.
    #[must_use]
    pub const fn encode_payload(&self) -> [u8; 4] {
        let b = self.base_seq.to_le_bytes();
        let m = self.bitmap.to_le_bytes();
        [b[0], b[1], m[0], m[1]]
    }
}

impl Default for SackRxWindow {
    fn default() -> Self {
        Self::new()
    }
}
