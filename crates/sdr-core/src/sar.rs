//! `#![no_std]`, zero-heap Segmentation & Reassembly (SAR) for arbitrary datagrams
//! (e.g. `1280..=1500 B` IPv4/IPv6 packets) over dynamically sized packet-radio frames.
//!
//! ## Wire Layout (6-byte Little-Endian Header)
//! ```text
//! [msg_id: u16 LE][offset: u16 LE][total_len: u16 LE][chunk_bytes...]
//! ```
//! Using explicit byte `offset` and `total_len` (rather than fixed fragment indices)
//! means the sender can **change fragment size mid-packet** if an adaptive PHY shifts
//! MCS between fragments, and the receiver reassembles out-of-order SACK deliveries
//! and duplicate retransmits cleanly into exact byte positions.

/// Fixed SAR header size in bytes (`msg_id: u16`, `offset: u16`, `total_len: u16`).
pub const SAR_HDR_LEN: usize = 6;

/// Magic 6-byte prefix identifying an L2 multi-packet batch frame (`total_len == 0`,
/// which is strictly invalid for single-datagram [`SarHeader`] fragments).
///
/// Wire layout: `[0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00][len0: u16 LE][pkt0][len1: u16 LE][pkt1]...`
pub const SAR_BATCH_MAGIC: [u8; SAR_HDR_LEN] = [0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00];

/// Zero-heap builder coalescing multiple small complete datagrams (e.g. TCP ACKs, ICMP pings,
/// DNS queries) into a single radio payload up to `max_payload` bytes.
pub struct SarBatchBuilder<'a> {
    out: &'a mut [u8],
    cap: usize,
    pos: usize,
    count: usize,
}

impl<'a> SarBatchBuilder<'a> {
    /// Starts a new batch inside `out[..max_payload.min(out.len())]`.
    #[must_use]
    pub fn new(out: &'a mut [u8], max_payload: usize) -> Option<Self> {
        let cap = max_payload.min(out.len());
        if cap < SAR_HDR_LEN + 3 {
            return None;
        }
        out[..SAR_HDR_LEN].copy_from_slice(&SAR_BATCH_MAGIC);
        Some(Self {
            out,
            cap,
            pos: SAR_HDR_LEN,
            count: 0,
        })
    }

    /// Returns `true` if `datagram` fits in the remaining space of this batch.
    #[must_use]
    #[inline]
    pub const fn can_fit(&self, datagram_len: usize) -> bool {
        datagram_len > 0
            && datagram_len <= u16::MAX as usize
            && self.pos.saturating_add(2).saturating_add(datagram_len) <= self.cap
    }

    /// Appends one complete datagram to the batch. Returns `false` if it does not fit.
    pub fn try_push(&mut self, datagram: &[u8]) -> bool {
        if !self.can_fit(datagram.len()) {
            return false;
        }
        let len_u16 = datagram.len() as u16;
        self.out[self.pos..self.pos + 2].copy_from_slice(&len_u16.to_le_bytes());
        self.pos += 2;
        self.out[self.pos..self.pos + datagram.len()].copy_from_slice(datagram);
        self.pos += datagram.len();
        self.count += 1;
        true
    }

    /// Number of datagrams currently packed in this batch.
    #[must_use]
    #[inline]
    pub const fn count(&self) -> usize {
        self.count
    }

    /// Finalizes the batch and returns the total encoded byte length (`0` if empty).
    #[must_use]
    #[inline]
    pub const fn finish(self) -> usize {
        if self.count == 0 { 0 } else { self.pos }
    }
}

/// Returns `true` if `frame` carries an L2 multi-packet batch built by [`SarBatchBuilder`].
#[must_use]
#[inline]
pub fn is_sar_batch(frame: &[u8]) -> bool {
    frame.len() >= SAR_HDR_LEN && frame[..SAR_HDR_LEN] == SAR_BATCH_MAGIC
}

/// Decodes a multi-packet batch frame, invoking `on_datagram` for each packed datagram
/// and returning the number of datagrams delivered.
pub fn decode_sar_batch(frame: &[u8], mut on_datagram: impl FnMut(&[u8])) -> usize {
    if !is_sar_batch(frame) {
        return 0;
    }
    let mut pos = SAR_HDR_LEN;
    let mut count = 0usize;
    while pos + 2 <= frame.len() {
        let len = usize::from(u16::from_le_bytes([frame[pos], frame[pos + 1]]));
        pos += 2;
        if len == 0 || pos + len > frame.len() {
            break;
        }
        on_datagram(&frame[pos..pos + len]);
        pos += len;
        count += 1;
    }
    count
}

/// Decoded 6-byte SAR fragment header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SarHeader {
    /// Sender-assigned datagram identifier (wraps modulo 65,536).
    pub msg_id: u16,
    /// Byte offset of this fragment inside the original datagram.
    pub offset: u16,
    /// Total original datagram length in bytes (`1..=MAX_DATAGRAM`).
    pub total_len: u16,
}

impl SarHeader {
    /// Encodes this header into `out[..6]`.
    #[inline]
    pub fn encode_into(self, out: &mut [u8]) -> bool {
        if out.len() < SAR_HDR_LEN {
            return false;
        }
        out[0..2].copy_from_slice(&self.msg_id.to_le_bytes());
        out[2..4].copy_from_slice(&self.offset.to_le_bytes());
        out[4..6].copy_from_slice(&self.total_len.to_le_bytes());
        true
    }

    /// Parses a SAR header and returns `(header, fragment_payload)`.
    #[must_use]
    #[inline]
    pub fn decode(frame: &[u8]) -> Option<(Self, &[u8])> {
        if frame.len() < SAR_HDR_LEN {
            return None;
        }
        let hdr = Self {
            msg_id: u16::from_le_bytes([frame[0], frame[1]]),
            offset: u16::from_le_bytes([frame[2], frame[3]]),
            total_len: u16::from_le_bytes([frame[4], frame[5]]),
        };
        let body = &frame[SAR_HDR_LEN..];
        let end = usize::from(hdr.offset).checked_add(body.len())?;
        if hdr.total_len == 0 || body.is_empty() || end > usize::from(hdr.total_len) {
            return None;
        }
        Some((hdr, body))
    }
}

/// Stateful zero-heap SAR fragmenter emitting variable-sized radio frames.
///
/// Call [`Self::next_fragment`] repeatedly with the *current* maximum radio payload
/// (`max_radio_payload`, which may change between calls if adaptive MCS shifts!) until
/// it returns `None`.
#[derive(Clone, Copy, Debug)]
pub struct SarFragmenter<'a> {
    msg_id: u16,
    datagram: &'a [u8],
    offset: usize,
}

impl<'a> SarFragmenter<'a> {
    /// Begins fragmenting `datagram` under `msg_id`. Returns `None` if `datagram`
    /// is empty or exceeds `u16::MAX`.
    #[must_use]
    pub const fn new(msg_id: u16, datagram: &'a [u8]) -> Option<Self> {
        if datagram.is_empty() || datagram.len() > u16::MAX as usize {
            return None;
        }
        Some(Self {
            msg_id,
            datagram,
            offset: 0,
        })
    }

    /// Returns `true` when all datagram bytes have been emitted.
    #[must_use]
    #[inline]
    pub const fn is_done(&self) -> bool {
        self.offset >= self.datagram.len()
    }

    /// Returns remaining unsent datagram bytes.
    #[must_use]
    #[inline]
    pub const fn remaining(&self) -> usize {
        self.datagram.len().saturating_sub(self.offset)
    }

    /// Encodes the next fragment (fitting inside `max_radio_payload` and `out`) and
    /// returns the encoded frame length (`SAR_HDR_LEN + chunk_len`), or `None` when
    /// finished or if `max_radio_payload <= SAR_HDR_LEN`.
    pub fn next_fragment(&mut self, max_radio_payload: usize, out: &mut [u8]) -> Option<usize> {
        if self.is_done() {
            return None;
        }
        let cap = max_radio_payload.min(out.len());
        if cap <= SAR_HDR_LEN {
            return None;
        }
        let max_chunk = cap - SAR_HDR_LEN;
        let take = self.remaining().min(max_chunk);
        let hdr = SarHeader {
            msg_id: self.msg_id,
            offset: self.offset as u16,
            total_len: self.datagram.len() as u16,
        };
        hdr.encode_into(out);
        out[SAR_HDR_LEN..SAR_HDR_LEN + take]
            .copy_from_slice(&self.datagram[self.offset..self.offset + take]);
        self.offset += take;
        Some(SAR_HDR_LEN + take)
    }
}

/// Bitset words needed to track byte-level coverage of up to `MAX_DATAGRAM` bytes.
const fn cov_words(max_datagram: usize) -> usize {
    max_datagram.div_ceil(64)
}

struct ReasmSlot<const MAX_DATAGRAM: usize, const COV_WORDS: usize> {
    active: bool,
    src_addr: u16,
    msg_id: u16,
    total_len: u16,
    received_bytes: u16,
    last_rx_ms: u32,
    cov: [u64; COV_WORDS],
    data: [u8; MAX_DATAGRAM],
}

impl<const MAX_DATAGRAM: usize, const COV_WORDS: usize> ReasmSlot<MAX_DATAGRAM, COV_WORDS> {
    const fn new() -> Self {
        Self {
            active: false,
            src_addr: 0,
            msg_id: 0,
            total_len: 0,
            received_bytes: 0,
            last_rx_ms: 0,
            cov: [0; COV_WORDS],
            data: [0; MAX_DATAGRAM],
        }
    }

    fn reset(&mut self, src_addr: u16, msg_id: u16, total_len: u16, now_ms: u32) {
        self.active = true;
        self.src_addr = src_addr;
        self.msg_id = msg_id;
        self.total_len = total_len;
        self.received_bytes = 0;
        self.last_rx_ms = now_ms;
        self.cov.fill(0);
    }

    /// Inserts `chunk` at `offset`, counting only newly covered bytes (duplicate-safe).
    fn insert(&mut self, offset: usize, chunk: &[u8], now_ms: u32) -> bool {
        self.last_rx_ms = now_ms;
        for (i, &b) in chunk.iter().enumerate() {
            let pos = offset + i;
            let word = pos >> 6;
            let mask = 1u64 << (pos & 63);
            if (self.cov[word] & mask) == 0 {
                self.cov[word] |= mask;
                self.data[pos] = b;
                self.received_bytes = self.received_bytes.saturating_add(1);
            }
        }
        self.received_bytes == self.total_len
    }
}

/// Zero-heap, out-of-order, duplicate-safe SAR reassembler holding up to `SLOTS`
/// concurrent in-flight datagrams of up to `MAX_DATAGRAM` bytes each.
///
/// `COV_WORDS` must be `>= MAX_DATAGRAM.div_ceil(64)` (e.g. `24` for `1,536 B`).
pub struct SarReassembler<
    const MAX_DATAGRAM: usize = 1_536,
    const SLOTS: usize = 4,
    const COV_WORDS: usize = 24,
> {
    slots: [ReasmSlot<MAX_DATAGRAM, COV_WORDS>; SLOTS],
    timeout_ms: u32,
}

impl<const MAX_DATAGRAM: usize, const SLOTS: usize, const COV_WORDS: usize>
    SarReassembler<MAX_DATAGRAM, SLOTS, COV_WORDS>
{
    /// Creates an empty reassembler evicting incomplete datagrams idle for `timeout_ms`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` or heap-allocated host daemon.
    pub const fn new(timeout_ms: u32) -> Self {
        const {
            assert!(SLOTS >= 1, "SarReassembler requires at least 1 slot");
            assert!(
                COV_WORDS >= cov_words(MAX_DATAGRAM),
                "COV_WORDS must be >= MAX_DATAGRAM.div_ceil(64)"
            );
        }
        Self {
            slots: [const { ReasmSlot::new() }; SLOTS],
            timeout_ms,
        }
    }

    /// Expires incomplete slots whose last fragment arrived more than `timeout_ms` ago.
    pub fn expire(&mut self, now_ms: u32) {
        for slot in &mut self.slots {
            if slot.active && now_ms.wrapping_sub(slot.last_rx_ms) >= self.timeout_ms {
                slot.active = false;
            }
        }
    }

    /// Feeds one received radio payload from `src_addr` at timestamp `now_ms`.
    ///
    /// When a complete datagram is assembled (including single-fragment fast path),
    /// copies it into `out` and returns `Some(datagram_len)`.
    pub fn push_fragment(
        &mut self,
        src_addr: u16,
        frame: &[u8],
        now_ms: u32,
        out: &mut [u8],
    ) -> Option<usize> {
        let (hdr, body) = SarHeader::decode(frame)?;
        let total = usize::from(hdr.total_len);
        if total > MAX_DATAGRAM || total > out.len() {
            return None;
        }

        // Single-fragment fast path: zero reassembly slot needed.
        if hdr.offset == 0 && body.len() == total {
            out[..total].copy_from_slice(body);
            return Some(total);
        }

        self.expire(now_ms);

        // Find existing slot matching `(src_addr, msg_id, total_len)`.
        let mut idx: Option<usize> = None;
        for (i, slot) in self.slots.iter().enumerate() {
            if slot.active
                && slot.src_addr == src_addr
                && slot.msg_id == hdr.msg_id
                && slot.total_len == hdr.total_len
            {
                idx = Some(i);
                break;
            }
        }

        let slot_i = if let Some(i) = idx {
            i
        } else {
            // Allocate an inactive slot, else evict the oldest active slot.
            let mut pick = 0usize;
            let mut oldest_age = 0u32;
            let mut found_free = false;
            for (i, slot) in self.slots.iter().enumerate() {
                if !slot.active {
                    pick = i;
                    found_free = true;
                    break;
                }
                let age = now_ms.wrapping_sub(slot.last_rx_ms);
                if age >= oldest_age {
                    oldest_age = age;
                    pick = i;
                }
            }
            let _ = found_free;
            self.slots[pick].reset(src_addr, hdr.msg_id, hdr.total_len, now_ms);
            pick
        };

        let slot = &mut self.slots[slot_i];
        if slot.insert(usize::from(hdr.offset), body, now_ms) {
            out[..total].copy_from_slice(&slot.data[..total]);
            slot.active = false;
            Some(total)
        } else {
            None
        }
    }

    /// Processes either a multi-packet batch frame ([`SarBatchBuilder`]) or a single/fragmented
    /// SAR frame, invoking `on_datagram` for each completed datagram and returning the count.
    pub fn push_frame(
        &mut self,
        src_addr: u16,
        frame: &[u8],
        now_ms: u32,
        scratch: &mut [u8],
        mut on_datagram: impl FnMut(&[u8]),
    ) -> usize {
        if is_sar_batch(frame) {
            return decode_sar_batch(frame, on_datagram);
        }
        if let Some(n) = self.push_fragment(src_addr, frame, now_ms, scratch) {
            on_datagram(&scratch[..n]);
            1
        } else {
            0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dynamic_mid_packet_mtu_shift_out_of_order_and_duplicates() {
        let mut datagram = [0u8; 1_280];
        for (i, b) in datagram.iter_mut().enumerate() {
            *b = ((i * 73) ^ (i >> 3)) as u8;
        }

        // Simulate MCS downshifting mid-datagram: frag 0 at 640 B, frag 1 at 320 B, rest at 160 B!
        let mut frag = SarFragmenter::new(42, &datagram).expect("valid datagram");
        let mut frags = [[0u8; 640]; 8];
        let mut flens = [0usize; 8];
        let mut count = 0usize;
        let mtus = [640usize, 320, 160, 160, 160, 160, 160, 160];
        while !frag.is_done() {
            let n = frag
                .next_fragment(mtus[count], &mut frags[count])
                .expect("fragment");
            flens[count] = n;
            count += 1;
        }
        assert_eq!(count, 5); // 634 + 314 + 154 + 154 + 24 = 1,280 B

        let mut reasm = SarReassembler::<1_536, 4, 24>::new(2_000);
        let mut out = [0u8; 1_536];
        // Deliver out of order with a duplicate fragment 2 in the middle.
        for &idx in &[4usize, 1, 2, 2, 0] {
            assert_eq!(
                reasm.push_fragment(0x0012, &frags[idx][..flens[idx]], 100, &mut out),
                None
            );
        }
        let got = reasm
            .push_fragment(0x0012, &frags[3][..flens[3]], 110, &mut out)
            .expect("reassembled");
        assert_eq!(got, 1_280);
        assert_eq!(&out[..got], &datagram);
    }

    #[test]
    fn single_fragment_fast_path_and_timeout_eviction() {
        let small = b"hello ip packet";
        let mut frag = SarFragmenter::new(7, small).expect("small");
        let mut frame = [0u8; 64];
        let n = frag.next_fragment(64, &mut frame).expect("frag");
        assert!(frag.is_done());

        let mut reasm = SarReassembler::<1_536, 2, 24>::new(500);
        let mut out = [0u8; 1_536];
        assert_eq!(
            reasm.push_fragment(1, &frame[..n], 10, &mut out),
            Some(small.len())
        );
        assert_eq!(&out[..small.len()], small);

        // Incomplete datagram expires cleanly after timeout_ms.
        let big = [0xABu8; 400];
        let mut f2 = SarFragmenter::new(9, &big).expect("big");
        let mut fbuf = [0u8; 128];
        let n1 = f2.next_fragment(128, &mut fbuf).expect("f1");
        assert_eq!(reasm.push_fragment(1, &fbuf[..n1], 1_000, &mut out), None);
        reasm.expire(1_600);
        assert!(!reasm.slots[0].active);
    }

    #[test]
    fn multi_packet_batch_roundtrips_alongside_regular_sar() {
        let mut wire = [0u8; 256];
        let mut b = SarBatchBuilder::new(&mut wire, 200).expect("batch builder");
        assert!(b.try_push(b"tcp-ack-1"));
        assert!(b.try_push(b"tcp-ack-2"));
        assert!(b.try_push(b"icmp-echo-payload-84b"));
        assert_eq!(b.count(), 3);
        let n = b.finish();
        assert!(is_sar_batch(&wire[..n]));

        let mut reasm = SarReassembler::<1_536, 2, 24>::new(1_000);
        let mut scratch = [0u8; 1_536];
        let mut got = [[0u8; 32]; 4];
        let mut glens = [0usize; 4];
        let mut gi = 0usize;
        let delivered = reasm.push_frame(0x0012, &wire[..n], 50, &mut scratch, |pkt| {
            got[gi][..pkt.len()].copy_from_slice(pkt);
            glens[gi] = pkt.len();
            gi += 1;
        });
        assert_eq!(delivered, 3);
        assert_eq!(&got[0][..glens[0]], b"tcp-ack-1");
        assert_eq!(&got[1][..glens[1]], b"tcp-ack-2");
        assert_eq!(&got[2][..glens[2]], b"icmp-echo-payload-84b");
    }
}
