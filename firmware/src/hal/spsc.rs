//! Lock-free single-producer single-consumer (SPSC) burst queues for dual-core
//! Core 0 (RF capture / TX) <-> Core 1 (protocol DSP / pre-modulation) pipelining.
//!
//! Both [`BurstQueue`] (fixed-size slot ring) and [`BurstRing`] (variable-length
//! zero-copy ring) enforce the single-producer / single-consumer invariant at the
//! type level via a one-time [`split`](BurstQueue::split) returning `!Sync`
//! `Producer` / `Consumer` handles. This prevents safe code from ever calling
//! push or pop concurrently from two cores.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use sdr_core::Sample;
use sdr_core::dsp::BurstGateConfig;

/// Generic lock-free power-of-two single-producer single-consumer (SPSC) ring channel
/// for passing typed commands/events between Core 0 and Core 1 with zero heap allocation.
pub struct SpscChannel<T, const SLOTS: usize> {
    split_taken: AtomicBool,
    head: AtomicUsize,
    tail: AtomicUsize,
    slots: [UnsafeCell<core::mem::MaybeUninit<T>>; SLOTS],
}

// SAFETY: `SpscChannel` hands out at most one `!Sync` producer and one `!Sync` consumer
// via `split()`. Producer writes `slots[head & MASK]` before `Release`-storing `head`;
// consumer reads `slots[tail & MASK]` after `Acquire`-loading `head` and before `Release`-storing `tail`.
unsafe impl<T: Send, const SLOTS: usize> Sync for SpscChannel<T, SLOTS> {}

impl<T, const SLOTS: usize> Default for SpscChannel<T, SLOTS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T, const SLOTS: usize> SpscChannel<T, SLOTS> {
    const MASK: usize = SLOTS - 1;

    /// Creates an empty SPSC channel suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(
                SLOTS.is_power_of_two() && SLOTS >= 2,
                "SpscChannel SLOTS must be a power of two >= 2"
            );
        }
        Self {
            split_taken: AtomicBool::new(false),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            slots: [const { UnsafeCell::new(core::mem::MaybeUninit::uninit()) }; SLOTS],
        }
    }

    /// Splits the channel into its unique `(producer, consumer)` pair.
    ///
    /// # Panics
    /// Panics if called more than once on the same [`SpscChannel`].
    #[must_use]
    pub fn split(&self) -> (SpscProducer<'_, T, SLOTS>, SpscConsumer<'_, T, SLOTS>) {
        assert!(
            !self.split_taken.swap(true, Ordering::AcqRel),
            "SpscChannel::split() may only be called once"
        );
        (
            SpscProducer {
                ch: self,
                _not_sync: PhantomData,
            },
            SpscConsumer {
                ch: self,
                _not_sync: PhantomData,
            },
        )
    }
}

/// Exclusive producer endpoint for [`SpscChannel`] (`Send`, `!Sync`).
pub struct SpscProducer<'a, T, const SLOTS: usize> {
    ch: &'a SpscChannel<T, SLOTS>,
    _not_sync: PhantomData<*const ()>,
}

// SAFETY: Exclusive single-producer ownership can move across cores (`Send`).
unsafe impl<T: Send, const SLOTS: usize> Send for SpscProducer<'_, T, SLOTS> {}

impl<T, const SLOTS: usize> SpscProducer<'_, T, SLOTS> {
    /// Returns `true` when at least one slot is free.
    #[must_use]
    #[inline]
    pub fn has_space(&self) -> bool {
        let head = self.ch.head.load(Ordering::Relaxed);
        let tail = self.ch.tail.load(Ordering::Acquire);
        head.wrapping_sub(tail) < SLOTS
    }

    /// Attempts to push `val` without blocking. Returns `Err(val)` if full.
    ///
    /// # Errors
    /// Returns `Err(val)` when all `SLOTS` are currently occupied.
    pub fn try_push(&mut self, val: T) -> Result<(), T> {
        let head = self.ch.head.load(Ordering::Relaxed);
        let tail = self.ch.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= SLOTS {
            return Err(val);
        }
        let mask = SpscChannel::<T, SLOTS>::MASK;
        // SAFETY: `&mut self` guarantees exclusive producer ownership of `slots[head & mask]`.
        unsafe {
            (*self.ch.slots[head & mask].get()).write(val);
        }
        self.ch.head.store(head.wrapping_add(1), Ordering::Release);
        Ok(())
    }

    /// Zero-copy in-place push: passes a mutable pointer-backed `MaybeUninit<T>` slot
    /// directly inside the static ring so large messages never live on the caller's stack.
    ///
    /// The closure must initialize `slot` (e.g. via `slot.write(..)`) and return the
    /// resulting `&mut T` pointing at `slot`.
    /// Returns `true` if the slot was initialized and published, `false` if full.
    ///
    /// # Panics
    /// Panics before publishing if `init` returns a reference that does not point at `slot`.
    pub fn try_push_with<F>(&mut self, init: F) -> bool
    where
        F: for<'s> FnOnce(&'s mut core::mem::MaybeUninit<T>) -> &'s mut T,
    {
        let head = self.ch.head.load(Ordering::Relaxed);
        let tail = self.ch.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= SLOTS {
            return false;
        }
        let mask = SpscChannel::<T, SLOTS>::MASK;
        // SAFETY: `&mut self` guarantees exclusive producer ownership of `slots[head & mask]`.
        let slot = unsafe { &mut *self.ch.slots[head & mask].get() };
        let expected_ptr = slot.as_ptr();
        let written: &mut T = init(slot);
        assert!(
            core::ptr::eq(core::ptr::from_ref(written), expected_ptr),
            "SpscProducer::try_push_with closure must return the reference from slot.write(..)"
        );
        self.ch.head.store(head.wrapping_add(1), Ordering::Release);
        true
    }
}

/// Exclusive consumer endpoint for [`SpscChannel`] (`Send`, `!Sync`).
pub struct SpscConsumer<'a, T, const SLOTS: usize> {
    ch: &'a SpscChannel<T, SLOTS>,
    _not_sync: PhantomData<*const ()>,
}

// SAFETY: Exclusive single-consumer ownership can move across cores (`Send`).
unsafe impl<T: Send, const SLOTS: usize> Send for SpscConsumer<'_, T, SLOTS> {}

impl<T, const SLOTS: usize> SpscConsumer<'_, T, SLOTS> {
    /// Returns `true` when at least one element is ready to pop.
    #[must_use]
    #[inline]
    pub fn is_ready(&self) -> bool {
        self.ch.tail.load(Ordering::Relaxed) != self.ch.head.load(Ordering::Acquire)
    }

    /// Attempts to pop the oldest queued element without blocking.
    pub fn try_pop(&mut self) -> Option<T> {
        let tail = self.ch.tail.load(Ordering::Relaxed);
        let head = self.ch.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let mask = SpscChannel::<T, SLOTS>::MASK;
        // SAFETY: `head != tail` after `Acquire` load guarantees `slots[tail & mask]` is initialized.
        let val = unsafe { (*self.ch.slots[tail & mask].get()).assume_init_read() };
        self.ch.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(val)
    }

    /// Zero-copy in-place consume: borrows the oldest queued element directly from
    /// the static ring without copying it onto the consumer's stack, then drops and
    /// releases the slot. Returns `true` if an element was consumed.
    pub fn try_consume(&mut self, f: impl FnOnce(&T)) -> bool {
        let tail = self.ch.tail.load(Ordering::Relaxed);
        let head = self.ch.head.load(Ordering::Acquire);
        if tail == head {
            return false;
        }
        let mask = SpscChannel::<T, SLOTS>::MASK;
        // SAFETY: `head != tail` after `Acquire` load guarantees `slots[tail & mask]` is initialized.
        let slot = unsafe { &mut *self.ch.slots[tail & mask].get() };
        // SAFETY: `slot` was initialized by the producer before `Release`-storing `head`.
        let val_ref = unsafe { slot.assume_init_ref() };
        f(val_ref);
        // SAFETY: `val_ref` borrow ended; dropping once before releasing slot to producer.
        unsafe {
            slot.assume_init_drop();
        }
        self.ch.tail.store(tail.wrapping_add(1), Ordering::Release);
        true
    }
}

struct BurstSlot<const MAX_WORDS: usize> {
    len: usize,
    win_lo: usize,
    words: [u32; MAX_WORDS],
}

impl<const MAX_WORDS: usize> BurstSlot<MAX_WORDS> {
    const fn new() -> Self {
        Self {
            len: 0,
            win_lo: 0,
            words: [0; MAX_WORDS],
        }
    }
}

/// Lock-free power-of-two SPSC queue storing packed `iq10` (or DAC) word slices.
///
/// Call [`Self::split`] once at startup to obtain one [`BurstQueueProducer`]
/// (moved to the producer core) and one [`BurstQueueConsumer`] (moved to the
/// consumer core).
pub struct BurstQueue<const MAX_WORDS: usize, const SLOTS: usize = 2> {
    split_taken: AtomicBool,
    head: AtomicUsize,
    tail: AtomicUsize,
    slots: [UnsafeCell<BurstSlot<MAX_WORDS>>; SLOTS],
}

// SAFETY: `BurstQueue` only exposes `split()` on `&self`, which hands out at most one
// `!Sync` `BurstQueueProducer` and one `!Sync` `BurstQueueConsumer`. The producer
// exclusively writes `slots[head & MASK]` before `Release`-storing `head`, and the
// consumer exclusively reads `slots[tail & MASK]` after `Acquire`-loading `head` and
// before `Release`-storing `tail`.
unsafe impl<const MAX_WORDS: usize, const SLOTS: usize> Sync for BurstQueue<MAX_WORDS, SLOTS> {}

impl<const MAX_WORDS: usize, const SLOTS: usize> Default for BurstQueue<MAX_WORDS, SLOTS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_WORDS: usize, const SLOTS: usize> BurstQueue<MAX_WORDS, SLOTS> {
    const MASK: usize = SLOTS - 1;

    /// Creates an empty queue suitable for a `static`.
    ///
    /// Fails to compile if `SLOTS` is not a power of two `>= 2`.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(
                SLOTS.is_power_of_two() && SLOTS >= 2,
                "BurstQueue SLOTS must be a power of two >= 2"
            );
        }
        Self {
            split_taken: AtomicBool::new(false),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            slots: [const { UnsafeCell::new(BurstSlot::new()) }; SLOTS],
        }
    }

    /// Splits the queue into its unique `(producer, consumer)` endpoint pair.
    ///
    /// # Panics
    /// Panics if called more than once on the same [`BurstQueue`].
    #[must_use]
    pub fn split(
        &self,
    ) -> (
        BurstQueueProducer<'_, MAX_WORDS, SLOTS>,
        BurstQueueConsumer<'_, MAX_WORDS, SLOTS>,
    ) {
        assert!(
            !self.split_taken.swap(true, Ordering::AcqRel),
            "BurstQueue::split() may only be called once"
        );
        (
            BurstQueueProducer {
                queue: self,
                _not_sync: PhantomData,
            },
            BurstQueueConsumer {
                queue: self,
                _not_sync: PhantomData,
            },
        )
    }
}

/// Exclusive producer endpoint for [`BurstQueue`] (`Send`, intentionally `!Sync`).
pub struct BurstQueueProducer<'a, const MAX_WORDS: usize, const SLOTS: usize = 2> {
    queue: &'a BurstQueue<MAX_WORDS, SLOTS>,
    _not_sync: PhantomData<*const ()>,
}

// SAFETY: Ownership of the single producer role can be transferred across cores (`Send`),
// while `!Sync` prevents concurrent pushes from shared references.
unsafe impl<const MAX_WORDS: usize, const SLOTS: usize> Send
    for BurstQueueProducer<'_, MAX_WORDS, SLOTS>
{
}

impl<const MAX_WORDS: usize, const SLOTS: usize> BurstQueueProducer<'_, MAX_WORDS, SLOTS> {
    /// Copies `src` (clamped to `MAX_WORDS`) into a free slot using native 32-bit
    /// word stores (much faster than byte-wise `memcpy` on Xtensa).
    /// Returns `false` if all slots are full (consumer fell behind).
    pub fn try_push(&mut self, src: &[u32], win_lo: usize) -> bool {
        let head = self.queue.head.load(Ordering::Relaxed);
        let tail = self.queue.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= SLOTS {
            return false;
        }
        let n = src.len().min(MAX_WORDS);
        // SAFETY: `&mut self` guarantees exclusive producer ownership; slot `head & MASK`
        // is free because `head - tail < SLOTS` and invisible to consumer until `Release` below.
        let slot =
            unsafe { &mut *self.queue.slots[head & BurstQueue::<MAX_WORDS, SLOTS>::MASK].get() };
        slot.len = n;
        slot.win_lo = win_lo;
        for (dst, &w) in slot.words[..n].iter_mut().zip(&src[..n]) {
            *dst = w;
        }
        self.queue
            .head
            .store(head.wrapping_add(1), Ordering::Release);
        true
    }

    /// Zero-copy fill: invokes `fill(&mut slot_words)` directly into the next
    /// free slot and publishes the returned word count. Returns `false` if full.
    pub fn try_push_with(&mut self, win_lo: usize, fill: impl FnOnce(&mut [u32]) -> usize) -> bool {
        let head = self.queue.head.load(Ordering::Relaxed);
        let tail = self.queue.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= SLOTS {
            return false;
        }
        // SAFETY: `&mut self` guarantees exclusive producer ownership of free slot `head & MASK`.
        let slot =
            unsafe { &mut *self.queue.slots[head & BurstQueue::<MAX_WORDS, SLOTS>::MASK].get() };
        slot.len = fill(&mut slot.words).min(MAX_WORDS);
        slot.win_lo = win_lo;
        self.queue
            .head
            .store(head.wrapping_add(1), Ordering::Release);
        true
    }
}

/// Exclusive consumer endpoint for [`BurstQueue`] (`Send`, intentionally `!Sync`).
pub struct BurstQueueConsumer<'a, const MAX_WORDS: usize, const SLOTS: usize = 2> {
    queue: &'a BurstQueue<MAX_WORDS, SLOTS>,
    _not_sync: PhantomData<*const ()>,
}

// SAFETY: Ownership of the single consumer role can be transferred across cores (`Send`),
// while `!Sync` prevents concurrent pops from shared references.
unsafe impl<const MAX_WORDS: usize, const SLOTS: usize> Send
    for BurstQueueConsumer<'_, MAX_WORDS, SLOTS>
{
}

impl<const MAX_WORDS: usize, const SLOTS: usize> BurstQueueConsumer<'_, MAX_WORDS, SLOTS> {
    /// Processes the oldest queued burst in place and releases the slot.
    /// Returns `true` if a burst was consumed.
    pub fn try_consume(&mut self, f: impl FnOnce(&[u32], usize)) -> bool {
        let tail = self.queue.tail.load(Ordering::Relaxed);
        let head = self.queue.head.load(Ordering::Acquire);
        if tail == head {
            return false;
        }
        // SAFETY: `&mut self` guarantees exclusive consumer ownership; slot `tail & MASK`
        // was fully written before producer's `Release` store to `head`.
        let slot = unsafe { &*self.queue.slots[tail & BurstQueue::<MAX_WORDS, SLOTS>::MASK].get() };
        f(&slot.words[..slot.len], slot.win_lo);
        self.queue
            .tail
            .store(tail.wrapping_add(1), Ordering::Release);
        true
    }
}

/// Lock-free variable-length zero-copy SPSC burst ring (`CAP_WORDS` backing buffer,
/// `SLOTS` power-of-two descriptors). Eliminates a separate `BurstExtractor` copy buffer
/// so Core 0 writes active 256-word blocks straight into the ring and Core 1 consumes
/// contiguous slices in place.
pub struct BurstRing<const CAP_WORDS: usize, const SLOTS: usize = 16> {
    split_taken: AtomicBool,
    head: AtomicUsize,
    tail: AtomicUsize,
    wr: UnsafeCell<usize>,
    descs: [UnsafeCell<(usize, usize, usize)>; SLOTS],
    buf: UnsafeCell<[u32; CAP_WORDS]>,
}

// SAFETY: `BurstRing` only hands out one `!Sync` `BurstRingProducer` and one `!Sync`
// `BurstRingConsumer` via `split()`. The producer exclusively owns `wr`, `descs[head & MASK]`,
// and words outside `[oldest..wr)` until `Release`-storing `head`; the consumer exclusively
// reads `descs[tail & MASK]` and its slice until `Release`-storing `tail`.
unsafe impl<const CAP_WORDS: usize, const SLOTS: usize> Sync for BurstRing<CAP_WORDS, SLOTS> {}

impl<const CAP_WORDS: usize, const SLOTS: usize> Default for BurstRing<CAP_WORDS, SLOTS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP_WORDS: usize, const SLOTS: usize> BurstRing<CAP_WORDS, SLOTS> {
    const MASK: usize = SLOTS - 1;

    /// Creates an empty variable-length burst ring suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(
                SLOTS.is_power_of_two() && SLOTS >= 2,
                "BurstRing SLOTS must be a power of two >= 2"
            );
        }
        Self {
            split_taken: AtomicBool::new(false),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            wr: UnsafeCell::new(0),
            descs: [const { UnsafeCell::new((0, 0, 0)) }; SLOTS],
            buf: UnsafeCell::new([0; CAP_WORDS]),
        }
    }

    /// Splits the ring into its unique `(producer, consumer)` endpoint pair.
    ///
    /// # Panics
    /// Panics if called more than once on the same [`BurstRing`].
    #[must_use]
    pub fn split(
        &self,
    ) -> (
        BurstRingProducer<'_, CAP_WORDS, SLOTS>,
        BurstRingConsumer<'_, CAP_WORDS, SLOTS>,
    ) {
        assert!(
            !self.split_taken.swap(true, Ordering::AcqRel),
            "BurstRing::split() may only be called once"
        );
        (
            BurstRingProducer {
                ring: self,
                _not_sync: PhantomData,
            },
            BurstRingConsumer {
                ring: self,
                _not_sync: PhantomData,
            },
        )
    }
}

/// Exclusive producer endpoint for [`BurstRing`] (`Send`, intentionally `!Sync`).
pub struct BurstRingProducer<'a, const CAP_WORDS: usize, const SLOTS: usize = 16> {
    ring: &'a BurstRing<CAP_WORDS, SLOTS>,
    _not_sync: PhantomData<*const ()>,
}

// SAFETY: Single producer ownership can move across cores; `!Sync` forbids concurrent writers.
unsafe impl<const CAP_WORDS: usize, const SLOTS: usize> Send
    for BurstRingProducer<'_, CAP_WORDS, SLOTS>
{
}

impl<'a, const CAP_WORDS: usize, const SLOTS: usize> BurstRingProducer<'a, CAP_WORDS, SLOTS> {
    /// Begins a new contiguous zero-copy burst writer if a descriptor slot is free.
    pub fn begin_burst(&mut self) -> Option<RingBurstWriter<'a, CAP_WORDS, SLOTS>> {
        let head = self.ring.head.load(Ordering::Relaxed);
        let tail = self.ring.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= SLOTS {
            return None;
        }
        let start = if head == tail {
            // Queue is guaranteed empty; reset cursor to 0 for maximum contiguous runway.
            // SAFETY: `&mut self` guarantees exclusive producer ownership of `wr`.
            unsafe {
                *self.ring.wr.get() = 0;
            }
            0
        } else {
            // SAFETY: `head != tail` guarantees `descs[tail & MASK]` is valid; `&mut self` owns `wr`.
            let oldest = unsafe { (*self.ring.descs[tail & (SLOTS - 1)].get()).0 };
            let wr = unsafe { *self.ring.wr.get() };
            // Zero-copy pre-wrap: if remaining tail runway is smaller than free head runway
            // `[0..oldest)`, start directly at 0 so the burst never stalls or copies mid-capture!
            if wr > oldest && oldest > CAP_WORDS.saturating_sub(wr) {
                unsafe {
                    *self.ring.wr.get() = 0;
                }
                0
            } else {
                wr
            }
        };
        Some(RingBurstWriter {
            ring: self.ring,
            start,
            len: 0,
            _not_sync: PhantomData,
        })
    }
}

/// Exclusive consumer endpoint for [`BurstRing`] (`Send`, intentionally `!Sync`).
pub struct BurstRingConsumer<'a, const CAP_WORDS: usize, const SLOTS: usize = 16> {
    ring: &'a BurstRing<CAP_WORDS, SLOTS>,
    _not_sync: PhantomData<*const ()>,
}

// SAFETY: Single consumer ownership can move across cores; `!Sync` forbids concurrent readers.
unsafe impl<const CAP_WORDS: usize, const SLOTS: usize> Send
    for BurstRingConsumer<'_, CAP_WORDS, SLOTS>
{
}

impl<const CAP_WORDS: usize, const SLOTS: usize> BurstRingConsumer<'_, CAP_WORDS, SLOTS> {
    /// Processes the oldest queued burst in place and releases its ring region.
    pub fn try_consume(&mut self, f: impl FnOnce(&[u32], usize)) -> bool {
        let tail = self.ring.tail.load(Ordering::Relaxed);
        let head = self.ring.head.load(Ordering::Acquire);
        if tail == head {
            return false;
        }
        let mask = BurstRing::<CAP_WORDS, SLOTS>::MASK;
        // SAFETY: `&mut self` guarantees exclusive consumer ownership of `descs[tail & MASK]`
        // and its backing slice in `buf` until `tail` is advanced with `Release`.
        let (start, len, win_lo) = unsafe { *self.ring.descs[tail & mask].get() };
        // SAFETY: `start + len <= CAP_WORDS` was enforced when the burst was committed.
        let slice = unsafe { &(&*self.ring.buf.get())[start..start + len] };
        f(slice, win_lo);
        self.ring
            .tail
            .store(tail.wrapping_add(1), Ordering::Release);
        true
    }

    /// Processes the oldest queued burst mutably in place (e.g. for zero-copy per-sample
    /// HW AGC gain normalization) and releases its ring region.
    pub fn try_consume_mut(&mut self, f: impl FnOnce(&mut [u32], usize)) -> bool {
        let tail = self.ring.tail.load(Ordering::Relaxed);
        let head = self.ring.head.load(Ordering::Acquire);
        if tail == head {
            return false;
        }
        let mask = BurstRing::<CAP_WORDS, SLOTS>::MASK;
        // SAFETY: `&mut self` guarantees exclusive consumer ownership of `descs[tail & MASK]`
        // and its backing slice `[start..start + len]` in `buf` until `tail` advances with `Release`.
        let (start, len, win_lo) = unsafe { *self.ring.descs[tail & mask].get() };
        debug_assert!(start.saturating_add(len) <= CAP_WORDS);
        // SAFETY: Producer never aliases `[start..start + len]` while `tail` has not advanced;
        // creating the subslice directly from raw pointers avoids creating an aliasing `&mut`
        // over the rest of `buf` that Core 0 may concurrently write.
        let slice = unsafe {
            core::slice::from_raw_parts_mut(self.ring.buf.get().cast::<u32>().add(start), len)
        };
        f(slice, win_lo);
        self.ring
            .tail
            .store(tail.wrapping_add(1), Ordering::Release);
        true
    }
}

/// Active zero-copy producer handle writing blocks directly into [`BurstRing`].
pub struct RingBurstWriter<'a, const CAP_WORDS: usize, const SLOTS: usize> {
    ring: &'a BurstRing<CAP_WORDS, SLOTS>,
    start: usize,
    len: usize,
    _not_sync: PhantomData<*const ()>,
}

impl<const CAP_WORDS: usize, const SLOTS: usize> RingBurstWriter<'_, CAP_WORDS, SLOTS> {
    /// Current accumulated word count of the in-progress burst.
    #[must_use]
    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns `true` if no words have been pushed into this burst yet.
    #[must_use]
    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Appends `src` directly into the ring buffer using 32-bit word stores.
    /// Relocates the partial burst to offset `0` if it hits the end of the ring and
    /// `[0..len + src.len())` is free. Returns `false` if the ring has no space.
    pub fn push_block(&mut self, src: &[u32]) -> bool {
        let n = src.len();
        let head = self.ring.head.load(Ordering::Relaxed);
        let tail = self.ring.tail.load(Ordering::Acquire);

        let limit = if head == tail {
            // Only relocate tiny partial bursts (<= 1,024 words = <= 4 KiB, < 6 us) so
            // Core 0's DMA loop never stalls copying a huge burst.
            let cur_end = self.start + self.len;
            if cur_end + n > CAP_WORDS
                && self.start > 0
                && self.len <= 1_024
                && self.len + n <= CAP_WORDS
            {
                // SAFETY: `head == tail` guarantees exclusive producer ownership of the full ring.
                unsafe {
                    let buf = &mut *self.ring.buf.get();
                    buf.copy_within(self.start..cur_end, 0);
                }
                self.start = 0;
            }
            CAP_WORDS
        } else {
            // SAFETY: `descs[tail & MASK]` was initialized before `head` was `Release`-stored.
            let oldest = unsafe { (*self.ring.descs[tail & (SLOTS - 1)].get()).0 };
            let cur_end = self.start + self.len;
            if cur_end == oldest && self.len == 0 {
                // `wr == oldest` while non-empty => ring is completely full.
                return false;
            }
            if self.start < oldest {
                oldest
            } else if cur_end + n <= CAP_WORDS {
                CAP_WORDS
            } else if self.len + n <= oldest {
                // Relocate partial burst `[start..start+len)` -> `[0..len)` (strictly disjoint
                // from `[oldest..start)` because `len + n <= oldest`).
                // SAFETY: Both `[0..self.len + n)` and `[self.start..cur_end)` are producer-owned.
                unsafe {
                    let buf = &mut *self.ring.buf.get();
                    for i in 0..self.len {
                        buf[i] = buf[self.start + i];
                    }
                }
                self.start = 0;
                oldest
            } else {
                return false;
            }
        };

        let cur_end = self.start + self.len;
        if cur_end + n > limit {
            return false;
        }
        // SAFETY: `[cur_end..cur_end + n)` is strictly outside all live consumer descriptors.
        unsafe {
            let buf = &mut *self.ring.buf.get();
            for (dst, &w) in buf[cur_end..cur_end + n].iter_mut().zip(src) {
                *dst = w;
            }
        }
        self.len += n;
        true
    }

    /// Commits the accumulated burst to the consumer core (if `self.len > 0`).
    pub fn commit(self, win_lo: usize) {
        if self.len == 0 {
            return;
        }
        let head = self.ring.head.load(Ordering::Relaxed);
        let end = self.start + self.len;
        let next_wr = if end >= CAP_WORDS { 0 } else { end };
        // SAFETY: Exclusive producer owns `descs[head & MASK]` and `wr`.
        unsafe {
            *self.ring.descs[head & (SLOTS - 1)].get() = (self.start, self.len, win_lo);
            *self.ring.wr.get() = next_wr;
        }
        self.ring
            .head
            .store(head.wrapping_add(1), Ordering::Release);
    }
}

/// Zero-copy 256-word energy burst gate writing active RF bursts directly into a
/// [`BurstRingProducer`] without an intermediate `BurstExtractor` copy buffer.
pub struct RingGateState<
    'a,
    const CAP_WORDS: usize,
    const SLOTS: usize,
    const MIN_BURST_WORDS: usize,
    const MAX_BURST_WORDS: usize,
> {
    dc_i: i32,
    dc_q: i32,
    noise_ema: u32,
    last_pwr: u32,
    burst_peak_abs: u16,
    last_burst_peak_abs: u16,
    seeded: bool,
    hang_left: u8,
    has_preroll: bool,
    preroll: [u32; 256],
    tail: [u32; 256],
    tail_len: usize,
    writer: Option<RingBurstWriter<'a, CAP_WORDS, SLOTS>>,
    dropped: bool,
}

impl<
    const CAP_WORDS: usize,
    const SLOTS: usize,
    const MIN_BURST_WORDS: usize,
    const MAX_BURST_WORDS: usize,
> Default for RingGateState<'_, CAP_WORDS, SLOTS, MIN_BURST_WORDS, MAX_BURST_WORDS>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<
    'a,
    const CAP_WORDS: usize,
    const SLOTS: usize,
    const MIN_BURST_WORDS: usize,
    const MAX_BURST_WORDS: usize,
> RingGateState<'a, CAP_WORDS, SLOTS, MIN_BURST_WORDS, MAX_BURST_WORDS>
{
    /// Creates an idle zero-copy burst gate.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            dc_i: 0,
            dc_q: 0,
            noise_ema: 1_000,
            last_pwr: 0,
            burst_peak_abs: 0,
            last_burst_peak_abs: 0,
            seeded: false,
            hang_left: 0,
            has_preroll: false,
            preroll: [0; 256],
            tail: [0; 256],
            tail_len: 0,
            writer: None,
            dropped: false,
        }
    }

    /// Clear-Channel Assessment (CCA): returns `true` when the channel is currently busy.
    #[must_use]
    #[inline]
    pub const fn is_channel_busy(&self) -> bool {
        self.writer.is_some()
            || self.dropped
            || (self.seeded && self.last_pwr > self.noise_ema.saturating_mul(2))
    }

    /// Returns the learned idle block noise-floor EMA (for closed-loop software AGC).
    #[must_use]
    #[inline]
    pub const fn noise_ema(&self) -> u32 {
        self.noise_ema
    }

    /// Takes the peak `max(|I - dc_i|, |Q - dc_q|)` observed in the most recently completed
    /// burst (`0` if no burst completed since the last call), for closed-loop software AGC.
    #[inline]
    pub fn take_last_burst_peak(&mut self) -> u16 {
        let v = self.last_burst_peak_abs;
        self.last_burst_peak_abs = 0;
        v
    }

    /// Aborts any in-progress burst while keeping the learned DC and noise-floor EMA.
    pub fn reset_burst(&mut self) {
        self.writer = None;
        self.dropped = false;
        self.hang_left = 0;
        self.tail_len = 0;
        self.has_preroll = false;
        self.burst_peak_abs = 0;
    }

    /// Resets burst state AND clears the learned DC/noise EMA (call when `BurstGateConfig::stride`
    /// or RX gain changes so `noise_ema` re-seeds immediately at the new scale).
    pub fn reset_all(&mut self) {
        self.reset_burst();
        self.seeded = false;
        self.last_pwr = 0;
        self.last_burst_peak_abs = 0;
    }

    /// Feeds an arbitrary-length chunk of `16 MS/s` packed `iq10` words into the gate.
    /// When `emit` is `false`, updates DC/noise tracking without publishing bursts (used for warm-up).
    #[cfg_attr(feature = "esp32s3", esp_hal::ram)]
    pub fn push_chunk(
        &mut self,
        mut words: &[u32],
        cfg: BurstGateConfig,
        producer: &mut BurstRingProducer<'a, CAP_WORDS, SLOTS>,
        q_drops: &mut u32,
        emit: bool,
    ) {
        if self.tail_len > 0 {
            let need = 256 - self.tail_len;
            if words.len() < need {
                self.tail[self.tail_len..self.tail_len + words.len()].copy_from_slice(words);
                self.tail_len += words.len();
                return;
            }
            self.tail[self.tail_len..256].copy_from_slice(&words[..need]);
            self.tail_len = 0;
            let blk = self.tail;
            self.process_block(&blk, cfg, producer, q_drops, emit);
            words = &words[need..];
        }
        let (chunks, rem) = words.as_chunks::<256>();
        for blk in chunks {
            self.process_block(blk, cfg, producer, q_drops, emit);
        }
        if !rem.is_empty() {
            self.tail[..rem.len()].copy_from_slice(rem);
            self.tail_len = rem.len();
        }
    }

    #[allow(clippy::too_many_lines)]
    fn process_block(
        &mut self,
        blk: &[u32],
        cfg: BurstGateConfig,
        producer: &mut BurstRingProducer<'a, CAP_WORDS, SLOTS>,
        q_drops: &mut u32,
        emit: bool,
    ) {
        let stride = cfg.stride.max(1);
        let mut si = 0i32;
        let mut sq = 0i32;
        for &w in blk.iter().step_by(64) {
            let s = Sample::from_esp_iq10(w);
            si += i32::from(s.re);
            sq += i32::from(s.im);
        }
        let bi = si >> 2;
        let bq = sq >> 2;
        if !self.seeded {
            self.dc_i = bi;
            self.dc_q = bq;
        }
        let mi = self.dc_i;
        let mq = self.dc_q;
        let mut pwr = 0u32;
        let mut blk_peak = 0u16;
        for &w in blk.iter().step_by(stride) {
            let s = Sample::from_esp_iq10(w);
            let re = i32::from(s.re) - mi;
            let im = i32::from(s.im) - mq;
            let a = re.unsigned_abs().max(im.unsigned_abs()) as u16;
            if a > blk_peak {
                blk_peak = a;
            }
            pwr = pwr.saturating_add((re * re + im * im) as u32);
        }
        self.last_pwr = pwr;
        if !self.seeded {
            self.noise_ema = pwr.max(64);
            self.seeded = true;
        }
        let active = pwr >= cfg.min_peak
            && pwr.saturating_mul(cfg.contrast_den)
                >= self.noise_ema.saturating_mul(cfg.contrast_num);

        if self.writer.is_some() || self.dropped {
            if blk_peak > self.burst_peak_abs {
                self.burst_peak_abs = blk_peak;
            }
            if let Some(w) = self.writer.as_mut()
                && !w.push_block(blk)
            {
                self.writer = None;
                self.dropped = true;
                *q_drops = q_drops.wrapping_add(1);
            }
            if active {
                self.hang_left = cfg.hang_blocks;
            } else if self.hang_left > 0 {
                self.hang_left -= 1;
            } else {
                if let Some(w) = self.writer.take()
                    && emit
                    && w.len() >= MIN_BURST_WORDS
                {
                    w.commit(0);
                    if self.burst_peak_abs > self.last_burst_peak_abs {
                        self.last_burst_peak_abs = self.burst_peak_abs;
                    }
                }
                self.burst_peak_abs = 0;
                self.dropped = false;
                self.preroll.copy_from_slice(blk);
                self.has_preroll = true;
                return;
            }
            if let Some(w) = self.writer.as_ref()
                && w.len() + 256 > MAX_BURST_WORDS
                && let Some(w) = self.writer.take()
            {
                if emit && w.len() >= MIN_BURST_WORDS {
                    w.commit(0);
                    if self.burst_peak_abs > self.last_burst_peak_abs {
                        self.last_burst_peak_abs = self.burst_peak_abs;
                    }
                }
                self.burst_peak_abs = 0;
                self.dropped = false;
            }
        } else if active {
            self.burst_peak_abs = blk_peak;
            self.hang_left = cfg.hang_blocks;
            if emit {
                if let Some(mut w) = producer.begin_burst() {
                    let ok_pre = !self.has_preroll || w.push_block(&self.preroll);
                    if ok_pre && w.push_block(blk) {
                        self.writer = Some(w);
                    } else {
                        self.dropped = true;
                        *q_drops = q_drops.wrapping_add(1);
                    }
                } else {
                    self.dropped = true;
                    *q_drops = q_drops.wrapping_add(1);
                }
            } else {
                self.dropped = true;
            }
        } else {
            self.dc_i += (bi - self.dc_i) >> 4;
            self.dc_q += (bq - self.dc_q) >> 4;
            let shift = if pwr.saturating_mul(8) < self.noise_ema {
                1
            } else {
                4
            };
            let delta = (i64::from(pwr) - i64::from(self.noise_ema)) >> shift;
            self.noise_ema = (i64::from(self.noise_ema) + delta).max(64) as u32;
            self.preroll.copy_from_slice(blk);
            self.has_preroll = true;
        }
    }
}
