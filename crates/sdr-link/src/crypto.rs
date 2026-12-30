//! RFC 3610 AES-128-CCM authenticated encryption (`M = 8` 64-bit MIC, `L = 2`,
//! 13-byte nonce, cleartext header AAD) backed by `RustCrypto` `ccm` and `aes`.
//!
//! On targets whose [`DspAccel`] sets [`DspAccel::HAS_HW_AES`] to `true` (such as
//! the ESP32-S3 hardware AES accelerator), the block cipher adapter dispatches directly to
//! [`DspAccel::aes128_encrypt_block_opt`] with no software key expansion so LLVM
//! dead-code-eliminates `aes::Aes128`. On targets without hardware AES, it delegates
//! to `RustCrypto`'s audited, constant-time fixsliced `aes::Aes128`.
//!
//! Only compiled when Cargo feature `crypto-ccm` is enabled (zero bytes otherwise).

#![cfg(feature = "crypto-ccm")]

use aes::Aes128;
use ccm::Ccm;
use ccm::aead::AeadInPlace;
use ccm::consts::{U8, U13};
use cipher::consts::{U1, U16};
use cipher::{
    Block, BlockBackend, BlockCipher, BlockClosure, BlockEncrypt, BlockSizeUser, KeyInit,
    KeySizeUser, ParBlocksSizeUser,
};
use sdr_core::{DspAccel, ScalarDsp};
use zeroize::Zeroize;

pub use crate::frame::LinkKey;

/// Maximum AAD length supported by the 2-byte RFC 3610 AAD length encoding (`0xFEFF`).
const MAX_AAD_LEN: usize = 0xFF00 - 1;

/// Maximum plaintext length supported by RFC 3610 with `L = 2` (`65,535` bytes).
const MAX_PT_LEN: usize = u16::MAX as usize;

/// AES-128 block cipher adapter implementing `RustCrypto` [`BlockEncrypt`] over [`DspAccel`].
///
/// Uses the compile-time [`DspAccel::HAS_HW_AES`] constant so hardware-accelerated builds
/// store only the raw 16-byte key (zeroized on drop) without compiling or running software
/// key expansion, while software builds delegate to constant-time `aes::Aes128`.
struct AccelAes128<A: DspAccel> {
    accel: A,
    hw_key: [u8; 16],
    sw: Option<Aes128>,
}

impl<A: DspAccel> AccelAes128<A> {
    #[inline]
    fn new(accel: A, key: &[u8; 16]) -> Self {
        if A::HAS_HW_AES {
            Self {
                accel,
                hw_key: *key,
                sw: None,
            }
        } else {
            Self {
                accel,
                hw_key: [0u8; 16],
                sw: Some(Aes128::new(key.into())),
            }
        }
    }
}

impl<A: DspAccel> Drop for AccelAes128<A> {
    #[inline]
    fn drop(&mut self) {
        self.hw_key.zeroize();
    }
}

impl<A: DspAccel> KeySizeUser for AccelAes128<A> {
    type KeySize = U16;
}

impl<A: DspAccel> BlockSizeUser for AccelAes128<A> {
    type BlockSize = U16;
}

impl<A: DspAccel> ParBlocksSizeUser for AccelAes128<A> {
    type ParBlocksSize = U1;
}

impl<A: DspAccel> BlockCipher for AccelAes128<A> {}

impl<A: DspAccel> BlockBackend for AccelAes128<A> {
    #[inline]
    fn proc_block(&mut self, mut block: cipher::inout::InOut<'_, '_, Block<Self>>) {
        let mut raw: [u8; 16] = (*block.get_in()).into();
        if A::HAS_HW_AES {
            let ok = self.accel.aes128_encrypt_block_opt(&self.hw_key, &mut raw);
            debug_assert!(ok, "DspAccel::HAS_HW_AES is true but HW AES returned false");
            *block.get_out() = raw.into();
        } else if let Some(ref sw) = self.sw {
            let mut blk = Block::<Aes128>::from(raw);
            sw.encrypt_block(&mut blk);
            *block.get_out() = blk;
        }
    }
}

impl<A: DspAccel> BlockEncrypt for AccelAes128<A> {
    #[inline]
    fn encrypt_with_backend(&self, f: impl BlockClosure<BlockSize = Self::BlockSize>) {
        if A::HAS_HW_AES {
            let mut backend = HwAesBackend {
                accel: self.accel,
                key: &self.hw_key,
            };
            f.call(&mut backend);
        } else if let Some(ref sw) = self.sw {
            sw.encrypt_with_backend(f);
        }
    }
}

struct HwAesBackend<'a, A: DspAccel> {
    accel: A,
    key: &'a [u8; 16],
}

impl<A: DspAccel> BlockSizeUser for HwAesBackend<'_, A> {
    type BlockSize = U16;
}

impl<A: DspAccel> ParBlocksSizeUser for HwAesBackend<'_, A> {
    type ParBlocksSize = U1;
}

impl<A: DspAccel> BlockBackend for HwAesBackend<'_, A> {
    #[inline]
    fn proc_block(&mut self, mut block: cipher::inout::InOut<'_, '_, Block<Self>>) {
        let mut raw: [u8; 16] = (*block.get_in()).into();
        let ok = self.accel.aes128_encrypt_block_opt(self.key, &mut raw);
        debug_assert!(ok, "DspAccel::HAS_HW_AES is true but HW AES returned false");
        *block.get_out() = raw.into();
    }
}

/// Hardware-accelerated variant of [`ccm_encrypt_in_place`] using `accel`.
///
/// Encrypts `buf` in place using RFC 3610 AES-128-CCM (`M = 8`, `L = 2`) and returns
/// `Some(mic)`. Returns `None` without modifying `buf` if `buf.len() > u16::MAX` or
/// `aad.len() >= 0xFF00`.
#[must_use]
pub fn ccm_encrypt_in_place_with<A: DspAccel>(
    accel: A,
    key: &[u8; 16],
    nonce: &[u8; 13],
    aad: &[u8],
    buf: &mut [u8],
) -> Option<[u8; 8]> {
    if buf.len() > MAX_PT_LEN || aad.len() > MAX_AAD_LEN {
        return None;
    }
    let cipher = AccelAes128::new(accel, key);
    let ccm = Ccm::<AccelAes128<A>, U8, U13>::from(cipher);
    let tag = ccm.encrypt_in_place_detached(nonce.into(), aad, buf).ok()?;
    let mut mic = [0u8; 8];
    mic.copy_from_slice(&tag);
    Some(mic)
}

/// Hardware-accelerated variant of [`ccm_decrypt_in_place`] using `accel`.
///
/// Decrypts `buf` in place and verifies `expected_mic` in constant time. Zeroizes
/// `buf` and returns `false` on authentication failure or out-of-range lengths.
#[must_use]
pub fn ccm_decrypt_in_place_with<A: DspAccel>(
    accel: A,
    key: &[u8; 16],
    nonce: &[u8; 13],
    aad: &[u8],
    buf: &mut [u8],
    expected_mic: &[u8; 8],
) -> bool {
    if buf.len() > MAX_PT_LEN || aad.len() > MAX_AAD_LEN {
        buf.zeroize();
        return false;
    }
    let cipher = AccelAes128::new(accel, key);
    let ccm = Ccm::<AccelAes128<A>, U8, U13>::from(cipher);
    if ccm
        .decrypt_in_place_detached(nonce.into(), aad, buf, expected_mic.into())
        .is_ok()
    {
        true
    } else {
        buf.zeroize();
        false
    }
}

/// Encrypts `buf` in place using RFC 3610 AES-128-CCM (`M = 8`, `L = 2`) and returns
/// `Some(mic)`, or `None` if `buf.len() > u16::MAX` or `aad.len() >= 0xFF00`.
#[must_use]
#[inline]
pub fn ccm_encrypt_in_place(
    key: &[u8; 16],
    nonce: &[u8; 13],
    aad: &[u8],
    buf: &mut [u8],
) -> Option<[u8; 8]> {
    ccm_encrypt_in_place_with(ScalarDsp, key, nonce, aad, buf)
}

/// Decrypts `buf` in place using RFC 3610 AES-128-CCM (`M = 8`, `L = 2`) and verifies
/// `expected_mic` in constant time. Zeroizes `buf` and returns `false` on failure.
#[must_use]
#[inline]
pub fn ccm_decrypt_in_place(
    key: &[u8; 16],
    nonce: &[u8; 13],
    aad: &[u8],
    buf: &mut [u8],
    expected_mic: &[u8; 8],
) -> bool {
    ccm_decrypt_in_place_with(ScalarDsp, key, nonce, aad, buf, expected_mic)
}

#[inline]
fn aes_encrypt_block_accel<A: DspAccel>(cipher: &AccelAes128<A>, block: &mut [u8; 16]) {
    let mut blk = Block::<AccelAes128<A>>::from(*block);
    cipher.encrypt_block(&mut blk);
    *block = blk.into();
}

#[inline]
fn cmac_subkey(input: &[u8; 16]) -> [u8; 16] {
    let mut out = [0u8; 16];
    let mut carry = 0u8;
    for i in (0..16).rev() {
        out[i] = (input[i] << 1) | carry;
        carry = input[i] >> 7;
    }
    if (input[0] & 0x80) != 0 {
        out[15] ^= 0x87;
    }
    out
}

/// Constant-time 16-byte equality check.
#[must_use]
#[inline]
pub fn ct_eq_16(a: &[u8; 16], b: &[u8; 16]) -> bool {
    let mut diff = 0u8;
    for i in 0..16 {
        diff |= a[i] ^ b[i];
    }
    diff == 0
}

/// Computes RFC 4493 AES-128-CMAC using `accel` (hardware AES on ESP32-S3, software on host).
#[must_use]
pub fn aes128_cmac_with<A: DspAccel>(accel: A, key: &[u8; 16], msg: &[u8]) -> [u8; 16] {
    let cipher = AccelAes128::new(accel, key);
    let mut l = [0u8; 16];
    aes_encrypt_block_accel(&cipher, &mut l);
    let mut k1 = cmac_subkey(&l);
    let mut k2 = cmac_subkey(&k1);

    let (n_blocks, complete) = if msg.is_empty() {
        (1usize, false)
    } else {
        (msg.len().div_ceil(16), msg.len().is_multiple_of(16))
    };

    let mut x = [0u8; 16];
    for blk_idx in 0..n_blocks.saturating_sub(1) {
        let start = blk_idx * 16;
        for i in 0..16 {
            x[i] ^= msg[start + i];
        }
        aes_encrypt_block_accel(&cipher, &mut x);
    }

    let last_start = (n_blocks - 1) * 16;
    let rem = &msg[last_start..];
    let mut m_last = [0u8; 16];
    if complete {
        for i in 0..16 {
            m_last[i] = rem[i] ^ k1[i];
        }
    } else {
        m_last[..rem.len()].copy_from_slice(rem);
        m_last[rem.len()] = 0x80;
        for i in 0..16 {
            m_last[i] ^= k2[i];
        }
    }
    for i in 0..16 {
        x[i] ^= m_last[i];
    }
    aes_encrypt_block_accel(&cipher, &mut x);

    l.zeroize();
    k1.zeroize();
    k2.zeroize();
    m_last.zeroize();
    x
}

/// Software-backed RFC 4493 AES-128-CMAC convenience wrapper.
#[must_use]
#[inline]
pub fn aes128_cmac(key: &[u8; 16], msg: &[u8]) -> [u8; 16] {
    aes128_cmac_with(ScalarDsp, key, msg)
}

/// Derives a fresh 128-bit per-session AES key from a pre-shared key and two 128-bit
/// random nonces (`salt_initiator`, `salt_responder`) via AES-128-CMAC KDF.
#[must_use]
pub fn derive_session_key_with<A: DspAccel>(
    accel: A,
    psk: &[u8; 16],
    domain: &[u8; 4],
    salt_initiator: &[u8; 16],
    salt_responder: &[u8; 16],
) -> [u8; 16] {
    let mut input = [0u8; 37];
    input[0] = 0x01; // counter = 1 (SP 800-108 KDF in Counter Mode)
    input[1..5].copy_from_slice(domain);
    input[5..21].copy_from_slice(salt_initiator);
    input[21..37].copy_from_slice(salt_responder);
    let key = aes128_cmac_with(accel, psk, &input);
    input.zeroize();
    key
}

/// Fixed wire size (bytes) of a [`SessionAuth`] challenge/response handshake payload.
pub const HANDSHAKE_MSG_LEN: usize = 50;
/// Handshake message kind: initiator requests a fresh session challenge.
pub const HS_HELLO_REQ: u8 = 0x01;
/// Handshake message kind: responder echoes initiator salt and issues a fresh 128-bit challenge.
pub const HS_HELLO_CHALLENGE: u8 = 0x02;
/// Handshake message kind: initiator echoes responder challenge to commit the session key.
pub const HS_HELLO_FINISH: u8 = 0x03;
/// Handshake message kind: responder confirms `HELLO_FINISH` so one-way TX sessions stay pinned.
pub const HS_HELLO_CONFIRM: u8 = 0x04;

/// Active authenticated session state derived from a completed 4-message handshake.
#[derive(Clone)]
pub struct ActiveSession {
    /// Authenticated peer identifier (e.g. 6-byte MAC address or BLE role ID).
    pub peer_id: [u8; 6],
    /// Fresh 128-bit AES-CCM session key derived from `PSK + salt_init + salt_resp`.
    pub session_key: [u8; 16],
    /// Non-zero 15-bit session tag (`1..=0x7FFF`) derived from `session_key` for fast framing.
    pub session_tag: u16,
    /// Next outgoing sequence number (`1..=u32::MAX`).
    pub tx_seq: u32,
    /// Highest authenticated incoming sequence number accepted in this session.
    pub rx_seq: u32,
}

impl Drop for ActiveSession {
    fn drop(&mut self) {
        self.session_key.zeroize();
    }
}

/// Number of simultaneous responder challenges retained so a replayed old `HELLO_REQ`
/// landing between `HELLO_CHALLENGE` and `HELLO_FINISH` cannot evict a live peer's challenge.
const PENDING_RESP_SLOTS: usize = 4;

/// `(peer_id, peer_salt, our_challenge)` tuple retained during an in-flight handshake.
type PendingChallenge = ([u8; 6], [u8; 16], [u8; 16]);

/// Authenticated 4-message CMAC challenge/response session manager for point-to-point NICs
/// (`HELLO_REQ -> HELLO_CHALLENGE -> HELLO_FINISH -> HELLO_CONFIRM`).
///
/// Guarantees:
/// - **Zero `(key, nonce)` reuse across reboots:** Every boot/re-link draws 128 bits of
///   fresh hardware entropy on both sides to derive a fresh 128-bit AES-CCM session key.
/// - **Zero peer-reboot lockout:** Duplicate `HELLO_REQ`s for the same `(peer, salt)` return
///   the same challenge (idempotent), and an unconfirmed initiator retries `HELLO_FINISH` or
///   resets if `HELLO_CONFIRM` never arrives, recovering even after arbitrarily many missed frames.
/// - **One-way traffic safe:** `HELLO_CONFIRM` explicitly confirms the session without waiting
///   for reverse user traffic (`rx_seq == 0` stays healthy indefinitely on unidirectional TX).
/// - **Zero replay/rollback disruption:** Receiving a replayed `HELLO_REQ` from an old boot
///   occupies a separate pending challenge slot without evicting an in-flight challenge or
///   disturbing the live [`ActiveSession`] until a valid `HELLO_FINISH` completes.
pub struct SessionAuth {
    domain: [u8; 4],
    psk: [u8; 16],
    my_id: [u8; 6],
    my_salt: [u8; 16],
    awaiting_challenge: bool,
    pending_resp: [Option<PendingChallenge>; PENDING_RESP_SLOTS],
    pending_next: usize,
    last_finish: Option<PendingChallenge>,
    last_confirm: Option<PendingChallenge>,
    active: Option<ActiveSession>,
}

impl Drop for SessionAuth {
    fn drop(&mut self) {
        self.psk.zeroize();
        self.my_salt.zeroize();
    }
}

impl SessionAuth {
    /// Creates a new unauthenticated session manager initialized with a fresh 128-bit TRNG salt.
    #[must_use]
    pub fn new(domain: [u8; 4], psk: [u8; 16], my_id: [u8; 6], my_salt: [u8; 16]) -> Self {
        Self {
            domain,
            psk,
            my_id,
            my_salt: Self::ensure_nonzero_salt(my_salt),
            awaiting_challenge: true,
            pending_resp: [None; PENDING_RESP_SLOTS],
            pending_next: 0,
            last_finish: None,
            last_confirm: None,
            active: None,
        }
    }

    #[inline]
    fn ensure_nonzero_salt(mut s: [u8; 16]) -> [u8; 16] {
        if s == [0u8; 16] {
            s[0] = 1;
        }
        s
    }

    /// Resets session state (e.g. on link reconnect or sequence exhaustion) with a new TRNG salt.
    pub fn reset(&mut self, new_id: [u8; 6], new_salt: [u8; 16]) {
        self.my_id = new_id;
        self.my_salt = Self::ensure_nonzero_salt(new_salt);
        self.awaiting_challenge = true;
        self.pending_resp = [None; PENDING_RESP_SLOTS];
        self.pending_next = 0;
        self.last_finish = None;
        self.last_confirm = None;
        self.active = None;
    }

    /// Returns the currently active authenticated session, if established.
    #[must_use]
    pub fn active(&self) -> Option<&ActiveSession> {
        self.active.as_ref()
    }

    /// Returns mutable access to the active session.
    pub fn active_mut(&mut self) -> Option<&mut ActiveSession> {
        self.active.as_mut()
    }

    /// Returns `true` when this node has an active authenticated session.
    #[must_use]
    pub fn is_established(&self) -> bool {
        self.active.is_some()
    }

    /// Returns `true` when this node committed as initiator (`HELLO_FINISH` sent) and has not
    /// yet received the responder's authenticated `HELLO_CONFIRM` (or any authenticated inbound
    /// data frame). Cleared immediately upon `HELLO_CONFIRM`, so healthy unidirectional TX
    /// sessions (`rx_seq == 0`) are never torn down.
    #[must_use]
    pub fn is_unconfirmed_initiator(&self) -> bool {
        self.last_finish.is_some() && self.active.is_some()
    }

    /// Re-encodes the unconfirmed initiator's `HELLO_FINISH` message (along with the responder's
    /// peer ID) for periodic retransmission if `HELLO_FINISH` or `HELLO_CONFIRM` was dropped on air.
    #[must_use]
    pub fn pending_finish_msg<A: DspAccel>(
        &self,
        accel: A,
    ) -> Option<([u8; 6], [u8; HANDSHAKE_MSG_LEN])> {
        let (peer_id, init_salt, resp_chal) = self.last_finish?;
        Some((
            peer_id,
            self.encode_msg(accel, HS_HELLO_FINISH, &init_salt, &resp_chal),
        ))
    }

    /// Allocates the next monotonic `tx_seq` (`1..=u32::MAX - 16`) for the active session.
    /// Returns `None` if no session is established or sequence space is exhausted (caller should `reset`).
    pub fn next_tx_seq(&mut self) -> Option<([u8; 6], [u8; 16], u16, u32)> {
        let s = self.active.as_mut()?;
        if s.tx_seq >= u32::MAX - 16 {
            return None;
        }
        let seq = s.tx_seq;
        s.tx_seq = seq + 1;
        Some((s.peer_id, s.session_key, s.session_tag, seq))
    }

    /// Checks whether an incoming data frame `(peer_id, session_tag, seq)` passes the
    /// active session's strict monotonic anti-replay filter. Call [`Self::commit_rx_seq`]
    /// only after AES-CCM MIC authentication succeeds!
    #[must_use]
    pub fn check_rx_data(
        &self,
        peer_id: &[u8; 6],
        session_tag: u16,
        seq: u32,
    ) -> Option<&[u8; 16]> {
        let s = self.active.as_ref()?;
        if &s.peer_id != peer_id || s.session_tag != session_tag || seq == 0 || seq <= s.rx_seq {
            return None;
        }
        Some(&s.session_key)
    }

    /// Advances the authenticated `rx_seq` watermark after AES-CCM decryption succeeds.
    pub fn commit_rx_seq(&mut self, seq: u32) {
        if let Some(s) = self.active.as_mut()
            && seq > s.rx_seq
        {
            s.rx_seq = seq;
            self.last_finish = None;
        }
    }

    /// Builds a `HELLO_REQ` message carrying our fresh 128-bit initiator salt.
    #[must_use]
    pub fn build_hello_req<A: DspAccel>(&self, accel: A) -> [u8; HANDSHAKE_MSG_LEN] {
        self.encode_msg(accel, HS_HELLO_REQ, &self.my_salt, &[0u8; 16])
    }

    /// If a responder challenge is pending for `peer_id`, re-encodes the most recent one
    /// (used if `HELLO_FINISH` was lost on air and the initiator sends undecryptable data frames).
    #[must_use]
    pub fn pending_challenge_for<A: DspAccel>(
        &self,
        accel: A,
        peer_id: &[u8; 6],
    ) -> Option<[u8; HANDSHAKE_MSG_LEN]> {
        for back in 1..=PENDING_RESP_SLOTS {
            let idx = (self.pending_next + PENDING_RESP_SLOTS - back) % PENDING_RESP_SLOTS;
            if let Some((p_id, p_salt, my_chal)) = self.pending_resp[idx]
                && &p_id == peer_id
            {
                return Some(self.encode_msg(accel, HS_HELLO_CHALLENGE, &my_chal, &p_salt));
            }
        }
        None
    }

    fn encode_msg<A: DspAccel>(
        &self,
        accel: A,
        kind: u8,
        sender_salt: &[u8; 16],
        echo_salt: &[u8; 16],
    ) -> [u8; HANDSHAKE_MSG_LEN] {
        let mut msg = [0u8; HANDSHAKE_MSG_LEN];
        msg[0] = kind;
        msg[1] = 0;
        msg[2..18].copy_from_slice(sender_salt);
        msg[18..34].copy_from_slice(echo_salt);
        let tag = self.compute_tag(accel, kind, self.my_id, sender_salt, echo_salt);
        msg[34..50].copy_from_slice(&tag);
        msg
    }

    fn compute_tag<A: DspAccel>(
        &self,
        accel: A,
        kind: u8,
        sender_id: [u8; 6],
        sender_salt: &[u8; 16],
        echo_salt: &[u8; 16],
    ) -> [u8; 16] {
        let mut mac_in = [0u8; 43];
        mac_in[0..4].copy_from_slice(&self.domain);
        mac_in[4] = kind;
        mac_in[5..11].copy_from_slice(&sender_id);
        mac_in[11..27].copy_from_slice(sender_salt);
        mac_in[27..43].copy_from_slice(echo_salt);
        aes128_cmac_with(accel, &self.psk, &mac_in)
    }

    fn activate_session<A: DspAccel>(
        &mut self,
        accel: A,
        peer_id: [u8; 6],
        salt_init: &[u8; 16],
        salt_resp: &[u8; 16],
    ) {
        let session_key =
            derive_session_key_with(accel, &self.psk, &self.domain, salt_init, salt_resp);
        let stag_mac = aes128_cmac_with(accel, &session_key, b"STAG");
        let session_tag = (u16::from_le_bytes([stag_mac[0], stag_mac[1]]) & 0x7FFF).max(1);
        self.active = Some(ActiveSession {
            peer_id,
            session_key,
            session_tag,
            tx_seq: 1,
            rx_seq: 0,
        });
    }

    /// Processes an incoming 50-byte handshake message from `peer_id`.
    ///
    /// Returns `Some(reply_msg)` when a `HELLO_CHALLENGE` or `HELLO_FINISH` reply should be
    /// transmitted back to `peer_id`, or `None` if dropped or handshake completed.
    #[must_use]
    pub fn on_rx_handshake<A: DspAccel>(
        &mut self,
        accel: A,
        peer_id: [u8; 6],
        msg: &[u8],
        fresh_challenge_rand: [u8; 16],
    ) -> Option<[u8; HANDSHAKE_MSG_LEN]> {
        if msg.len() != HANDSHAKE_MSG_LEN || peer_id == self.my_id {
            return None;
        }
        let kind = msg[0];
        let mut sender_salt = [0u8; 16];
        let mut echo_salt = [0u8; 16];
        let mut tag = [0u8; 16];
        sender_salt.copy_from_slice(&msg[2..18]);
        echo_salt.copy_from_slice(&msg[18..34]);
        tag.copy_from_slice(&msg[34..50]);

        if sender_salt == [0u8; 16] {
            return None;
        }
        let expected = self.compute_tag(accel, kind, peer_id, &sender_salt, &echo_salt);
        if !ct_eq_16(&tag, &expected) {
            return None;
        }

        match kind {
            HS_HELLO_REQ => {
                if echo_salt != [0u8; 16] {
                    return None;
                }
                // Deterministic tie-breaker when BOTH peers are booting simultaneously:
                // only the higher-ID node answers HELLO_REQ; if we already have an active
                // session (so the peer rebooted), ALWAYS answer with a fresh challenge
                // without disturbing our active session!
                if self.active.is_none() && self.my_id < peer_id {
                    return None;
                }
                // Idempotent responder challenge: if we already minted a challenge for this exact
                // `(peer_id, sender_salt)`, re-send it instead of overwriting it so back-to-back
                // `HELLO_REQ` retries can never desynchronize the initiator's `HELLO_FINISH`.
                for slot in &self.pending_resp {
                    if let Some((p_id, p_salt, existing_chal)) = *slot
                        && p_id == peer_id
                        && p_salt == sender_salt
                    {
                        return Some(self.encode_msg(
                            accel,
                            HS_HELLO_CHALLENGE,
                            &existing_chal,
                            &sender_salt,
                        ));
                    }
                }
                let challenge = Self::ensure_nonzero_salt(fresh_challenge_rand);
                self.pending_resp[self.pending_next] = Some((peer_id, sender_salt, challenge));
                self.pending_next = (self.pending_next + 1) % PENDING_RESP_SLOTS;
                Some(self.encode_msg(accel, HS_HELLO_CHALLENGE, &challenge, &sender_salt))
            }
            HS_HELLO_CHALLENGE => {
                if echo_salt != self.my_salt {
                    return None;
                }
                // If our previous HELLO_FINISH was lost and the responder re-sent the exact
                // same challenge, re-transmit HELLO_FINISH without resetting session counters.
                if self.last_finish == Some((peer_id, self.my_salt, sender_salt)) {
                    return Some(self.encode_msg(
                        accel,
                        HS_HELLO_FINISH,
                        &self.my_salt,
                        &sender_salt,
                    ));
                }
                if !self.awaiting_challenge {
                    return None;
                }
                self.awaiting_challenge = false;
                let init_salt = self.my_salt;
                self.activate_session(accel, peer_id, &init_salt, &sender_salt);
                self.last_finish = Some((peer_id, init_salt, sender_salt));
                self.last_confirm = None;
                Some(self.encode_msg(accel, HS_HELLO_FINISH, &init_salt, &sender_salt))
            }
            HS_HELLO_FINISH => {
                // Idempotent responder confirm: if `HELLO_CONFIRM` was dropped on air and the
                // initiator retries the same `HELLO_FINISH`, re-emit `HELLO_CONFIRM` without
                // disturbing the active session or sequence numbers.
                if self.last_confirm == Some((peer_id, sender_salt, echo_salt)) {
                    return Some(self.encode_msg(
                        accel,
                        HS_HELLO_CONFIRM,
                        &echo_salt,
                        &sender_salt,
                    ));
                }
                let matched = self.pending_resp.iter().any(|slot| {
                    matches!(
                        *slot,
                        Some((p_id, p_salt, my_chal))
                            if p_id == peer_id && p_salt == sender_salt && my_chal == echo_salt
                    )
                });
                if !matched {
                    return None;
                }
                self.pending_resp = [None; PENDING_RESP_SLOTS];
                self.pending_next = 0;
                self.awaiting_challenge = false;
                self.last_finish = None;
                self.last_confirm = Some((peer_id, sender_salt, echo_salt));
                self.activate_session(accel, peer_id, &sender_salt, &echo_salt);
                Some(self.encode_msg(accel, HS_HELLO_CONFIRM, &echo_salt, &sender_salt))
            }
            HS_HELLO_CONFIRM => {
                if self.last_finish == Some((peer_id, echo_salt, sender_salt)) {
                    self.last_finish = None;
                }
                None
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{FrameFlags, LinkHeader, MAX_WIRE_LEN, Mcs, decode_frame, encode_frame};

    /// Mock [`DspAccel`] with `HAS_HW_AES = true` backed by software `aes::Aes128`
    /// to verify the hardware-AES dispatch path and ensure `Ccm` produces identical outputs.
    #[derive(Clone, Copy)]
    struct MockHwAesDsp;

    impl DspAccel for MockHwAesDsp {
        const HAS_HW_AES: bool = true;

        fn aes128_encrypt_block_opt(self, key: &[u8; 16], block: &mut [u8; 16]) -> bool {
            let sw = Aes128::new(key.into());
            let mut blk = Block::<Aes128>::from(*block);
            sw.encrypt_block(&mut blk);
            *block = blk.into();
            true
        }
    }

    #[test]
    fn aes128_fips197_appendix_b_vector() {
        // FIPS-197 Appendix B cipher example (also exercises both SW and HW paths).
        let key = [
            0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf,
            0x4f, 0x3c,
        ];
        let pt = [
            0x32, 0x43, 0xf6, 0xa8, 0x88, 0x5a, 0x30, 0x8d, 0x31, 0x31, 0x98, 0xa2, 0xe0, 0x37,
            0x07, 0x34,
        ];
        let expected = [
            0x39, 0x25, 0x84, 0x1d, 0x02, 0xdc, 0x09, 0xfb, 0xdc, 0x11, 0x85, 0x97, 0x19, 0x6a,
            0x0b, 0x32,
        ];

        let sw = AccelAes128::new(ScalarDsp, &key);
        let mut sw_block = Block::<Aes128>::from(pt);
        sw.encrypt_block(&mut sw_block);
        assert_eq!(<[u8; 16]>::from(sw_block), expected);

        let hw = AccelAes128::new(MockHwAesDsp, &key);
        assert!(hw.sw.is_none());
        let mut hw_block = Block::<Aes128>::from(pt);
        hw.encrypt_block(&mut hw_block);
        assert_eq!(<[u8; 16]>::from(hw_block), expected);
    }

    #[test]
    fn rfc3610_packet_vector_1_sw_and_hw() {
        // RFC 3610 Section 8 Packet Vector #1 (M=8, L=2, nonce=13B, AAD=8B, PT=23B).
        let key = [
            0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD,
            0xCE, 0xCF,
        ];
        let nonce = [
            0x00, 0x00, 0x00, 0x03, 0x02, 0x01, 0x00, 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5,
        ];
        let aad = [0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07];
        let orig = [
            0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15,
            0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E,
        ];
        let expected_ct = [
            0x58, 0x8C, 0x97, 0x9A, 0x61, 0xC6, 0x63, 0xD2, 0xF0, 0x66, 0xD0, 0xC2, 0xC0, 0xF9,
            0x89, 0x80, 0x6D, 0x5F, 0x6B, 0x61, 0xDA, 0xC3, 0x84,
        ];
        let expected_mic = [0x17, 0xE8, 0xD1, 0x2C, 0xFD, 0xF9, 0x26, 0xE0];

        // Software path.
        let mut msg = orig;
        let mic = ccm_encrypt_in_place(&key, &nonce, &aad, &mut msg).expect("encrypt");
        assert_eq!(msg, expected_ct);
        assert_eq!(mic, expected_mic);
        assert!(ccm_decrypt_in_place(&key, &nonce, &aad, &mut msg, &mic));
        assert_eq!(msg, orig);

        // Hardware AES mock path (`HAS_HW_AES = true`).
        let mut msg_hw = orig;
        let mic_hw =
            ccm_encrypt_in_place_with(MockHwAesDsp, &key, &nonce, &aad, &mut msg_hw).expect("hw");
        assert_eq!(msg_hw, expected_ct);
        assert_eq!(mic_hw, expected_mic);
        assert!(ccm_decrypt_in_place_with(
            MockHwAesDsp,
            &key,
            &nonce,
            &aad,
            &mut msg_hw,
            &mic_hw
        ));
        assert_eq!(msg_hw, orig);
    }

    #[test]
    fn ccm_edge_cases_empty_aad_empty_pt_multiblock_aad_and_exact_16b_pt() {
        let key = [0x11u8; 16];
        let nonce = [0x22u8; 13];

        // 1. AAD = 0 bytes, PT = 16 bytes (exact single AES block).
        let pt16 = *b"0123456789ABCDEF";
        let mut buf16 = pt16;
        let mic = ccm_encrypt_in_place(&key, &nonce, &[], &mut buf16).expect("enc 16B");
        assert_ne!(buf16, pt16);
        assert!(ccm_decrypt_in_place(&key, &nonce, &[], &mut buf16, &mic));
        assert_eq!(buf16, pt16);

        // Cross-verify SW encrypt -> HW decrypt.
        let mut buf16_hw = pt16;
        let mic_hw = ccm_encrypt_in_place(&key, &nonce, &[], &mut buf16_hw).expect("enc");
        assert!(ccm_decrypt_in_place_with(
            MockHwAesDsp,
            &key,
            &nonce,
            &[],
            &mut buf16_hw,
            &mic_hw
        ));
        assert_eq!(buf16_hw, pt16);

        // 2. PT = 0 bytes (authenticate-only), multi-block AAD (> 14 bytes: 32 bytes).
        let aad32 = [0xA5u8; 32];
        let mut empty = [];
        let mic0 = ccm_encrypt_in_place(&key, &nonce, &aad32, &mut empty).expect("enc empty pt");
        assert!(ccm_decrypt_in_place(
            &key, &nonce, &aad32, &mut empty, &mic0
        ));
        let mut bad_aad = aad32;
        bad_aad[31] ^= 1;
        assert!(!ccm_decrypt_in_place(
            &key, &nonce, &bad_aad, &mut empty, &mic0
        ));

        // 3. Multi-block AAD (18 B = max sdr-link header) + 16 B PT.
        let aad18 = [0x7Eu8; 18];
        let mut buf = pt16;
        let mic18 = ccm_encrypt_in_place_with(MockHwAesDsp, &key, &nonce, &aad18, &mut buf)
            .expect("enc 18B aad");
        assert!(ccm_decrypt_in_place(&key, &nonce, &aad18, &mut buf, &mic18));
        assert_eq!(buf, pt16);
    }

    #[test]
    fn decrypt_zeroizes_buffer_on_mic_mismatch() {
        let key = [0x99u8; 16];
        let nonce = [0x01u8; 13];
        let aad = [0x55u8; 12];
        let mut buf = *b"sensitive-secret-data!";
        let mut mic = ccm_encrypt_in_place(&key, &nonce, &aad, &mut buf).expect("enc");
        mic[7] ^= 0x01; // Flip 1 bit in MIC.

        assert!(!ccm_decrypt_in_place(&key, &nonce, &aad, &mut buf, &mic));
        assert_eq!(
            buf, [0u8; 22],
            "decrypt must zeroize buffer on authentication failure"
        );
    }

    #[test]
    fn encrypted_frame_authenticates_header_aad_and_rejects_tampering() {
        let key = LinkKey::new([0x42u8; 16]);
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(FrameFlags::ENC),
            current_mcs: Mcs::Msk2m,
            peer_mcs_hint: Mcs::Msk4m,
            src_addr: 0x0012,
            dst_addr: 0x0000,
            seq: 7,
            rx_snr_db: 15,
            payload_len: 12,
            csa: None,
            epoch: Some(0x0000_0005),
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let n = encode_frame(&hdr, b"secret=42.0C", Some(&key), &mut wire).expect("seal");
        let dec = decode_frame(&wire[..n], Some(&key)).expect("open");
        assert_eq!(dec.payload_bytes(), b"secret=42.0C");
        assert_eq!(dec.hdr.epoch, Some(5));

        // Tampering with cleartext header (`mcs_ctrl`) + recomputing CRC must fail CCM AAD check.
        wire[3] ^= 0x20;
        let crc = sdr_core::dsp::crc16_ccitt_bytes(&wire[..n - 2]);
        wire[n - 2..n].copy_from_slice(&crc.to_le_bytes());
        assert!(decode_frame(&wire[..n], Some(&key)).is_err());
    }

    #[test]
    fn aes128_cmac_matches_rfc4493_vectors_sw_and_hw() {
        let key = [
            0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf,
            0x4f, 0x3c,
        ];
        // Example 1: empty message
        let expected_empty = [
            0xbb, 0x1d, 0x69, 0x29, 0xe9, 0x59, 0x37, 0x28, 0x7f, 0xa3, 0x7d, 0x12, 0x9b, 0x75,
            0x67, 0x46,
        ];
        assert_eq!(aes128_cmac(&key, &[]), expected_empty);
        assert_eq!(aes128_cmac_with(MockHwAesDsp, &key, &[]), expected_empty);

        // Example 2: 16-byte single full block
        let msg16 = [
            0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93,
            0x17, 0x2a,
        ];
        let expected_one_block = [
            0x07, 0x0a, 0x16, 0xb4, 0x6b, 0x4d, 0x41, 0x44, 0xf7, 0x9b, 0xdd, 0x9d, 0xd0, 0x4a,
            0x28, 0x7c,
        ];
        assert_eq!(aes128_cmac(&key, &msg16), expected_one_block);
        assert_eq!(
            aes128_cmac_with(MockHwAesDsp, &key, &msg16),
            expected_one_block
        );

        // Example 3: 40-byte multi-block partial tail
        let msg40 = [
            0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93,
            0x17, 0x2a, 0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c, 0x9e, 0xb7, 0x6f, 0xac,
            0x45, 0xaf, 0x8e, 0x51, 0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11,
        ];
        let expected_multi_block = [
            0xdf, 0xa6, 0x67, 0x47, 0xde, 0x9a, 0xe6, 0x30, 0x30, 0xca, 0x32, 0x61, 0x14, 0x97,
            0xc8, 0x27,
        ];
        assert_eq!(aes128_cmac(&key, &msg40), expected_multi_block);
        assert_eq!(
            aes128_cmac_with(MockHwAesDsp, &key, &msg40),
            expected_multi_block
        );
    }

    #[test]
    fn session_auth_cold_boot_reboot_recovery_and_replay_resistance() {
        let psk = *b"test-session-psk";
        let dom = *b"WNHS";
        let mac_a = [0x02, 0, 0, 0, 0, 0x01];
        let mac_b = [0x02, 0, 0, 0, 0, 0x02];
        let mut a = SessionAuth::new(dom, psk, mac_a, [0x11; 16]);
        let mut b = SessionAuth::new(dom, psk, mac_b, [0x22; 16]);

        // Simultaneous cold boot: lower-MAC node (A) ignores B's HELLO_REQ; higher-MAC (B) answers A.
        let req_b = b.build_hello_req(ScalarDsp);
        assert!(
            a.on_rx_handshake(ScalarDsp, mac_b, &req_b, [0xAA; 16])
                .is_none()
        );

        let req_a = a.build_hello_req(ScalarDsp);
        let chal_b = b
            .on_rx_handshake(ScalarDsp, mac_a, &req_a, [0x33; 16])
            .expect("B replies with challenge");
        assert!(!b.is_established(), "B must not commit before HELLO_FINISH");

        let fin_a = a
            .on_rx_handshake(ScalarDsp, mac_b, &chal_b, [0x44; 16])
            .expect("A commits and sends HELLO_FINISH");
        assert!(a.is_established());

        // Simulate lost HELLO_FINISH: B re-sends pending challenge and A re-emits HELLO_FINISH
        // without resetting A's session key or sequence numbers.
        let (_, key_a1, tag_a1, seq1) = a.next_tx_seq().expect("tx seq 1");
        assert_eq!(seq1, 1);
        let retry_chal = b.pending_challenge_for(ScalarDsp, &mac_a).expect("pending");
        let fin_a_retry = a
            .on_rx_handshake(ScalarDsp, mac_b, &retry_chal, [0x99; 16])
            .expect("A re-sends HELLO_FINISH");
        assert_eq!(fin_a_retry, fin_a);
        assert_eq!(a.active().unwrap().tx_seq, 2);

        // B receives HELLO_FINISH, derives the exact same session key & tag, and replies HELLO_CONFIRM.
        let conf_b = b
            .on_rx_handshake(ScalarDsp, mac_a, &fin_a_retry, [0x55; 16])
            .expect("B replies with HELLO_CONFIRM");
        assert_eq!(conf_b[0], HS_HELLO_CONFIRM);
        assert!(a.is_unconfirmed_initiator());
        assert!(
            a.on_rx_handshake(ScalarDsp, mac_b, &conf_b, [0x56; 16])
                .is_none()
        );
        assert!(!a.is_unconfirmed_initiator());
        let sess_b1 = b.active().expect("B established");
        assert_eq!(sess_b1.session_key, key_a1);
        assert_eq!(sess_b1.session_tag, tag_a1);
        assert!(b.check_rx_data(&mac_a, tag_a1, 1).is_some());
        b.commit_rx_seq(1);
        assert!(
            b.check_rx_data(&mac_a, tag_a1, 1).is_none(),
            "strict monotonic replay reject"
        );

        // Attacker replays captured old HELLO_REQ (`req_a`) against live B:
        // B issues a fresh challenge, but MUST NOT disturb its active session S1!
        let attacker_chal = b
            .on_rx_handshake(ScalarDsp, mac_a, &req_a, [0x66; 16])
            .expect("B replies with fresh challenge");
        assert_ne!(attacker_chal, chal_b);
        assert_eq!(b.active().unwrap().session_key, key_a1);
        assert!(b.check_rx_data(&mac_a, tag_a1, 2).is_some());
        // Replaying current `fin_a` only re-emits the same confirm and leaves S1 & rx_seq intact!
        let conf_dup = b
            .on_rx_handshake(ScalarDsp, mac_a, &fin_a, [0x77; 16])
            .expect("idempotent confirm");
        assert_eq!(conf_dup, conf_b);
        assert_eq!(b.active().unwrap().session_key, key_a1);
        assert_eq!(b.active().unwrap().rx_seq, 1);

        // Peer B reboots (higher-MAC node!) while A stays live and off-channel for > 8 ticks:
        let mut b_rebooted = SessionAuth::new(dom, psk, mac_b, [0x88; 16]);
        for _ in 0..20 {
            let _dropped = b_rebooted.build_hello_req(ScalarDsp);
        }
        // A returns on-channel and receives B's 21st HELLO_REQ: A is active so it replies!
        let req_b2 = b_rebooted.build_hello_req(ScalarDsp);
        let chal_a2 = a
            .on_rx_handshake(ScalarDsp, mac_b, &req_b2, [0x99; 16])
            .expect("live A challenges rebooted B regardless of MAC order");
        let fin_b2 = b_rebooted
            .on_rx_handshake(ScalarDsp, mac_a, &chal_a2, [0xAA; 16])
            .expect("rebooted B finishes");
        let conf_a2 = a
            .on_rx_handshake(ScalarDsp, mac_b, &fin_b2, [0xBB; 16])
            .expect("A confirms S2");
        assert!(
            b_rebooted
                .on_rx_handshake(ScalarDsp, mac_a, &conf_a2, [0xBC; 16])
                .is_none()
        );
        assert!(!b_rebooted.is_unconfirmed_initiator());
        // Replaying a prior-session `fin_a` against B_rebooted or A is strictly rejected!
        assert!(
            a.on_rx_handshake(ScalarDsp, mac_b, &fin_a, [0xBD; 16])
                .is_none()
        );
        assert_eq!(
            a.active().unwrap().session_key,
            b_rebooted.active().unwrap().session_key
        );
        assert_ne!(
            a.active().unwrap().session_key,
            key_a1,
            "reboot must derive a brand-new 128-bit session key"
        );
        // Old S1 packets are rejected under S2!
        assert!(a.check_rx_data(&mac_b, tag_a1, 999).is_none());
    }

    #[test]
    fn session_auth_duplicate_req_and_interleaved_replay_never_lock_out() {
        let psk = *b"0123456789abcdef";
        let dom = *b"WNHS";
        let mac_a = [0x02, 0x00, 0x00, 0x00, 0x00, 0x01];
        let mac_b = [0x02, 0x00, 0x00, 0x00, 0x00, 0x02];

        // Establish initial session S1 between A and B.
        let mut a = SessionAuth::new(dom, psk, mac_a, [0x11; 16]);
        let mut b = SessionAuth::new(dom, psk, mac_b, [0x22; 16]);
        let req_a1 = a.build_hello_req(ScalarDsp);
        let chal1 = b
            .on_rx_handshake(ScalarDsp, mac_a, &req_a1, [0x33; 16])
            .unwrap();
        let fin1 = a
            .on_rx_handshake(ScalarDsp, mac_b, &chal1, [0x44; 16])
            .unwrap();
        assert!(
            a.is_unconfirmed_initiator(),
            "initiator stays unconfirmed until HELLO_CONFIRM arrives"
        );
        let conf1 = b
            .on_rx_handshake(ScalarDsp, mac_a, &fin1, [0x55; 16])
            .expect("responder emits HELLO_CONFIRM");
        assert_eq!(conf1[0], HS_HELLO_CONFIRM);
        assert!(!b.is_unconfirmed_initiator());
        assert!(
            a.on_rx_handshake(ScalarDsp, mac_b, &conf1, [0x56; 16])
                .is_none()
        );
        assert!(!a.is_unconfirmed_initiator());

        // Case 1: B reboots and queues TWO identical HELLO_REQs before A drains RX_RING.
        // A MUST return the exact same challenge for both so B's HELLO_FINISH(chal_1) commits!
        let mut b_new = SessionAuth::new(dom, psk, mac_b, [0x77; 16]);
        let req_b_new = b_new.build_hello_req(ScalarDsp);
        let chal_first = a
            .on_rx_handshake(ScalarDsp, mac_b, &req_b_new, [0xA1; 16])
            .expect("first challenge");
        let chal_dup = a
            .on_rx_handshake(ScalarDsp, mac_b, &req_b_new, [0xA2; 16])
            .expect("duplicate REQ returns identical challenge");
        assert_eq!(
            chal_first, chal_dup,
            "duplicate HELLO_REQ must be idempotent"
        );

        // Case 2: Attacker injects a captured old HELLO_REQ with a different salt BETWEEN
        // chal_first and B's HELLO_FINISH. A's multi-slot table MUST NOT evict chal_first!
        let old_b = SessionAuth::new(dom, psk, mac_b, [0x22; 16]);
        let replayed_old_req = old_b.build_hello_req(ScalarDsp);
        let _attacker_chal = a
            .on_rx_handshake(ScalarDsp, mac_b, &replayed_old_req, [0xB9; 16])
            .expect("responder still answers without disturbing pending valid challenge");

        let fin_b_new = b_new
            .on_rx_handshake(ScalarDsp, mac_a, &chal_first, [0xC1; 16])
            .expect("B finishes on chal_first");
        assert!(b_new.is_unconfirmed_initiator());
        let conf_a = a
            .on_rx_handshake(ScalarDsp, mac_b, &fin_b_new, [0xD1; 16])
            .expect("A emits HELLO_CONFIRM");
        assert!(
            b_new
                .on_rx_handshake(ScalarDsp, mac_a, &conf_a, [0xD2; 16])
                .is_none()
        );
        assert!(!b_new.is_unconfirmed_initiator());
        assert_eq!(
            a.active().unwrap().session_key,
            b_new.active().unwrap().session_key,
            "both sides must converge on the same new key despite duplicate REQ and interleaved replay"
        );
        assert_ne!(
            a.active().unwrap().session_key,
            b.active().unwrap().session_key
        );
    }

    #[test]
    fn session_auth_one_way_tx_stays_confirmed_and_lost_confirm_recovers() {
        let psk = *b"one-way-test-psk";
        let dom = *b"WNHS";
        let mac_a = [0x02, 0, 0, 0, 0, 0x10];
        let mac_b = [0x02, 0, 0, 0, 0, 0x20];
        let mut a = SessionAuth::new(dom, psk, mac_a, [0x31; 16]);
        let mut b = SessionAuth::new(dom, psk, mac_b, [0x42; 16]);

        let req = a.build_hello_req(ScalarDsp);
        let chal = b
            .on_rx_handshake(ScalarDsp, mac_a, &req, [0x53; 16])
            .expect("chal");
        let fin = a
            .on_rx_handshake(ScalarDsp, mac_b, &chal, [0x64; 16])
            .expect("fin");
        let _dropped_conf = b
            .on_rx_handshake(ScalarDsp, mac_a, &fin, [0x75; 16])
            .expect("initial confirm dropped on air");

        // Initiator transmits early one-way frames while confirm is still missing.
        let (_, _, tag, seq1) = a.next_tx_seq().expect("seq1");
        assert!(b.check_rx_data(&mac_a, tag, seq1).is_some());
        b.commit_rx_seq(seq1);
        assert!(a.is_unconfirmed_initiator());

        // Initiator retries HELLO_FINISH; responder re-sends HELLO_CONFIRM idempotently
        // without resetting its active session or rx_seq watermark!
        let (peer, fin_retry) = a.pending_finish_msg(ScalarDsp).expect("pending finish");
        assert_eq!(peer, mac_b);
        assert_eq!(fin_retry, fin);
        let conf_retry = b
            .on_rx_handshake(ScalarDsp, mac_a, &fin_retry, [0x86; 16])
            .expect("idempotent confirm retry");
        assert_eq!(conf_retry[0], HS_HELLO_CONFIRM);
        assert_eq!(b.active().unwrap().rx_seq, 1);

        assert!(
            a.on_rx_handshake(ScalarDsp, mac_b, &conf_retry, [0x97; 16])
                .is_none()
        );
        assert!(!a.is_unconfirmed_initiator());
        assert!(a.pending_finish_msg(ScalarDsp).is_none());

        // Pure one-way TX for 500 frames (simulating >> 1.5 s with rx_seq == 0 on initiator):
        // session stays confirmed and never requests reset!
        for expected_seq in 2..=501u32 {
            let (_, _, t, seq) = a.next_tx_seq().expect("tx seq");
            assert_eq!(seq, expected_seq);
            assert!(!a.is_unconfirmed_initiator());
            assert_eq!(a.active().unwrap().rx_seq, 0);
            assert!(b.check_rx_data(&mac_a, t, seq).is_some());
            b.commit_rx_seq(seq);
        }
    }
}
