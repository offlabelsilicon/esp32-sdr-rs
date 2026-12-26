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
}
