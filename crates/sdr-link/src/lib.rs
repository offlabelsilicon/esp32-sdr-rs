//! `sdr-link` — Unified, `#![no_std]`, zero-heap, zero-float adaptive wireless
//! link stack.
//!
//! Spans all 8 MCS tiers under one little-endian wire frame format with
//! negotiated MCS adaptation, CSA channel switching, 16-packet Selective ACK
//! (`SACK`) burst windowing, and optional RFC 3610 AES-128-CCM (`crypto-ccm`):
//! - `MCS 0..=1`: Sub-noise Chirp Spread Spectrum (`CSS SF8/SF7`, [`sdr_core::StreamingRxModem`])
//! - `MCS 2..=4`: Constant-envelope MSK (`1M+FEC / 2M / 4M`, [`sdr_core::BurstRxModem`])
//! - `MCS 5..=7`: Pure-integer BFP 64-pt OFDM (`QPSK R1/2 / 16-QAM R1/2 / 64-QAM R2/3`,
//!   `4.8 / 9.6 / 14.4 Mbps`, [`sdr_core::BurstRxModem`])
#![no_std]
#[cfg(test)]
extern crate std;

#[cfg(feature = "crypto-ccm")]
pub mod crypto;
pub mod css;
pub(crate) mod css_common;
pub mod css_deep;
pub mod endpoint;
pub mod frame;
pub mod link;
pub mod msk;
pub mod ofdm;
pub mod session;

pub use css::{
    CssModem, CssProfile, CssRxPacing, CssSf, CssState, CssTxStream, DEFAULT_CSS_RING_CHIPS,
    MAX_CSS_SYMS, encode_css_symbols,
};
pub use css_deep::{
    CssChipDecimator, CssDeepModem, CssDeepProfile, CssDeepSf, CssDeepState, CssDeepTxStream,
    DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS, MAX_CSS_DEEP_SYMS,
    MAX_DEEP_BLOCK_WIRE_BYTES, encode_css_deep_symbols,
};
pub use endpoint::{SdrLinkEndpoint, SdrLinkEndpointConfig, SdrLinkEndpointError};
pub use frame::{
    BASE_HDR_LEN, BROADCAST_ADDR, CRC_LEN, CsaExt, FrameError, FrameFlags, LinkFrame, LinkHeader,
    LinkKey, MAX_PAYLOAD, MAX_WIRE_LEN, MIC_LEN, Mcs, ROOT_ADDR, SNR_UNKNOWN, WIRE_VERSION,
    decode_frame, decode_frame_with, encode_frame, encode_frame_with, pn9_xor_seeded,
};
pub use link::{
    AckMode, AdaptiveChannelManager, ChannelPolicy, LinkConfig, LinkController, LinkNonceError,
    McsPolicy, SackRxWindow, SackTxWindow, ism_ch_to_khz, khz_to_ism_ch,
};
pub use msk::{
    DEFAULT_MSK_BURST_WORDS, DEFAULT_MSK_MAX_WIRE, DEFAULT_MSK_VITERBI_BITS, MAX_MSK_AIR_BYTES,
    MskModem, MskProfile, MskScratch, build_msk_air_bytes, sync_word_for_net,
};
pub use ofdm::{
    DEFAULT_OFDM_MAX_WIRE, DEFAULT_OFDM_VITERBI_BITS, OFDM_CP, OFDM_DATA_CARRIERS, OFDM_N,
    OFDM_SYM, OfdmDiag, OfdmMod, OfdmModem, OfdmProfile, OfdmScratch, OfdmTxStream,
    is_ofdm_burst_iq10,
};
pub use session::{
    DEFAULT_SESSION_MAX_WIRE, DEFAULT_SESSION_TX_SLOTS, LinkSession, LinkSessionConfig,
    LinkTelemetry, SessionAction, SessionTxError,
};
