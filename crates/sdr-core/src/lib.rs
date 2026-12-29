//! Core `no_std`, zero-heap, fixed-point SDR primitives and radio HAL trait.
#![no_std]

pub mod accel;
pub mod channelizer;
pub mod dsp;
pub mod endpoint;
pub mod fec;
pub mod fft;
pub mod lo_plan;
pub mod modem;
pub mod radio;
pub mod sample;
pub mod sar;
pub mod spectrum;

pub use accel::{DspAccel, OFDM_DATA_CARRIERS_64, ScalarDsp};
pub use channelizer::{DdcChannel, channel_band_peak_64, spectral_router_64};
pub use endpoint::{LinkStats, PacketEndpoint, RadioMux, StandaloneLink, TxReport};
pub use fec::{
    CodeRate, VITERBI_TB_DEPTH, VITERBI_WIN_STEPS, ViterbiScratch, conv_encode_bytes,
    viterbi_decode_hard, viterbi_decode_soft,
};
pub use fft::{
    Complex32, SIN256_Q15, apply_hann_window, fft_bfp, ifft_bfp, ifft_bfp_unscaled, power_to_db_q4,
    sincos_interp_q15,
};
pub use lo_plan::{
    ESP32S3_LO_5_6_MAX_HZ, ESP32S3_LO_MIN_HZ, ESP32S3_PLL_MAX_HZ, ESP32S3_PLL_MIN_HZ, LoMode,
    LoPlan, plan_esp32s3_lo,
};
pub use modem::{
    BurstAdapter, BurstAdapterState, BurstRxModem, FskBitsTxStream, FskBytesTxStream, RxMeta,
    StreamingRxModem, TxChunk, TxModem, TxStream,
};
pub use radio::{DEFAULT_RX_GAIN_PCT, Radio, RadioCaps, StreamingRadio};
pub use sample::{Sample, SampleTime, normalize_esp_iq10_burst, power_to_qdb};
pub use sar::{SAR_HDR_LEN, SarFragmenter, SarHeader, SarReassembler};
pub use spectrum::{ISM_BASE_KHZ, ISM_BINS, ISM_SCAN_HOPS_KHZ, Spectrum83};
