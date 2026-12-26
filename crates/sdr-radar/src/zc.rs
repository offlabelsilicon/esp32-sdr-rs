//! Zadoff-Chu (ZC) CAZAC sequence tables and `40 MS/s` / `80 MS/s` radar frame builders.
//!
//! # Why Zadoff-Chu (CAZAC) and a Cyclic Prefix?
//!
//! A Zadoff-Chu sequence `x[n] = exp(-j * pi * u * n^2 / N)` (with even length `N = 256`
//! and root `u = 29` coprime to `N`) is a **CAZAC** (Constant Amplitude Zero
//! autocorrelation) sequence:
//! - **Constant amplitude in both time and frequency**: every sample has unit magnitude
//!   (`0 dB` peak-to-average power ratio, ideal for saturating or 10-bit DACs) and its
//!   `N`-point DFT also has flat magnitude across all `256` bins.
//! - **Zero periodic autocorrelation sidelobes**: circularly correlating `x` with itself
//!   yields a single sharp impulse of height `N` (`10 * log10(256) ≈ 24.1 dB` processing
//!   gain) at lag `0` and zero at every other cyclic shift `1..N`.
//! - **Cyclic prefix (`ZC_CP = 32`)**: real radio channels convolve the transmitted pulse
//!   *linearly* with multipath echoes. Prepending the last `32` chips of the pulse before
//!   the `256`-chip body ensures that any `256`-sample receiver window starting inside the
//!   cyclic prefix sees a complete circular period of the ZC sequence for every multipath
//!   echo up to `32` samples of excess delay. That turns linear channel convolution into
//!   *circular* convolution, letting the receiver compute the exact `256`-tap Channel
//!   Impulse Response (CIR) with a single `256`-point FFT, complex multiply by
//!   `conj(FFT(ZC256))`, and inverse FFT.

use sdr_core::{SIN256_Q15, Sample};

/// Zadoff-Chu sequence length (`256` chips = `16.0 us` @ `16.0 MS/s`).
pub const ZC_N: usize = 256;

/// Zadoff-Chu root index (`u = 29`, odd so `gcd(u, 256) = 1` for ideal CAZAC autocorrelation).
pub const ZC_ROOT: usize = 29;

/// Cyclic prefix length prepended before each `256`-chip ZC pulse (`32` chips = `2.0 us` at `16 MS/s`).
pub const ZC_CP: usize = 32;

/// Total `16 MS/s` chips in a dual-pulse ranging frame:
/// `32 guard + 32 CP + 256 Pulse0 + 32 CP + 256 Pulse1 + 32 guard = 640` chips (`40.0 us`).
pub const RADAR_FRAME_CHIPS_16M: usize = 640;

/// Total `40 MS/s` DAC words for one dual-pulse ranging frame (`640 * 5 / 2 = 1,600` words).
pub const RADAR_FRAME_DAC_40M: usize = (RADAR_FRAME_CHIPS_16M * 5) / 2;

/// Total `80 MS/s` DAC words for one `1:1` wideband dual-pulse ranging frame (`640` words = `8.0 us`).
pub const RADAR_FRAME_DAC_80M: usize = RADAR_FRAME_CHIPS_16M;

/// Total `80 MS/s` DAC words for a single-pulse wideband initiator ping
/// (`32 guard + 64 CP + 256 ZC + 32 guard = 384` words = `4.8 us`).
pub const RADAR_PING_DAC_80M: usize = 384;

/// Linearly interpolated Q15 sine over `phase in 0..1024` (`2*pi = 1024`).
const fn sin1024_q15(phase: usize) -> i16 {
    let p = phase & 1023;
    let base = p >> 2;
    let frac = (p & 3) as i32;
    if frac == 0 {
        SIN256_Q15[base]
    } else {
        let s0 = SIN256_Q15[base] as i32;
        let s1 = SIN256_Q15[(base + 1) & 255] as i32;
        ((s0 * (4 - frac) + s1 * frac + 2) >> 2) as i16
    }
}

/// Compile-time `N = 256` Zadoff-Chu sequence in Q15 (`exp(-j * pi * u * n^2 / 256)` for even `N`).
///
/// For even `N`, `pi * u * n^2 / N = 2*pi * (u * n^2) / (2*N)`. With `1024`-step phase
/// resolution (`2*pi = 1024`), `phase = (2 * u * n * n) & 1023`.
const fn build_zc256_q15() -> [Sample; ZC_N] {
    let mut out = [Sample::ZERO; ZC_N];
    let mut n = 0usize;
    while n < ZC_N {
        let ph = (2 * ZC_ROOT * n * n) & 1023;
        let re = sin1024_q15((ph + 256) & 1023);
        let im = -sin1024_q15(ph);
        out[n] = Sample::new(re, im);
        n += 1;
    }
    out
}

/// Compile-time `N = 256` Q15 Zadoff-Chu time-domain template (`u = 29`).
pub static ZC256_Q15: [Sample; ZC_N] = build_zc256_q15();

/// Compile-time `N = 256` DFT conjugate `conj(FFT(ZC256))` normalized to Q15 for
/// frequency-domain matched filtering.
const fn build_zc256_conj_fft_q15() -> [Sample; ZC_N] {
    let mut raw_re = [0i64; ZC_N];
    let mut raw_im = [0i64; ZC_N];
    let mut peak = 1i64;
    let mut k = 0usize;
    while k < ZC_N {
        let mut ar = 0i64;
        let mut ai = 0i64;
        let mut n = 0usize;
        while n < ZC_N {
            // Forward DFT: sum_n x[n] * exp(-j * 2*pi * k * n / 256)
            let x = ZC256_Q15[n];
            let ph = ((k * n) << 2) & 1023;
            let wr = sin1024_q15((ph + 256) & 1023) as i64;
            let wi = -(sin1024_q15(ph) as i64);
            let xr = x.re as i64;
            let xi = x.im as i64;
            ar += (xr * wr - xi * wi) >> 15;
            ai += (xr * wi + xi * wr) >> 15;
            n += 1;
        }
        // Conjugate for matched filter: (ar, -ai)
        raw_re[k] = ar;
        raw_im[k] = -ai;
        let a_r = if ar < 0 { -ar } else { ar };
        let a_i = if ai < 0 { -ai } else { ai };
        if a_r > peak {
            peak = a_r;
        }
        if a_i > peak {
            peak = a_i;
        }
        k += 1;
    }
    let mut out = [Sample::ZERO; ZC_N];
    let mut i = 0usize;
    while i < ZC_N {
        out[i] = Sample::new(
            ((raw_re[i] * 32_767) / peak) as i16,
            ((raw_im[i] * 32_767) / peak) as i16,
        );
        i += 1;
    }
    out
}

/// Compile-time Q15 frequency-domain matched filter `conj(FFT(ZC256))`.
pub(crate) static ZC256_CONJ_FFT_Q15: [Sample; ZC_N] = build_zc256_conj_fft_q15();

/// Scales a cyclic ZC sample at index `idx mod ZC_N` by clamped DAC amplitude `amp_i32`.
#[inline]
fn scale_zc_sample(idx: usize, amp_i32: i32) -> Sample {
    let s = ZC256_Q15[idx & (ZC_N - 1)];
    Sample::new(
        ((i32::from(s.re) * amp_i32 + 16_384) >> 15) as i16,
        ((i32::from(s.im) * amp_i32 + 16_384) >> 15) as i16,
    )
}

/// Scales a cyclic ZC sample at index `idx mod ZC_N` and packs it into an Espressif TX DAC word.
#[inline]
fn pack_zc_dac(idx: usize, amp_i32: i32) -> u32 {
    scale_zc_sample(idx, amp_i32).to_esp_dac_iq10()
}

/// Writes `cp_len` cyclic-prefix samples followed by the `ZC_N`-sample cyclic-shifted body
/// directly as packed Espressif TX DAC words into `dst[..cp_len + ZC_N]`.
fn fill_zc_pulse_dac(dst: &mut [u32], cp_len: usize, shift: usize, amp_i32: i32) {
    for (i, slot) in dst[..cp_len].iter_mut().enumerate() {
        *slot = pack_zc_dac((ZC_N - cp_len + i).wrapping_sub(shift), amp_i32);
    }
    for (i, slot) in dst[cp_len..cp_len + ZC_N].iter_mut().enumerate() {
        *slot = pack_zc_dac(i.wrapping_sub(shift), amp_i32);
    }
}

/// Generates a `40.0 MS/s` packed Espressif DAC dual-pulse Zadoff-Chu radar frame
/// (`1,600` words = `40.0 us`):
/// - Pulse 0 (`ZC(0)`): timing & CIR reference
/// - Pulse 1 (`ZC(telemetry_byte)`): cyclic-shifted telemetry byte (`0..=255`)
///
/// Returns `RADAR_FRAME_DAC_40M` (`1,600`) or `0` if `out` is too small.
pub fn build_radar_frame_dac_40m(telemetry_byte: u8, amp: i16, out: &mut [u32]) -> usize {
    if out.len() < RADAR_FRAME_DAC_40M {
        return 0;
    }
    let a = i32::from(amp.clamp(1, 240));
    let shift = usize::from(telemetry_byte);

    // Render 640-chip 16 MS/s baseband frame first.
    let mut chips = [Sample::ZERO; RADAR_FRAME_CHIPS_16M];

    // Pulse 0: guard [0..32], CP [32..64] = tail of ZC(0), body [64..320] = ZC(0).
    for i in 0..ZC_CP {
        chips[32 + i] = scale_zc_sample(ZC_N - ZC_CP + i, a);
    }
    for i in 0..ZC_N {
        chips[64 + i] = scale_zc_sample(i, a);
    }
    // Pulse 1: CP [320..352] = tail of ZC(shift), body [352..608] = ZC(shift), guard [608..640].
    for i in 0..ZC_CP {
        chips[320 + i] = scale_zc_sample((ZC_N - ZC_CP + i).wrapping_sub(shift), a);
    }
    for i in 0..ZC_N {
        chips[352 + i] = scale_zc_sample(i.wrapping_sub(shift), a);
    }

    // 5:2 linear interpolation (`16 MS/s -> 40 MS/s`): every 2 chips -> 5 DAC words
    // sampled at t = 0.0, 0.4, 0.8, 1.2, 1.6 chips.
    for pair in 0..(RADAR_FRAME_CHIPS_16M / 2) {
        let s0 = chips[pair * 2];
        let s1 = chips[pair * 2 + 1];
        let s2 = if pair * 2 + 2 < RADAR_FRAME_CHIPS_16M {
            chips[pair * 2 + 2]
        } else {
            Sample::ZERO
        };
        let lerp = |x: Sample, y: Sample, num: i32| -> u32 {
            let re = (i32::from(x.re) * (5 - num) + i32::from(y.re) * num + 2) / 5;
            let im = (i32::from(x.im) * (5 - num) + i32::from(y.im) * num + 2) / 5;
            Sample::new(re as i16, im as i16).to_esp_dac_iq10()
        };
        let base = pair * 5;
        out[base] = s0.to_esp_dac_iq10(); // t = 0.0
        out[base + 1] = lerp(s0, s1, 2); // t = 0.4
        out[base + 2] = lerp(s0, s1, 4); // t = 0.8
        out[base + 3] = lerp(s1, s2, 1); // t = 1.2
        out[base + 4] = lerp(s1, s2, 3); // t = 1.6
    }

    RADAR_FRAME_DAC_40M
}

/// Generates an `80.0 MS/s` `1:1` direct packed Espressif DAC dual-pulse Zadoff-Chu
/// wideband radar frame (`640` words = `8.000 us`, no interpolation):
/// - Pulse 0 (`ZC(0)`): wideband timing & `12.5 ns` (`3.75 m`) CIR reference
/// - Pulse 1 (`ZC(telemetry_byte)`): cyclic-shifted telemetry byte (`0..=255`)
///
/// Designed for `ESP32-S3` `TX_RATE_80M` paired with `80.0 MS/s` RX and the `40 MHz`
/// analog filter. Returns `RADAR_FRAME_DAC_80M` (`640`) or `0` if `out` is too small.
pub fn build_radar_frame_dac_80m(telemetry_byte: u8, amp: i16, out: &mut [u32]) -> usize {
    if out.len() < RADAR_FRAME_DAC_80M {
        return 0;
    }
    let a = i32::from(amp.clamp(1, 240));
    let shift = usize::from(telemetry_byte);

    out[0..32].fill(0);
    fill_zc_pulse_dac(&mut out[32..320], ZC_CP, 0, a);
    fill_zc_pulse_dac(&mut out[320..608], ZC_CP, shift, a);
    out[608..RADAR_FRAME_DAC_80M].fill(0);
    RADAR_FRAME_DAC_80M
}

/// Generates a single-pulse `80.0 MS/s` wideband initiator ping (`384` words = `4.800 us`)
/// with a `64`-sample cyclic prefix (`32 guard + 64 CP + 256 ZC(0) + 32 guard`).
///
/// Using a single `ZC(0)` pulse on the outbound leg avoids Pulse-0/Pulse-1 ambiguity on the
/// responder while the `64`-sample CP prevents cyclic wrap in `detect_radar_pulse0_with`.
pub fn build_radar_ping_dac_80m(amp: i16, out: &mut [u32]) -> usize {
    if out.len() < RADAR_PING_DAC_80M {
        return 0;
    }
    let a = i32::from(amp.clamp(1, 240));

    out[0..32].fill(0);
    fill_zc_pulse_dac(&mut out[32..352], 64, 0, a);
    out[352..RADAR_PING_DAC_80M].fill(0);
    RADAR_PING_DAC_80M
}
