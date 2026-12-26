//! Build script for `esp32-sdr-fw`:
//! - Emits a clear compile-time regulatory reminder when `--features tx` is enabled.
//! - Assembles the `ESP32-S3` 128-bit PIE SIMD IRAM kernels (`src/hal/pie_kernels.S`)
//!   when building for `feature = "esp32s3"`.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=src/hal/pie_kernels.S");

    if env::var_os("CARGO_FEATURE_TX").is_some() {
        println!(
            "cargo:warning=RF TX enabled (--features tx): ensure compliance with local RF regulations, band plans, and power limits (use shielded benches / coaxial attenuators outside permitted bands)."
        );
    }

    let target = env::var("TARGET").unwrap_or_default();
    let is_s3 = env::var_os("CARGO_FEATURE_ESP32S3").is_some();
    if !is_s3 || !target.starts_with("xtensa-esp32s3") {
        return;
    }

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let obj = out_dir.join("pie_kernels.o");
    let lib = out_dir.join("libpie_kernels.a");

    let status = Command::new("xtensa-esp32s3-elf-as")
        .args([
            "--text-section-literals",
            "-o",
            obj.to_str().expect("obj path"),
            "src/hal/pie_kernels.S",
        ])
        .status()
        .expect("failed to invoke xtensa-esp32s3-elf-as");
    assert!(status.success(), "xtensa-esp32s3-elf-as failed: {status}");

    let status = Command::new("xtensa-esp32s3-elf-ar")
        .args([
            "crs",
            lib.to_str().expect("lib path"),
            obj.to_str().expect("obj path"),
        ])
        .status()
        .expect("failed to invoke xtensa-esp32s3-elf-ar");
    assert!(status.success(), "xtensa-esp32s3-elf-ar failed: {status}");

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=pie_kernels");
}
