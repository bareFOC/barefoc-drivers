//! Transport-presence cfg emission for compile-time sensor pruning.
//!
//! Custom `--cfg` flags emitted by a downstream crate's build script do
//! not propagate into dependencies, so `barefoc-drivers` cannot rely on
//! the `has_*_sensors` cfgs that `bareFOC/build.rs` emits for the
//! firmware binary. Instead this build script reads the same
//! `BAREFOC_BOARD` board config (bareFOC's build plumbing /
//! `cargo xtask check-boards` set it to an absolute `barefoc.cfg` path)
//! and emits the same transport cfgs for this crate from the union of
//! all sensor slots' `supported_mask`:
//!
//! - `has_i2c_sensors` — any I2C/IR3C sensor type (TMAG5273, AS5600, AS5048B)
//! - `has_spi_sensors` — any SPI or SSI sensor type (SSI rides an SPI bus)
//! - `has_ssi_sensors` — MT6701 / GenericSsi
//! - `has_qei_sensors` — QEI / Hall pin sensors
//!
//! `UniversalSensor` gates its variants/builders on these cfgs, so a
//! physically unreachable driver family (e.g. MT6701/AS5047P/AS5048A on
//! an I2C-only PCB) is not compiled into the firmware image. When
//! `BAREFOC_BOARD` is unset or unreadable (standalone library builds and
//! host tests) every transport is enabled — the historical behaviour.

use std::env;
use std::fs;
use std::path::PathBuf;

const CHECK_CFGS: [&str; 4] = [
    "has_i2c_sensors",
    "has_spi_sensors",
    "has_ssi_sensors",
    "has_qei_sensors",
];

fn emit_all() {
    for cfg in CHECK_CFGS {
        println!("cargo:rustc-cfg={cfg}");
    }
}

fn main() {
    for cfg in CHECK_CFGS {
        println!("cargo:rustc-check-cfg=cfg({cfg})");
    }
    println!("cargo:rerun-if-env-changed=BAREFOC_BOARD");

    let Some(board_env) = env::var_os("BAREFOC_BOARD") else {
        emit_all();
        return;
    };

    let manifest_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let board_env_path = PathBuf::from(&board_env);
    let candidates = [
        board_env_path.clone(),
        manifest_dir.join(&board_env_path),
        // Relative paths are written for the bareFOC crate root
        // (e.g. `examples/fishyservo/barefoc.cfg`).
        manifest_dir.join("../../bareFOC").join(&board_env_path),
    ];
    let Some(board_path) = candidates.iter().find(|p| p.is_file()) else {
        println!("cargo:warning=BAREFOC_BOARD={board_env_path:?} not found; enabling all sensor transports");
        emit_all();
        return;
    };
    println!("cargo:rerun-if-changed={}", board_path.display());

    let cfg_text = match fs::read_to_string(board_path) {
        Ok(text) => text,
        Err(e) => {
            println!("cargo:warning=failed to read BAREFOC_BOARD {}: {e}; enabling all sensor transports", board_path.display());
            emit_all();
            return;
        }
    };
    let board = match bare_bsp::schema::parse_barefoc_cfg(&cfg_text) {
        Ok(board) => board,
        Err(e) => {
            println!("cargo:warning=failed to parse BAREFOC_BOARD {}: {e}; enabling all sensor transports", board_path.display());
            emit_all();
            return;
        }
    };

    // Canonical SensorType discriminants (barefoc_registers::SensorType):
    // Tmag5273=2, As5600=3, As5048b=4 (I2C); Mt6701=5, GenericSsi=9 (SSI);
    // As5047p=6, As5048a=7, Ma730=8 (SPI); Qei=10, Hall=11 (pin).
    let supported_mask = board.supported_sensors_mask();
    let has = |id: u16| (supported_mask & (1u16 << id)) != 0;
    if has(2) || has(3) || has(4) {
        println!("cargo:rustc-cfg=has_i2c_sensors");
    }
    if has(5) || has(6) || has(7) || has(8) || has(9) {
        println!("cargo:rustc-cfg=has_spi_sensors");
    }
    if has(5) || has(9) {
        println!("cargo:rustc-cfg=has_ssi_sensors");
    }
    if has(10) || has(11) {
        println!("cargo:rustc-cfg=has_qei_sensors");
    }
}
