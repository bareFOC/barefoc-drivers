//! # dc — brushed DC motor driver and controller support
//!
//! Re-exports first-class brushed DC motor support from [`barefoc_core`]:
//! - [`DCDriver`], [`DCDriverParams`], [`NoPin`] (`barefoc_core::traits::driver`)
//! - [`DCDriver1PWM`] (`barefoc_core::drivers::dc_1pwm`)
//! - [`DCDriver2PWM`] (`barefoc_core::drivers::dc_2pwm`)
//! - [`DCMotor`], [`DummySensor`], [`DummyCurrentSense`] (`barefoc_core::motor::dc`)
//! - [`CurrentMirrorSense`] (`barefoc_core::current_sense::current_mirror`)

pub use barefoc_core::current_sense::current_mirror as current_sense;
pub use barefoc_core::drivers::dc_1pwm as driver_1pwm;
pub use barefoc_core::drivers::dc_2pwm as driver_2pwm;
pub use barefoc_core::motor::dc as motor;

pub mod traits {
    pub use barefoc_core::traits::driver::{DCDriver, DCDriverParams, NoPin};
}

pub use barefoc_core::current_sense::current_mirror::CurrentMirrorSense;
pub use barefoc_core::drivers::dc_1pwm::DCDriver1PWM;
pub use barefoc_core::drivers::dc_2pwm::DCDriver2PWM;
pub use barefoc_core::motor::dc::{DCMotor, DummyCurrentSense, DummySensor};
pub use barefoc_core::traits::driver::{DCDriver, DCDriverParams, NoPin};
