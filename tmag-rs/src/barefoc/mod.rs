//! # barefoc — BareFOC Trait Implementations
//!
//! Provides first-class integration with the BareFOC motor control and kinematics ecosystem:
//! - [`Tmag5273Sensor`]: Implements [`barefoc_core::traits::sensor::Sensor`] for 1-DOF joint control.
//! - [`Tmag5273Sensor2D`]: Implements [`barefoc_core::kinematics::sensor::Sensor2D`] for 2-DOF coupled differential joints.

pub mod sensor_1d;
#[cfg(feature = "async")]
pub mod sensor_1d_async;
pub mod sensor_2d;

pub use sensor_1d::Tmag5273Sensor;
#[cfg(feature = "async")]
pub use sensor_1d_async::Tmag5273SensorAsync;
pub use sensor_2d::Tmag5273Sensor2D;
