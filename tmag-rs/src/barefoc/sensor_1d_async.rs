//! # barefoc::sensor_1d_async — Async DMA 1-DOF TMAG5273 Adapter
//!
//! Mirrors [`super::sensor_1d::Tmag5273Sensor`] but drives the driver over
//! `embedded_hal_async::i2c::I2c` (DMA-capable) instead of the blocking bus.
//!
//! The synchronous [`barefoc_core::traits::sensor::Sensor`] trait cannot
//! `await`, so the bus transaction is performed explicitly by
//! [`Tmag5273SensorAsync::poll`] (callers may wrap it in
//! `embassy_time::with_timeout`). The trait methods then only read the cached
//! angle/status, keeping the FOC loop free of blocking I/O.

use barefoc_core::common::time::Clock;
use barefoc_core::traits::sensor::{
    Sensor, SensorAsync, SensorBase, SensorConfig, SensorConfigError, SensorError, SensorStatus,
};

use crate::error::Error;
use crate::magnetic::MagneticField3D;
use crate::tmag5273::Tmag5273;
use crate::types::{
    ConversionAverage, GainChannel, I2cReadMode, MagneticTempCoefficient, PowerNoiseMode, Range,
};

const SENSOR_ERR_DEBOUNCE: u8 = 50;

/// 1-DOF joint position sensor adapter implementing BareFOC [`Sensor`] over an
/// async DMA I2C bus.
pub struct Tmag5273SensorAsync<I2C> {
    driver: Tmag5273<I2C>,
    base: SensorBase,
    last_status: SensorStatus,
    last_angle: f32,
    last_mag: MagneticField3D,
    consecutive_errors: u8,
}

impl<I2C> Tmag5273SensorAsync<I2C> {
    /// Create a new async 1-DOF sensor adapter wrapping a configured driver.
    pub fn new(driver: Tmag5273<I2C>) -> Self {
        Self {
            driver,
            base: SensorBase::new(),
            last_status: SensorStatus::Ok,
            last_angle: 0.0,
            last_mag: MagneticField3D::default(),
            consecutive_errors: 0,
        }
    }

    /// Return the number of consecutive read errors since the last valid sample.
    pub fn consecutive_errors(&self) -> u8 {
        self.consecutive_errors
    }

    /// Clear consecutive read errors and restore [`SensorStatus::Ok`] after a
    /// successful bus/sensor recovery.
    pub fn reset_error_state(&mut self) {
        self.consecutive_errors = 0;
        self.last_status = SensorStatus::Ok;
    }

    /// Return the most recently cached 3D magnetic field vector (mT).
    pub fn last_magnetic(&self) -> MagneticField3D {
        self.last_mag
    }

    /// Borrow the underlying async driver.
    pub fn driver(&self) -> &Tmag5273<I2C> {
        &self.driver
    }

    /// Mutably borrow the underlying async driver.
    pub fn driver_mut(&mut self) -> &mut Tmag5273<I2C> {
        &mut self.driver
    }
}

impl<I2C: embedded_hal_async::i2c::I2c> Tmag5273SensorAsync<I2C> {
    /// Perform one async CORDIC angle read, cache it, and advance [`SensorBase`].
    ///
    /// Convenience wrapper over [`SensorAsync::update_async`] that always
    /// returns the cached angle (held on error).
    pub async fn poll<C: Clock>(&mut self, clock: &C) -> f32 {
        let _ = SensorAsync::update_async(self, clock).await;
        self.last_angle
    }

    /// Read the 3D magnetic vector asynchronously and cache it.
    pub async fn poll_magnetic(&mut self) -> Result<MagneticField3D, Error<I2C::Error>> {
        let mag = self.driver.read_magnetic_async().await?;
        self.last_mag = mag;
        Ok(mag)
    }
}

impl<I2C: embedded_hal_async::i2c::I2c, C: Clock> SensorAsync<C> for Tmag5273SensorAsync<I2C> {
    async fn update_async(&mut self, clock: &C) -> Result<(), SensorError> {
        let result = match self.driver.read_angle_async().await {
            Ok(angle) => {
                let rad = angle.radians();
                if rad.is_finite() && rad >= 0.0 && rad < barefoc_core::math::_2PI {
                    self.consecutive_errors = 0;
                    self.last_status = SensorStatus::Ok;
                    self.last_angle = rad;
                    Ok(())
                } else {
                    self.consecutive_errors = self.consecutive_errors.saturating_add(1);
                    if self.consecutive_errors >= SENSOR_ERR_DEBOUNCE {
                        self.last_status = SensorStatus::MagFieldFault;
                    }
                    Err(SensorError::Invalid)
                }
            }
            Err(err) => {
                self.consecutive_errors = self.consecutive_errors.saturating_add(1);
                if self.consecutive_errors >= SENSOR_ERR_DEBOUNCE {
                    self.last_status = match err {
                        Error::I2c(_) | Error::DeviceNotFound => SensorStatus::Disconnected,
                        Error::CrcMismatch { .. } => SensorStatus::CrcError,
                        _ => SensorStatus::MagFieldFault,
                    };
                }
                Err(match err {
                    Error::CrcMismatch { .. } => SensorError::Invalid,
                    _ => SensorError::Bus,
                })
            }
        };
        // Advance the velocity/unwrap estimator even on a held sample.
        Sensor::<C>::update(self, clock);
        result
    }

    fn cached_angle(&self) -> f32 {
        self.last_angle
    }
}

impl<I2C: embedded_hal_async::i2c::I2c, C: Clock> Sensor<C> for Tmag5273SensorAsync<I2C> {
    fn base(&self) -> &SensorBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        &mut self.base
    }

    fn get_sensor_angle(&self) -> f32 {
        self.last_angle
    }

    fn status(&self) -> SensorStatus {
        self.last_status
    }
}

impl<I2C: embedded_hal_async::i2c::I2c> Tmag5273SensorAsync<I2C> {
    /// Snapshot the portable sensor configuration from the driver.
    pub fn sensor_config(&self) -> SensorConfig {
        let cfg = self.driver.config();
        SensorConfig {
            range: cfg.xy_range as u8,
            averaging: cfg.averaging as u8,
            power_mode: match cfg.power_noise {
                PowerNoiseMode::LowNoise => 0,
                PowerNoiseMode::LowPower => 1,
            },
            crc_enabled: cfg.crc_enabled,
            glitch_filter: cfg.glitch_filter,
            tempco: cfg.mag_tempco as u8,
            read_mode: cfg.read_mode as u8,
            gain_channel: cfg.gain_channel as u8,
            gain: cfg.mag_gain_config,
            offset_1: cfg.mag_offset_1,
            offset_2: cfg.mag_offset_2,
        }
    }

    /// Apply a portable sensor configuration via the async DMA write path.
    pub async fn apply_sensor_config_async(
        &mut self,
        cfg: SensorConfig,
    ) -> Result<(), SensorConfigError> {
        let range = Range::try_from(cfg.range).map_err(|_| SensorConfigError::InvalidParameter)?;
        let averaging = ConversionAverage::try_from(cfg.averaging)
            .map_err(|_| SensorConfigError::InvalidParameter)?;
        let power_noise = match cfg.power_mode {
            0 => PowerNoiseMode::LowNoise,
            1 => PowerNoiseMode::LowPower,
            _ => return Err(SensorConfigError::InvalidParameter),
        };
        let tempco = MagneticTempCoefficient::try_from(cfg.tempco)
            .map_err(|_| SensorConfigError::InvalidParameter)?;
        let read_mode = I2cReadMode::try_from(cfg.read_mode)
            .map_err(|_| SensorConfigError::InvalidParameter)?;
        let gain_channel = GainChannel::try_from(cfg.gain_channel)
            .map_err(|_| SensorConfigError::InvalidParameter)?;

        let mut new_cfg = *self.driver.config();
        new_cfg.xy_range = range;
        new_cfg.z_range = range;
        new_cfg.averaging = averaging;
        new_cfg.power_noise = power_noise;
        new_cfg.crc_enabled = cfg.crc_enabled;
        new_cfg.glitch_filter = cfg.glitch_filter;
        new_cfg.mag_tempco = tempco;
        new_cfg.read_mode = read_mode;
        new_cfg.gain_channel = gain_channel;
        new_cfg.mag_gain_config = cfg.gain;
        new_cfg.mag_offset_1 = cfg.offset_1;
        new_cfg.mag_offset_2 = cfg.offset_2;

        // The configuration registers are shared by the sync and async
        // implementations; use the blocking-free async write path.
        self.driver
            .reconfigure_async(new_cfg)
            .await
            .map_err(|_| SensorConfigError::BusError)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{AngleEnable, I2cReadMode};
    use barefoc_core::motor::base::NullClock;

    fn block_on<F: core::future::Future>(fut: F) -> F::Output {
        use core::task::{Context, Poll};
        use std::boxed::Box;
        use std::sync::Arc;
        use std::task::{Wake, Waker};

        struct Noop;
        impl Wake for Noop {
            fn wake(self: Arc<Self>) {}
        }
        let waker = Waker::from(Arc::new(Noop));
        let mut cx = Context::from_waker(&waker);
        let mut fut = Box::pin(fut);
        loop {
            if let Poll::Ready(out) = fut.as_mut().poll(&mut cx) {
                return out;
            }
        }
    }

    #[derive(Debug)]
    struct MockError;
    impl embedded_hal::i2c::Error for MockError {
        fn kind(&self) -> embedded_hal::i2c::ErrorKind {
            embedded_hal::i2c::ErrorKind::Other
        }
    }

    /// Minimal async I2C mock: answers every read with `response`.
    struct MockI2c {
        response: [u8; 2],
    }

    impl embedded_hal::i2c::ErrorType for MockI2c {
        type Error = MockError;
    }

    impl embedded_hal_async::i2c::I2c for MockI2c {
        async fn transaction(
            &mut self,
            _address: u8,
            operations: &mut [embedded_hal::i2c::Operation<'_>],
        ) -> Result<(), Self::Error> {
            for op in operations {
                match op {
                    embedded_hal::i2c::Operation::Read(buf) => {
                        for (dst, src) in buf.iter_mut().zip(self.response.iter()) {
                            *dst = *src;
                        }
                    }
                    embedded_hal::i2c::Operation::Write(_) => {}
                }
            }
            Ok(())
        }
    }

    #[test]
    fn async_tmag_adapter_caches_angle_and_advances_base() {
        // 180 degrees => raw 9.4 fixed point 0x0B40.
        let i2c = MockI2c {
            response: [0x0B, 0x40],
        };
        let mut dev = Tmag5273::new_uninit(i2c, 0x35);
        dev.config.angle_enabled = AngleEnable::XY;
        dev.read_mode = I2cReadMode::Standard;
        let mut sensor = Tmag5273SensorAsync::new(dev);
        let clock = NullClock;

        let angle = block_on(sensor.poll(&clock));
        assert!((angle - core::f32::consts::PI).abs() < 1e-3);
        assert_eq!(sensor.consecutive_errors(), 0);
        assert_eq!(Sensor::<NullClock>::status(&sensor), SensorStatus::Ok);
        assert_eq!(Sensor::<NullClock>::get_sensor_angle(&sensor), angle);
    }

    #[test]
    fn async_tmag_reset_error_state_clears_errors_and_status() {
        let i2c = MockI2c {
            response: [0x16, 0x80], // out-of-range (>= 360 deg)
        };
        let mut dev = Tmag5273::new_uninit(i2c, 0x35);
        dev.config.angle_enabled = AngleEnable::XY;
        dev.read_mode = I2cReadMode::Standard;
        let mut sensor = Tmag5273SensorAsync::new(dev);
        let clock = NullClock;

        for _ in 0..SENSOR_ERR_DEBOUNCE {
            let _ = block_on(sensor.poll(&clock));
        }
        assert!(sensor.consecutive_errors() >= SENSOR_ERR_DEBOUNCE);
        assert_eq!(
            Sensor::<NullClock>::status(&sensor),
            SensorStatus::MagFieldFault
        );

        sensor.reset_error_state();
        assert_eq!(sensor.consecutive_errors(), 0);
        assert_eq!(Sensor::<NullClock>::status(&sensor), SensorStatus::Ok);
    }
}
