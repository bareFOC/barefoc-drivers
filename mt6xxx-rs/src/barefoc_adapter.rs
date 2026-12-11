//! # barefoc_adapter — BareFOC Sensor trait implementation for MT6701
//!
//! Upstream reference:
//! - [`MagneticSensorMT6701SSI.h`](ref/Miniata/simplefoc-drivers/src/encoders/mt6701/MagneticSensorMT6701SSI.h)
//! - [`MagneticSensorMT6701SSI.cpp`](ref/Miniata/simplefoc-drivers/src/encoders/mt6701/MagneticSensorMT6701SSI.cpp)

use barefoc_core::common::time::Clock;
use barefoc_core::traits::sensor::{
    Sensor, SensorAsync, SensorBase, SensorConfig, SensorConfigError, SensorError,
    SensorRuntimeConfig, SensorStatus,
};
use embedded_hal::spi::SpiDevice;

use crate::mt6701::blocking::Mt6701;

impl<SPI: SpiDevice, C: Clock> Sensor<C> for Mt6701<SPI> {
    fn base(&self) -> &SensorBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        &mut self.base
    }

    fn get_sensor_angle(&self) -> f32 {
        self.read_angle_radians()
    }

    fn status(&self) -> SensorStatus {
        if self.has_fault() {
            return SensorStatus::CrcError;
        }
        let st = self.last_status();
        if st.los || st.mgh || st.mgl {
            return SensorStatus::MagFieldFault;
        }
        SensorStatus::Ok
    }
}

/// Async DMA-backed MT6701 sensor adapter implementing BareFOC [`Sensor`].
///
/// The synchronous [`Sensor`] trait cannot `await`, so the actual SPI/DMA
/// transaction is driven explicitly with [`Mt6701SensorAsync::poll`] from an
/// async runner (optionally under `embassy_time::with_timeout`). The trait
/// methods then only read the cached angle/status, keeping the control loop
/// free of blocking I/O.
#[cfg(feature = "async")]
pub struct Mt6701SensorAsync<SPI> {
    driver: crate::mt6701::asynch::Mt6701Async<SPI>,
    base: SensorBase,
    last_angle: f32,
    last_status: SensorStatus,
}

#[cfg(feature = "async")]
impl<SPI: embedded_hal_async::spi::SpiDevice> Mt6701SensorAsync<SPI> {
    /// Wrap an already-configured [`Mt6701Async`](crate::mt6701::asynch::Mt6701Async) driver.
    pub fn new(driver: crate::mt6701::asynch::Mt6701Async<SPI>) -> Self {
        Self {
            driver,
            base: SensorBase::new(),
            last_angle: 0.0,
            last_status: SensorStatus::Ok,
        }
    }

    /// Borrow the underlying async driver.
    pub fn driver(&self) -> &crate::mt6701::asynch::Mt6701Async<SPI> {
        &self.driver
    }

    /// Mutably borrow the underlying async driver.
    pub fn driver_mut(&mut self) -> &mut crate::mt6701::asynch::Mt6701Async<SPI> {
        &mut self.driver
    }

    /// Perform one async SPI/DMA read, cache the angle and status, and advance
    /// the velocity/unwrap estimator in [`SensorBase`]. Returns the cached angle.
    pub async fn poll<C: Clock>(&mut self, clock: &C) -> f32 {
        let _ = SensorAsync::update_async(self, clock).await;
        self.last_angle
    }
}

#[cfg(feature = "async")]
impl<SPI: embedded_hal_async::spi::SpiDevice, C: Clock> SensorAsync<C>
    for Mt6701SensorAsync<SPI>
{
    async fn update_async(&mut self, clock: &C) -> Result<(), SensorError> {
        let angle = self.driver.read_angle_radians().await;
        self.last_angle = angle;
        let st = self.driver.last_status();
        self.last_status = if self.driver.has_fault() {
            SensorStatus::CrcError
        } else if st.los || st.mgh || st.mgl {
            SensorStatus::MagFieldFault
        } else {
            SensorStatus::Ok
        };
        Sensor::<C>::update(self, clock);
        if self.driver.has_fault() {
            Err(SensorError::Invalid)
        } else {
            Ok(())
        }
    }

    fn cached_angle(&self) -> f32 {
        self.last_angle
    }
}

#[cfg(feature = "async")]
impl<SPI: embedded_hal_async::spi::SpiDevice, C: Clock> Sensor<C> for Mt6701SensorAsync<SPI> {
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

impl<SPI: SpiDevice> SensorRuntimeConfig for Mt6701<SPI> {
    fn sensor_config(&self) -> SensorConfig {
        SensorConfig {
            range: 1,
            averaging: 0,
            power_mode: 0,
            crc_enabled: true,
            glitch_filter: false,
            ..SensorConfig::default()
        }
    }

    fn apply_sensor_config(&mut self, cfg: SensorConfig) -> Result<(), SensorConfigError> {
        // MT6701 SSI frames have fixed hardware CRC-6 and fixed range/averaging.
        if cfg.range > 1
            || cfg.averaging > 0
            || cfg.power_mode > 1
            || !cfg.crc_enabled
            || cfg.glitch_filter
            || cfg.tempco != 0
            || cfg.read_mode != 0
            || cfg.gain_channel != 0
            || cfg.gain != 0
            || cfg.offset_1 != 0
            || cfg.offset_2 != 0
        {
            return Err(SensorConfigError::Unsupported);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::spi::{ErrorType, Operation};

    struct DummySpi;
    #[derive(Debug)]
    struct DummyErr;
    impl embedded_hal::spi::Error for DummyErr {
        fn kind(&self) -> embedded_hal::spi::ErrorKind {
            embedded_hal::spi::ErrorKind::Other
        }
    }
    impl ErrorType for DummySpi {
        type Error = DummyErr;
    }
    impl SpiDevice for DummySpi {
        fn transaction(&mut self, _operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    #[test]
    fn mt6701_runtime_config_reports_and_validates() {
        let mut sensor = Mt6701::new(DummySpi);
        let cfg = sensor.sensor_config();
        assert!(cfg.crc_enabled);
        assert_eq!(cfg.range, 1);
        assert_eq!(cfg.averaging, 0);

        assert!(sensor.apply_sensor_config(cfg).is_ok());
        assert_eq!(
            sensor.apply_sensor_config(SensorConfig {
                crc_enabled: false,
                ..cfg
            }),
            Err(SensorConfigError::Unsupported)
        );
        assert_eq!(
            sensor.apply_sensor_config(SensorConfig {
                tempco: 1,
                ..cfg
            }),
            Err(SensorConfigError::Unsupported)
        );
        assert_eq!(
            sensor.apply_sensor_config(SensorConfig {
                gain: 128,
                ..cfg
            }),
            Err(SensorConfigError::Unsupported)
        );
    }

    #[cfg(feature = "async")]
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

    #[cfg(feature = "async")]
    #[test]
    fn async_mt6701_adapter_caches_angle_and_advances_base() {
        use crate::mt6701::asynch::Mt6701Async;
        use crate::MT6701_CPR;
        use barefoc_core::motor::base::NullClock;
        use embedded_hal_mock::eh1::spi::{Mock as SpiMock, Transaction as SpiTransaction};
        use std::vec;
        use std::vec::Vec;

        // Build a valid Mode1 frame for angle 4096.
        let data18 = 4096u32 << 4;
        let crc = crate::compute_crc6(data18, 0) as u32;
        let raw = (data18 << 6) | crc;
        let bytes: Vec<u8> = vec![
            ((raw >> 16) & 0xFF) as u8,
            ((raw >> 8) & 0xFF) as u8,
            (raw & 0xFF) as u8,
        ];
        let expectations = [
            SpiTransaction::transaction_start(),
            SpiTransaction::read_vec(bytes),
            SpiTransaction::transaction_end(),
        ];
        let mut spi = SpiMock::new(&expectations);
        let driver = Mt6701Async::new(spi.clone());
        let mut sensor = Mt6701SensorAsync::new(driver);
        let clock = NullClock;

        let angle = block_on(sensor.poll(&clock));
        let expected = (4096.0 / MT6701_CPR) * crate::_2PI;
        assert!((angle - expected).abs() < 1e-4);
        assert_eq!(Sensor::<NullClock>::get_sensor_angle(&sensor), angle);
        assert_eq!(Sensor::<NullClock>::status(&sensor), SensorStatus::Ok);

        drop(sensor);
        spi.done();
    }
}
