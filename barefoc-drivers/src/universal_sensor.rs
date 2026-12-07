//! # universal_sensor — runner-agnostic sensor dispatch
//!
//! Extracted from `bareFOC/src/runners/sensor.rs` so boards and library
//! consumers share one sensor factory and [`UniversalSensor`] wrapper.
//!
//! Decouples motor/actuator runners (`dc`, `bldc_foc_3pwm`, `bldc_foc_6pwm`,
//! `stepper`) from concrete sensor drivers (`Tmag5273Sensor`, `Mt6701`,
//! `DummySensor`) via [`Sensor`] and [`SensorRuntimeConfig`].
//!
//! Upstream reference:
//! [`Sensor.h`](source/Arduino-FOC/src/common/base_classes/Sensor.h) and the
//! Arduino-FOC-drivers sensor adapters.

#![allow(dead_code)]

use barefoc_core::common::time::Clock;
use barefoc_core::control_table::{ControlTable, SensorType};
use barefoc_core::motor::dc::DummySensor;
use barefoc_core::traits::sensor::{
    Sensor, SensorBase, SensorConfig, SensorConfigError, SensorRuntimeConfig, SensorStatus,
};
// Transport-presence cfgs are emitted by this crate's build.rs from the
// board's SENSOR_SLOTS supported_mask union (see build.rs). Variants and
// builders for transports the PCB cannot support are compiled out; the
// corresponding SensorTypes fall back to the dummy sensor.
#[cfg(has_i2c_sensors)]
use crate::encoders::As5600;
#[cfg(has_spi_sensors)]
use crate::encoders::{As5047p, As5048a};
#[cfg(has_ssi_sensors)]
use crate::encoders::GenericSsi;
#[cfg(has_ssi_sensors)]
use mt6xxx_rs::{Config as Mt6701Config, Mt6701, SpiMode};
#[cfg(has_i2c_sensors)]
use tmag_rs::barefoc::Tmag5273Sensor;
#[cfg(has_i2c_sensors)]
use tmag_rs::{
    AngleEnable, ConversionAverage, DeviceVariant, GainChannel, I2cReadMode, MagneticChannel,
    MagneticTempCoefficient, OperatingMode, PowerNoiseMode, Range, Tmag5273,
};

/// Zero-sized placeholder error for unused bus types in [`UniversalSensor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoBusError;

impl embedded_hal::i2c::Error for NoBusError {
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        embedded_hal::i2c::ErrorKind::Other
    }
}

impl embedded_hal::spi::Error for NoBusError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

/// Zero-sized placeholder I2C bus for SPI-only runners.
pub struct NoI2c;

impl embedded_hal::i2c::ErrorType for NoI2c {
    type Error = NoBusError;
}

impl embedded_hal::i2c::I2c for NoI2c {
    fn transaction(
        &mut self,
        _address: u8,
        _operations: &mut [embedded_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        Err(NoBusError)
    }
}

/// Zero-sized placeholder SPI device for I2C-only runners.
pub struct NoSpi;

impl embedded_hal::spi::ErrorType for NoSpi {
    type Error = NoBusError;
}

impl embedded_hal::spi::SpiDevice for NoSpi {
    fn transaction(
        &mut self,
        _operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        Err(NoBusError)
    }
}

/// Runner-agnostic sensor wrapper implementing [`Sensor`] and [`SensorRuntimeConfig`].
///
/// Variants for transports absent from the board config (per the
/// build.rs-emitted `has_i2c_sensors` / `has_spi_sensors` /
/// `has_ssi_sensors` cfgs) are compiled out entirely.
pub enum UniversalSensor<I2C, SPI, C: Clock> {
    /// TI TMAG5273 3D Hall-effect sensor (I2C).
    #[cfg(has_i2c_sensors)]
    Tmag(Tmag5273Sensor<I2C>),
    /// MagnTek MT6701 14-bit magnetic encoder (SPI/SSI).
    #[cfg(has_ssi_sensors)]
    Mt6701(Mt6701<SPI>),
    /// ams AS5048A 14-bit magnetic encoder (SPI).
    #[cfg(has_spi_sensors)]
    As5048a(As5048a<SPI>),
    /// ams AS5047P 14-bit magnetic encoder (SPI).
    #[cfg(has_spi_sensors)]
    As5047p(As5047p<SPI>),
    /// ams AS5600 12-bit magnetic encoder (I2C).
    #[cfg(has_i2c_sensors)]
    As5600(As5600<I2C>),
    /// Generic binary/Gray-code SSI encoder (SPI/SSI).
    #[cfg(has_ssi_sensors)]
    GenericSsi(GenericSsi<SPI>),
    /// Fallback dummy sensor when no physical sensor is detected.
    Fallback(DummySensor<C>),
    /// Phantom-carrying fallback present only when the I2C transport is
    /// pruned, keeping the `I2C` type parameter used. Never constructed
    /// by the factory (`fallback()` yields `Fallback`).
    #[cfg(not(has_i2c_sensors))]
    NoI2cFallback(core::marker::PhantomData<I2C>, DummySensor<C>),
    /// Phantom-carrying fallback present only when both SPI transports
    /// are pruned, keeping the `SPI` type parameter used. Never
    /// constructed by the factory.
    #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
    NoSpiFallback(core::marker::PhantomData<SPI>, DummySensor<C>),
}

impl<I2C, SPI, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Construct a fallback dummy sensor.
    pub const fn fallback() -> Self {
        Self::Fallback(DummySensor::new())
    }

    /// Return the consecutive read error count (0 for sensors without debounce counters).
    pub fn consecutive_errors(&self) -> u8 {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => s.consecutive_errors(),
            Self::Fallback(_) => 0,
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => 0,
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(..) => 0,
            #[cfg(any(has_i2c_sensors, has_ssi_sensors, has_spi_sensors))]
            _ => 0,
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Build and initialize a [`Tmag5273Sensor`] from a portable [`SensorConfig`].
    #[cfg(has_i2c_sensors)]
    pub fn build_tmag5273(
        i2c: I2C,
        addr: u8,
        variant: DeviceVariant,
        cfg: SensorConfig,
    ) -> Result<Self, tmag_rs::Error<I2C::Error>> {
        let range = if cfg.range == 0 {
            Range::Low
        } else {
            Range::High
        };
        let avg = ConversionAverage::try_from(cfg.averaging).unwrap_or(ConversionAverage::Avg1x);
        let power_noise = if cfg.power_mode == 1 {
            PowerNoiseMode::LowPower
        } else {
            PowerNoiseMode::LowNoise
        };
        let tempco =
            MagneticTempCoefficient::try_from(cfg.tempco).unwrap_or(MagneticTempCoefficient::None);
        let read_mode = I2cReadMode::try_from(cfg.read_mode).unwrap_or(I2cReadMode::Standard);
        let gain_channel = GainChannel::try_from(cfg.gain_channel).unwrap_or(GainChannel::None);

        let dev = Tmag5273::builder(i2c, addr)
            .variant(variant)
            .operating_mode(OperatingMode::ContinuousMeasure)
            .channels(MagneticChannel::XYZ)
            .angle_enabled(AngleEnable::XY)
            .xy_range(range)
            .z_range(range)
            .averaging(avg)
            .power_noise(power_noise)
            .glitch_filter(cfg.glitch_filter)
            .crc_enabled(cfg.crc_enabled)
            .mag_tempco(tempco)
            .read_mode(read_mode)
            .gain_channel(gain_channel)
            .mag_gain_config(cfg.gain)
            .mag_offset_1(cfg.offset_1)
            .mag_offset_2(cfg.offset_2)
            .build()?;
        Ok(Self::Tmag(Tmag5273Sensor::new(dev)))
    }

    /// Build an [`As5600`] I2C magnetic encoder wrapped in [`UniversalSensor`].
    #[cfg(has_i2c_sensors)]
    pub fn build_as5600(i2c: I2C, addr: u8) -> Self {
        let dev = if addr == 0 {
            As5600::new(i2c)
        } else {
            As5600::new_with_address(i2c, addr)
        };
        Self::As5600(dev)
    }

    /// Attempt fault recovery for sensors that support it (TMAG5273:
    /// rewrite cached configuration after a bus/brownout fault — a POR
    /// resets the device registers while the driver cache desyncs, leaving
    /// reads succeeding with zero conversions until reconfigured).
    /// Returns `true` on successful recovery; `false` for other sensors.
    pub fn recover(&self) -> bool {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let Ok(mut driver) = s.driver.try_borrow_mut() else {
                    return false;
                };
                let cfg = *driver.config();
                driver.reconfigure(cfg).is_ok()
            }
            _ => false,
        }
    }

    /// Read live 3D magnetic flux `(x, y, z, ||B||)` in mT if this slot holds a TMAG5273.
    pub fn read_magnetic_xyz(&self) -> Option<[f32; 4]> {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => s
                .read_magnetic_cached()
                .map(|mag| [mag.x, mag.y, mag.z, mag.magnitude()]),
            _ => None,
        }
    }
}

impl<I2C, SPI: embedded_hal::spi::SpiDevice, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Build an [`Mt6701`] SPI/SSI encoder wrapped in [`UniversalSensor`].
    #[cfg(has_ssi_sensors)]
    pub fn build_mt6701(spi: SPI, spi_mode: SpiMode, max_retries: u8) -> Self {
        Self::Mt6701(Mt6701::with_config(
            spi,
            Mt6701Config {
                spi_mode,
                crc_init: 0,
                max_retries,
            },
        ))
    }

    /// Build an [`As5048a`] SPI encoder wrapped in [`UniversalSensor`].
    #[cfg(has_spi_sensors)]
    pub fn build_as5048a(spi: SPI) -> Self {
        Self::As5048a(As5048a::new(spi))
    }

    /// Build an [`As5047p`] SPI encoder wrapped in [`UniversalSensor`].
    #[cfg(has_spi_sensors)]
    pub fn build_as5047p(spi: SPI) -> Self {
        Self::As5047p(As5047p::new(spi))
    }

    /// Build a [`GenericSsi`] encoder wrapped in [`UniversalSensor`].
    #[cfg(has_ssi_sensors)]
    pub fn build_generic_ssi(spi: SPI, resolution_bits: u8) -> Self {
        match GenericSsi::new(spi, resolution_bits) {
            Ok(dev) => Self::GenericSsi(dev),
            Err(_) => Self::fallback(),
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI: embedded_hal::spi::SpiDevice, C: Clock>
    UniversalSensor<I2C, SPI, C>
{
    /// Instantiate a sensor for `slot` (`0..4`) at runtime from [`ControlTable`]
    /// on the board's compile-time bus peripherals (`i2c` / `spi`), board-agnostically.
    #[allow(unused_variables)] // `cfg`/`bus_addr` unused when their transport is pruned
    pub fn build_from_control_table(
        slot: usize,
        table: &ControlTable,
        i2c: Option<I2C>,
        spi: Option<SPI>,
    ) -> Self {
        let sensor_type = table.sensor_type(slot);
        let bus_addr = table.sensor_bus_addr(slot);
        let cfg = table.sensor_config();
        match sensor_type {
            SensorType::None
            | SensorType::Virtual
            | SensorType::Qei
            | SensorType::Hall
            | SensorType::SensorlessBemf
            | SensorType::SensorlessOrtega
            | SensorType::SensorlessHfi => Self::fallback(),
            #[cfg(has_i2c_sensors)]
            SensorType::Tmag5273 => match i2c {
                Some(bus) => {
                    let addr = if bus_addr == 0 { 0x35 } else { bus_addr };
                    Self::build_tmag5273(bus, addr, DeviceVariant::B2, cfg)
                        .unwrap_or_else(|_| Self::fallback())
                }
                None => Self::fallback(),
            },
            #[cfg(not(has_i2c_sensors))]
            SensorType::Tmag5273 => Self::fallback(),
            #[cfg(has_i2c_sensors)]
            SensorType::As5600 | SensorType::As5048b => match i2c {
                Some(bus) => Self::build_as5600(bus, bus_addr),
                None => Self::fallback(),
            },
            #[cfg(not(has_i2c_sensors))]
            SensorType::As5600 | SensorType::As5048b => Self::fallback(),
            #[cfg(has_ssi_sensors)]
            SensorType::Mt6701 => match spi {
                Some(dev) => Self::build_mt6701(dev, SpiMode::Mode1, 3),
                None => Self::fallback(),
            },
            #[cfg(not(has_ssi_sensors))]
            SensorType::Mt6701 => Self::fallback(),
            #[cfg(has_spi_sensors)]
            SensorType::As5048a => match spi {
                Some(dev) => Self::build_as5048a(dev),
                None => Self::fallback(),
            },
            #[cfg(not(has_spi_sensors))]
            SensorType::As5048a => Self::fallback(),
            #[cfg(has_spi_sensors)]
            SensorType::As5047p | SensorType::Ma730 => match spi {
                Some(dev) => Self::build_as5047p(dev),
                None => Self::fallback(),
            },
            #[cfg(not(has_spi_sensors))]
            SensorType::As5047p | SensorType::Ma730 => Self::fallback(),
            #[cfg(has_ssi_sensors)]
            SensorType::GenericSsi => match spi {
                Some(dev) => Self::build_generic_ssi(dev, 14),
                None => Self::fallback(),
            },
            #[cfg(not(has_ssi_sensors))]
            SensorType::GenericSsi => Self::fallback(),
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI: embedded_hal::spi::SpiDevice, C: Clock> Sensor<C>
    for UniversalSensor<I2C, SPI, C>
{
    fn base(&self) -> &SensorBase {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::base(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::base(s),
            #[cfg(has_spi_sensors)]
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::base(s),
            #[cfg(has_spi_sensors)]
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::base(s),
            #[cfg(has_i2c_sensors)]
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::base(s),
            #[cfg(has_ssi_sensors)]
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::base(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(_, s) => <DummySensor<C> as Sensor<C>>::base(s),
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(_, s) => <DummySensor<C> as Sensor<C>>::base(s),
        }
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::base_mut(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::base_mut(s),
            #[cfg(has_spi_sensors)]
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::base_mut(s),
            #[cfg(has_spi_sensors)]
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::base_mut(s),
            #[cfg(has_i2c_sensors)]
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::base_mut(s),
            #[cfg(has_ssi_sensors)]
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::base_mut(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base_mut(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(_, s) => <DummySensor<C> as Sensor<C>>::base_mut(s),
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(_, s) => <DummySensor<C> as Sensor<C>>::base_mut(s),
        }
    }

    fn get_sensor_angle(&self) -> f32 {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(has_spi_sensors)]
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(has_spi_sensors)]
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(has_i2c_sensors)]
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(has_ssi_sensors)]
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::get_sensor_angle(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(_, s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(_, s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
        }
    }

    fn status(&self) -> SensorStatus {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::status(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::status(s),
            #[cfg(has_spi_sensors)]
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::status(s),
            #[cfg(has_spi_sensors)]
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::status(s),
            #[cfg(has_i2c_sensors)]
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::status(s),
            #[cfg(has_ssi_sensors)]
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::status(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::status(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(_, s) => <DummySensor<C> as Sensor<C>>::status(s),
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(_, s) => <DummySensor<C> as Sensor<C>>::status(s),
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI: embedded_hal::spi::SpiDevice, C: Clock> SensorRuntimeConfig
    for UniversalSensor<I2C, SPI, C>
{
    fn sensor_config(&self) -> SensorConfig {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => s.sensor_config(),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => s.sensor_config(),
            #[cfg(has_spi_sensors)]
            Self::As5048a(s) => s.sensor_config(),
            #[cfg(has_spi_sensors)]
            Self::As5047p(s) => s.sensor_config(),
            #[cfg(has_i2c_sensors)]
            Self::As5600(s) => s.sensor_config(),
            #[cfg(has_ssi_sensors)]
            Self::GenericSsi(s) => s.sensor_config(),
            Self::Fallback(_) => SensorConfig::default(),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => SensorConfig::default(),
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(..) => SensorConfig::default(),
        }
    }

    fn apply_sensor_config(&mut self, cfg: SensorConfig) -> Result<(), SensorConfigError> {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => s.apply_sensor_config(cfg),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => s.apply_sensor_config(cfg),
            #[cfg(has_spi_sensors)]
            Self::As5048a(s) => s.apply_sensor_config(cfg),
            #[cfg(has_spi_sensors)]
            Self::As5047p(s) => s.apply_sensor_config(cfg),
            #[cfg(has_i2c_sensors)]
            Self::As5600(s) => s.apply_sensor_config(cfg),
            #[cfg(has_ssi_sensors)]
            Self::GenericSsi(s) => s.apply_sensor_config(cfg),
            Self::Fallback(_) => Err(SensorConfigError::Unsupported),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => Err(SensorConfigError::Unsupported),
            #[cfg(not(any(has_spi_sensors, has_ssi_sensors)))]
            Self::NoSpiFallback(..) => Err(SensorConfigError::Unsupported),
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_core::common::time::Clock;
    use embedded_hal_mock::eh1::i2c::Mock as I2cMock;
    use embedded_hal_mock::eh1::spi::Mock as SpiMock;

    struct TestClock;

    impl Clock for TestClock {
        fn now_us(&self) -> u32 {
            0
        }
    }

    #[test]
    #[cfg(has_i2c_sensors)]
    fn tmag_recover_rewrites_cached_config() {
        extern crate alloc;
        use alloc::vec;
        use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTransaction};
        use tmag_rs::registers::*;

        let addr = 0x35;
        // Default Config::default() reconfigure() sequence (crc off).
        let expectations = [
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0x00]),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_2, 0x1A]),
            I2cTransaction::write(addr, vec![SENSOR_CONFIG_1, 0x70]),
            I2cTransaction::write(addr, vec![SENSOR_CONFIG_2, 0x03]),
            I2cTransaction::write(addr, vec![T_CONFIG, 0x00]),
            I2cTransaction::write(addr, vec![MAG_GAIN_CONFIG, 0x00]),
            I2cTransaction::write(addr, vec![MAG_OFFSET_CONFIG_1, 0x00]),
            I2cTransaction::write(addr, vec![MAG_OFFSET_CONFIG_2, 0x00]),
        ];
        let i2c = I2cMock::new(&expectations);
        let dev = Tmag5273::new_uninit(i2c, addr);
        let sensor = UniversalSensor::<I2cMock, SpiMock<u8>, TestClock>::Tmag(
            Tmag5273Sensor::new(dev),
        );

        assert!(sensor.recover());

        if let UniversalSensor::Tmag(s) = sensor {
            s.driver.into_inner().into_inner().done();
        }
    }

    #[test]
    fn fallback_recover_is_false() {
        let sensor = UniversalSensor::<NoI2c, NoSpi, TestClock>::fallback();
        assert!(!sensor.recover());
    }

    #[test]
    fn fallback_is_selected_when_no_bus() {
        let mut sensor = UniversalSensor::<NoI2c, NoSpi, TestClock>::fallback();
        assert_eq!(sensor.consecutive_errors(), 0);
        assert!(sensor.read_magnetic_xyz().is_none());
    }

    #[test]
    fn no_bus_stubs_error_like_unavailable_buses() {
        use embedded_hal::i2c::I2c as _;
        use embedded_hal::spi::SpiDevice as _;

        let mut i2c = NoI2c;
        let mut ops: [embedded_hal::i2c::Operation<'_>; 0] = [];
        assert_eq!(i2c.transaction(0x40, &mut ops), Err(NoBusError));

        let mut spi = NoSpi;
        let mut spi_ops: [embedded_hal::spi::Operation<'_, u8>; 0] = [];
        assert_eq!(spi.transaction(&mut spi_ops), Err(NoBusError));
    }

    #[test]
    fn control_table_none_selects_fallback() {
        let table = ControlTable::empty();
        let sensor = UniversalSensor::<I2cMock, SpiMock<u8>, TestClock>::build_from_control_table(
            0, &table, None, None,
        );
        assert!(matches!(sensor, UniversalSensor::Fallback(_)));
    }
}
