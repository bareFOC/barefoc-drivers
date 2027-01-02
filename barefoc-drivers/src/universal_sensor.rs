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

/// Convert a canonical control-table angle-plane code (`0=XY`, `1=YZ`, `2=XZ`)
/// into the corresponding [`tmag_rs::AngleEnable`] enum value.
#[cfg(has_i2c_sensors)]
#[inline]
pub const fn angle_enable_from_plane(plane: u8) -> AngleEnable {
    match plane {
        1 => AngleEnable::YZ,
        2 => AngleEnable::XZ,
        _ => AngleEnable::XY,
    }
}

/// Decode a packed per-slot magnetic range byte (`bit 0` = `Z_RANGE`, `bit 1` = `X_Y_RANGE`;
/// `0` = `Range::Low` high-sensitivity, `1` = `Range::High` wide-range) into `(xy, z)`.
#[cfg(has_i2c_sensors)]
#[inline]
pub const fn ranges_from_packed(packed: u8) -> (Range, Range) {
    let xy = if (packed & 0x02) != 0 {
        Range::High
    } else {
        Range::Low
    };
    let z = if (packed & 0x01) != 0 {
        Range::High
    } else {
        Range::Low
    };
    (xy, z)
}

/// Detect the dominant rotation plane from a slice of 3-axis magnetic flux
/// samples `[Bx, By, Bz]` (mT) by selecting the two axes with the largest
/// `(max - min)` span.
///
/// Returns canonical control-table plane encoding: `0 = XY`, `1 = YZ`, `2 = XZ`.
/// Falls back to `0` (`XY`) when fewer than 2 samples are provided or spans are non-finite.
pub fn detect_dominant_plane(samples: &[[f32; 3]]) -> u8 {
    if samples.len() < 2 {
        return 0;
    }
    let mut min_v = samples[0];
    let mut max_v = samples[0];
    for s in &samples[1..] {
        for axis in 0..3 {
            let v = s[axis];
            if !v.is_finite() {
                continue;
            }
            if !min_v[axis].is_finite() || v < min_v[axis] {
                min_v[axis] = v;
            }
            if !max_v[axis].is_finite() || v > max_v[axis] {
                max_v[axis] = v;
            }
        }
    }
    let sx = if max_v[0].is_finite() && min_v[0].is_finite() {
        max_v[0] - min_v[0]
    } else {
        0.0
    };
    let sy = if max_v[1].is_finite() && min_v[1].is_finite() {
        max_v[1] - min_v[1]
    } else {
        0.0
    };
    let sz = if max_v[2].is_finite() && min_v[2].is_finite() {
        max_v[2] - min_v[2]
    } else {
        0.0
    };
    // Smallest span indicates the axis perpendicular to the rotation plane.
    if sx <= sy && sx <= sz {
        1 // YZ
    } else if sy <= sx && sy <= sz {
        2 // XZ
    } else {
        0 // XY
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Build and initialize a [`Tmag5273Sensor`] from a portable [`SensorConfig`],
    /// canonical angle plane (`0=XY`, `1=YZ`, `2=XZ`), and packed per-slot magnetic
    /// range (`bit 0` = `Z_RANGE`, `bit 1` = `X_Y_RANGE`; `0`=Low, `1`=High).
    #[cfg(has_i2c_sensors)]
    pub fn build_tmag5273(
        i2c: I2C,
        addr: u8,
        variant: DeviceVariant,
        cfg: SensorConfig,
        angle_plane: u8,
        mag_range: u8,
    ) -> Result<Self, tmag_rs::Error<I2C::Error>> {
        let (xy_range, z_range) = ranges_from_packed(mag_range);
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
            .angle_enabled(angle_enable_from_plane(angle_plane))
            .xy_range(xy_range)
            .z_range(z_range)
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
                let ok = driver.reconfigure(cfg).is_ok();
                if ok {
                    s.reset_error_state();
                }
                ok
            }
            _ => false,
        }
    }

    /// Update the active TMAG5273 CORDIC angle plane (`0=XY`, `1=YZ`, `2=XZ`) at runtime.
    /// Returns `true` if the device register was updated.
    pub fn set_angle_plane(&mut self, plane: u8) -> bool {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let Ok(mut driver) = s.driver.try_borrow_mut() else {
                    return false;
                };
                driver.set_angle_enabled(angle_enable_from_plane(plane)).is_ok()
            }
            _ => false,
        }
    }

    /// Update the active TMAG5273 magnetic range (`bit 0` = `Z_RANGE`, `bit 1` = `X_Y_RANGE`)
    /// at runtime. Returns `true` if the device register was updated.
    pub fn set_mag_range(&mut self, packed: u8) -> bool {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let Ok(mut driver) = s.driver.try_borrow_mut() else {
                    return false;
                };
                let (xy, z) = ranges_from_packed(packed);
                driver.set_ranges(xy, z).is_ok()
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
                Some(mut bus) => {
                    let addr = if bus_addr == 0 {
                        if slot == 0 {
                            0x35
                        } else {
                            // Never alias unconfigured secondary slots onto 0x35.
                            return Self::fallback();
                        }
                    } else {
                        bus_addr
                    };
                    let mut dev_id = [0u8; 1];
                    let is_v1 = bus
                        .write_read(addr, &[tmag_rs::registers::DEVICE_ID], &mut dev_id)
                        .is_ok()
                        && (dev_id[0] & tmag_rs::registers::VER_MASK) == tmag_rs::registers::VER_V1;
                    let variant = match (addr, is_v1) {
                        (0x35, true) => DeviceVariant::A1,
                        (0x35, false) => DeviceVariant::A2,
                        (0x78, true) => DeviceVariant::C1,
                        (0x78, false) => DeviceVariant::C2,
                        (0x44, true) => DeviceVariant::D1,
                        (0x44, false) => DeviceVariant::D2,
                        (_, true) => DeviceVariant::B1,
                        (_, false) => DeviceVariant::B2,
                    };
                    Self::build_tmag5273(
                        bus,
                        addr,
                        variant,
                        cfg,
                        table.sensor_angle_plane(slot),
                        table.sensor_mag_range(slot),
                    )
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

// ---------------------------------------------------------------------------
// Async universal sensor (feature = "async")
// ---------------------------------------------------------------------------

/// Zero-sized SPI placeholder for [`UniversalSensorAsync`] on I2C-only boards.
#[cfg(feature = "async")]
pub struct NoSpiAsync;

#[cfg(feature = "async")]
impl embedded_hal::spi::ErrorType for NoSpiAsync {
    type Error = NoBusError;
}

#[cfg(feature = "async")]
impl embedded_hal_async::spi::SpiDevice<u8> for NoSpiAsync {
    async fn transaction(
        &mut self,
        _operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        Err(NoBusError)
    }
}

/// Async-capable counterpart of [`UniversalSensor`] for DMA sensor buses.
///
/// Only the drivers with an async path are represented; other `SensorType`s
/// fall back to the dummy sensor.
#[cfg(feature = "async")]
pub enum UniversalSensorAsync<I2C, SPI, C: Clock> {
    /// TI TMAG5273 3D Hall-effect sensor (async I2C).
    #[cfg(has_i2c_sensors)]
    Tmag(tmag_rs::barefoc::Tmag5273SensorAsync<I2C>),
    /// MagnTek MT6701 14-bit magnetic encoder (async SPI/SSI).
    #[cfg(has_ssi_sensors)]
    Mt6701(mt6xxx_rs::Mt6701SensorAsync<SPI>),
    /// Fallback dummy sensor when no async-capable sensor is detected.
    Fallback(DummySensor<C>),
    /// Zero-sized phantom marker when I2C sensors are pruned out.
    #[cfg(not(has_i2c_sensors))]
    NoI2cFallback(core::marker::PhantomData<I2C>),
    /// Zero-sized phantom marker when SPI/SSI sensors are pruned out.
    #[cfg(not(has_ssi_sensors))]
    NoSpiFallback(core::marker::PhantomData<SPI>),
}

#[cfg(feature = "async")]
impl<I2C, SPI, C: Clock> UniversalSensorAsync<I2C, SPI, C> {
    /// Construct a fallback dummy sensor.
    pub const fn fallback() -> Self {
        Self::Fallback(DummySensor::new())
    }
}

#[cfg(feature = "async")]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    UniversalSensorAsync<I2C, SPI, C>
{
    /// Await the device configuration and construct one sensor for `slot`.
    pub async fn build_from_control_table_async(
        slot: usize,
        table: &ControlTable,
        i2c: Option<I2C>,
        spi: Option<SPI>,
    ) -> Self {
        let sensor_type = table.sensor_type(slot);
        let bus_addr = table.sensor_bus_addr(slot);
        let cfg = table.sensor_config();
        let angle_plane = table.sensor_angle_plane(slot);
        let mag_range = table.sensor_mag_range(slot);
        match sensor_type {
            #[cfg(has_i2c_sensors)]
            SensorType::Tmag5273 => match i2c {
                Some(mut bus) => {
                    let addr = if bus_addr == 0 {
                        if slot == 0 {
                            0x35
                        } else {
                            // Never alias unconfigured secondary slots onto 0x35.
                            return Self::fallback();
                        }
                    } else {
                        bus_addr
                    };
                    let mut dev_id = [0u8; 1];
                    let is_v1 = bus
                        .write_read(addr, &[tmag_rs::registers::DEVICE_ID], &mut dev_id)
                        .await
                        .is_ok()
                        && (dev_id[0] & tmag_rs::registers::VER_MASK) == tmag_rs::registers::VER_V1;
                    let variant = match (addr, is_v1) {
                        (0x35, true) => DeviceVariant::A1,
                        (0x35, false) => DeviceVariant::A2,
                        (0x78, true) => DeviceVariant::C1,
                        (0x78, false) => DeviceVariant::C2,
                        (0x44, true) => DeviceVariant::D1,
                        (0x44, false) => DeviceVariant::D2,
                        (_, true) => DeviceVariant::B1,
                        (_, false) => DeviceVariant::B2,
                    };
                    Self::build_tmag5273_async(bus, addr, variant, cfg, angle_plane, mag_range)
                        .await
                        .unwrap_or_else(|_| Self::fallback())
                }
                None => Self::fallback(),
            },
            #[cfg(has_ssi_sensors)]
            SensorType::Mt6701 => match spi {
                Some(dev) => Self::Mt6701(mt6xxx_rs::Mt6701SensorAsync::new(
                    mt6xxx_rs::Mt6701Async::new(dev),
                )),
                None => Self::fallback(),
            },
            _ => {
                let _ = (bus_addr, cfg, angle_plane, mag_range, i2c, spi);
                Self::fallback()
            }
        }
    }

    /// Build and configure a TMAG5273 over the async bus (awaits the writes).
    #[cfg(has_i2c_sensors)]
    pub async fn build_tmag5273_async(
        i2c: I2C,
        addr: u8,
        variant: DeviceVariant,
        cfg: SensorConfig,
        angle_plane: u8,
        mag_range: u8,
    ) -> Result<Self, tmag_rs::Error<I2C::Error>> {
        let (xy_range, z_range) = ranges_from_packed(mag_range);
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
            .angle_enabled(angle_enable_from_plane(angle_plane))
            .xy_range(xy_range)
            .z_range(z_range)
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
            .build_async()
            .await?;
        Ok(Self::Tmag(tmag_rs::barefoc::Tmag5273SensorAsync::new(dev)))
    }

    /// Update the active TMAG5273 CORDIC angle plane (`0=XY`, `1=YZ`, `2=XZ`) asynchronously.
    pub async fn set_angle_plane_async(&mut self, plane: u8) -> bool {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => s
                .driver_mut()
                .set_angle_enabled_async(angle_enable_from_plane(plane))
                .await
                .is_ok(),
            _ => {
                let _ = plane;
                false
            }
        }
    }

    /// Update the active TMAG5273 magnetic range (`bit 0` = `Z_RANGE`, `bit 1` = `X_Y_RANGE`)
    /// asynchronously.
    pub async fn set_mag_range_async(&mut self, packed: u8) -> bool {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let (xy, z) = ranges_from_packed(packed);
                s.driver_mut().set_ranges_async(xy, z).await.is_ok()
            }
            _ => {
                let _ = packed;
                false
            }
        }
    }

    /// Consecutive read errors (0 for sensors without a debounce counter).
    pub fn consecutive_errors(&self) -> u8 {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => s.consecutive_errors(),
            _ => 0,
        }
    }

    /// Recover a wedged sensor. Async configuration writes cannot run from
    /// this sync method, so prefer [`Self::recover_async`] from async tasks.
    pub fn recover(&self) -> bool {
        false
    }

    /// Reconfigure a brownout-reset TMAG5273 asynchronously.
    pub async fn recover_async(
        &mut self,
        cfg: SensorConfig,
        angle_plane: u8,
        mag_range: u8,
    ) -> bool {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let (xy_range, z_range) = ranges_from_packed(mag_range);
                let averaging =
                    ConversionAverage::try_from(cfg.averaging).unwrap_or(ConversionAverage::Avg1x);
                let power_noise = if cfg.power_mode == 1 {
                    PowerNoiseMode::LowPower
                } else {
                    PowerNoiseMode::LowNoise
                };
                let tempco = MagneticTempCoefficient::try_from(cfg.tempco)
                    .unwrap_or(MagneticTempCoefficient::None);
                let read_mode =
                    I2cReadMode::try_from(cfg.read_mode).unwrap_or(I2cReadMode::Standard);
                let gain_channel =
                    GainChannel::try_from(cfg.gain_channel).unwrap_or(GainChannel::None);

                let mut new_cfg = *s.driver().config();
                new_cfg.operating_mode = OperatingMode::ContinuousMeasure;
                new_cfg.channels = MagneticChannel::XYZ;
                new_cfg.angle_enabled = angle_enable_from_plane(angle_plane);
                new_cfg.xy_range = xy_range;
                new_cfg.z_range = z_range;
                new_cfg.averaging = averaging;
                new_cfg.power_noise = power_noise;
                new_cfg.glitch_filter = cfg.glitch_filter;
                new_cfg.crc_enabled = cfg.crc_enabled;
                new_cfg.mag_tempco = tempco;
                new_cfg.read_mode = read_mode;
                new_cfg.gain_channel = gain_channel;
                new_cfg.mag_gain_config = cfg.gain;
                new_cfg.mag_offset_1 = cfg.offset_1;
                new_cfg.mag_offset_2 = cfg.offset_2;

                let ok = s.driver_mut().reconfigure_async(new_cfg).await.is_ok();
                if ok {
                    s.reset_error_state();
                }
                ok
            }
            _ => {
                let _ = (cfg, angle_plane, mag_range);
                false
            }
        }
    }

    /// Cached 3D magnetic flux `(x, y, z, ||B||)` for a TMAG5273 slot.
    pub fn read_magnetic_xyz(&self) -> Option<[f32; 4]> {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let mag = s.last_magnetic();
                Some([mag.x, mag.y, mag.z, mag.magnitude()])
            }
            _ => None,
        }
    }
}

#[cfg(feature = "async")]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    Sensor<C> for UniversalSensorAsync<I2C, SPI, C>
{
    fn base(&self) -> &SensorBase {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::base(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::base(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => unreachable!(),
            #[cfg(not(has_ssi_sensors))]
            Self::NoSpiFallback(..) => unreachable!(),
        }
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::base_mut(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::base_mut(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base_mut(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => unreachable!(),
            #[cfg(not(has_ssi_sensors))]
            Self::NoSpiFallback(..) => unreachable!(),
        }
    }

    fn get_sensor_angle(&self) -> f32 {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::get_sensor_angle(s)
            }
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => {
                <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::get_sensor_angle(s)
            }
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => 0.0,
            #[cfg(not(has_ssi_sensors))]
            Self::NoSpiFallback(..) => 0.0,
        }
    }

    fn status(&self) -> SensorStatus {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::status(s),
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::status(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::status(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => SensorStatus::Ok,
            #[cfg(not(has_ssi_sensors))]
            Self::NoSpiFallback(..) => SensorStatus::Ok,
        }
    }
}

#[cfg(feature = "async")]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    barefoc_core::traits::sensor::SensorAsync<C> for UniversalSensorAsync<I2C, SPI, C>
{
    async fn update_async(
        &mut self,
        clock: &C,
    ) -> Result<(), barefoc_core::traits::sensor::SensorError> {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as barefoc_core::traits::sensor::SensorAsync<C>>::update_async(s, clock)
                    .await
            }
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => {
                <mt6xxx_rs::Mt6701SensorAsync<SPI> as barefoc_core::traits::sensor::SensorAsync<C>>::update_async(s, clock).await
            }
            Self::Fallback(_) => Ok(()),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => Ok(()),
            #[cfg(not(has_ssi_sensors))]
            Self::NoSpiFallback(..) => Ok(()),
        }
    }

    fn cached_angle(&self) -> f32 {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as barefoc_core::traits::sensor::SensorAsync<C>>::cached_angle(s)
            }
            #[cfg(has_ssi_sensors)]
            Self::Mt6701(s) => {
                <mt6xxx_rs::Mt6701SensorAsync<SPI> as barefoc_core::traits::sensor::SensorAsync<C>>::cached_angle(s)
            }
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
            #[cfg(not(has_i2c_sensors))]
            Self::NoI2cFallback(..) => 0.0,
            #[cfg(not(has_ssi_sensors))]
            Self::NoSpiFallback(..) => 0.0,
        }
    }
}

#[cfg(feature = "async")]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    SensorRuntimeConfig for UniversalSensorAsync<I2C, SPI, C>
{
    fn sensor_config(&self) -> SensorConfig {
        match self {
            #[cfg(has_i2c_sensors)]
            Self::Tmag(s) => {
                let cfg = s.driver().config();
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
            _ => SensorConfig::default(),
        }
    }

    fn apply_sensor_config(&mut self, _cfg: SensorConfig) -> Result<(), SensorConfigError> {
        Err(SensorConfigError::Unsupported)
    }
}

/// Probe a single 7-bit I2C address for supported magnetic encoders and return
/// `Some((sensor_type_id, health_flags))`.
///
/// For `TMAG5273`, performs two consecutive reads of `X/Y/Z + CONV_STATUS`
/// (`0x12..=0x18`):
/// - If either follow-up read NACKs / fails, returns `None` so unresponsive
///   chips are excluded from `scan_count` and the scan list instead of showing
///   a false positive from a one-shot `MANUF_ID` probe.
/// - If both reads succeed and all 6 `[X, Y, Z]` bytes are `0x00` (standby /
///   brownout), returns `Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_ZERO_FIELD))`.
/// - Otherwise returns `Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_LIVE))`.
#[cfg(has_i2c_sensors)]
pub fn probe_i2c_sensor_with_health<I2C: embedded_hal::i2c::I2c>(
    i2c: &mut I2C,
    addr: u8,
) -> Option<(u8, u8)> {
    if tmag_rs::probe_device(i2c, addr).is_ok() {
        let mut buf1 = [0u8; 7];
        let mut buf2 = [0u8; 7];
        let ok1 = i2c
            .write_read(addr, &[tmag_rs::registers::X_MSB_RESULT], &mut buf1)
            .is_ok();
        let ok2 = ok1
            && i2c
                .write_read(addr, &[tmag_rs::registers::X_MSB_RESULT], &mut buf2)
                .is_ok();
        if !ok2 {
            // Do not report a NACKing sensor as detected (and do not fall
            // through to generic 1-byte ACK probing).
            return None;
        }
        let health = if buf1[..6].iter().all(|&b| b == 0) && buf2[..6].iter().all(|&b| b == 0) {
            barefoc_core::SCAN_FLAG_ZERO_FIELD
        } else {
            barefoc_core::SCAN_FLAG_LIVE
        };
        Some((barefoc_core::control_table::SENSOR_TYPE_TMAG5273, health))
    } else if crate::encoders::i2c::as5600::probe_device(i2c, addr).is_ok() {
        Some((
            barefoc_core::control_table::SENSOR_TYPE_AS5600,
            barefoc_core::SCAN_FLAG_LIVE,
        ))
    } else if i2c.read(addr, &mut [0u8; 1]).is_ok() {
        Some((0xFF, barefoc_core::SCAN_FLAG_LIVE))
    } else {
        None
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

    #[cfg(has_i2c_sensors)]
    #[test]
    fn secondary_tmag_slot_with_zero_addr_does_not_alias_0x35() {
        let mut table = ControlTable::new();
        assert!(table.set_sensor_type(1, SensorType::Tmag5273));
        table.set_sensor_bus_addr(1, 0);
        let i2c = I2cMock::new(&[]);
        let mut handle = i2c.clone();
        let sensor = UniversalSensor::<I2cMock, SpiMock<u8>, TestClock>::build_from_control_table(
            1,
            &table,
            Some(i2c),
            None,
        );
        assert!(matches!(sensor, UniversalSensor::Fallback(_)));
        handle.done();
    }

    #[test]
    fn detect_dominant_plane_handles_xy_yz_xz_and_edge_cases() {
        assert_eq!(detect_dominant_plane(&[]), 0);
        assert_eq!(detect_dominant_plane(&[[10.0, 20.0, 30.0]]), 0);

        // XY sweep (small Z span)
        let xy = [[30.0, 0.0, 5.0], [0.0, 30.0, 5.5], [-30.0, 0.0, 4.8]];
        assert_eq!(detect_dominant_plane(&xy), 0);

        // YZ sweep (small X span) — modeled on Waist_Rot (S2 @ 0x78)
        let yz = [[2.0, -35.0, 10.0], [2.5, 10.0, -40.0], [1.8, 38.0, 25.0]];
        assert_eq!(detect_dominant_plane(&yz), 1);

        // XZ sweep (small Y span) — modeled on Thigh_1 (S0 @ 0x22) & Thigh_2 (S1 @ 0x35)
        let xz = [[-32.0, 3.0, -15.0], [5.0, 3.4, 42.0], [36.0, 2.9, -20.0]];
        assert_eq!(detect_dominant_plane(&xz), 2);
    }

    #[cfg(has_i2c_sensors)]
    #[test]
    fn angle_enable_from_plane_maps_correctly() {
        assert_eq!(angle_enable_from_plane(0), AngleEnable::XY);
        assert_eq!(angle_enable_from_plane(1), AngleEnable::YZ);
        assert_eq!(angle_enable_from_plane(2), AngleEnable::XZ);
        assert_eq!(angle_enable_from_plane(0xFF), AngleEnable::XY);
    }

    #[cfg(has_i2c_sensors)]
    #[test]
    fn ranges_from_packed_decodes_all_combinations() {
        assert_eq!(ranges_from_packed(0x00), (Range::Low, Range::Low));
        assert_eq!(ranges_from_packed(0x01), (Range::Low, Range::High));
        assert_eq!(ranges_from_packed(0x02), (Range::High, Range::Low));
        assert_eq!(ranges_from_packed(0x03), (Range::High, Range::High));
        assert_eq!(ranges_from_packed(0xFF), (Range::High, Range::High));
    }
}
