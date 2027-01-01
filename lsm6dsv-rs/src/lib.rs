//! # lsm6dsv-rs
//!
//! Standalone, `#![no_std]` driver for the ST LSM6DSV 6-axis IMU
//! (3-axis accelerometer, 3-axis gyroscope, die temperature, optional tap events).
//! Written once against [`barefoc_core::sensors::aux::RegBus`], providing both
//! I2C ([`Lsm6dsv::new_i2c`]) and SPI ([`Lsm6dsv::new_spi`]) support and
//! implementing [`barefoc_core::sensors::aux::AuxSensor`].

#![cfg_attr(not(feature = "std"), no_std)]

pub mod regs;

use barefoc_core::sensors::aux::{
    AuxCapability, AuxEvent, AuxSensor, AuxSensorConfig, AuxSensorEffectiveConfig,
    AuxSensorReading, AuxSensorStatus, I2cRegBus, ImuSample, RegBus, SpiRegBus, _DEG_TO_RAD, _G,
};
use embedded_hal::i2c::I2c;
use embedded_hal::spi::SpiDevice;

pub use regs::{AccelRange, GyroRange, Odr, I2C_ADDR_HIGH, I2C_ADDR_LOW, WHO_AM_I_LSM6DSV};

/// Driver error type for [`Lsm6dsv`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// Underlying I2C or SPI transport error.
    Bus(E),
    /// `WHO_AM_I` (`0x0F`) did not match `0x70`.
    InvalidChipId(u8),
}

impl<E> From<E> for Error<E> {
    fn from(err: E) -> Self {
        Self::Bus(err)
    }
}

/// ST LSM6DSV 6-axis IMU driver over any [`RegBus`].
#[derive(Debug, Clone, Copy)]
pub struct Lsm6dsv<B> {
    bus: B,
    accel_range: AccelRange,
    gyro_range: GyroRange,
    odr: Odr,
    tap_enabled: bool,
    seq: u32,
    initialized: bool,
}

impl<I: I2c> Lsm6dsv<I2cRegBus<I>> {
    /// Create a new LSM6DSV driver on an I2C bus at `addr` (typically [`I2C_ADDR_LOW`] `0x6A`).
    pub const fn new_i2c(i2c: I, addr: u8) -> Self {
        Self::new(I2cRegBus::new(i2c, addr))
    }
}

impl<S: SpiDevice> Lsm6dsv<SpiRegBus<S>> {
    /// Create a new LSM6DSV driver on an SPI bus using MSB-read (`reg | 0x80`) framing.
    pub const fn new_spi(spi: S) -> Self {
        Self::new(SpiRegBus::new_msb_read(spi))
    }
}

impl<B: RegBus> Lsm6dsv<B> {
    /// Construct a driver from any [`RegBus`] implementation.
    pub const fn new(bus: B) -> Self {
        Self {
            bus,
            accel_range: AccelRange::G4,
            gyro_range: GyroRange::Dps500,
            odr: Odr::Hz120,
            tap_enabled: false,
            seq: 0,
            initialized: false,
        }
    }

    /// Consume the driver and return the inner bus.
    pub fn into_inner(self) -> B {
        self.bus
    }

    /// Read the `WHO_AM_I` (`0x0F`) register.
    pub fn who_am_i(&mut self) -> Result<u8, Error<B::Error>> {
        self.bus.read_reg(regs::REG_WHO_AM_I).map_err(Error::Bus)
    }

    /// Issue a software reset via `CTRL3.SW_RESET`.
    pub fn soft_reset(&mut self) -> Result<(), Error<B::Error>> {
        self.bus
            .write_reg(regs::REG_CTRL3, regs::CTRL3_SW_RESET)
            .map_err(Error::Bus)
    }

    /// Currently configured accelerometer full-scale range.
    pub const fn accel_range(&self) -> AccelRange {
        self.accel_range
    }

    /// Currently configured gyroscope full-scale range.
    pub const fn gyro_range(&self) -> GyroRange {
        self.gyro_range
    }

    /// Currently configured output data rate.
    pub const fn odr(&self) -> Odr {
        self.odr
    }

    /// Read raw little-endian `(temp, gyro_xyz, accel_xyz)` from `0x20..=0x2D`.
    pub fn read_raw_all(&mut self) -> Result<(i16, [i16; 3], [i16; 3]), Error<B::Error>> {
        let mut buf = [0u8; 14];
        self.bus
            .read_regs(regs::REG_OUT_TEMP_L, &mut buf)
            .map_err(Error::Bus)?;
        let temp = i16::from_le_bytes([buf[0], buf[1]]);
        let gyro = [
            i16::from_le_bytes([buf[2], buf[3]]),
            i16::from_le_bytes([buf[4], buf[5]]),
            i16::from_le_bytes([buf[6], buf[7]]),
        ];
        let accel = [
            i16::from_le_bytes([buf[8], buf[9]]),
            i16::from_le_bytes([buf[10], buf[11]]),
            i16::from_le_bytes([buf[12], buf[13]]),
        ];
        Ok((temp, gyro, accel))
    }

    /// Poll `TAP_SRC` (`0x46`) and map single/double-tap bits to [`AuxEvent`].
    pub fn read_tap_events(&mut self) -> Result<u16, Error<B::Error>> {
        let src = self.bus.read_reg(regs::REG_TAP_SRC).map_err(Error::Bus)?;
        let mut ev = AuxEvent::NONE;
        if (src & regs::TAP_SRC_SINGLE_TAP) != 0 {
            ev.insert(AuxEvent::SINGLE_TAP);
        }
        if (src & regs::TAP_SRC_DOUBLE_TAP) != 0 {
            ev.insert(AuxEvent::DOUBLE_TAP);
        }
        Ok(ev.bits())
    }
}

/// Convert raw LSM6DSV temperature reading to °C (`25.0 + raw / 256.0`).
#[inline]
pub fn raw_to_temp_c(raw: i16) -> f32 {
    25.0 + (raw as f32) / 256.0
}

impl<B: RegBus> AuxSensor for Lsm6dsv<B> {
    type Error = Error<B::Error>;

    fn capabilities(&self) -> AuxCapability {
        let mut cap = AuxCapability::ACCEL3 | AuxCapability::GYRO3 | AuxCapability::TEMP;
        if self.tap_enabled {
            cap.insert(AuxCapability::TAP);
        }
        cap
    }

    fn init(&mut self, cfg: AuxSensorConfig) -> Result<AuxSensorEffectiveConfig, Self::Error> {
        let id = self.who_am_i()?;
        if id != WHO_AM_I_LSM6DSV {
            return Err(Error::InvalidChipId(id));
        }

        let accel_range = AccelRange::snap_g(cfg.accel_range_g);
        let gyro_range = GyroRange::snap_dps(cfg.gyro_range_dps);
        let odr = Odr::snap_hz(cfg.odr_hz);

        // Enable block-data-update (BDU) and register auto-increment (IF_INC).
        self.bus
            .write_reg(regs::REG_CTRL3, regs::CTRL3_BDU_IF_INC)
            .map_err(Error::Bus)?;
        self.bus
            .write_reg(regs::REG_CTRL8, accel_range.reg_value())
            .map_err(Error::Bus)?;
        self.bus
            .write_reg(regs::REG_CTRL6, gyro_range.reg_value())
            .map_err(Error::Bus)?;
        self.bus
            .write_reg(regs::REG_CTRL1, odr.reg_value())
            .map_err(Error::Bus)?;
        self.bus
            .write_reg(regs::REG_CTRL2, odr.reg_value())
            .map_err(Error::Bus)?;

        if cfg.tap_enable {
            self.bus
                .write_reg(regs::REG_TAP_CFG0, regs::TAP_CFG0_XYZ_EN)
                .map_err(Error::Bus)?;
            self.bus
                .write_reg(regs::REG_WAKE_UP_THS, regs::WAKE_UP_THS_SINGLE_DOUBLE_TAP)
                .map_err(Error::Bus)?;
        }

        self.accel_range = accel_range;
        self.gyro_range = gyro_range;
        self.odr = odr;
        self.tap_enabled = cfg.tap_enable;
        self.initialized = true;

        Ok(AuxSensorEffectiveConfig {
            odr_hz: odr.as_hz(),
            accel_range_g: accel_range.as_g(),
            gyro_range_dps: gyro_range.as_dps(),
            tap_enabled: cfg.tap_enable,
        })
    }

    fn read_sample(&mut self, timestamp_us: u32) -> Result<AuxSensorReading, Self::Error> {
        let (raw_temp, raw_gyro, raw_accel) = self.read_raw_all()?;
        let events = if self.tap_enabled {
            self.read_tap_events()?
        } else {
            0
        };

        let accel_scale = self.accel_range.mg_per_lsb() * 1e-3 * _G;
        let gyro_scale = self.gyro_range.mdps_per_lsb() * 1e-3 * _DEG_TO_RAD;

        let accel_mps2 = [
            raw_accel[0] as f32 * accel_scale,
            raw_accel[1] as f32 * accel_scale,
            raw_accel[2] as f32 * accel_scale,
        ];
        let gyro_rads = [
            raw_gyro[0] as f32 * gyro_scale,
            raw_gyro[1] as f32 * gyro_scale,
            raw_gyro[2] as f32 * gyro_scale,
        ];
        let temp_c = raw_to_temp_c(raw_temp);

        self.seq = self.seq.wrapping_add(1);
        let mut status = AuxSensorStatus::DATA_VALID;
        if self.initialized {
            status.insert(AuxSensorStatus::READY);
        }

        Ok(AuxSensorReading::Imu(ImuSample {
            status,
            events,
            timestamp_us,
            seq: self.seq,
            accel_mps2,
            gyro_rads,
            temp_c,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTx};
    use embedded_hal_mock::eh1::spi::{Mock as SpiMock, Transaction as SpiTx};

    fn pack_burst(temp: i16, gyro: [i16; 3], accel: [i16; 3]) -> Vec<u8> {
        let mut out = Vec::with_capacity(14);
        out.extend_from_slice(&temp.to_le_bytes());
        for g in gyro {
            out.extend_from_slice(&g.to_le_bytes());
        }
        for a in accel {
            out.extend_from_slice(&a.to_le_bytes());
        }
        out
    }

    #[test]
    fn i2c_init_read_and_tap_events() {
        let burst = pack_burst(256 * 10, [1000, -1000, 0], [0, 0, 8192]);
        let expectations = [
            I2cTx::write_read(I2C_ADDR_LOW, vec![regs::REG_WHO_AM_I], vec![WHO_AM_I_LSM6DSV]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_CTRL3, regs::CTRL3_BDU_IF_INC]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_CTRL8, AccelRange::G4.reg_value()]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_CTRL6, GyroRange::Dps500.reg_value()]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_CTRL1, Odr::Hz240.reg_value()]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_CTRL2, Odr::Hz240.reg_value()]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_TAP_CFG0, regs::TAP_CFG0_XYZ_EN]),
            I2cTx::write(
                I2C_ADDR_LOW,
                vec![regs::REG_WAKE_UP_THS, regs::WAKE_UP_THS_SINGLE_DOUBLE_TAP],
            ),
            I2cTx::write_read(I2C_ADDR_LOW, vec![regs::REG_OUT_TEMP_L], burst),
            I2cTx::write_read(
                I2C_ADDR_LOW,
                vec![regs::REG_TAP_SRC],
                vec![regs::TAP_SRC_SINGLE_TAP],
            ),
        ];

        let i2c = I2cMock::new(&expectations);
        let mut dev = Lsm6dsv::new_i2c(i2c, I2C_ADDR_LOW);
        let eff = dev
            .init(AuxSensorConfig {
                odr_hz: 250,         // snaps to 240 Hz
                accel_range_g: 4,    // ±4g
                gyro_range_dps: 500, // ±500 dps
                tap_enable: true,
            })
            .unwrap();
        assert_eq!(eff.odr_hz, 240);
        assert_eq!(eff.accel_range_g, 4);
        assert_eq!(eff.gyro_range_dps, 500);
        assert!(eff.tap_enabled);
        assert!(dev.capabilities().contains(AuxCapability::ACCEL3));
        assert!(dev.capabilities().contains(AuxCapability::GYRO3));
        assert!(dev.capabilities().contains(AuxCapability::TEMP));
        assert!(dev.capabilities().contains(AuxCapability::TAP));

        let AuxSensorReading::Imu(sample) = dev.read_sample(42_000).unwrap() else {
            panic!("expected IMU sample");
        };
        assert_eq!(sample.timestamp_us, 42_000);
        assert_eq!(sample.seq, 1);
        assert_eq!(sample.events, AuxEvent::SINGLE_TAP.bits());
        assert!((sample.temp_c - 35.0).abs() < 1e-4);
        // 8192 * 0.122 mg = 0.999424 g
        assert!((sample.accel_mps2[2] - (8192.0 * 0.122e-3 * _G)).abs() < 1e-4);
        // 1000 * 17.5 mdps = 17.5 dps
        assert!((sample.gyro_rads[0] - (17.5 * _DEG_TO_RAD)).abs() < 1e-4);
        assert!((sample.gyro_rads[1] - (-17.5 * _DEG_TO_RAD)).abs() < 1e-4);

        dev.into_inner().into_inner().done();
    }

    #[test]
    fn spi_init_and_read_uses_msb_read_mask() {
        let burst = pack_burst(-256 * 5, [0, 0, 2000], [1000, 0, 0]);
        let expectations = [
            // WHO_AM_I read (0x0F | 0x80 = 0x8F)
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![0x8F]),
            SpiTx::read_vec(vec![WHO_AM_I_LSM6DSV]),
            SpiTx::transaction_end(),
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_CTRL3, regs::CTRL3_BDU_IF_INC]),
            SpiTx::transaction_end(),
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_CTRL8, AccelRange::G8.reg_value()]),
            SpiTx::transaction_end(),
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_CTRL6, GyroRange::Dps2000.reg_value()]),
            SpiTx::transaction_end(),
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_CTRL1, Odr::Hz480.reg_value()]),
            SpiTx::transaction_end(),
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_CTRL2, Odr::Hz480.reg_value()]),
            SpiTx::transaction_end(),
            // Burst read OUT_TEMP_L..OUTZ_H_A (0x20 | 0x80 = 0xA0)
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![0xA0]),
            SpiTx::read_vec(burst),
            SpiTx::transaction_end(),
        ];

        let spi = SpiMock::new(&expectations);
        let mut dev = Lsm6dsv::new_spi(spi);
        let eff = dev
            .init(AuxSensorConfig {
                odr_hz: 500,          // snaps to 480 Hz
                accel_range_g: 8,     // ±8g
                gyro_range_dps: 2000, // ±2000 dps
                tap_enable: false,
            })
            .unwrap();
        assert_eq!(eff.odr_hz, 480);
        assert_eq!(eff.accel_range_g, 8);
        assert_eq!(eff.gyro_range_dps, 2000);
        assert!(!eff.tap_enabled);
        assert!(!dev.capabilities().contains(AuxCapability::TAP));

        let AuxSensorReading::Imu(sample) = dev.read_sample(77).unwrap() else {
            panic!("expected IMU sample");
        };
        assert!((sample.temp_c - 20.0).abs() < 1e-4);
        assert!((sample.accel_mps2[0] - (1000.0 * 0.244e-3 * _G)).abs() < 1e-4);
        assert!((sample.gyro_rads[2] - (2000.0 * 70.0e-3 * _DEG_TO_RAD)).abs() < 1e-4);

        dev.into_inner().into_inner().done();
    }

    #[test]
    fn wrong_who_am_i_fails_init() {
        let expectations = [I2cTx::write_read(
            I2C_ADDR_HIGH,
            vec![regs::REG_WHO_AM_I],
            vec![0x69],
        )];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Lsm6dsv::new_i2c(i2c, I2C_ADDR_HIGH);
        assert_eq!(
            dev.init(AuxSensorConfig::default()),
            Err(Error::InvalidChipId(0x69))
        );
        dev.into_inner().into_inner().done();
    }

    #[test]
    fn range_and_odr_snapping() {
        assert_eq!(AccelRange::snap_g(2), AccelRange::G2);
        assert_eq!(AccelRange::snap_g(5), AccelRange::G4);
        assert_eq!(AccelRange::snap_g(10), AccelRange::G8);
        assert_eq!(AccelRange::snap_g(16), AccelRange::G16);

        assert_eq!(GyroRange::snap_dps(100), GyroRange::Dps125);
        assert_eq!(GyroRange::snap_dps(250), GyroRange::Dps250);
        assert_eq!(GyroRange::snap_dps(500), GyroRange::Dps500);
        assert_eq!(GyroRange::snap_dps(1000), GyroRange::Dps1000);
        assert_eq!(GyroRange::snap_dps(2000), GyroRange::Dps2000);
        assert_eq!(GyroRange::snap_dps(4000), GyroRange::Dps4000);

        assert_eq!(Odr::snap_hz(0), Odr::PowerDown);
        assert_eq!(Odr::snap_hz(15), Odr::Hz15);
        assert_eq!(Odr::snap_hz(30), Odr::Hz30);
        assert_eq!(Odr::snap_hz(60), Odr::Hz60);
        assert_eq!(Odr::snap_hz(120), Odr::Hz120);
        assert_eq!(Odr::snap_hz(240), Odr::Hz240);
        assert_eq!(Odr::snap_hz(480), Odr::Hz480);
        assert_eq!(Odr::snap_hz(960), Odr::Hz960);
        assert_eq!(Odr::snap_hz(1920), Odr::Hz1920);
        assert_eq!(Odr::snap_hz(4000), Odr::Hz3840);
    }
}
