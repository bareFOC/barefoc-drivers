//! # stk8328-rs
//!
//! Standalone, `#![no_std]` driver for the Sensortek STK8328 3-axis accelerometer.
//! Written once against [`barefoc_core::sensors::aux::RegBus`], providing both
//! I2C ([`Stk8328::new_i2c`]) and SPI ([`Stk8328::new_spi`]) support and
//! implementing [`barefoc_core::sensors::aux::AuxSensor`].

#![cfg_attr(not(feature = "std"), no_std)]

pub mod regs;

use barefoc_core::sensors::aux::{
    AuxCapability, AuxSensor, AuxSensorConfig, AuxSensorEffectiveConfig, AuxSensorReading,
    AuxSensorStatus, I2cRegBus, ImuSample, RegBus, SpiRegBus, _G,
};
use embedded_hal::i2c::I2c;
use embedded_hal::spi::SpiDevice;

pub use regs::{AccelRange, Odr, I2C_ADDR_HIGH, I2C_ADDR_LOW, WHO_AM_I_STK8328};

/// Driver error type for [`Stk8328`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// Underlying I2C or SPI transport error.
    Bus(E),
    /// `WHO_AM_I` (`CHIPID`) register did not match `0x2A`.
    InvalidChipId(u8),
}

impl<E> From<E> for Error<E> {
    fn from(err: E) -> Self {
        Self::Bus(err)
    }
}

/// Sensortek STK8328 3-axis accelerometer driver over any [`RegBus`].
#[derive(Debug, Clone, Copy)]
pub struct Stk8328<B> {
    bus: B,
    range: AccelRange,
    odr: Odr,
    seq: u32,
    initialized: bool,
}

impl<I: I2c> Stk8328<I2cRegBus<I>> {
    /// Create a new STK8328 driver on an I2C bus at `addr` (typically [`I2C_ADDR_LOW`] `0x18`).
    pub const fn new_i2c(i2c: I, addr: u8) -> Self {
        Self::new(I2cRegBus::new(i2c, addr))
    }
}

impl<S: SpiDevice> Stk8328<SpiRegBus<S>> {
    /// Create a new STK8328 driver on an SPI bus using MSB-read (`reg | 0x80`) framing.
    pub const fn new_spi(spi: S) -> Self {
        Self::new(SpiRegBus::new_msb_read(spi))
    }
}

impl<B: RegBus> Stk8328<B> {
    /// Construct a driver from any [`RegBus`] implementation.
    pub const fn new(bus: B) -> Self {
        Self {
            bus,
            range: AccelRange::G4,
            odr: Odr::Hz125,
            seq: 0,
            initialized: false,
        }
    }

    /// Consume the driver and return the inner bus.
    pub fn into_inner(self) -> B {
        self.bus
    }

    /// Read the `CHIPID` (`0x00`) register.
    pub fn who_am_i(&mut self) -> Result<u8, Error<B::Error>> {
        self.bus.read_reg(regs::REG_CHIPID).map_err(Error::Bus)
    }

    /// Issue a soft reset command (`SWRST = 0xB6`).
    pub fn soft_reset(&mut self) -> Result<(), Error<B::Error>> {
        self.bus
            .write_reg(regs::REG_SWRST, regs::SWRST_VALUE)
            .map_err(Error::Bus)
    }

    /// Currently configured accelerometer full-scale range.
    pub const fn range(&self) -> AccelRange {
        self.range
    }

    /// Currently configured output data rate.
    pub const fn odr(&self) -> Odr {
        self.odr
    }

    /// Read raw 12-bit signed `[x, y, z]` accelerometer counts.
    pub fn read_raw_accel(&mut self) -> Result<[i16; 3], Error<B::Error>> {
        let mut buf = [0u8; 6];
        self.bus
            .read_regs(regs::REG_XOUT1, &mut buf)
            .map_err(Error::Bus)?;
        Ok([
            decode_12bit_le(buf[0], buf[1]),
            decode_12bit_le(buf[2], buf[3]),
            decode_12bit_le(buf[4], buf[5]),
        ])
    }

    /// Read calibrated linear acceleration `[x, y, z]` in $\text{m/s}^2$.
    pub fn read_accel_mps2(&mut self) -> Result<[f32; 3], Error<B::Error>> {
        let raw = self.read_raw_accel()?;
        let scale = self.range.g_per_lsb() * _G;
        Ok([
            raw[0] as f32 * scale,
            raw[1] as f32 * scale,
            raw[2] as f32 * scale,
        ])
    }
}

/// Decode a left-justified 12-bit signed sample stored as `[LSB, MSB]`.
#[inline]
pub const fn decode_12bit_le(lo: u8, hi: u8) -> i16 {
    i16::from_le_bytes([lo, hi]) >> 4
}

impl<B: RegBus> AuxSensor for Stk8328<B> {
    type Error = Error<B::Error>;

    fn capabilities(&self) -> AuxCapability {
        AuxCapability::ACCEL3
    }

    fn init(&mut self, cfg: AuxSensorConfig) -> Result<AuxSensorEffectiveConfig, Self::Error> {
        let id = self.who_am_i()?;
        if id != WHO_AM_I_STK8328 {
            return Err(Error::InvalidChipId(id));
        }

        let range = AccelRange::snap_g(cfg.accel_range_g);
        let odr = Odr::snap_hz(cfg.odr_hz);

        self.bus
            .write_reg(regs::REG_POWMODE, regs::POWMODE_NORMAL)
            .map_err(Error::Bus)?;
        self.bus
            .write_reg(regs::REG_RANGESEL, range.reg_value())
            .map_err(Error::Bus)?;
        self.bus
            .write_reg(regs::REG_BWSEL, odr.reg_value())
            .map_err(Error::Bus)?;

        self.range = range;
        self.odr = odr;
        self.initialized = true;

        Ok(AuxSensorEffectiveConfig {
            odr_hz: odr.as_hz(),
            accel_range_g: range.as_g(),
            gyro_range_dps: 0,
            tap_enabled: false,
        })
    }

    fn read_sample(&mut self, timestamp_us: u32) -> Result<AuxSensorReading, Self::Error> {
        let accel_mps2 = self.read_accel_mps2()?;
        self.seq = self.seq.wrapping_add(1);
        let mut status = AuxSensorStatus::DATA_VALID;
        if self.initialized {
            status.insert(AuxSensorStatus::READY);
        }
        Ok(AuxSensorReading::Imu(ImuSample {
            status,
            events: 0,
            timestamp_us,
            seq: self.seq,
            accel_mps2,
            gyro_rads: [0.0; 3],
            temp_c: 0.0,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTx};
    use embedded_hal_mock::eh1::spi::{Mock as SpiMock, Transaction as SpiTx};

    fn encode_12bit_le(val: i16) -> [u8; 2] {
        (val << 4).to_le_bytes()
    }

    #[test]
    fn i2c_init_and_read_12bit_accel() {
        let z_bytes = encode_12bit_le(1024); // +1g at ±2g
        let x_bytes = encode_12bit_le(-512); // -0.5g at ±2g
        let y_bytes = encode_12bit_le(0);

        let expectations = [
            I2cTx::write_read(I2C_ADDR_LOW, vec![regs::REG_CHIPID], vec![WHO_AM_I_STK8328]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_POWMODE, regs::POWMODE_NORMAL]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_RANGESEL, AccelRange::G2.reg_value()]),
            I2cTx::write(I2C_ADDR_LOW, vec![regs::REG_BWSEL, Odr::Hz250.reg_value()]),
            I2cTx::write_read(
                I2C_ADDR_LOW,
                vec![regs::REG_XOUT1],
                vec![x_bytes[0], x_bytes[1], y_bytes[0], y_bytes[1], z_bytes[0], z_bytes[1]],
            ),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Stk8328::new_i2c(i2c, I2C_ADDR_LOW);

        assert_eq!(dev.capabilities(), AuxCapability::ACCEL3);
        let eff = dev
            .init(AuxSensorConfig {
                odr_hz: 240,        // snaps to 250 Hz
                accel_range_g: 2,   // ±2g
                gyro_range_dps: 500,
                tap_enable: true,   // unsupported -> false
            })
            .unwrap();
        assert_eq!(eff.odr_hz, 250);
        assert_eq!(eff.accel_range_g, 2);
        assert_eq!(eff.gyro_range_dps, 0);
        assert!(!eff.tap_enabled);

        let AuxSensorReading::Imu(sample) = dev.read_sample(999).unwrap() else {
            panic!("expected IMU reading");
        };
        assert_eq!(sample.timestamp_us, 999);
        assert_eq!(sample.seq, 1);
        assert!(sample.status.contains(AuxSensorStatus::READY));
        assert!(sample.status.contains(AuxSensorStatus::DATA_VALID));
        assert!((sample.accel_mps2[0] - (-0.5 * _G)).abs() < 1e-4);
        assert!((sample.accel_mps2[1] - 0.0).abs() < 1e-4);
        assert!((sample.accel_mps2[2] - _G).abs() < 1e-4);
        assert_eq!(sample.gyro_rads, [0.0; 3]);
        assert_eq!(sample.temp_c, 0.0);

        dev.into_inner().into_inner().done();
    }

    #[test]
    fn spi_init_and_read_uses_msb_read_mask() {
        let x_bytes = encode_12bit_le(256); // +1g at ±8g
        let y_bytes = encode_12bit_le(0);
        let z_bytes = encode_12bit_le(-256); // -1g at ±8g

        let expectations = [
            // WHO_AM_I read (0x00 | 0x80 = 0x80)
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![0x80]),
            SpiTx::read_vec(vec![WHO_AM_I_STK8328]),
            SpiTx::transaction_end(),
            // POWMODE write
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_POWMODE, regs::POWMODE_NORMAL]),
            SpiTx::transaction_end(),
            // RANGESEL write (±8g)
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_RANGESEL, AccelRange::G8.reg_value()]),
            SpiTx::transaction_end(),
            // BWSEL write (125 Hz)
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![regs::REG_BWSEL, Odr::Hz125.reg_value()]),
            SpiTx::transaction_end(),
            // Burst read XOUT1..ZOUT2 (0x02 | 0x80 = 0x82)
            SpiTx::transaction_start(),
            SpiTx::write_vec(vec![0x82]),
            SpiTx::read_vec(vec![
                x_bytes[0], x_bytes[1], y_bytes[0], y_bytes[1], z_bytes[0], z_bytes[1],
            ]),
            SpiTx::transaction_end(),
        ];

        let spi = SpiMock::new(&expectations);
        let mut dev = Stk8328::new_spi(spi);
        let eff = dev
            .init(AuxSensorConfig {
                odr_hz: 100,       // snaps to 125 Hz
                accel_range_g: 8,  // ±8g
                ..Default::default()
            })
            .unwrap();
        assert_eq!(eff.odr_hz, 125);
        assert_eq!(eff.accel_range_g, 8);

        let AuxSensorReading::Imu(sample) = dev.read_sample(123).unwrap() else {
            panic!("expected IMU reading");
        };
        assert!((sample.accel_mps2[0] - _G).abs() < 1e-4);
        assert!((sample.accel_mps2[2] - (-_G)).abs() < 1e-4);

        dev.into_inner().into_inner().done();
    }

    #[test]
    fn wrong_chip_id_fails_init() {
        let expectations = [I2cTx::write_read(
            I2C_ADDR_HIGH,
            vec![regs::REG_CHIPID],
            vec![0xFF],
        )];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Stk8328::new_i2c(i2c, I2C_ADDR_HIGH);
        assert_eq!(
            dev.init(AuxSensorConfig::default()),
            Err(Error::InvalidChipId(0xFF))
        );
        dev.into_inner().into_inner().done();
    }

    #[test]
    fn range_and_odr_snapping() {
        assert_eq!(AccelRange::snap_g(1), AccelRange::G2);
        assert_eq!(AccelRange::snap_g(3), AccelRange::G2);
        assert_eq!(AccelRange::snap_g(4), AccelRange::G4);
        assert_eq!(AccelRange::snap_g(7), AccelRange::G8);
        assert_eq!(AccelRange::snap_g(16), AccelRange::G16);
        assert_eq!(AccelRange::snap_g(32), AccelRange::G16);

        assert_eq!(Odr::snap_hz(10), Odr::Hz15);
        assert_eq!(Odr::snap_hz(30), Odr::Hz31);
        assert_eq!(Odr::snap_hz(60), Odr::Hz62);
        assert_eq!(Odr::snap_hz(120), Odr::Hz125);
        assert_eq!(Odr::snap_hz(240), Odr::Hz250);
        assert_eq!(Odr::snap_hz(480), Odr::Hz500);
        assert_eq!(Odr::snap_hz(2000), Odr::Hz1000);
    }
}
