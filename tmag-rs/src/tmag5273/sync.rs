//! # sync — Synchronous I2C Driver Implementation
//!
//! Provides blocking driver operations over `embedded_hal::i2c::I2c`.

use embedded_hal::i2c::I2c;

use super::{Tmag5273, Tmag5273Builder};
use crate::angle::Angle;
use crate::error::Error;
use crate::magnetic::MagneticField3D;
use crate::registers::*;
use crate::types::*;

impl<I2C: I2c> Tmag5273Builder<I2C> {
    /// Build and initialize the sensor synchronously.
    ///
    /// Verifies manufacturer ID `0x5449`, verifies device variant version,
    /// clears power-on-reset and latched fault flags, and writes configuration registers.
    pub fn build(mut self) -> Result<Tmag5273<I2C>, Error<I2C::Error>> {
        // 1. Verify manufacturer ID (0x5449)
        let mut mfg_buf = [0u8; 2];
        self.i2c
            .write_read(self.address, &[MANUFACTURER_ID_LSB], &mut mfg_buf)
            .map_err(Error::I2c)?;
        let mfg_id = u16::from_le_bytes(mfg_buf);
        if mfg_id != 0x5449 {
            return Err(Error::InvalidManufacturerId(mfg_id));
        }

        // 2. Verify device ID version
        let mut dev_id = [0u8; 1];
        self.i2c
            .write_read(self.address, &[DEVICE_ID], &mut dev_id)
            .map_err(Error::I2c)?;
        let ver = dev_id[0] & VER_MASK;
        let expected_ver = self.config.variant.version();
        if ver != expected_ver {
            return Err(Error::VersionMismatch {
                expected: expected_ver,
                got: ver,
            });
        }

        // 3. Clear initial POR and fault flags
        self.i2c
            .write(self.address, &[CONV_STATUS, POR_MASK])
            .map_err(Error::I2c)?;
        self.i2c
            .write(self.address, &[DEVICE_STATUS, FAULT_CLEAR_MASK])
            .map_err(Error::I2c)?;

        // 4. Configure device registers via shared reconfigure()
        // Silicon starts with CRC_EN = 0 at POR; start dev with crc_enabled = false
        // so DEVICE_CONFIG_1 is written without CRC before CRC takes effect.
        let config = self.config;
        let mut init_config = config;
        init_config.crc_enabled = false;
        let mut dev = Tmag5273 {
            i2c: self.i2c,
            address: self.address,
            config: init_config,
            read_mode: config.read_mode,
            variant: config.variant,
        };
        dev.reconfigure(config)?;
        Ok(dev)
    }
}

impl<I2C: I2c> Tmag5273<I2C> {
    /// Initialize a new TMAG5273 sensor using default configuration.
    pub fn new(i2c: I2C, address: u8) -> Result<Self, Error<I2C::Error>> {
        Self::builder(i2c, address).build()
    }

    /// Write a single register byte.
    ///
    /// Per TI TMAG5273 Datasheet Section 6.5.1.3.1, I2C register writes do not
    /// carry a CRC byte even when `CRC_EN` is set; only I2C reads append CRC-8.
    #[inline]
    pub fn write_register(&mut self, register: u8, value: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.address, &[register, value])
            .map_err(Error::I2c)
    }

    /// Read a single register byte.
    #[inline]
    pub fn read_register(&mut self, register: u8) -> Result<u8, Error<I2C::Error>> {
        let mut buf = [0u8; 1];
        self.read_registers(register, &mut buf)?;
        Ok(buf[0])
    }

    /// Read multiple contiguous register bytes starting at `register`.
    ///
    /// In TMAG5273 standard 3-byte read mode with `CRC_EN = 1`, the sensor
    /// appends one CRC-8 byte after every 4 consecutive data bytes (`[d0, d1, d2, d3, crc]`),
    /// computed over those 4 data bytes (`0x07` polynomial, init `0xFF`).
    #[inline]
    pub fn read_registers(&mut self, register: u8, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        if buf.is_empty() {
            return Ok(());
        }
        if self.config.crc_enabled && buf.len() <= 32 {
            let num_chunks = (buf.len() + 3) / 4;
            let wire_len = num_chunks * 5;
            let mut tmp = [0u8; 40];
            self.i2c
                .write_read(self.address, &[register], &mut tmp[..wire_len])
                .map_err(Error::I2c)?;
            crate::crc::verify_and_unpack_chunks(&tmp[..wire_len], buf)
                .map_err(|(expected, computed)| Error::CrcMismatch { expected, computed })
        } else {
            self.i2c
                .write_read(self.address, &[register], buf)
                .map_err(Error::I2c)
        }
    }

    /// Execute a 1-byte fast stream read directly without sending a register address byte.
    ///
    /// Unlocks 20 kSPS high-speed feedback in continuous conversion mode.
    /// When `crc_enabled` is `true`, verifies CRC-8 after every 4 data bytes.
    #[inline]
    pub fn read_stream(&mut self, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        if buf.is_empty() {
            return Ok(());
        }
        if self.config.crc_enabled && buf.len() <= 32 {
            let num_chunks = (buf.len() + 3) / 4;
            let wire_len = num_chunks * 5;
            let mut tmp = [0u8; 40];
            self.i2c
                .read(self.address, &mut tmp[..wire_len])
                .map_err(Error::I2c)?;
            crate::crc::verify_and_unpack_chunks(&tmp[..wire_len], buf)
                .map_err(|(expected, computed)| Error::CrcMismatch { expected, computed })
        } else {
            self.i2c.read(self.address, buf).map_err(Error::I2c)
        }
    }

    /// Clear the latched Power-On-Reset (POR) flag in `CONV_STATUS` (0x18).
    #[inline]
    pub fn clear_por(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_register(CONV_STATUS, POR_MASK)
    }

    /// Clear all latched fault flags in `DEVICE_STATUS` (0x1C).
    #[inline]
    pub fn clear_faults(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_register(DEVICE_STATUS, FAULT_CLEAR_MASK)
    }

    /// Read and decode the device status register (`DEVICE_STATUS`, 0x1C).
    pub fn read_status(&mut self) -> Result<DeviceStatus, Error<I2C::Error>> {
        let val = self.read_register(DEVICE_STATUS)?;
        Ok(DeviceStatus::from_raw(val))
    }

    /// Read and decode the conversion status register (`CONV_STATUS`, 0x18).
    pub fn read_conv_status(&mut self) -> Result<ConversionStatus, Error<I2C::Error>> {
        let val = self.read_register(CONV_STATUS)?;
        Ok(ConversionStatus::from_raw(val))
    }

    /// Read the hardware CORDIC angle from `ANGLE_RESULT_MSB` and `ANGLE_RESULT_LSB` (0x19..0x1A).
    ///
    /// Supports `I2cReadMode::Standard`, `I2cReadMode::OneByte16Bit`, and `I2cReadMode::OneByte8Bit`.
    pub fn read_angle(&mut self) -> Result<Angle, Error<I2C::Error>> {
        if self.config.angle_enabled == AngleEnable::None {
            return Err(Error::AngleNotEnabled);
        }
        let (raw, msb) = match self.read_mode {
            I2cReadMode::Standard => {
                let mut buf = [0u8; 2];
                self.read_registers(ANGLE_RESULT_MSB, &mut buf)?;
                (u16::from_be_bytes(buf), buf[0])
            }
            I2cReadMode::OneByte16Bit => {
                let mut buf = [0u8; 2];
                self.read_stream(&mut buf)?;
                (u16::from_be_bytes(buf), buf[0])
            }
            I2cReadMode::OneByte8Bit => {
                let mut buf = [0u8; 1];
                self.read_stream(&mut buf)?;
                ((buf[0] as u16) << 8, buf[0])
            }
        };
        Angle::from_raw(raw).ok_or(Error::InvalidRegisterValue {
            register: ANGLE_RESULT_MSB,
            value: msb,
        })
    }

    /// Read synchronous 3D magnetic flux density vector $[B_x, B_y, B_z]$ via a 6-byte burst read.
    pub fn read_magnetic(&mut self) -> Result<MagneticField3D, Error<I2C::Error>> {
        let mut buf = [0u8; 6];
        self.read_registers(X_MSB_RESULT, &mut buf)?;
        let raw_x = i16::from_be_bytes([buf[0], buf[1]]);
        let raw_y = i16::from_be_bytes([buf[2], buf[3]]);
        let raw_z = i16::from_be_bytes([buf[4], buf[5]]);

        let range_xy = self.variant.range_value(self.config.xy_range);
        let range_z = self.variant.range_value(self.config.z_range);

        Ok(MagneticField3D::from_raw_16bit(
            raw_x, raw_y, raw_z, range_xy, range_z,
        ))
    }

    /// Read magnetic field using fast 8-bit MSB reading mode.
    ///
    /// Halves I2C bus transaction time for low-latency FOC velocity loops.
    pub fn read_magnetic_8bit(&mut self) -> Result<MagneticField3D, Error<I2C::Error>> {
        let range_xy = self.variant.range_value(self.config.xy_range);
        let range_z = self.variant.range_value(self.config.z_range);

        if self.read_mode == I2cReadMode::OneByte8Bit {
            let mut buf = [0u8; 4];
            self.read_stream(&mut buf)?;
            Ok(MagneticField3D::from_raw_8bit(
                buf[0] as i8,
                buf[1] as i8,
                buf[2] as i8,
                range_xy,
                range_z,
            ))
        } else {
            let raw_x = self.read_register(X_MSB_RESULT)? as i8;
            let raw_y = self.read_register(Y_MSB_RESULT)? as i8;
            let raw_z = self.read_register(Z_MSB_RESULT)? as i8;
            Ok(MagneticField3D::from_raw_8bit(
                raw_x, raw_y, raw_z, range_xy, range_z,
            ))
        }
    }

    /// Read temperature in degrees Celsius from `T_MSB_RESULT` and `T_LSB_RESULT` (0x10..0x11).
    pub fn read_temperature(&mut self) -> Result<f32, Error<I2C::Error>> {
        let mut buf = [0u8; 2];
        self.read_registers(T_MSB_RESULT, &mut buf)?;
        let raw = i16::from_be_bytes(buf);
        let temp = 25.0 + ((raw as f32) - 17508.0) / 60.1;
        Ok(temp)
    }

    /// Update I2C read mode in `DEVICE_CONFIG_1` (0x00).
    pub fn set_read_mode(&mut self, mode: I2cReadMode) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_1)?;
        let updated = insert(current, I2C_RD_MASK, I2C_RD_SHIFT, mode as u8);
        self.write_register(DEVICE_CONFIG_1, updated)?;
        self.read_mode = mode;
        self.config.read_mode = mode;
        Ok(())
    }

    /// Update device operating mode in `DEVICE_CONFIG_2` (0x01).
    pub fn set_operating_mode(&mut self, mode: OperatingMode) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_2)?;
        let updated = insert(current, OPERATING_MODE_MASK, OPERATING_MODE_SHIFT, mode as u8);
        self.write_register(DEVICE_CONFIG_2, updated)?;
        self.config.operating_mode = mode;
        Ok(())
    }

    /// Update X and Y axis magnetic measurement range in `SENSOR_CONFIG_2` (0x03).
    pub fn set_xy_range(&mut self, range: Range) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(SENSOR_CONFIG_2)?;
        let updated = insert(current, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, range as u8);
        self.write_register(SENSOR_CONFIG_2, updated)?;
        self.config.xy_range = range;
        Ok(())
    }

    /// Update Z axis magnetic measurement range in `SENSOR_CONFIG_2` (0x03).
    pub fn set_z_range(&mut self, range: Range) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(SENSOR_CONFIG_2)?;
        let updated = insert(current, Z_RANGE_MASK, Z_RANGE_SHIFT, range as u8);
        self.write_register(SENSOR_CONFIG_2, updated)?;
        self.config.z_range = range;
        Ok(())
    }

    /// Update both X/Y and Z axis magnetic measurement ranges in `SENSOR_CONFIG_2` (0x03)
    /// without rewriting other registers.
    pub fn set_ranges(&mut self, xy: Range, z: Range) -> Result<(), Error<I2C::Error>> {
        let mut sc2 = 0u8;
        sc2 = insert(sc2, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, self.config.gain_channel as u8);
        sc2 = insert(sc2, ANGLE_EN_MASK, ANGLE_EN_SHIFT, self.config.angle_enabled as u8);
        sc2 = insert(sc2, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, xy as u8);
        sc2 = insert(sc2, Z_RANGE_MASK, Z_RANGE_SHIFT, z as u8);
        self.write_register(SENSOR_CONFIG_2, sc2)?;
        self.config.xy_range = xy;
        self.config.z_range = z;
        Ok(())
    }

    /// Update conversion averaging filter in `DEVICE_CONFIG_1` (0x00).
    pub fn set_averaging(&mut self, avg: ConversionAverage) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_1)?;
        let updated = insert(current, CONV_AVG_MASK, CONV_AVG_SHIFT, avg as u8);
        self.write_register(DEVICE_CONFIG_1, updated)?;
        self.config.averaging = avg;
        Ok(())
    }

    /// Update power vs. noise mode in `DEVICE_CONFIG_2` (0x01).
    pub fn set_power_noise(&mut self, mode: PowerNoiseMode) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_2)?;
        let updated = insert(current, LP_LN_MASK, LP_LN_SHIFT, mode as u8);
        self.write_register(DEVICE_CONFIG_2, updated)?;
        self.config.power_noise = mode;
        Ok(())
    }

    /// Enable or disable the I2C glitch filter in `DEVICE_CONFIG_2` (0x01).
    pub fn set_glitch_filter(&mut self, enabled: bool) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_2)?;
        let updated = if enabled {
            current | I2C_GLITCH_FILTER_MASK
        } else {
            current & !I2C_GLITCH_FILTER_MASK
        };
        self.write_register(DEVICE_CONFIG_2, updated)?;
        self.config.glitch_filter = enabled;
        Ok(())
    }

    /// Enable or disable CRC-8 on I2C transactions in `DEVICE_CONFIG_1` (0x00).
    pub fn set_crc_enabled(&mut self, enabled: bool) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_1)?;
        let updated = if enabled {
            current | CRC_EN_MASK
        } else {
            current & !CRC_EN_MASK
        };
        self.write_register(DEVICE_CONFIG_1, updated)?;
        self.config.crc_enabled = enabled;
        Ok(())
    }

    /// Update magnetic temperature compensation (`MAG_TEMPCO`) in `DEVICE_CONFIG_1` (0x00).
    pub fn set_mag_tempco(
        &mut self,
        tempco: MagneticTempCoefficient,
    ) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(DEVICE_CONFIG_1)?;
        let updated = insert(current, MAG_TEMPCO_MASK, MAG_TEMPCO_SHIFT, tempco as u8);
        self.write_register(DEVICE_CONFIG_1, updated)?;
        self.config.mag_tempco = tempco;
        Ok(())
    }

    /// Update volatile gain channel (`SENSOR_CONFIG_2[5:4]`) and gain/offset calibration
    /// registers (`0x09..=0x0B`).
    pub fn set_gain_offset(
        &mut self,
        channel: GainChannel,
        gain: u8,
        offset_1: i8,
        offset_2: i8,
    ) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register(SENSOR_CONFIG_2)?;
        let updated = insert(current, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, channel as u8);
        self.write_register(SENSOR_CONFIG_2, updated)?;
        self.write_register(MAG_GAIN_CONFIG, gain)?;
        self.write_register(MAG_OFFSET_CONFIG_1, offset_1 as u8)?;
        self.write_register(MAG_OFFSET_CONFIG_2, offset_2 as u8)?;
        self.config.gain_channel = channel;
        self.config.mag_gain_config = gain;
        self.config.mag_offset_1 = offset_1;
        self.config.mag_offset_2 = offset_2;
        Ok(())
    }

    /// Update the internal CORDIC angle plane (`ANGLE_EN` in `SENSOR_CONFIG_2`) without rewriting other registers.
    pub fn set_angle_enabled(&mut self, angle: AngleEnable) -> Result<(), Error<I2C::Error>> {
        let mut sc2 = 0u8;
        sc2 = insert(sc2, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, self.config.gain_channel as u8);
        sc2 = insert(sc2, ANGLE_EN_MASK, ANGLE_EN_SHIFT, angle as u8);
        sc2 = insert(sc2, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, self.config.xy_range as u8);
        sc2 = insert(sc2, Z_RANGE_MASK, Z_RANGE_SHIFT, self.config.z_range as u8);
        self.write_register(SENSOR_CONFIG_2, sc2)?;
        self.config.angle_enabled = angle;
        Ok(())
    }

    /// Reconfigure all device configuration registers in-place without dropping the I2C peripheral.
    pub fn reconfigure(&mut self, cfg: Config) -> Result<(), Error<I2C::Error>> {
        // DEVICE_CONFIG_1
        let mut dc1 = 0u8;
        if cfg.crc_enabled {
            dc1 |= CRC_EN_MASK;
        }
        dc1 = insert(dc1, MAG_TEMPCO_MASK, MAG_TEMPCO_SHIFT, cfg.mag_tempco as u8);
        dc1 = insert(dc1, CONV_AVG_MASK, CONV_AVG_SHIFT, cfg.averaging as u8);
        dc1 = insert(dc1, I2C_RD_MASK, I2C_RD_SHIFT, cfg.read_mode as u8);
        self.write_register(DEVICE_CONFIG_1, dc1)?;
        // Silicon updates CRC_EN immediately on DEVICE_CONFIG_1 write; sync local flag
        // before writing subsequent registers.
        self.config.crc_enabled = cfg.crc_enabled;

        // DEVICE_CONFIG_2
        let mut dc2 = 0u8;
        dc2 = insert(dc2, LP_LN_MASK, LP_LN_SHIFT, cfg.power_noise as u8);
        if cfg.glitch_filter {
            dc2 |= I2C_GLITCH_FILTER_MASK;
        }
        dc2 = insert(
            dc2,
            OPERATING_MODE_MASK,
            OPERATING_MODE_SHIFT,
            cfg.operating_mode as u8,
        );
        self.write_register(DEVICE_CONFIG_2, dc2)?;

        // SENSOR_CONFIG_1
        let sc1 = insert(0, MAG_CH_EN_MASK, MAG_CH_EN_SHIFT, cfg.channels as u8);
        self.write_register(SENSOR_CONFIG_1, sc1)?;

        // SENSOR_CONFIG_2
        let mut sc2 = 0u8;
        sc2 = insert(sc2, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, cfg.gain_channel as u8);
        sc2 = insert(sc2, ANGLE_EN_MASK, ANGLE_EN_SHIFT, cfg.angle_enabled as u8);
        sc2 = insert(sc2, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, cfg.xy_range as u8);
        sc2 = insert(sc2, Z_RANGE_MASK, Z_RANGE_SHIFT, cfg.z_range as u8);
        self.write_register(SENSOR_CONFIG_2, sc2)?;

        // T_CONFIG
        let tc = if cfg.temp_enabled { T_CH_EN_MASK } else { 0 };
        self.write_register(T_CONFIG, tc)?;

        // Volatile gain & offset calibration (0x09..=0x0B)
        self.write_register(MAG_GAIN_CONFIG, cfg.mag_gain_config)?;
        self.write_register(MAG_OFFSET_CONFIG_1, cfg.mag_offset_1 as u8)?;
        self.write_register(MAG_OFFSET_CONFIG_2, cfg.mag_offset_2 as u8)?;

        self.config = cfg;
        self.read_mode = cfg.read_mode;
        self.variant = cfg.variant;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTransaction};

    #[test]
    fn live_setters_update_registers_and_cached_config() {
        let addr = 0x35;
        let expectations = [
            // set_xy_range(Range::Low) -> read SENSOR_CONFIG_2 (0x03), write updated
            I2cTransaction::write_read(addr, vec![SENSOR_CONFIG_2], vec![0x06]),
            I2cTransaction::write(addr, vec![SENSOR_CONFIG_2, 0x04]),
            // set_averaging(ConversionAverage::Avg8x) -> read DEVICE_CONFIG_1 (0x00), write updated
            I2cTransaction::write_read(addr, vec![DEVICE_CONFIG_1], vec![0x00]),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0x0C]),
            // set_crc_enabled(true) -> read DEVICE_CONFIG_1 (0x00), write updated
            I2cTransaction::write_read(addr, vec![DEVICE_CONFIG_1], vec![0x0C]),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0x8C]),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);

        dev.set_xy_range(Range::Low).unwrap();
        assert_eq!(dev.config().xy_range, Range::Low);

        dev.set_averaging(ConversionAverage::Avg8x).unwrap();
        assert_eq!(dev.config().averaging, ConversionAverage::Avg8x);

        dev.set_crc_enabled(true).unwrap();
        assert!(dev.config().crc_enabled);

        dev.into_inner().done();
    }

    #[test]
    fn reconfigure_writes_all_config_registers_in_place() {
        let addr = 0x35;
        let cfg = Config {
            xy_range: Range::Low,
            z_range: Range::Low,
            averaging: ConversionAverage::Avg4x,
            power_noise: PowerNoiseMode::LowNoise,
            glitch_filter: true,
            crc_enabled: true,
            operating_mode: OperatingMode::ContinuousMeasure,
            channels: MagneticChannel::XYZ,
            angle_enabled: AngleEnable::XY,
            mag_tempco: MagneticTempCoefficient::NdBFe,
            gain_channel: GainChannel::Channel2,
            mag_gain_config: 0xAA,
            mag_offset_1: -10,
            mag_offset_2: 12,
            ..Config::default()
        };
        let expectations = [
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0xA8]),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_2, 0x1A]),
            I2cTransaction::write(addr, vec![SENSOR_CONFIG_1, 0x70]),
            I2cTransaction::write(addr, vec![SENSOR_CONFIG_2, 0x24]),
            I2cTransaction::write(addr, vec![T_CONFIG, 0x00]),
            I2cTransaction::write(addr, vec![MAG_GAIN_CONFIG, 0xAA]),
            I2cTransaction::write(addr, vec![MAG_OFFSET_CONFIG_1, 0xF6]),
            I2cTransaction::write(addr, vec![MAG_OFFSET_CONFIG_2, 0x0C]),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);

        dev.reconfigure(cfg).unwrap();
        assert_eq!(dev.config().xy_range, Range::Low);
        assert_eq!(dev.config().averaging, ConversionAverage::Avg4x);
        assert!(dev.config().crc_enabled);
        assert!(dev.config().glitch_filter);
        assert_eq!(dev.config().mag_tempco, MagneticTempCoefficient::NdBFe);
        assert_eq!(dev.config().gain_channel, GainChannel::Channel2);
        assert_eq!(dev.config().mag_gain_config, 0xAA);
        assert_eq!(dev.config().mag_offset_1, -10);
        assert_eq!(dev.config().mag_offset_2, 12);

        dev.into_inner().done();
    }

    #[test]
    fn crc8_read_write_and_angle_verification() {
        let addr = 0x35;

        let reg_read_crc = crate::crc::crc8(&[0x00, 0x01, 0x02, 0x03]);
        // Angle raw = 0x0B40 (180.0 deg = (0x0B40 >> 4) + (0x0B40 & 0xF)/16)
        let angle_msb = 0x0Bu8;
        let angle_lsb = 0x40u8;
        let angle_crc = crate::crc::crc8(&[angle_msb, angle_lsb, 0x10, 0x20]);

        let expectations = [
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_2, 0x02]),
            I2cTransaction::write_read(
                addr,
                vec![DEVICE_STATUS],
                vec![0x00, 0x01, 0x02, 0x03, reg_read_crc],
            ),
            I2cTransaction::write_read(
                addr,
                vec![ANGLE_RESULT_MSB],
                vec![angle_msb, angle_lsb, 0x10, 0x20, angle_crc],
            ),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);
        dev.config.crc_enabled = true;
        dev.config.angle_enabled = AngleEnable::XY;

        dev.write_register(DEVICE_CONFIG_2, 0x02).unwrap();
        assert_eq!(dev.read_register(DEVICE_STATUS).unwrap(), 0x00);
        let angle = dev.read_angle().unwrap();
        assert!((angle.degrees() - 180.0).abs() < 0.1);

        dev.into_inner().done();
    }

    #[test]
    fn crc8_mismatch_returns_error_on_corrupted_read() {
        let addr = 0x35;

        let good_reg_crc = crate::crc::crc8(&[0x00, 0x00, 0x00, 0x00]);
        let bad_reg_crc = good_reg_crc ^ 0xFF;

        let angle_msb = 0x0Bu8;
        let angle_lsb = 0x40u8;
        let good_angle_crc = crate::crc::crc8(&[angle_msb, angle_lsb, 0x00, 0x00]);
        let bad_angle_crc = good_angle_crc ^ 0x01;

        let expectations = [
            I2cTransaction::write_read(
                addr,
                vec![DEVICE_STATUS],
                vec![0x00, 0x00, 0x00, 0x00, bad_reg_crc],
            ),
            I2cTransaction::write_read(
                addr,
                vec![ANGLE_RESULT_MSB],
                vec![angle_msb, angle_lsb, 0x00, 0x00, bad_angle_crc],
            ),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);
        dev.config.crc_enabled = true;
        dev.config.angle_enabled = AngleEnable::XY;

        assert_eq!(
            dev.read_register(DEVICE_STATUS),
            Err(Error::CrcMismatch {
                expected: bad_reg_crc,
                computed: good_reg_crc,
            })
        );
        assert_eq!(
            dev.read_angle(),
            Err(Error::CrcMismatch {
                expected: bad_angle_crc,
                computed: good_angle_crc,
            })
        );

        dev.into_inner().done();
    }

    #[test]
    fn crc_enable_disable_transitions_match_silicon_state() {
        let addr = 0x35;

        let read_dc1_with_crc = crate::crc::crc8(&[0x8C, 0x00, 0x00, 0x00]);

        let expectations = [
            // false -> true: read without CRC, write without CRC
            I2cTransaction::write_read(addr, vec![DEVICE_CONFIG_1], vec![0x0C]),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0x8C]),
            // true -> false: read WITH CRC (4 data + 1 CRC), write without CRC
            I2cTransaction::write_read(
                addr,
                vec![DEVICE_CONFIG_1],
                vec![0x8C, 0x00, 0x00, 0x00, read_dc1_with_crc],
            ),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0x0C]),
            // Now CRC is disabled again: read without CRC
            I2cTransaction::write_read(addr, vec![DEVICE_CONFIG_1], vec![0x0C]),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);

        dev.set_crc_enabled(true).unwrap();
        assert!(dev.config().crc_enabled);

        dev.set_crc_enabled(false).unwrap();
        assert!(!dev.config().crc_enabled);

        assert_eq!(dev.read_register(DEVICE_CONFIG_1).unwrap(), 0x0C);

        dev.into_inner().done();
    }

    #[test]
    fn six_byte_magnetic_read_verifies_crc8_chunks() {
        let addr = 0x35;
        let c0 = crate::crc::crc8(&[0x40, 0x00, 0x00, 0x00]);
        let c1 = crate::crc::crc8(&[0x40, 0x00, 0x00, 0x00]);
        let bad_c1 = c1 ^ 0x01;

        let expectations = [
            I2cTransaction::write_read(
                addr,
                vec![X_MSB_RESULT],
                vec![0x40, 0x00, 0x00, 0x00, c0, 0x40, 0x00, 0x00, 0x00, c1],
            ),
            I2cTransaction::write_read(
                addr,
                vec![X_MSB_RESULT],
                vec![0x40, 0x00, 0x00, 0x00, c0, 0x40, 0x00, 0x00, 0x00, bad_c1],
            ),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);
        dev.config.crc_enabled = true;

        let mag = dev.read_magnetic().unwrap();
        assert!((mag.x - 40.0).abs() < 1e-3);
        assert!((mag.z - 40.0).abs() < 1e-3);

        assert_eq!(
            dev.read_magnetic(),
            Err(Error::CrcMismatch {
                expected: bad_c1,
                computed: c1,
            })
        );

        dev.into_inner().done();
    }

    #[test]
    fn short_frame_read_angle_and_stream_crc8() {
        let addr = 0x35;
        // 180.0 deg -> 0x0B40
        let c_16 = crate::crc::crc8(&[0x0B, 0x40, 0x00, 0x00]);
        // 8-bit MSB 0x0B -> (0x0B << 8) = 0x0B00 = 176.0 deg
        let c_8 = crate::crc::crc8(&[0x0B, 0x00, 0x00, 0x00]);
        let bad_c8 = c_8 ^ 0x55;

        let expectations = [
            I2cTransaction::read(addr, vec![0x0B, 0x40, 0x00, 0x00, c_16]),
            I2cTransaction::read(addr, vec![0x0B, 0x00, 0x00, 0x00, c_8]),
            I2cTransaction::read(addr, vec![0x0B, 0x00, 0x00, 0x00, bad_c8]),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);
        dev.config.crc_enabled = true;
        dev.config.angle_enabled = AngleEnable::XY;
        dev.read_mode = I2cReadMode::OneByte16Bit;

        let a16 = dev.read_angle().unwrap();
        assert!((a16.degrees() - 180.0).abs() < 0.1);

        dev.read_mode = I2cReadMode::OneByte8Bit;
        let a8 = dev.read_angle().unwrap();
        assert!((a8.degrees() - 176.0).abs() < 0.1);

        assert_eq!(
            dev.read_angle(),
            Err(Error::CrcMismatch {
                expected: bad_c8,
                computed: c_8,
            })
        );

        dev.into_inner().done();
    }

    #[test]
    fn live_tempco_and_gain_offset_setters() {
        let addr = 0x35;
        let expectations = [
            I2cTransaction::write_read(addr, vec![DEVICE_CONFIG_1], vec![0x00]),
            I2cTransaction::write(addr, vec![DEVICE_CONFIG_1, 0x20]),
            I2cTransaction::write_read(addr, vec![SENSOR_CONFIG_2], vec![0x04]),
            I2cTransaction::write(addr, vec![SENSOR_CONFIG_2, 0x14]),
            I2cTransaction::write(addr, vec![MAG_GAIN_CONFIG, 0xC0]),
            I2cTransaction::write(addr, vec![MAG_OFFSET_CONFIG_1, 0xFC]),
            I2cTransaction::write(addr, vec![MAG_OFFSET_CONFIG_2, 0x04]),
        ];
        let i2c = I2cMock::new(&expectations);
        let mut dev = Tmag5273::new_uninit(i2c, addr);

        dev.set_mag_tempco(MagneticTempCoefficient::NdBFe).unwrap();
        assert_eq!(dev.config().mag_tempco, MagneticTempCoefficient::NdBFe);

        dev.set_gain_offset(GainChannel::Channel1, 0xC0, -4, 4)
            .unwrap();
        assert_eq!(dev.config().gain_channel, GainChannel::Channel1);
        assert_eq!(dev.config().mag_gain_config, 0xC0);
        assert_eq!(dev.config().mag_offset_1, -4);
        assert_eq!(dev.config().mag_offset_2, 4);

        dev.into_inner().done();
    }
}
