//! # asynch — Asynchronous I2C Driver Implementation
//!
//! Provides non-blocking driver operations over `embedded_hal_async::i2c::I2c`.

use embedded_hal_async::i2c::I2c;

use super::{Tmag5273, Tmag5273Builder};
use crate::angle::Angle;
use crate::error::Error;
use crate::magnetic::MagneticField3D;
use crate::registers::*;
use crate::types::*;

impl<I2C: I2c> Tmag5273Builder<I2C> {
    /// Build and initialize the sensor asynchronously.
    ///
    /// Verifies manufacturer ID `0x5449`, verifies device variant version,
    /// clears power-on-reset and latched fault flags, and writes configuration registers.
    pub async fn build_async(mut self) -> Result<Tmag5273<I2C>, Error<I2C::Error>> {
        // 1. Verify manufacturer ID (0x5449)
        let mut mfg_buf = [0u8; 2];
        self.i2c
            .write_read(self.address, &[MANUFACTURER_ID_LSB], &mut mfg_buf)
            .await
            .map_err(Error::I2c)?;
        let mfg_id = u16::from_le_bytes(mfg_buf);
        if mfg_id != 0x5449 {
            return Err(Error::InvalidManufacturerId(mfg_id));
        }

        // 2. Verify device ID version
        let mut dev_id = [0u8; 1];
        self.i2c
            .write_read(self.address, &[DEVICE_ID], &mut dev_id)
            .await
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
            .await
            .map_err(Error::I2c)?;
        self.i2c
            .write(self.address, &[DEVICE_STATUS, FAULT_CLEAR_MASK])
            .await
            .map_err(Error::I2c)?;

        // 4. Configure device registers via shared reconfigure_async()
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
        dev.reconfigure_async(config).await?;
        Ok(dev)
    }
}

impl<I2C: I2c> Tmag5273<I2C> {
    /// Initialize a new TMAG5273 sensor asynchronously using default configuration.
    pub async fn new_async(i2c: I2C, address: u8) -> Result<Self, Error<I2C::Error>> {
        Self::builder(i2c, address).build_async().await
    }

    /// Write a single register byte asynchronously.
    #[inline]
    pub async fn write_register_async(
        &mut self,
        register: u8,
        value: u8,
    ) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.address, &[register, value])
            .await
            .map_err(Error::I2c)
    }

    /// Read a single register byte asynchronously.
    #[inline]
    pub async fn read_register_async(&mut self, register: u8) -> Result<u8, Error<I2C::Error>> {
        let mut buf = [0u8; 1];
        self.read_registers_async(register, &mut buf).await?;
        Ok(buf[0])
    }

    /// Read multiple contiguous register bytes starting at `register` asynchronously.
    ///
    /// When `crc_enabled` is `true`, verifies CRC-8 after every 4 data bytes.
    #[inline]
    pub async fn read_registers_async(
        &mut self,
        register: u8,
        buf: &mut [u8],
    ) -> Result<(), Error<I2C::Error>> {
        if buf.is_empty() {
            return Ok(());
        }
        if self.config.crc_enabled && buf.len() <= 32 {
            let num_chunks = (buf.len() + 3) / 4;
            let wire_len = num_chunks * 5;
            let mut tmp = [0u8; 40];
            self.i2c
                .write_read(self.address, &[register], &mut tmp[..wire_len])
                .await
                .map_err(Error::I2c)?;
            crate::crc::verify_and_unpack_chunks(&tmp[..wire_len], buf)
                .map_err(|(expected, computed)| Error::CrcMismatch { expected, computed })
        } else {
            self.i2c
                .write_read(self.address, &[register], buf)
                .await
                .map_err(Error::I2c)
        }
    }

    /// Execute an asynchronous 1-byte fast stream read directly without sending a register address byte.
    ///
    /// When `crc_enabled` is `true`, verifies CRC-8 after every 4 data bytes.
    #[inline]
    pub async fn read_stream_async(&mut self, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        if buf.is_empty() {
            return Ok(());
        }
        if self.config.crc_enabled && buf.len() <= 32 {
            let num_chunks = (buf.len() + 3) / 4;
            let wire_len = num_chunks * 5;
            let mut tmp = [0u8; 40];
            self.i2c
                .read(self.address, &mut tmp[..wire_len])
                .await
                .map_err(Error::I2c)?;
            crate::crc::verify_and_unpack_chunks(&tmp[..wire_len], buf)
                .map_err(|(expected, computed)| Error::CrcMismatch { expected, computed })
        } else {
            self.i2c.read(self.address, buf).await.map_err(Error::I2c)
        }
    }

    /// Clear the latched Power-On-Reset (POR) flag in `CONV_STATUS` (0x18) asynchronously.
    #[inline]
    pub async fn clear_por_async(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_register_async(CONV_STATUS, POR_MASK).await
    }

    /// Clear all latched fault flags in `DEVICE_STATUS` (0x1C) asynchronously.
    #[inline]
    pub async fn clear_faults_async(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_register_async(DEVICE_STATUS, FAULT_CLEAR_MASK)
            .await
    }

    /// Read and decode device status asynchronously (`DEVICE_STATUS`, 0x1C).
    pub async fn read_status_async(&mut self) -> Result<DeviceStatus, Error<I2C::Error>> {
        let val = self.read_register_async(DEVICE_STATUS).await?;
        Ok(DeviceStatus::from_raw(val))
    }

    /// Read and decode conversion status asynchronously (`CONV_STATUS`, 0x18).
    pub async fn read_conv_status_async(&mut self) -> Result<ConversionStatus, Error<I2C::Error>> {
        let val = self.read_register_async(CONV_STATUS).await?;
        Ok(ConversionStatus::from_raw(val))
    }

    /// Read the hardware CORDIC angle asynchronously.
    ///
    /// Supports `I2cReadMode::Standard`, `I2cReadMode::OneByte16Bit`, and `I2cReadMode::OneByte8Bit`.
    pub async fn read_angle_async(&mut self) -> Result<Angle, Error<I2C::Error>> {
        if self.config.angle_enabled == AngleEnable::None {
            return Err(Error::AngleNotEnabled);
        }
        let (raw, msb) = match self.read_mode {
            I2cReadMode::Standard => {
                let mut buf = [0u8; 2];
                self.read_registers_async(ANGLE_RESULT_MSB, &mut buf).await?;
                (u16::from_be_bytes(buf), buf[0])
            }
            I2cReadMode::OneByte16Bit => {
                let mut buf = [0u8; 2];
                self.read_stream_async(&mut buf).await?;
                (u16::from_be_bytes(buf), buf[0])
            }
            I2cReadMode::OneByte8Bit => {
                let mut buf = [0u8; 1];
                self.read_stream_async(&mut buf).await?;
                ((buf[0] as u16) << 8, buf[0])
            }
        };
        Angle::from_raw(raw).ok_or(Error::InvalidRegisterValue {
            register: ANGLE_RESULT_MSB,
            value: msb,
        })
    }

    /// Read synchronous 3D magnetic flux density vector $[B_x, B_y, B_z]$ via a 6-byte burst read asynchronously.
    pub async fn read_magnetic_async(&mut self) -> Result<MagneticField3D, Error<I2C::Error>> {
        let mut buf = [0u8; 6];
        self.read_registers_async(X_MSB_RESULT, &mut buf).await?;
        let raw_x = i16::from_be_bytes([buf[0], buf[1]]);
        let raw_y = i16::from_be_bytes([buf[2], buf[3]]);
        let raw_z = i16::from_be_bytes([buf[4], buf[5]]);

        let range_xy = self.variant.range_value(self.config.xy_range);
        let range_z = self.variant.range_value(self.config.z_range);

        Ok(MagneticField3D::from_raw_16bit(
            raw_x, raw_y, raw_z, range_xy, range_z,
        ))
    }

    /// Read magnetic field using fast 8-bit MSB reading mode asynchronously.
    pub async fn read_magnetic_8bit_async(&mut self) -> Result<MagneticField3D, Error<I2C::Error>> {
        let range_xy = self.variant.range_value(self.config.xy_range);
        let range_z = self.variant.range_value(self.config.z_range);

        if self.read_mode == I2cReadMode::OneByte8Bit {
            let mut buf = [0u8; 4];
            self.read_stream_async(&mut buf).await?;
            Ok(MagneticField3D::from_raw_8bit(
                buf[0] as i8,
                buf[1] as i8,
                buf[2] as i8,
                range_xy,
                range_z,
            ))
        } else {
            let raw_x = self.read_register_async(X_MSB_RESULT).await? as i8;
            let raw_y = self.read_register_async(Y_MSB_RESULT).await? as i8;
            let raw_z = self.read_register_async(Z_MSB_RESULT).await? as i8;
            Ok(MagneticField3D::from_raw_8bit(
                raw_x, raw_y, raw_z, range_xy, range_z,
            ))
        }
    }

    /// Read temperature in degrees Celsius asynchronously.
    pub async fn read_temperature_async(&mut self) -> Result<f32, Error<I2C::Error>> {
        let mut buf = [0u8; 2];
        self.read_registers_async(T_MSB_RESULT, &mut buf).await?;
        let raw = i16::from_be_bytes(buf);
        let temp = 25.0 + ((raw as f32) - 17508.0) / 60.1;
        Ok(temp)
    }

    /// Update I2C read mode in `DEVICE_CONFIG_1` asynchronously.
    pub async fn set_read_mode_async(&mut self, mode: I2cReadMode) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register_async(DEVICE_CONFIG_1).await?;
        let updated = insert(current, I2C_RD_MASK, I2C_RD_SHIFT, mode as u8);
        self.write_register_async(DEVICE_CONFIG_1, updated).await?;
        self.read_mode = mode;
        self.config.read_mode = mode;
        Ok(())
    }

    /// Update device operating mode in `DEVICE_CONFIG_2` asynchronously.
    pub async fn set_operating_mode_async(&mut self, mode: OperatingMode) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register_async(DEVICE_CONFIG_2).await?;
        let updated = insert(current, OPERATING_MODE_MASK, OPERATING_MODE_SHIFT, mode as u8);
        self.write_register_async(DEVICE_CONFIG_2, updated).await?;
        self.config.operating_mode = mode;
        Ok(())
    }

    /// Update magnetic temperature compensation (`MAG_TEMPCO`) in `DEVICE_CONFIG_1` asynchronously.
    pub async fn set_mag_tempco_async(
        &mut self,
        tempco: MagneticTempCoefficient,
    ) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register_async(DEVICE_CONFIG_1).await?;
        let updated = insert(current, MAG_TEMPCO_MASK, MAG_TEMPCO_SHIFT, tempco as u8);
        self.write_register_async(DEVICE_CONFIG_1, updated).await?;
        self.config.mag_tempco = tempco;
        Ok(())
    }

    /// Update volatile gain channel (`SENSOR_CONFIG_2[5:4]`) and gain/offset calibration
    /// registers (`0x09..=0x0B`) asynchronously.
    pub async fn set_gain_offset_async(
        &mut self,
        channel: GainChannel,
        gain: u8,
        offset_1: i8,
        offset_2: i8,
    ) -> Result<(), Error<I2C::Error>> {
        let current = self.read_register_async(SENSOR_CONFIG_2).await?;
        let updated = insert(current, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, channel as u8);
        self.write_register_async(SENSOR_CONFIG_2, updated).await?;
        self.write_register_async(MAG_GAIN_CONFIG, gain).await?;
        self.write_register_async(MAG_OFFSET_CONFIG_1, offset_1 as u8)
            .await?;
        self.write_register_async(MAG_OFFSET_CONFIG_2, offset_2 as u8)
            .await?;
        self.config.gain_channel = channel;
        self.config.mag_gain_config = gain;
        self.config.mag_offset_1 = offset_1;
        self.config.mag_offset_2 = offset_2;
        Ok(())
    }

    /// Reconfigure all device configuration registers in-place asynchronously.
    pub async fn reconfigure_async(&mut self, cfg: Config) -> Result<(), Error<I2C::Error>> {
        // DEVICE_CONFIG_1
        let mut dc1 = 0u8;
        if cfg.crc_enabled {
            dc1 |= CRC_EN_MASK;
        }
        dc1 = insert(dc1, MAG_TEMPCO_MASK, MAG_TEMPCO_SHIFT, cfg.mag_tempco as u8);
        dc1 = insert(dc1, CONV_AVG_MASK, CONV_AVG_SHIFT, cfg.averaging as u8);
        dc1 = insert(dc1, I2C_RD_MASK, I2C_RD_SHIFT, cfg.read_mode as u8);
        self.write_register_async(DEVICE_CONFIG_1, dc1).await?;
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
        self.write_register_async(DEVICE_CONFIG_2, dc2).await?;

        // SENSOR_CONFIG_1
        let sc1 = insert(0, MAG_CH_EN_MASK, MAG_CH_EN_SHIFT, cfg.channels as u8);
        self.write_register_async(SENSOR_CONFIG_1, sc1).await?;

        // SENSOR_CONFIG_2
        let mut sc2 = 0u8;
        sc2 = insert(sc2, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, cfg.gain_channel as u8);
        sc2 = insert(sc2, ANGLE_EN_MASK, ANGLE_EN_SHIFT, cfg.angle_enabled as u8);
        sc2 = insert(sc2, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, cfg.xy_range as u8);
        sc2 = insert(sc2, Z_RANGE_MASK, Z_RANGE_SHIFT, cfg.z_range as u8);
        self.write_register_async(SENSOR_CONFIG_2, sc2).await?;

        // T_CONFIG
        let tc = if cfg.temp_enabled { T_CH_EN_MASK } else { 0 };
        self.write_register_async(T_CONFIG, tc).await?;

        // Volatile gain & offset calibration (0x09..=0x0B)
        self.write_register_async(MAG_GAIN_CONFIG, cfg.mag_gain_config)
            .await?;
        self.write_register_async(MAG_OFFSET_CONFIG_1, cfg.mag_offset_1 as u8)
            .await?;
        self.write_register_async(MAG_OFFSET_CONFIG_2, cfg.mag_offset_2 as u8)
            .await?;

        self.config = cfg;
        self.read_mode = cfg.read_mode;
        self.variant = cfg.variant;
        Ok(())
    }

    /// Update the internal CORDIC angle plane (`ANGLE_EN` in `SENSOR_CONFIG_2`) asynchronously.
    pub async fn set_angle_enabled_async(
        &mut self,
        angle: AngleEnable,
    ) -> Result<(), Error<I2C::Error>> {
        let mut sc2 = 0u8;
        sc2 = insert(sc2, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, self.config.gain_channel as u8);
        sc2 = insert(sc2, ANGLE_EN_MASK, ANGLE_EN_SHIFT, angle as u8);
        sc2 = insert(sc2, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, self.config.xy_range as u8);
        sc2 = insert(sc2, Z_RANGE_MASK, Z_RANGE_SHIFT, self.config.z_range as u8);
        self.write_register_async(SENSOR_CONFIG_2, sc2).await?;
        self.config.angle_enabled = angle;
        Ok(())
    }

    /// Update both X/Y and Z axis magnetic measurement ranges in `SENSOR_CONFIG_2` (0x03)
    /// asynchronously without rewriting other registers.
    pub async fn set_ranges_async(
        &mut self,
        xy: Range,
        z: Range,
    ) -> Result<(), Error<I2C::Error>> {
        let mut sc2 = 0u8;
        sc2 = insert(sc2, MAG_GAIN_CH_MASK, MAG_GAIN_CH_SHIFT, self.config.gain_channel as u8);
        sc2 = insert(sc2, ANGLE_EN_MASK, ANGLE_EN_SHIFT, self.config.angle_enabled as u8);
        sc2 = insert(sc2, X_Y_RANGE_MASK, X_Y_RANGE_SHIFT, xy as u8);
        sc2 = insert(sc2, Z_RANGE_MASK, Z_RANGE_SHIFT, z as u8);
        self.write_register_async(SENSOR_CONFIG_2, sc2).await?;
        self.config.xy_range = xy;
        self.config.z_range = z;
        Ok(())
    }
}
