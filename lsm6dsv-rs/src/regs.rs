//! Register map and constants for the ST LSM6DSV 6-axis IMU.

/// Default 7-bit I2C address when SA0/SDO is pulled low (`0x6A`).
pub const I2C_ADDR_LOW: u8 = 0x6A;
/// Alternate 7-bit I2C address when SA0/SDO is pulled high (`0x6B`).
pub const I2C_ADDR_HIGH: u8 = 0x6B;

/// Device identification register (`WHO_AM_I`, `0x0F`).
pub const REG_WHO_AM_I: u8 = 0x0F;
/// Expected `WHO_AM_I` value for LSM6DSV (`0x70`).
pub const WHO_AM_I_LSM6DSV: u8 = 0x70;

/// Accelerometer control register 1 (`CTRL1`, `0x10`).
pub const REG_CTRL1: u8 = 0x10;
/// Gyroscope control register 2 (`CTRL2`, `0x11`).
pub const REG_CTRL2: u8 = 0x11;
/// General control register 3 (`CTRL3`, `0x12`).
pub const REG_CTRL3: u8 = 0x12;
/// `CTRL3` default: `BDU` (bit 6) | `IF_INC` (bit 2) = `0x44`.
pub const CTRL3_BDU_IF_INC: u8 = 0x44;
/// `CTRL3` software reset bit (`SW_RESET`, bit 0).
pub const CTRL3_SW_RESET: u8 = 0x01;
/// Gyroscope full-scale control register (`CTRL6`, `0x15`).
pub const REG_CTRL6: u8 = 0x15;
/// Accelerometer full-scale control register (`CTRL8`, `0x17`).
pub const REG_CTRL8: u8 = 0x17;

/// Data-ready status register (`STATUS_REG`, `0x1E`).
pub const REG_STATUS_REG: u8 = 0x1E;
/// First byte of contiguous 14-byte output burst (`OUT_TEMP_L`, `0x20`).
pub const REG_OUT_TEMP_L: u8 = 0x20;
/// First byte of gyroscope output registers (`OUTX_L_G`, `0x22`).
pub const REG_OUTX_L_G: u8 = 0x22;
/// First byte of accelerometer output registers (`OUTX_L_A`, `0x28`).
pub const REG_OUTX_L_A: u8 = 0x28;

/// Tap source register (`TAP_SRC`, `0x46`).
pub const REG_TAP_SRC: u8 = 0x46;
/// `TAP_SRC` single-tap event bit (`0x20`).
pub const TAP_SRC_SINGLE_TAP: u8 = 1 << 5;
/// `TAP_SRC` double-tap event bit (`0x10`).
pub const TAP_SRC_DOUBLE_TAP: u8 = 1 << 4;

/// Tap configuration register 0 (`TAP_CFG0`, `0x56`).
pub const REG_TAP_CFG0: u8 = 0x56;
/// Enable X/Y/Z axis tap detection (`TAP_X_EN | TAP_Y_EN | TAP_Z_EN`).
pub const TAP_CFG0_XYZ_EN: u8 = 0x0E;
/// Tap configuration register 1 (`TAP_CFG1`, `0x57`).
pub const REG_TAP_CFG1: u8 = 0x57;
/// Tap configuration register 2 (`TAP_CFG2`, `0x58`).
pub const REG_TAP_CFG2: u8 = 0x58;
/// Tap threshold register (`TAP_THS_6D`, `0x59`).
pub const REG_TAP_THS_6D: u8 = 0x59;
/// Tap duration register (`TAP_DUR`, `0x5A`).
pub const REG_TAP_DUR: u8 = 0x5A;
/// Wake-up / single-double tap enable register (`WAKE_UP_THS`, `0x5B`).
pub const REG_WAKE_UP_THS: u8 = 0x5B;
/// Enable both single- and double-tap detection (`SINGLE_DOUBLE_TAP`, bit 7).
pub const WAKE_UP_THS_SINGLE_DOUBLE_TAP: u8 = 1 << 7;

/// Supported accelerometer full-scale ranges in ±g.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AccelRange {
    /// ±2g (`0.061` mg/LSB).
    G2,
    /// ±4g (`0.122` mg/LSB).
    #[default]
    G4,
    /// ±8g (`0.244` mg/LSB).
    G8,
    /// ±16g (`0.488` mg/LSB).
    G16,
}

impl AccelRange {
    /// Snap a requested range (in ±g) to the nearest supported hardware step.
    pub const fn snap_g(requested_g: u8) -> Self {
        if requested_g <= 3 {
            Self::G2
        } else if requested_g <= 6 {
            Self::G4
        } else if requested_g <= 12 {
            Self::G8
        } else {
            Self::G16
        }
    }

    /// Range value in ±g.
    pub const fn as_g(self) -> u8 {
        match self {
            Self::G2 => 2,
            Self::G4 => 4,
            Self::G8 => 8,
            Self::G16 => 16,
        }
    }

    /// `CTRL8.FS_XL[1:0]` encoding.
    pub const fn reg_value(self) -> u8 {
        match self {
            Self::G2 => 0x00,
            Self::G4 => 0x01,
            Self::G8 => 0x02,
            Self::G16 => 0x03,
        }
    }

    /// Sensitivity in mg/LSB.
    pub const fn mg_per_lsb(self) -> f32 {
        match self {
            Self::G2 => 0.061,
            Self::G4 => 0.122,
            Self::G8 => 0.244,
            Self::G16 => 0.488,
        }
    }
}

/// Supported gyroscope full-scale ranges in ±dps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GyroRange {
    /// ±125 dps (`4.375` mdps/LSB).
    Dps125,
    /// ±250 dps (`8.75` mdps/LSB).
    Dps250,
    /// ±500 dps (`17.50` mdps/LSB).
    #[default]
    Dps500,
    /// ±1000 dps (`35.0` mdps/LSB).
    Dps1000,
    /// ±2000 dps (`70.0` mdps/LSB).
    Dps2000,
    /// ±4000 dps (`140.0` mdps/LSB).
    Dps4000,
}

impl GyroRange {
    /// Snap a requested range (in ±dps) to the nearest supported hardware step.
    pub const fn snap_dps(requested_dps: u16) -> Self {
        if requested_dps <= 187 {
            Self::Dps125
        } else if requested_dps <= 375 {
            Self::Dps250
        } else if requested_dps <= 750 {
            Self::Dps500
        } else if requested_dps <= 1500 {
            Self::Dps1000
        } else if requested_dps <= 3000 {
            Self::Dps2000
        } else {
            Self::Dps4000
        }
    }

    /// Range value in ±dps.
    pub const fn as_dps(self) -> u16 {
        match self {
            Self::Dps125 => 125,
            Self::Dps250 => 250,
            Self::Dps500 => 500,
            Self::Dps1000 => 1000,
            Self::Dps2000 => 2000,
            Self::Dps4000 => 4000,
        }
    }

    /// `CTRL6.FS_G[3:0]` encoding.
    pub const fn reg_value(self) -> u8 {
        match self {
            Self::Dps125 => 0x00,
            Self::Dps250 => 0x01,
            Self::Dps500 => 0x02,
            Self::Dps1000 => 0x03,
            Self::Dps2000 => 0x04,
            Self::Dps4000 => 0x0C,
        }
    }

    /// Sensitivity in mdps/LSB.
    pub const fn mdps_per_lsb(self) -> f32 {
        match self {
            Self::Dps125 => 4.375,
            Self::Dps250 => 8.75,
            Self::Dps500 => 17.50,
            Self::Dps1000 => 35.0,
            Self::Dps2000 => 70.0,
            Self::Dps4000 => 140.0,
        }
    }
}

/// Supported common output data rates for both accel (`CTRL1`) and gyro (`CTRL2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Odr {
    /// Power-down (`0x00`).
    PowerDown,
    /// 15 Hz (`0x03`).
    Hz15,
    /// 30 Hz (`0x04`).
    Hz30,
    /// 60 Hz (`0x05`).
    Hz60,
    /// 120 Hz (`0x06`).
    #[default]
    Hz120,
    /// 240 Hz (`0x07`).
    Hz240,
    /// 480 Hz (`0x08`).
    Hz480,
    /// 960 Hz (`0x09`).
    Hz960,
    /// 1920 Hz (`0x0A`).
    Hz1920,
    /// 3840 Hz (`0x0B`).
    Hz3840,
}

impl Odr {
    /// Snap a requested ODR (in Hz) to the nearest supported hardware step.
    pub const fn snap_hz(requested_hz: u16) -> Self {
        if requested_hz == 0 {
            Self::PowerDown
        } else if requested_hz <= 22 {
            Self::Hz15
        } else if requested_hz <= 45 {
            Self::Hz30
        } else if requested_hz <= 90 {
            Self::Hz60
        } else if requested_hz <= 180 {
            Self::Hz120
        } else if requested_hz <= 360 {
            Self::Hz240
        } else if requested_hz <= 720 {
            Self::Hz480
        } else if requested_hz <= 1440 {
            Self::Hz960
        } else if requested_hz <= 2880 {
            Self::Hz1920
        } else {
            Self::Hz3840
        }
    }

    /// Effective ODR in Hz.
    pub const fn as_hz(self) -> u16 {
        match self {
            Self::PowerDown => 0,
            Self::Hz15 => 15,
            Self::Hz30 => 30,
            Self::Hz60 => 60,
            Self::Hz120 => 120,
            Self::Hz240 => 240,
            Self::Hz480 => 480,
            Self::Hz960 => 960,
            Self::Hz1920 => 1920,
            Self::Hz3840 => 3840,
        }
    }

    /// `CTRL1` / `CTRL2` ODR nibble (`[3:0]`, high-performance mode `[6:4] = 0`).
    pub const fn reg_value(self) -> u8 {
        match self {
            Self::PowerDown => 0x00,
            Self::Hz15 => 0x03,
            Self::Hz30 => 0x04,
            Self::Hz60 => 0x05,
            Self::Hz120 => 0x06,
            Self::Hz240 => 0x07,
            Self::Hz480 => 0x08,
            Self::Hz960 => 0x09,
            Self::Hz1920 => 0x0A,
            Self::Hz3840 => 0x0B,
        }
    }
}
