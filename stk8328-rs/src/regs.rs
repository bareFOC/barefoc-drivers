//! Register map and constants for the Sensortek STK8328 3-axis accelerometer.

/// Default 7-bit I2C address when SA0/SDO is pulled low (`0x18`).
pub const I2C_ADDR_LOW: u8 = 0x18;
/// Alternate 7-bit I2C address when SA0/SDO is pulled high (`0x19`).
pub const I2C_ADDR_HIGH: u8 = 0x19;

/// Chip ID register (`CHIPID`, `0x00`).
pub const REG_CHIPID: u8 = 0x00;
/// Expected `CHIPID` value for STK8328 (`0x2A`).
pub const WHO_AM_I_STK8328: u8 = 0x2A;

/// X-axis LSB output register (`XOUT1`, `0x02`).
pub const REG_XOUT1: u8 = 0x02;
/// X-axis MSB output register (`XOUT2`, `0x03`).
pub const REG_XOUT2: u8 = 0x03;
/// Y-axis LSB output register (`YOUT1`, `0x04`).
pub const REG_YOUT1: u8 = 0x04;
/// Y-axis MSB output register (`YOUT2`, `0x05`).
pub const REG_YOUT2: u8 = 0x05;
/// Z-axis LSB output register (`ZOUT1`, `0x06`).
pub const REG_ZOUT1: u8 = 0x06;
/// Z-axis MSB output register (`ZOUT2`, `0x07`).
pub const REG_ZOUT2: u8 = 0x07;

/// Full-scale range selection register (`RANGESEL`, `0x0F`).
pub const REG_RANGESEL: u8 = 0x0F;
/// Bandwidth / ODR selection register (`BWSEL`, `0x10`).
pub const REG_BWSEL: u8 = 0x10;
/// Power mode register (`POWMODE`, `0x11`).
pub const REG_POWMODE: u8 = 0x11;
/// Soft reset register (`SWRST`, `0x14`).
pub const REG_SWRST: u8 = 0x14;
/// Soft reset magic byte (`0xB6`).
pub const SWRST_VALUE: u8 = 0xB6;

/// `POWMODE` value for normal active measurement mode (`0x00`).
pub const POWMODE_NORMAL: u8 = 0x00;

/// Supported accelerometer full-scale ranges in ±g.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AccelRange {
    /// ±2g (`RANGESEL = 0x03`).
    G2,
    /// ±4g (`RANGESEL = 0x05`).
    #[default]
    G4,
    /// ±8g (`RANGESEL = 0x08`).
    G8,
    /// ±16g (`RANGESEL = 0x0C`).
    G16,
}

impl AccelRange {
    /// Snap an arbitrary requested range (in ±g) to the nearest supported hardware step.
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

    /// `RANGESEL` register encoding.
    pub const fn reg_value(self) -> u8 {
        match self {
            Self::G2 => 0x03,
            Self::G4 => 0x05,
            Self::G8 => 0x08,
            Self::G16 => 0x0C,
        }
    }

    /// Scale factor in g per 12-bit signed LSB (`range_g / 2048.0`).
    pub const fn g_per_lsb(self) -> f32 {
        match self {
            Self::G2 => 2.0 / 2048.0,
            Self::G4 => 4.0 / 2048.0,
            Self::G8 => 8.0 / 2048.0,
            Self::G16 => 16.0 / 2048.0,
        }
    }
}

/// Supported ODR / bandwidth steps (`BWSEL`, `0x10`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Odr {
    /// ~15 Hz ODR (`BWSEL = 0x08`, 7.81 Hz BW).
    Hz15,
    /// ~31 Hz ODR (`BWSEL = 0x09`, 15.63 Hz BW).
    Hz31,
    /// ~62 Hz ODR (`BWSEL = 0x0A`, 31.25 Hz BW).
    Hz62,
    /// ~125 Hz ODR (`BWSEL = 0x0B`, 62.5 Hz BW).
    #[default]
    Hz125,
    /// ~250 Hz ODR (`BWSEL = 0x0C`, 125 Hz BW).
    Hz250,
    /// ~500 Hz ODR (`BWSEL = 0x0D`, 250 Hz BW).
    Hz500,
    /// ~1000 Hz ODR (`BWSEL = 0x0E`, 500 Hz BW).
    Hz1000,
}

impl Odr {
    /// Snap an arbitrary requested ODR (in Hz) to the nearest supported hardware step.
    pub const fn snap_hz(requested_hz: u16) -> Self {
        if requested_hz <= 23 {
            Self::Hz15
        } else if requested_hz <= 46 {
            Self::Hz31
        } else if requested_hz <= 93 {
            Self::Hz62
        } else if requested_hz <= 187 {
            Self::Hz125
        } else if requested_hz <= 375 {
            Self::Hz250
        } else if requested_hz <= 750 {
            Self::Hz500
        } else {
            Self::Hz1000
        }
    }

    /// Effective ODR in Hz.
    pub const fn as_hz(self) -> u16 {
        match self {
            Self::Hz15 => 15,
            Self::Hz31 => 31,
            Self::Hz62 => 62,
            Self::Hz125 => 125,
            Self::Hz250 => 250,
            Self::Hz500 => 500,
            Self::Hz1000 => 1000,
        }
    }

    /// `BWSEL` register encoding.
    pub const fn reg_value(self) -> u8 {
        match self {
            Self::Hz15 => 0x08,
            Self::Hz31 => 0x09,
            Self::Hz62 => 0x0A,
            Self::Hz125 => 0x0B,
            Self::Hz250 => 0x0C,
            Self::Hz500 => 0x0D,
            Self::Hz1000 => 0x0E,
        }
    }
}
