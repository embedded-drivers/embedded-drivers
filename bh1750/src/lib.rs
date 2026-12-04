//! Driver for the BH1750FVI ambient light sensor.
//!
//! The BH1750 has no register map: it is controlled with a short instruction
//! set and returns a 16-bit measurement, which converts to lux as `raw / 1.2`
//! (`raw / 2.4` in H-resolution mode2).
//!
//! This module contains the asynchronous driver. See [`blocking`] for the
//! blocking variant.
//!
//! The instruction set and timings follow the Rohm BH1750FVI datasheet
//! (No.11046EDT01).

#![cfg_attr(not(test), no_std)]

use embedded_hal_async::delay::DelayNs;

pub mod blocking;

/// Version of this crate, from its own manifest. Handy for `*_info` metrics.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Default 7-bit I2C address, selected by tying `ADDR` low.
pub const ADDRESS: u8 = 0x23;

/// Alternative 7-bit I2C address, selected by tying `ADDR` high.
pub const ADDRESS_ALT: u8 = 0x5C;

/// Instruction opcodes.
pub mod cmds {
    /// Power down the sensor.
    pub const POWER_DOWN: u8 = 0x00;
    /// Power on the sensor.
    pub const POWER_ON: u8 = 0x01;
    /// Reset the data register. This does not reset the sensor or change its
    /// measurement mode.
    pub const RESET: u8 = 0x07;

    /// Continuous measurement, high resolution (1 lx).
    pub const CONTINUOUS_H_RES: u8 = 0x10;
    /// Continuous measurement, high resolution 2 (0.5 lx).
    pub const CONTINUOUS_H_RES2: u8 = 0x11;
    /// Continuous measurement, low resolution (4 lx).
    pub const CONTINUOUS_L_RES: u8 = 0x13;

    /// One-time measurement, high resolution (1 lx).
    pub const ONE_TIME_H_RES: u8 = 0x20;
    /// One-time measurement, high resolution 2 (0.5 lx).
    pub const ONE_TIME_H_RES2: u8 = 0x21;
    /// One-time measurement, low resolution (4 lx).
    pub const ONE_TIME_L_RES: u8 = 0x23;
}

/// Errors returned by this driver.
#[derive(Debug)]
pub enum Error<E> {
    /// The I2C bus returned an error.
    Bus(E),
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Bus(error)
    }
}

/// Measurement resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Resolution {
    /// 1 lx resolution, 120 ms typical measurement time.
    #[default]
    High,
    /// 0.5 lx resolution, 120 ms typical measurement time.
    High2,
    /// 4 lx resolution, 16 ms typical measurement time.
    Low,
}

impl Resolution {
    /// Opcode bits that select this resolution.
    const fn code(self) -> u8 {
        match self {
            Resolution::High => 0x00,
            Resolution::High2 => 0x01,
            Resolution::Low => 0x03,
        }
    }

    /// Worst-case time from starting a measurement until the result is ready,
    /// in milliseconds.
    pub const fn measurement_time_ms(self) -> u32 {
        match self {
            Resolution::Low => 24,
            Resolution::High | Resolution::High2 => 180,
        }
    }
}

/// Measurement configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Keep measuring continuously (`true`, the default) or take one
    /// measurement per read (`false`).
    pub continuous: bool,
    /// Measurement resolution.
    pub resolution: Resolution,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            continuous: true,
            resolution: Resolution::High,
        }
    }
}

impl Config {
    /// The instruction byte for this configuration.
    const fn command(self) -> u8 {
        let base = if self.continuous {
            cmds::CONTINUOUS_H_RES
        } else {
            cmds::ONE_TIME_H_RES
        };
        base | self.resolution.code()
    }
}

/// Illuminance below which [`BH1750::is_dark`] reports darkness.
pub const DARK_THRESHOLD_LUX: u16 = 10;

/// Convert a raw reading to lux.
///
/// The datasheet gives `lux = raw / 1.2` for H-resolution and L-resolution
/// modes. H-resolution mode2 has twice the resolution, so its counts are
/// doubled and the scale is `lux = raw / 2.4`.
pub(crate) fn raw_to_lux(raw: u16, resolution: Resolution) -> u16 {
    let numerator = u32::from(raw) * 10;
    let denominator = match resolution {
        Resolution::High2 => 24,
        Resolution::High | Resolution::Low => 12,
    };

    ((numerator + denominator / 2) / denominator) as u16
}

/// BH1750 ambient light sensor.
pub struct BH1750<I2C: embedded_hal_async::i2c::I2c> {
    i2c: I2C,
    addr: u8,
    config: Config,
}

impl<I2C: embedded_hal_async::i2c::I2c> BH1750<I2C> {
    /// Create a driver for a sensor at `addr`.
    pub fn new(i2c: I2C, addr: u8) -> Self {
        Self {
            i2c,
            addr,
            config: Config::default(),
        }
    }

    /// Create a driver for a sensor at [`ADDRESS`].
    pub fn new_primary(i2c: I2C) -> Self {
        Self::new(i2c, ADDRESS)
    }

    /// Power the sensor on and start the configured measurement mode.
    pub async fn init(&mut self, config: Config, delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        self.config = config;
        self.power_on(delay).await
    }

    /// Power the sensor on and restart the current measurement mode.
    ///
    /// Call this after [`BH1750::power_down`] to resume measuring.
    pub async fn power_on(&mut self, mut delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[cmds::POWER_ON]).await?;
        self.i2c.write(self.addr, &[self.config.command()]).await?;
        delay.delay_ms(self.config.resolution.measurement_time_ms()).await;
        Ok(())
    }

    /// Put the sensor into power-down mode.
    pub async fn power_down(&mut self) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[cmds::POWER_DOWN]).await?;
        Ok(())
    }

    /// Read the raw 16-bit measurement.
    ///
    /// In one-time mode this starts a new measurement and waits for it. In
    /// continuous mode the `delay` argument is unused.
    pub async fn read_raw(&mut self, mut delay: impl DelayNs) -> Result<u16, Error<I2C::Error>> {
        if !self.config.continuous {
            self.i2c.write(self.addr, &[self.config.command()]).await?;
            delay.delay_ms(self.config.resolution.measurement_time_ms()).await;
        }

        let mut buf = [0u8; 2];
        self.i2c.read(self.addr, &mut buf).await?;
        Ok(u16::from_be_bytes(buf))
    }

    /// Read the illuminance in lux.
    pub async fn read_lux(&mut self, delay: impl DelayNs) -> Result<u16, Error<I2C::Error>> {
        Ok(raw_to_lux(self.read_raw(delay).await?, self.config.resolution))
    }

    /// Return `true` when the illuminance is below [`DARK_THRESHOLD_LUX`].
    pub async fn is_dark(&mut self, delay: impl DelayNs) -> Result<bool, Error<I2C::Error>> {
        Ok(self.read_lux(delay).await? < DARK_THRESHOLD_LUX)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_commands_match_datasheet() {
        let continuous = |resolution| Config {
            continuous: true,
            resolution,
        };
        let one_time = |resolution| Config {
            continuous: false,
            resolution,
        };

        assert_eq!(continuous(Resolution::High).command(), 0x10);
        assert_eq!(continuous(Resolution::High2).command(), 0x11);
        assert_eq!(continuous(Resolution::Low).command(), 0x13);
        assert_eq!(one_time(Resolution::High).command(), 0x20);
        assert_eq!(one_time(Resolution::High2).command(), 0x21);
        assert_eq!(one_time(Resolution::Low).command(), 0x23);
    }

    #[test]
    fn raw_to_lux_uses_datasheet_scale() {
        assert_eq!(raw_to_lux(0, Resolution::High), 0);
        assert_eq!(raw_to_lux(12, Resolution::High), 10);
        assert_eq!(raw_to_lux(1200, Resolution::High), 1000);
        assert_eq!(raw_to_lux(u16::MAX, Resolution::High), 54_613);

        // H-resolution mode2 counts twice as fast for the same illuminance.
        assert_eq!(raw_to_lux(1200, Resolution::High2), 500);
        assert_eq!(raw_to_lux(2400, Resolution::High2), 1000);
        assert_eq!(raw_to_lux(u16::MAX, Resolution::High2), 27_306);

        // L-resolution mode uses the same scale as H-resolution mode.
        assert_eq!(raw_to_lux(1200, Resolution::Low), 1000);
    }

    #[test]
    fn default_config_is_continuous_high_resolution() {
        let config = Config::default();
        assert!(config.continuous);
        assert_eq!(config.resolution, Resolution::High);
    }
}
