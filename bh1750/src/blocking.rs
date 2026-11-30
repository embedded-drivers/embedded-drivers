//! Blocking API.

use embedded_hal::delay::DelayNs;

use crate::{ADDRESS, Config, DARK_THRESHOLD_LUX, Error, cmds, raw_to_lux};

/// BH1750 ambient light sensor.
pub struct BH1750<I2C: embedded_hal::i2c::I2c> {
    i2c: I2C,
    addr: u8,
    config: Config,
}

impl<I2C: embedded_hal::i2c::I2c> BH1750<I2C> {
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
    pub fn init(&mut self, config: Config, delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        self.config = config;
        self.power_on(delay)
    }

    /// Power the sensor on and restart the current measurement mode.
    ///
    /// Call this after [`BH1750::power_down`] to resume measuring.
    pub fn power_on(&mut self, mut delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[cmds::POWER_ON])?;
        self.i2c.write(self.addr, &[self.config.command()])?;
        delay.delay_ms(self.config.resolution.measurement_time_ms());
        Ok(())
    }

    /// Put the sensor into power-down mode.
    pub fn power_down(&mut self) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[cmds::POWER_DOWN])?;
        Ok(())
    }

    /// Read the raw 16-bit measurement.
    ///
    /// In one-time mode this starts a new measurement and waits for it. In
    /// continuous mode the `delay` argument is unused.
    pub fn read_raw(&mut self, mut delay: impl DelayNs) -> Result<u16, Error<I2C::Error>> {
        if !self.config.continuous {
            self.i2c.write(self.addr, &[self.config.command()])?;
            delay.delay_ms(self.config.resolution.measurement_time_ms());
        }

        let mut buf = [0u8; 2];
        self.i2c.read(self.addr, &mut buf)?;
        Ok(u16::from_be_bytes(buf))
    }

    /// Read the illuminance in lux.
    pub fn read_lux(&mut self, delay: impl DelayNs) -> Result<u16, Error<I2C::Error>> {
        Ok(raw_to_lux(self.read_raw(delay)?, self.config.resolution))
    }

    /// Return `true` when the illuminance is below [`DARK_THRESHOLD_LUX`].
    pub fn is_dark(&mut self, delay: impl DelayNs) -> Result<bool, Error<I2C::Error>> {
        Ok(self.read_lux(delay)? < DARK_THRESHOLD_LUX)
    }
}
