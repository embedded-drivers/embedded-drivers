//! Blocking API.

use embedded_hal::delay::DelayNs;

use crate::{ADDRESS, CHIP_ID, Config, Error, block_command, byte_command, init_writes, lux_from_channels, regs};

/// APDS9930 ambient light and proximity sensor.
pub struct APDS9930<I2C: embedded_hal::i2c::I2c> {
    i2c: I2C,
    addr: u8,
    config: Config,
}

impl<I2C: embedded_hal::i2c::I2c> APDS9930<I2C> {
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

    /// Verify the device ID, apply `config` and start measuring.
    pub fn init(&mut self, config: Config, mut delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        // The device needs 4.5 ms after power-on before it accepts commands.
        delay.delay_ms(5);

        if self.read_reg(regs::ID)? != CHIP_ID {
            return Err(Error::InvalidDevice);
        }

        for (reg, value) in init_writes(&config) {
            self.write_reg(reg, value)?;
        }

        // The state machine runs proximity, the wait timer and then ALS, so
        // the first ALS result does not appear until a full cycle has passed.
        // Poll AVALID rather than returning a blank result.
        self.config = config;
        let attempts = config.startup_time_us().div_ceil(1_000);
        let mut ready = false;
        for _ in 0..attempts {
            delay.delay_ms(1);
            if self.read_reg(regs::STATUS)? & regs::STATUS_AVALID != 0 {
                ready = true;
                break;
            }
        }
        if !ready {
            return Err(Error::Timeout);
        }

        Ok(())
    }

    /// Read the two ALS channels as `(clear, IR)`.
    pub fn read_ch_data(&mut self) -> Result<(u16, u16), Error<I2C::Error>> {
        let mut buf = [0u8; 4];
        self.read_regs(regs::CH0DATAL, &mut buf)?;

        Ok((
            u16::from_le_bytes([buf[0], buf[1]]),
            u16::from_le_bytes([buf[2], buf[3]]),
        ))
    }

    /// Read the raw proximity count.
    pub fn read_proximity(&mut self) -> Result<u16, Error<I2C::Error>> {
        let mut buf = [0u8; 2];
        self.read_regs(regs::PDATAL, &mut buf)?;

        Ok(u16::from_le_bytes(buf))
    }

    /// Read the ambient illuminance in lux.
    pub fn read_lux(&mut self) -> Result<u16, Error<I2C::Error>> {
        let (ch0, ch1) = self.read_ch_data()?;
        Ok(lux_from_channels(ch0, ch1, &self.config))
    }

    /// Read a single register.
    pub fn read_reg(&mut self, reg: u8) -> Result<u8, Error<I2C::Error>> {
        let mut buf = [0u8; 1];
        self.i2c.write_read(self.addr, &[byte_command(reg)], &mut buf)?;
        Ok(buf[0])
    }

    /// Read consecutive registers starting at `reg`.
    pub fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c.write_read(self.addr, &[block_command(reg)], buf)?;
        Ok(())
    }

    /// Write a single register.
    pub fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[byte_command(reg), value])?;
        Ok(())
    }
}
