//! Blocking API.

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::Operation;

use crate::{
    Config, Error, MOTION_REGISTERS, Motion, OBSERVATION1_INIT_MASK, POWER_UP_RESET_CMD, PRODUCT_ID,
    READ_ADDRESS_DATA_DELAY_NS, REQUIRED_WRITES, SHUTDOWN_CMD, SPI_CLOCK_OFF_CMD, SPI_CLOCK_ON_CMD,
    SPI_CLOCK_STARTUP_US, SPI_PAGE0_CMD, SPI_PAGE1_CMD, SPI_WRITE, WAKEUP_CMD, WAKEUP_TIME_MS, WRITE_SPACING_US,
    read_address, regs, res_step_value, valid_cpi,
};

/// PMW3610 low-power laser mouse sensor.
pub struct PMW3610<SPI: embedded_hal::spi::SpiDevice> {
    spi: SPI,
    config: Config,
}

impl<SPI: embedded_hal::spi::SpiDevice> PMW3610<SPI> {
    /// Create a driver.
    pub fn new(spi: SPI) -> Self {
        Self {
            spi,
            config: Config::default(),
        }
    }

    /// Run the power-up sequence, verify the sensor and apply `config`.
    pub fn init(&mut self, config: Config, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        if !valid_cpi(config.cpi) {
            return Err(Error::InvalidConfig);
        }

        // The reset command precedes the SPI clock request, so write it raw.
        self.write_reg_raw(regs::POWER_UP_RESET, POWER_UP_RESET_CMD)?;
        delay.delay_ms(10);

        if self.read_reg(regs::PRODUCT_ID)? != PRODUCT_ID {
            return Err(Error::InvalidDevice);
        }

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD)?;
        delay.delay_us(SPI_CLOCK_STARTUP_US);

        self.write_reg_raw(regs::OBSERVATION1, 0x00)?;
        delay.delay_ms(10);

        if self.read_reg(regs::OBSERVATION1)? & OBSERVATION1_INIT_MASK != OBSERVATION1_INIT_MASK {
            return Err(Error::InvalidDevice);
        }

        // Clear the motion registers, as required by the power-up sequence.
        for reg in MOTION_REGISTERS {
            self.read_reg(reg)?;
        }

        for (reg, value) in REQUIRED_WRITES {
            self.write_reg_raw(reg, value)?;
            delay.delay_us(WRITE_SPACING_US);
        }

        self.write_res_step_raw(&config, &mut delay)?;

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_OFF_CMD)?;
        delay.delay_us(WRITE_SPACING_US);

        self.config = config;
        Ok(())
    }

    /// Change the resolution and orientation after initialisation.
    pub fn set_config(&mut self, config: Config, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        if !valid_cpi(config.cpi) {
            return Err(Error::InvalidConfig);
        }

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD)?;
        delay.delay_us(SPI_CLOCK_STARTUP_US);

        self.write_res_step_raw(&config, &mut delay)?;

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_OFF_CMD)?;
        delay.delay_us(WRITE_SPACING_US);

        self.config = config;
        Ok(())
    }

    /// Read a motion burst.
    pub fn read_motion(&mut self) -> Result<Motion, Error<SPI::Error>> {
        let address = [read_address(regs::MOTION_BURST)];
        let mut data = [0u8; 4];
        {
            let mut ops = [
                Operation::Write(&address[..]),
                Operation::DelayNs(READ_ADDRESS_DATA_DELAY_NS),
                Operation::Read(&mut data[..]),
            ];
            self.spi.transaction(&mut ops)?;
        }
        Ok(Motion::from_burst(data))
    }

    /// Clear any residual motion by writing to the motion register.
    pub fn clear_motion(&mut self, delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg(regs::MOTION, 0x00, delay)
    }

    /// Put the sensor into shutdown.
    ///
    /// The SPI port must not be accessed again until [`PMW3610::resume`], so
    /// the SPI clock is left on rather than turned off after the command.
    pub fn suspend(&mut self, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD)?;
        delay.delay_us(SPI_CLOCK_STARTUP_US);
        self.write_reg_raw(regs::SHUTDOWN, SHUTDOWN_CMD)
    }

    /// Wake the sensor from shutdown and re-run the power-up sequence.
    ///
    /// The wake-up command is the only access allowed while the sensor is shut
    /// down. The datasheet requires a reset after shutdown, and a reset
    /// restores the register defaults, so this reapplies the stored
    /// [`Config`]. The sensor is ready for motion reads when it returns.
    pub fn resume(&mut self, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg_raw(regs::POWER_UP_RESET, WAKEUP_CMD)?;
        delay.delay_ms(WAKEUP_TIME_MS);
        self.init(self.config, delay)
    }

    /// Read a single register.
    ///
    /// Bit 7 of `reg` is masked off, so the datasheet's page-1 read addresses
    /// can be passed after selecting page 1 through [`regs::SPI_PAGE`].
    /// Selecting the page is the caller's responsibility.
    pub fn read_reg(&mut self, reg: u8) -> Result<u8, Error<SPI::Error>> {
        let address = [read_address(reg)];
        let mut data = [0u8; 1];
        {
            let mut ops = [
                Operation::Write(&address[..]),
                Operation::DelayNs(READ_ADDRESS_DATA_DELAY_NS),
                Operation::Read(&mut data[..]),
            ];
            self.spi.transaction(&mut ops)?;
        }
        Ok(data[0])
    }

    /// Write a single register.
    ///
    /// The write is bracketed by the sensor's SPI clock request so the sensor
    /// accepts it after [`PMW3610::init`] has turned the clock off. Bit 7 of
    /// `reg` is set, so the datasheet's page-1 write addresses can be passed
    /// after selecting page 1 through [`regs::SPI_PAGE`]. Prefer
    /// [`PMW3610::set_config`] and [`PMW3610::clear_motion`] over writing their
    /// registers directly.
    pub fn write_reg(&mut self, reg: u8, value: u8, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD)?;
        delay.delay_us(SPI_CLOCK_STARTUP_US);

        self.write_reg_raw(reg, value)?;
        delay.delay_us(WRITE_SPACING_US);

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_OFF_CMD)?;
        delay.delay_us(WRITE_SPACING_US);

        Ok(())
    }

    /// Write a register without managing the SPI clock or `tSWW`.
    fn write_reg_raw(&mut self, reg: u8, value: u8) -> Result<(), Error<SPI::Error>> {
        self.spi.write(&[reg | SPI_WRITE, value])?;
        Ok(())
    }

    /// Select page 1, write `RES_STEP` and return to page 0.
    fn write_res_step_raw(&mut self, config: &Config, delay: &mut impl DelayNs) -> Result<(), Error<SPI::Error>> {
        // The datasheet's RES_STEP procedure selects page 1 through SPI_PAGE
        // (0x7F = 0xFF) and returns with `w 7f 00`, i.e. SPI_PAGE = 0x00.
        self.write_reg_raw(regs::SPI_PAGE, SPI_PAGE1_CMD)?;
        delay.delay_us(WRITE_SPACING_US);
        self.write_reg_raw(regs::RES_STEP, res_step_value(config))?;
        delay.delay_us(WRITE_SPACING_US);
        self.write_reg_raw(regs::SPI_PAGE, SPI_PAGE0_CMD)?;
        delay.delay_us(WRITE_SPACING_US);
        Ok(())
    }
}
