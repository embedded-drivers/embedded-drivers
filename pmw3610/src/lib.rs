//! Driver for the PixArt PMW3610DM-SUDU low-power laser mouse sensor.
//!
//! The PMW3610 uses a 3-wire SPI interface: `SDIO` is a single half-duplex
//! data line, and the bus must be configured for mode 3 (CPOL = 1, CPHA = 1),
//! MSB first. On the wire, bit 7 of the address byte is the direction flag:
//! clear for reads, set for writes. The page-1 registers are documented as
//! `0x85`, `0x9E` and so on, which already carry that bit; `read_reg` masks
//! it off and `write_reg` sets it, so both accept the documented address.
//! The page itself is selected separately through [`regs::SPI_PAGE`].
//!
//! The register map and the power-up sequence follow the PMW3610DM-SUDU
//! datasheet (PMS0003-PMW3610DM-SUDU-DS-R2.4). The part number is frequently
//! mistyped as "PWM3610"; this crate uses the correct "PMW3610".
//!
//! This module contains the asynchronous driver. See [`blocking`] for the
//! blocking variant.
//!
//! # Bus requirements
//!
//! Reads require at least `tSRAD` = 4 us between the address byte and the
//! data byte while chip select stays asserted. [`SpiDevice`] does not split a
//! transaction, so the driver inserts that gap with
//! [`embedded_hal::spi::Operation::DelayNs`]; the `SpiDevice` implementation
//! must support that variant.
//!
//! Writes must be bracketed by the sensor's SPI clock request register: write
//! `0xBA` to [`regs::SPI_CLK_ON_REQ`], wait 300 us, write the register, wait
//! `tSWW` = 30 us, then write `0xB5` to turn the clock off again. After
//! [`PMW3610::init`] the driver does this automatically around
//! [`PMW3610::write_reg`], so writes need a [`DelayNs`] argument.
//!
//! [`SpiDevice`]: embedded_hal_async::spi::SpiDevice

#![cfg_attr(not(test), no_std)]

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::Operation;

pub mod blocking;

/// Version of this crate, from its own manifest. Handy for `*_info` metrics.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Value expected in the product ID register ([`regs::PRODUCT_ID`]).
pub const PRODUCT_ID: u8 = 0x3E;

/// Smallest supported resolution, in counts per inch.
pub const CPI_MIN: u16 = 200;

/// Largest supported resolution, in counts per inch.
pub const CPI_MAX: u16 = 3200;

/// Resolution step, in counts per inch.
pub const CPI_STEP: u16 = 200;

/// SPI write flag, set in the address byte.
pub(crate) const SPI_WRITE: u8 = 0x80;

const POWER_UP_RESET_CMD: u8 = 0x5A;
const WAKEUP_CMD: u8 = 0x96;
const SHUTDOWN_CMD: u8 = 0xE7;
const SPI_CLOCK_ON_CMD: u8 = 0xBA;
const SPI_CLOCK_OFF_CMD: u8 = 0xB5;
const SPI_PAGE0_CMD: u8 = 0x00;
const SPI_PAGE1_CMD: u8 = 0xFF;
const OBSERVATION1_INIT_MASK: u8 = 0x0F;
const PERFORMANCE_INIT: u8 = 0x0D;
const RUN_DOWNSHIFT_INIT: u8 = 0x04;
const REST1_RATE_INIT: u8 = 0x04;
const REST1_DOWNSHIFT_INIT: u8 = 0x0F;
const MOTION_BIT: u8 = 0x80;

/// Time to wait after asserting the SPI clock request, in microseconds.
const SPI_CLOCK_STARTUP_US: u32 = 300;

/// `tSWW`, the minimum spacing between two write commands, in microseconds.
const WRITE_SPACING_US: u32 = 30;

/// `tSRAD`, in nanoseconds, between the address byte and the data byte of a
/// read.
const READ_ADDRESS_DATA_DELAY_NS: u32 = 4_000;

/// Time to wait after the wake-up command, in milliseconds. The datasheet
/// gives 16 ms minimum and 23 ms typical for `tWAKEUP`.
const WAKEUP_TIME_MS: u32 = 25;

/// Write commands applied during [`PMW3610::init`], in order.
const REQUIRED_WRITES: [(u8, u8); 4] = [
    (regs::PERFORMANCE, PERFORMANCE_INIT),
    (regs::RUN_DOWNSHIFT, RUN_DOWNSHIFT_INIT),
    (regs::REST1_RATE, REST1_RATE_INIT),
    (regs::REST1_DOWNSHIFT, REST1_DOWNSHIFT_INIT),
];

/// Motion registers cleared by the power-up sequence.
const MOTION_REGISTERS: [u8; 4] = [regs::MOTION, regs::DELTA_X_L, regs::DELTA_Y_L, regs::DELTA_XY_H];

/// Register addresses. Addresses up to [`regs::SPI_PAGE`] are in page 0;
/// [`regs::RES_STEP`] and [`regs::SPI_PAGE1`] are in page 1.
pub mod regs {
    /// Product ID, reads [`super::PRODUCT_ID`].
    pub const PRODUCT_ID: u8 = 0x00;
    /// Revision ID.
    pub const REVISION_ID: u8 = 0x01;
    /// Motion status.
    pub const MOTION: u8 = 0x02;
    /// Delta X, low byte.
    pub const DELTA_X_L: u8 = 0x03;
    /// Delta Y, low byte.
    pub const DELTA_Y_L: u8 = 0x04;
    /// Delta X and Y, high nibbles.
    pub const DELTA_XY_H: u8 = 0x05;
    /// Surface quality.
    pub const SQUAL: u8 = 0x06;
    /// Shutter, high byte.
    pub const SHUTTER_HIGHER: u8 = 0x07;
    /// Shutter, low byte.
    pub const SHUTTER_LOWER: u8 = 0x08;
    /// Maximum pixel value.
    pub const PIX_MAX: u8 = 0x09;
    /// Average pixel value.
    pub const PIX_AVG: u8 = 0x0A;
    /// Minimum pixel value.
    pub const PIX_MIN: u8 = 0x0B;
    /// CRC0.
    pub const CRC0: u8 = 0x0C;
    /// CRC1.
    pub const CRC1: u8 = 0x0D;
    /// CRC2.
    pub const CRC2: u8 = 0x0E;
    /// CRC3.
    pub const CRC3: u8 = 0x0F;
    /// Self test.
    pub const SELF_TEST: u8 = 0x10;
    /// Performance and force-awake.
    pub const PERFORMANCE: u8 = 0x11;
    /// Motion burst read.
    pub const MOTION_BURST: u8 = 0x12;
    /// Run-mode downshift.
    pub const RUN_DOWNSHIFT: u8 = 0x1B;
    /// Rest1 mode sample rate.
    pub const REST1_RATE: u8 = 0x1C;
    /// Rest1 mode downshift.
    pub const REST1_DOWNSHIFT: u8 = 0x1D;
    /// Rest2 mode sample rate.
    pub const REST2_RATE: u8 = 0x1E;
    /// Rest2 mode downshift.
    pub const REST2_DOWNSHIFT: u8 = 0x1F;
    /// Rest3 mode sample rate.
    pub const REST3_RATE: u8 = 0x20;
    /// Per-frame observation register used by the power-up self test.
    pub const OBSERVATION1: u8 = 0x2D;
    /// Test pad.
    pub const DTEST2_PAD: u8 = 0x32;
    /// Pixel grab.
    pub const PIXEL_GRAB: u8 = 0x35;
    /// Frame grab.
    pub const FRAME_GRAB: u8 = 0x36;
    /// Power-up reset and wake-up command register.
    pub const POWER_UP_RESET: u8 = 0x3A;
    /// Shutdown command register.
    pub const SHUTDOWN: u8 = 0x3B;
    /// Inverted revision ID.
    pub const NOT_REV_ID: u8 = 0x3E;
    /// Inverted product ID.
    pub const NOT_PROD_ID: u8 = 0x3F;
    /// SPI clock request.
    pub const SPI_CLK_ON_REQ: u8 = 0x41;
    /// PRBS test control.
    pub const PRBS_TEST_CTL: u8 = 0x47;
    /// Page select. Write `0xFF` for page 1, `0x00` for page 0.
    pub const SPI_PAGE: u8 = 0x7F;
    /// Resolution and orientation, page 1 only.
    pub const RES_STEP: u8 = 0x85;
    /// VCSEL control, page 1 only.
    pub const VCSEL_CTL: u8 = 0x9E;
    /// Laser control, page 1 only.
    pub const LSR_CONTROL: u8 = 0x9F;
    /// Page selector as seen from page 1. The driver re-selects page 0 through
    /// [`SPI_PAGE`] (`0x7F` = `0x00`), as the datasheet's `RES_STEP` procedure
    /// does.
    pub const SPI_PAGE1: u8 = 0xFF;
}

/// Errors returned by this driver.
#[derive(Debug)]
pub enum Error<E> {
    /// The SPI bus returned an error.
    Bus(E),
    /// The product ID or the power-up self test did not match.
    InvalidDevice,
    /// [`Config::cpi`] is outside [`CPI_MIN`]..=[`CPI_MAX`] or is not a
    /// multiple of [`CPI_STEP`].
    InvalidConfig,
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Bus(error)
    }
}

/// Sensor configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Resolution in counts per inch. Must be a multiple of 200 between 200
    /// and 3200.
    pub cpi: u16,
    /// Swap the X and Y axes.
    pub swap_xy: bool,
    /// Invert the X axis.
    pub invert_x: bool,
    /// Invert the Y axis.
    pub invert_y: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            cpi: 1000,
            swap_xy: false,
            invert_x: false,
            invert_y: false,
        }
    }
}

/// A motion burst result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Motion {
    /// The motion bit was set in the burst.
    pub detected: bool,
    /// Delta X in counts.
    pub dx: i16,
    /// Delta Y in counts.
    pub dy: i16,
}

impl Motion {
    /// Parse the four bytes returned by a motion burst.
    fn from_burst(data: [u8; 4]) -> Self {
        let x = ((u16::from(data[3]) << 4) & 0x0F00) | u16::from(data[1]);
        let y = ((u16::from(data[3]) << 8) & 0x0F00) | u16::from(data[2]);

        Self {
            detected: data[0] & MOTION_BIT != 0,
            dx: sign_extend_12(x),
            dy: sign_extend_12(y),
        }
    }
}

/// Sign-extend a 12-bit two's-complement value to 16 bits.
const fn sign_extend_12(value: u16) -> i16 {
    ((value << 4) as i16) >> 4
}

/// Address byte for a read: bit 7 is the direction flag and must be clear.
pub(crate) const fn read_address(reg: u8) -> u8 {
    reg & 0x7F
}

/// Whether `cpi` is a supported resolution.
pub(crate) fn valid_cpi(cpi: u16) -> bool {
    (CPI_MIN..=CPI_MAX).contains(&cpi) && cpi % CPI_STEP == 0
}

/// `RES_STEP` register value for `config`.
pub(crate) const fn res_step_value(config: &Config) -> u8 {
    let resolution = (config.cpi / CPI_STEP) as u8;
    resolution | ((config.swap_xy as u8) << 7) | ((config.invert_x as u8) << 6) | ((config.invert_y as u8) << 5)
}

/// PMW3610 low-power laser mouse sensor.
pub struct PMW3610<SPI: embedded_hal_async::spi::SpiDevice> {
    spi: SPI,
    config: Config,
}

impl<SPI: embedded_hal_async::spi::SpiDevice> PMW3610<SPI> {
    /// Create a driver.
    pub fn new(spi: SPI) -> Self {
        Self {
            spi,
            config: Config::default(),
        }
    }

    /// Run the power-up sequence, verify the sensor and apply `config`.
    pub async fn init(&mut self, config: Config, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        if !valid_cpi(config.cpi) {
            return Err(Error::InvalidConfig);
        }

        // The reset command precedes the SPI clock request, so write it raw.
        self.write_reg_raw(regs::POWER_UP_RESET, POWER_UP_RESET_CMD).await?;
        delay.delay_ms(10).await;

        if self.read_reg(regs::PRODUCT_ID).await? != PRODUCT_ID {
            return Err(Error::InvalidDevice);
        }

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD).await?;
        delay.delay_us(SPI_CLOCK_STARTUP_US).await;

        self.write_reg_raw(regs::OBSERVATION1, 0x00).await?;
        delay.delay_ms(10).await;

        if self.read_reg(regs::OBSERVATION1).await? & OBSERVATION1_INIT_MASK != OBSERVATION1_INIT_MASK {
            return Err(Error::InvalidDevice);
        }

        // Clear the motion registers, as required by the power-up sequence.
        for reg in MOTION_REGISTERS {
            self.read_reg(reg).await?;
        }

        for (reg, value) in REQUIRED_WRITES {
            self.write_reg_raw(reg, value).await?;
            delay.delay_us(WRITE_SPACING_US).await;
        }

        self.write_res_step_raw(&config, &mut delay).await?;

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_OFF_CMD).await?;
        delay.delay_us(WRITE_SPACING_US).await;

        self.config = config;
        Ok(())
    }

    /// Change the resolution and orientation after initialisation.
    pub async fn set_config(&mut self, config: Config, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        if !valid_cpi(config.cpi) {
            return Err(Error::InvalidConfig);
        }

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD).await?;
        delay.delay_us(SPI_CLOCK_STARTUP_US).await;

        self.write_res_step_raw(&config, &mut delay).await?;

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_OFF_CMD).await?;
        delay.delay_us(WRITE_SPACING_US).await;

        self.config = config;
        Ok(())
    }

    /// Read a motion burst.
    pub async fn read_motion(&mut self) -> Result<Motion, Error<SPI::Error>> {
        let address = [read_address(regs::MOTION_BURST)];
        let mut data = [0u8; 4];
        {
            let mut ops = [
                Operation::Write(&address[..]),
                Operation::DelayNs(READ_ADDRESS_DATA_DELAY_NS),
                Operation::Read(&mut data[..]),
            ];
            self.spi.transaction(&mut ops).await?;
        }
        Ok(Motion::from_burst(data))
    }

    /// Clear any residual motion by writing to the motion register.
    pub async fn clear_motion(&mut self, delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg(regs::MOTION, 0x00, delay).await
    }

    /// Put the sensor into shutdown.
    ///
    /// The SPI port must not be accessed again until [`PMW3610::resume`], so
    /// the SPI clock is left on rather than turned off after the command.
    pub async fn suspend(&mut self, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD).await?;
        delay.delay_us(SPI_CLOCK_STARTUP_US).await;
        self.write_reg_raw(regs::SHUTDOWN, SHUTDOWN_CMD).await
    }

    /// Wake the sensor from shutdown and re-run the power-up sequence.
    ///
    /// The wake-up command is the only access allowed while the sensor is shut
    /// down. The datasheet requires a reset after shutdown, and a reset
    /// restores the register defaults, so this reapplies the stored
    /// [`Config`]. The sensor is ready for motion reads when it returns.
    pub async fn resume(&mut self, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg_raw(regs::POWER_UP_RESET, WAKEUP_CMD).await?;
        delay.delay_ms(WAKEUP_TIME_MS).await;
        self.init(self.config, delay).await
    }

    /// Read a single register.
    ///
    /// Bit 7 of `reg` is masked off, so the datasheet's page-1 read addresses
    /// can be passed after selecting page 1 through [`regs::SPI_PAGE`].
    /// Selecting the page is the caller's responsibility.
    pub async fn read_reg(&mut self, reg: u8) -> Result<u8, Error<SPI::Error>> {
        let address = [read_address(reg)];
        let mut data = [0u8; 1];
        {
            let mut ops = [
                Operation::Write(&address[..]),
                Operation::DelayNs(READ_ADDRESS_DATA_DELAY_NS),
                Operation::Read(&mut data[..]),
            ];
            self.spi.transaction(&mut ops).await?;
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
    pub async fn write_reg(&mut self, reg: u8, value: u8, mut delay: impl DelayNs) -> Result<(), Error<SPI::Error>> {
        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_ON_CMD).await?;
        delay.delay_us(SPI_CLOCK_STARTUP_US).await;

        self.write_reg_raw(reg, value).await?;
        delay.delay_us(WRITE_SPACING_US).await;

        self.write_reg_raw(regs::SPI_CLK_ON_REQ, SPI_CLOCK_OFF_CMD).await?;
        delay.delay_us(WRITE_SPACING_US).await;

        Ok(())
    }

    /// Write a register without managing the SPI clock or `tSWW`.
    async fn write_reg_raw(&mut self, reg: u8, value: u8) -> Result<(), Error<SPI::Error>> {
        self.spi.write(&[reg | SPI_WRITE, value]).await?;
        Ok(())
    }

    /// Select page 1, write `RES_STEP` and return to page 0.
    async fn write_res_step_raw(&mut self, config: &Config, delay: &mut impl DelayNs) -> Result<(), Error<SPI::Error>> {
        // The datasheet's RES_STEP procedure selects page 1 through SPI_PAGE
        // (0x7F = 0xFF) and returns with `w 7f 00`, i.e. SPI_PAGE = 0x00.
        self.write_reg_raw(regs::SPI_PAGE, SPI_PAGE1_CMD).await?;
        delay.delay_us(WRITE_SPACING_US).await;
        self.write_reg_raw(regs::RES_STEP, res_step_value(config)).await?;
        delay.delay_us(WRITE_SPACING_US).await;
        self.write_reg_raw(regs::SPI_PAGE, SPI_PAGE0_CMD).await?;
        delay.delay_us(WRITE_SPACING_US).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cpi_validation() {
        assert!(valid_cpi(200));
        assert!(valid_cpi(1200));
        assert!(valid_cpi(3200));

        assert!(!valid_cpi(100));
        assert!(!valid_cpi(210));
        assert!(!valid_cpi(3400));
    }

    #[test]
    fn res_step_encodes_resolution_and_orientation() {
        let config = Config {
            cpi: 1000,
            swap_xy: false,
            invert_x: false,
            invert_y: false,
        };
        assert_eq!(res_step_value(&config), 5);

        let config = Config {
            cpi: 400,
            swap_xy: true,
            invert_x: true,
            invert_y: true,
        };
        assert_eq!(res_step_value(&config), 0xE2);
    }

    #[test]
    fn read_address_masks_direction_bit() {
        assert_eq!(read_address(regs::PRODUCT_ID), 0x00);
        assert_eq!(read_address(regs::OBSERVATION1), 0x2D);
        assert_eq!(read_address(regs::RES_STEP), 0x05);
        assert_eq!(read_address(regs::SPI_PAGE1), 0x7F);
    }

    #[test]
    fn motion_burst_is_parsed_and_sign_extended() {
        let motion = Motion::from_burst([0x80, 0x01, 0x7F, 0xF0]);
        assert!(motion.detected);
        assert_eq!(motion.dx, -255);
        assert_eq!(motion.dy, 127);

        let motion = Motion::from_burst([0x00, 0x00, 0x00, 0x00]);
        assert!(!motion.detected);
        assert_eq!(motion.dx, 0);
        assert_eq!(motion.dy, 0);

        // Most negative 12-bit value.
        let motion = Motion::from_burst([0x00, 0x00, 0x00, 0x08]);
        assert_eq!(motion.dx, 0);
        assert_eq!(motion.dy, -2048);
    }
}
