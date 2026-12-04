//! Driver for the APDS9930 ambient light and proximity sensor.
//!
//! The APDS9930 combines an ambient light sensor (ALS) with an infrared
//! proximity detector. The ALS exposes two photodiode channels; the clear
//! channel difference is converted to lux with the coefficients from the
//! datasheet's application note.
//!
//! This module contains the asynchronous driver. See [`blocking`] for the
//! blocking variant. Raw register access is available through
//! [`APDS9930::read_reg`], [`APDS9930::read_regs`] and [`APDS9930::write_reg`].
//!
//! The register map and the lux conversion follow the Avago APDS-9930
//! datasheet (AV02-3190EN).

#![cfg_attr(not(test), no_std)]

use embedded_hal_async::delay::DelayNs;

pub mod blocking;

/// Version of this crate, from its own manifest. Handy for `*_info` metrics.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// 7-bit I2C address. The APDS9930 does not provide address selection.
pub const ADDRESS: u8 = 0x39;

/// Value expected in the device ID register ([`regs::ID`]).
pub const CHIP_ID: u8 = 0x39;

/// Register addresses.
pub mod regs {
    /// Enable of states and interrupts.
    pub const ENABLE: u8 = 0x00;
    /// ALS ADC integration time.
    pub const ATIME: u8 = 0x01;
    /// Proximity ADC integration time.
    pub const PTIME: u8 = 0x02;
    /// Wait time.
    pub const WTIME: u8 = 0x03;

    /// ALS interrupt low threshold, low byte.
    pub const AILTL: u8 = 0x04;
    /// ALS interrupt low threshold, high byte.
    pub const AILTH: u8 = 0x05;
    /// ALS interrupt high threshold, low byte.
    pub const AIHTL: u8 = 0x06;
    /// ALS interrupt high threshold, high byte.
    pub const AIHTH: u8 = 0x07;

    /// Proximity interrupt low threshold, low byte.
    pub const PILTL: u8 = 0x08;
    /// Proximity interrupt low threshold, high byte.
    pub const PILTH: u8 = 0x09;
    /// Proximity interrupt high threshold, low byte.
    pub const PIHTL: u8 = 0x0A;
    /// Proximity interrupt high threshold, high byte.
    pub const PIHTH: u8 = 0x0B;

    /// Interrupt persistence filters.
    pub const PERS: u8 = 0x0C;
    /// Configuration.
    pub const CONFIG: u8 = 0x0D;
    /// Proximity pulse count.
    pub const PPULSE: u8 = 0x0E;
    /// Gain control register.
    pub const CONTROL: u8 = 0x0F;

    /// Device ID.
    pub const ID: u8 = 0x12;
    /// Device status.
    pub const STATUS: u8 = 0x13;
    /// `STATUS` bit: the ALS channels completed an integration cycle.
    pub const STATUS_AVALID: u8 = 0x01;
    /// `STATUS` bit: the proximity detector completed an integration cycle.
    pub const STATUS_PVALID: u8 = 0x02;

    /// Clear channel ADC data, low byte.
    pub const CH0DATAL: u8 = 0x14;
    /// Clear channel ADC data, high byte.
    pub const CH0DATAH: u8 = 0x15;
    /// IR channel ADC data, low byte.
    pub const CH1DATAL: u8 = 0x16;
    /// IR channel ADC data, high byte.
    pub const CH1DATAH: u8 = 0x17;

    /// Proximity ADC data, low byte.
    pub const PDATAL: u8 = 0x18;
    /// Proximity ADC data, high byte.
    pub const PDATAH: u8 = 0x19;
    /// Proximity offset.
    pub const POFFSET: u8 = 0x1E;
}

/// Command byte for a single-byte read or a write.
pub(crate) const fn byte_command(reg: u8) -> u8 {
    0x80 | reg
}

/// Command byte for a block read with auto-incrementing address.
pub(crate) const fn block_command(reg: u8) -> u8 {
    0xA0 | reg
}

/// Errors returned by this driver.
#[derive(Debug)]
pub enum Error<E> {
    /// The I2C bus returned an error.
    Bus(E),
    /// The device ID register did not contain [`CHIP_ID`].
    InvalidDevice,
    /// The first ALS conversion did not complete within the expected cycle
    /// time.
    Timeout,
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Bus(error)
    }
}

/// ALS gain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AlsGain {
    /// 1x gain.
    #[default]
    X1 = 0,
    /// 8x gain.
    X8 = 1,
    /// 16x gain.
    X16 = 2,
    /// 120x gain.
    X120 = 3,
}

impl AlsGain {
    /// Numeric gain applied by this setting.
    const fn factor(self) -> u8 {
        match self {
            AlsGain::X1 => 1,
            AlsGain::X8 => 8,
            AlsGain::X16 => 16,
            AlsGain::X120 => 120,
        }
    }
}

/// Proximity gain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ProxGain {
    /// 1x gain.
    #[default]
    X1 = 0,
    /// 2x gain.
    X2 = 1,
    /// 4x gain.
    X4 = 2,
    /// 8x gain.
    X8 = 3,
}

/// Measurement configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// ALS integration time register. Integration time is
    /// `2.73 ms * (256 - ATIME)`.
    pub atime: u8,
    /// Wait time register. Wait time is `2.73 ms * (256 - WTIME)`.
    pub wtime: u8,
    /// Proximity integration time register. Integration time is
    /// `2.73 ms * (256 - PTIME)`.
    pub ptime: u8,
    /// Number of proximity LED pulses, 0 to 255. The signal grows with the
    /// pulse count while the noise grows with its square root.
    pub ppulse: u8,
    /// ALS gain.
    pub again: AlsGain,
    /// Proximity gain.
    pub pgain: ProxGain,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            atime: 0xED,
            wtime: 0xFF,
            ptime: 0xFF,
            ppulse: 8,
            again: AlsGain::X1,
            pgain: ProxGain::X1,
        }
    }
}

impl Config {
    /// ALS integration time in microseconds.
    pub const fn als_integration_time_us(&self) -> u32 {
        2_730 * (256 - self.atime as u32)
    }

    /// Proximity integration time in microseconds.
    pub const fn prox_integration_time_us(&self) -> u32 {
        2_730 * (256 - self.ptime as u32)
    }

    /// Wait time between measurement cycles in microseconds.
    pub const fn wait_time_us(&self) -> u32 {
        2_730 * (256 - self.wtime as u32)
    }

    /// Upper bound for one complete state-machine cycle, in microseconds.
    ///
    /// With both engines enabled the sequence is prox init, proximity
    /// accumulation (16 us per pulse), prox wait, prox ADC (`PTIME` steps),
    /// wait (`WTIME` steps), ALS init and ALS ADC (`ATIME` steps). The
    /// datasheet's worst-case step is 2.90 ms, so the three fixed states and
    /// the programmable steps all use that value; 1 ms is added on top.
    pub(crate) const fn startup_time_us(&self) -> u32 {
        let steps = 3 + (256 - self.atime as u32) + (256 - self.ptime as u32) + (256 - self.wtime as u32);
        steps * STEP_TIME_MAX_US + self.ppulse as u32 * 16 + 1_000
    }
}

/// Bits written to [`regs::ENABLE`]: power on, ALS enable, proximity enable and
/// wait enable.
const ENABLE_BITS: u8 = 0b1111;

/// Datasheet maximum for one 2.73 ms state-machine step, in microseconds.
const STEP_TIME_MAX_US: u32 = 2_900;

/// `CONTROL` register value for `config`.
pub(crate) const fn control_bits(config: &Config) -> u8 {
    // PDRIVE = 100 mA, PDIODE = CH1.
    0x20 | (config.again as u8) | ((config.pgain as u8) << 2)
}

/// Register writes applied by [`APDS9930::init`], in order.
///
/// The engines are switched off first so the timing and gain registers can be
/// changed without a conversion running, then switched on again.
pub(crate) fn init_writes(config: &Config) -> [(u8, u8); 7] {
    [
        (regs::ENABLE, 0x00),
        (regs::ATIME, config.atime),
        (regs::PTIME, config.ptime),
        (regs::WTIME, config.wtime),
        (regs::PPULSE, config.ppulse),
        (regs::CONTROL, control_bits(config)),
        (regs::ENABLE, ENABLE_BITS),
    ]
}

/// Convert the two ALS channels to lux.
///
/// The coefficients are the open-air values from the datasheet application
/// note. The conversion is the one place this driver uses floating point; it
/// performs a single final conversion, like the `f32` accessors in the other
/// drivers.
pub(crate) fn lux_from_channels(ch0: u16, ch1: u16, config: &Config) -> u16 {
    const GA: f32 = 0.49;
    const B: f32 = 1.862;
    const C: f32 = 0.746;
    const D: f32 = 1.291;
    const DF: f32 = 52.0;

    let ch0 = f32::from(ch0);
    let ch1 = f32::from(ch1);

    // ALS integration time in ms and the gain applied to both channels.
    let als_it = 2.73 * (256.0 - f32::from(config.atime));
    let again = f32::from(config.again.factor());
    let lpc = GA * DF / (als_it * again);

    let iac1 = ch0 - B * ch1;
    let iac2 = C * ch0 - D * ch1;
    let iac = iac1.max(iac2);

    if iac <= 0.0 { 0 } else { (iac * lpc) as u16 }
}

/// APDS9930 ambient light and proximity sensor.
pub struct APDS9930<I2C: embedded_hal_async::i2c::I2c> {
    i2c: I2C,
    addr: u8,
    config: Config,
}

impl<I2C: embedded_hal_async::i2c::I2c> APDS9930<I2C> {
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
    pub async fn init(&mut self, config: Config, mut delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        // The device needs 4.5 ms after power-on before it accepts commands.
        delay.delay_ms(5).await;

        if self.read_reg(regs::ID).await? != CHIP_ID {
            return Err(Error::InvalidDevice);
        }

        for (reg, value) in init_writes(&config) {
            self.write_reg(reg, value).await?;
        }

        // The state machine runs proximity, the wait timer and then ALS, so
        // the first ALS result does not appear until a full cycle has passed.
        // Poll AVALID rather than returning a blank result.
        self.config = config;
        let attempts = config.startup_time_us().div_ceil(1_000);
        let mut ready = false;
        for _ in 0..attempts {
            delay.delay_ms(1).await;
            if self.read_reg(regs::STATUS).await? & regs::STATUS_AVALID != 0 {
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
    pub async fn read_ch_data(&mut self) -> Result<(u16, u16), Error<I2C::Error>> {
        let mut buf = [0u8; 4];
        self.read_regs(regs::CH0DATAL, &mut buf).await?;

        Ok((
            u16::from_le_bytes([buf[0], buf[1]]),
            u16::from_le_bytes([buf[2], buf[3]]),
        ))
    }

    /// Read the raw proximity count.
    pub async fn read_proximity(&mut self) -> Result<u16, Error<I2C::Error>> {
        let mut buf = [0u8; 2];
        self.read_regs(regs::PDATAL, &mut buf).await?;

        Ok(u16::from_le_bytes(buf))
    }

    /// Read the ambient illuminance in lux.
    pub async fn read_lux(&mut self) -> Result<u16, Error<I2C::Error>> {
        let (ch0, ch1) = self.read_ch_data().await?;
        Ok(lux_from_channels(ch0, ch1, &self.config))
    }

    /// Read a single register.
    pub async fn read_reg(&mut self, reg: u8) -> Result<u8, Error<I2C::Error>> {
        let mut buf = [0u8; 1];
        self.i2c.write_read(self.addr, &[byte_command(reg)], &mut buf).await?;
        Ok(buf[0])
    }

    /// Read consecutive registers starting at `reg`.
    pub async fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c.write_read(self.addr, &[block_command(reg)], buf).await?;
        Ok(())
    }

    /// Write a single register.
    pub async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[byte_command(reg), value]).await?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_encoding_matches_datasheet() {
        assert_eq!(byte_command(regs::ID), 0x92);
        assert_eq!(block_command(regs::CH0DATAL), 0xB4);
        assert_eq!(block_command(regs::PDATAL), 0xB8);
    }

    #[test]
    fn control_bits_layout() {
        let mut config = Config::default();
        assert_eq!(control_bits(&config), 0x20);

        config.again = AlsGain::X120;
        config.pgain = ProxGain::X8;
        assert_eq!(control_bits(&config), 0x2F);
    }

    #[test]
    fn init_writes_disable_then_enable() {
        let writes = init_writes(&Config::default());

        assert_eq!(writes[0], (regs::ENABLE, 0x00));
        assert_eq!(writes[1], (regs::ATIME, 0xED));
        assert_eq!(writes[6], (regs::ENABLE, ENABLE_BITS));
    }

    #[test]
    fn integration_times_match_datasheet_formula() {
        let config = Config::default();

        assert_eq!(config.als_integration_time_us(), 51_870);
        assert_eq!(config.prox_integration_time_us(), 2_730);
        assert_eq!(config.wait_time_us(), 2_730);

        // Full prox + wait + ALS cycle at the datasheet's worst-case 2.90 ms
        // step, plus the 8 proximity pulses and 1 ms margin.
        assert_eq!(config.startup_time_us(), 70_728);
    }

    #[test]
    fn lux_conversion_uses_clear_channel_difference() {
        let config = Config::default();

        assert_eq!(lux_from_channels(1000, 0, &config), 491);
        assert_eq!(lux_from_channels(0, 1000, &config), 0);
        assert_eq!(lux_from_channels(0, 0, &config), 0);
    }
}
