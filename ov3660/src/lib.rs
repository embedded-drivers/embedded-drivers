//! Driver for the OmniVision OV3660 3-megapixel camera sensor (SCCB/I2C, JPEG/RGB565).
//!
//! Register tables adapted from Espressif's `esp32-camera` (`sensors/ov3660.c`, Apache-2.0).

#![cfg_attr(not(test), no_std)]

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

/// Version of this crate, from its own manifest. Handy for `*_info` metrics.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// SCCB (I2C) 7-bit address of the OV3660.
pub const ADDRESS: u8 = 0x3C;

/// Expected value of the chip ID registers (`PIDH`/`PIDL`).
pub const PID: u16 = 0x3660;

/// Default JPEG quality written by [`Ov3660::init`]. Lower values mean higher
/// quality and larger frames; the register accepts 1..=63.
pub const DEFAULT_JPEG_QUALITY: u8 = 12;

/// Chip ID high byte register.
pub const REG_PID_H: u16 = 0x300A;
/// Chip ID low byte register.
pub const REG_PID_L: u16 = 0x300B;

/// Pseudo-register used by [`Ov3660::apply`] to insert a delay. The value is
/// interpreted as milliseconds.
pub const REG_DLY: u16 = 0xFFFF;

/// One register write: `(register address, value)`.
pub type RegWrite = (u16, u8);

const REG_SYSTEM_CTRL0: u16 = 0x3008;
const REG_FORMAT_CTRL: u16 = 0x501F;
const REG_FORMAT_CTRL00: u16 = 0x4300;
const REG_ISP_CONTROL_01: u16 = 0x5001;
const REG_TIMING_TC_REG20: u16 = 0x3820;
const REG_TIMING_TC_REG21: u16 = 0x3821;
const REG_X_ADDR_START: u16 = 0x3800;
const REG_X_ADDR_END: u16 = 0x3804;
const REG_X_OUTPUT_SIZE: u16 = 0x3808;
const REG_X_TOTAL_SIZE: u16 = 0x380C;
const REG_X_OFFSET: u16 = 0x3810;
const REG_SC_PLLS_CTRL0: u16 = 0x303A;
const REG_SC_PLLS_CTRL1: u16 = 0x303B;
const REG_SC_PLLS_CTRL2: u16 = 0x303C;
const REG_SC_PLLS_CTRL3: u16 = 0x303D;
const REG_PCLK_RATIO: u16 = 0x3824;
const REG_VFIFO_CTRL0C: u16 = 0x460C;
const REG_JPEG_QUALITY: u16 = 0x4407;

const SENSOR_WIDTH: u16 = 2048;
const SENSOR_HEIGHT: u16 = 1536;
const SENSOR_END_X: u16 = 2079;
const SENSOR_END_Y: u16 = 1547;
const TOTAL_WIDTH: u16 = 2300;
const TOTAL_HEIGHT: u16 = 1564;

const JPEG_PLL_HZ: u32 = 200_000_000;
const JPEG_PCLK_HZ: u32 = 10_000_000;

/// SCCB clock and timing configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// XCLK fed to the sensor by the HAL, in hertz. The driver uses it to pick
    /// PLL dividers; it cannot measure the clock itself.
    pub xclk_hz: u32,
}

impl Config {
    /// New configuration for an XCLK of `xclk_hz` hertz.
    pub const fn new(xclk_hz: u32) -> Self {
        Self { xclk_hz }
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::new(10_000_000)
    }
}

/// Output resolution. All modes use the sensor's 4:3 window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Resolution {
    /// 320x240
    #[default]
    Qvga,
    /// 640x480
    Vga,
    /// 800x600
    Svga,
    /// 1024x768
    Xga,
    /// 1280x960
    Sxga,
    /// 1600x1200
    Uxga,
    /// 2048x1536, the sensor's full resolution.
    Qxga,
}

impl Resolution {
    /// `(width, height)` in pixels.
    pub const fn dimensions(self) -> (u16, u16) {
        match self {
            Resolution::Qvga => (320, 240),
            Resolution::Vga => (640, 480),
            Resolution::Svga => (800, 600),
            Resolution::Xga => (1024, 768),
            Resolution::Sxga => (1280, 960),
            Resolution::Uxga => (1600, 1200),
            Resolution::Qxga => (2048, 1536),
        }
    }
}

/// Pixel format produced by the sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PixelFormat {
    /// Baseline JPEG. Frame length varies per scene, so the capture side must
    /// find the SOI/EOI markers rather than expecting a fixed size.
    #[default]
    Jpeg,
    /// Uncompressed RGB565, big-endian on the DVP bus.
    Rgb565,
}

/// Fixed white-balance preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WhiteBalance {
    /// Automatic white balance.
    #[default]
    Auto,
    /// Sunny daylight.
    Sunny,
    /// Cloudy daylight.
    Cloudy,
    /// Office fluorescent lighting.
    Office,
    /// Warm indoor lighting.
    Home,
}

/// Errors returned by this driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The SCCB bus returned an error.
    Bus(E),
    /// The chip ID did not match [`PID`]; the value is what was read.
    WrongChipId(u16),
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Bus(error)
    }
}

impl<E: core::fmt::Display> core::fmt::Display for Error<E> {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Bus(error) => write!(formatter, "SCCB bus error: {error}"),
            Error::WrongChipId(id) => write!(formatter, "unexpected chip ID {id:#06x}"),
        }
    }
}

/// OV3660 camera sensor controlled over SCCB.
pub struct Ov3660<I, D> {
    i2c: I,
    delay: D,
    config: Config,
    format: PixelFormat,
    resolution: Resolution,
    binning: bool,
    hmirror: bool,
    vflip: bool,
}

impl<I, D> Ov3660<I, D>
where
    I: I2c,
    D: DelayNs,
{
    /// Create a driver around an SCCB bus and a delay source. No bus traffic is
    /// generated until [`init`](Self::init) or another method is called.
    pub fn new(i2c: I, delay: D, config: Config) -> Self {
        Self {
            i2c,
            delay,
            config,
            format: PixelFormat::Jpeg,
            resolution: Resolution::Qvga,
            binning: true,
            hmirror: false,
            vflip: false,
        }
    }

    /// Give the bus and delay source back.
    pub fn release(self) -> (I, D) {
        (self.i2c, self.delay)
    }

    /// Access the SCCB bus.
    pub fn i2c(&mut self) -> &mut I {
        &mut self.i2c
    }

    /// Access the delay source.
    pub fn delay(&mut self) -> &mut D {
        &mut self.delay
    }

    /// Read the combined 16-bit chip ID.
    pub fn chip_id(&mut self) -> Result<u16, Error<I::Error>> {
        let high = self.read_reg(REG_PID_H)?;
        let low = self.read_reg(REG_PID_L)?;
        Ok(u16::from_be_bytes([high, low]))
    }

    /// Probe the sensor, load its default register table, and configure the
    /// requested format and resolution. JPEG additionally gets
    /// [`DEFAULT_JPEG_QUALITY`].
    pub fn init(&mut self, format: PixelFormat, resolution: Resolution) -> Result<(), Error<I::Error>> {
        let id = self.chip_id()?;
        if id != PID {
            return Err(Error::WrongChipId(id));
        }
        self.apply(DEFAULT_REGS)?;
        self.delay.delay_ms(100);
        self.set_format(format)?;
        self.set_resolution(resolution)?;
        if format == PixelFormat::Jpeg {
            self.set_quality(DEFAULT_JPEG_QUALITY)?;
        }
        Ok(())
    }

    /// Select the pixel format. Re-applies the image options and PLL, because
    /// both depend on the format.
    pub fn set_format(&mut self, format: PixelFormat) -> Result<(), Error<I::Error>> {
        let regs = match format {
            PixelFormat::Jpeg => JPEG_FORMAT,
            PixelFormat::Rgb565 => RGB565_FORMAT,
        };
        self.apply(regs)?;
        self.format = format;
        self.write_image_options()?;
        self.apply_pll()
    }

    /// Select the output resolution and re-apply the window, scaling and PLL.
    pub fn set_resolution(&mut self, resolution: Resolution) -> Result<(), Error<I::Error>> {
        let (width, height) = resolution.dimensions();
        let binning = width <= SENSOR_WIDTH / 2 && height <= SENSOR_HEIGHT / 2;
        let scale = !((width == SENSOR_WIDTH && height == SENSOR_HEIGHT)
            || (width == SENSOR_WIDTH / 2 && height == SENSOR_HEIGHT / 2));

        self.binning = binning;
        self.resolution = resolution;

        self.write_addr_reg(REG_X_ADDR_START, 0, 0)?;
        self.write_addr_reg(REG_X_ADDR_END, SENSOR_END_X, SENSOR_END_Y)?;
        self.write_addr_reg(REG_X_OUTPUT_SIZE, width, height)?;
        if binning {
            self.write_addr_reg(REG_X_TOTAL_SIZE, TOTAL_WIDTH, TOTAL_HEIGHT / 2 + 1)?;
            self.write_addr_reg(REG_X_OFFSET, 8, 2)?;
        } else {
            self.write_addr_reg(REG_X_TOTAL_SIZE, TOTAL_WIDTH, TOTAL_HEIGHT)?;
            self.write_addr_reg(REG_X_OFFSET, 16, 6)?;
        }

        let isp = self.read_reg(REG_ISP_CONTROL_01)?;
        let isp = if scale { isp | 0x20 } else { isp & !0x20 };
        self.write_reg(REG_ISP_CONTROL_01, isp)?;

        self.write_image_options()?;
        self.apply_pll()
    }

    /// Set JPEG quality, 1..=63. Lower is better quality and a larger frame.
    /// Values outside the range are clamped.
    pub fn set_quality(&mut self, quality: u8) -> Result<(), Error<I::Error>> {
        self.write_reg(REG_JPEG_QUALITY, quality.clamp(1, 63))
    }

    /// Select a fixed white-balance preset, or return to automatic.
    pub fn set_white_balance(&mut self, mode: WhiteBalance) -> Result<(), Error<I::Error>> {
        let (enable, red, green, blue) = match mode {
            WhiteBalance::Auto => (0, 0, 0, 0),
            WhiteBalance::Sunny => (1, 0x05E0, 0x0410, 0x0540),
            WhiteBalance::Cloudy => (1, 0x0650, 0x0410, 0x04F0),
            WhiteBalance::Office => (1, 0x0520, 0x0410, 0x0660),
            WhiteBalance::Home => (1, 0x0420, 0x03F0, 0x0710),
        };
        self.write_reg(0x3406, enable)?;
        if enable != 0 {
            self.write_reg16_value(0x3400, red)?;
            self.write_reg16_value(0x3402, green)?;
            self.write_reg16_value(0x3404, blue)?;
        }
        Ok(())
    }

    /// Brightness, -3..=3. Values outside the range are clamped.
    pub fn set_brightness(&mut self, level: i8) -> Result<(), Error<I::Error>> {
        let (value, negative) = match level.clamp(-3, 3) {
            3 => (0x30, false),
            2 => (0x20, false),
            1 => (0x10, false),
            -1 => (0x10, true),
            -2 => (0x20, true),
            -3 => (0x30, true),
            _ => (0x00, false),
        };
        self.write_reg(0x5587, value)?;
        let bits = self.read_reg(0x5588)? & !0x08;
        self.write_reg(0x5588, bits | if negative { 0x08 } else { 0x00 })
    }

    /// Contrast, -3..=3. Values outside the range are clamped.
    pub fn set_contrast(&mut self, level: i8) -> Result<(), Error<I::Error>> {
        let level = level.clamp(-3, 3);
        self.write_reg(0x5586, ((level + 4) << 3) as u8)
    }

    /// Saturation, -4..=4. Values outside the range are clamped.
    pub fn set_saturation(&mut self, level: i8) -> Result<(), Error<I::Error>> {
        let level = level.clamp(-4, 4);
        let values = &SATURATION_LEVELS[(level + 4) as usize];
        for (index, value) in values.iter().enumerate() {
            self.write_reg(0x5381 + index as u16, *value)?;
        }
        Ok(())
    }

    /// Sharpness, -3..=3. Values outside the range are clamped.
    pub fn set_sharpness(&mut self, level: i8) -> Result<(), Error<I::Error>> {
        let level = level.clamp(-3, 3);
        let offset2 = ((level + 3) * 8) as u8;
        let offset1 = offset2 + 1;

        let auto = self.read_reg(0x5308)? & !0x40;
        self.write_reg(0x5308, auto)?;
        for (reg, value) in [
            (0x5300, 0x10),
            (0x5301, 0x10),
            (0x5302, offset1),
            (0x5303, offset2),
            (0x5309, 0x10),
            (0x530A, 0x10),
            (0x530B, 0x04),
            (0x530C, 0x06),
        ] {
            self.write_reg(reg, value)?;
        }
        Ok(())
    }

    /// Mirror horizontally and/or flip vertically.
    pub fn set_mirror_flip(&mut self, hmirror: bool, vflip: bool) -> Result<(), Error<I::Error>> {
        self.hmirror = hmirror;
        self.vflip = vflip;
        self.write_image_options()
    }

    /// Read an 8-bit register value.
    pub fn read_reg(&mut self, reg: u16) -> Result<u8, Error<I::Error>> {
        let address = reg.to_be_bytes();
        let mut value = [0u8; 1];
        self.i2c.write_read(ADDRESS, &address, &mut value)?;
        Ok(value[0])
    }

    /// Write an 8-bit register value.
    pub fn write_reg(&mut self, reg: u16, value: u8) -> Result<(), Error<I::Error>> {
        let [high, low] = reg.to_be_bytes();
        self.i2c.write(ADDRESS, &[high, low, value])?;
        Ok(())
    }

    /// Apply a register table, including [`REG_DLY`] delay entries.
    pub fn apply(&mut self, regs: &[RegWrite]) -> Result<(), Error<I::Error>> {
        for &(reg, value) in regs {
            if reg == REG_DLY {
                self.delay.delay_ms(u32::from(value));
            } else {
                self.write_reg(reg, value)?;
            }
        }
        Ok(())
    }

    fn write_addr_reg(&mut self, reg: u16, x: u16, y: u16) -> Result<(), Error<I::Error>> {
        self.write_reg(reg, (x >> 8) as u8)?;
        self.write_reg(reg + 1, x as u8)?;
        self.write_reg(reg + 2, (y >> 8) as u8)?;
        self.write_reg(reg + 3, y as u8)
    }

    fn write_reg16_value(&mut self, reg: u16, value: u16) -> Result<(), Error<I::Error>> {
        self.write_reg(reg, (value >> 8) as u8)?;
        self.write_reg(reg + 1, value as u8)
    }

    fn write_image_options(&mut self) -> Result<(), Error<I::Error>> {
        let mut reg20 = if self.binning { 0x01 } else { 0x40 };
        let mut reg21 = if self.binning { 0x01 } else { 0x00 };
        if self.format == PixelFormat::Jpeg {
            reg21 |= 0x20;
        }

        let mut route = if self.binning { 4 } else { 0 };
        if self.vflip {
            reg20 |= 0x06;
            route |= 1;
        }
        if self.hmirror {
            reg21 |= 0x06;
            route |= 2;
        }
        let reg4514 = match route {
            0 | 1 => 0x88,
            4 | 7 => 0xAA,
            _ => 0xBB,
        };

        self.write_reg(REG_TIMING_TC_REG20, reg20)?;
        self.write_reg(REG_TIMING_TC_REG21, reg21)?;
        self.write_reg(0x4514, reg4514)?;
        if self.binning {
            self.write_reg(0x4520, 0x0B)?;
            self.write_reg(0x3814, 0x31)?;
            self.write_reg(0x3815, 0x31)
        } else {
            self.write_reg(0x4520, 0xB0)?;
            self.write_reg(0x3814, 0x11)?;
            self.write_reg(0x3815, 0x11)
        }
    }

    fn apply_pll(&mut self) -> Result<(), Error<I::Error>> {
        let (multiplier, sys_div, pre_div, seld5, pclk_div) = match self.format {
            PixelFormat::Jpeg => jpeg_pll(self.config.xclk_hz, self.resolution),
            PixelFormat::Rgb565 => RGB565_PLL,
        };
        self.write_reg(REG_SC_PLLS_CTRL0, 0x00)?;
        self.write_reg(REG_SC_PLLS_CTRL1, multiplier & 0x1F)?;
        self.write_reg(REG_SC_PLLS_CTRL2, 0x10 | (sys_div & 0x0F))?;
        self.write_reg(REG_SC_PLLS_CTRL3, ((pre_div & 0x03) << 4) | (seld5 & 0x03))?;
        self.write_reg(REG_PCLK_RATIO, pclk_div & 0x1F)?;
        self.write_reg(REG_VFIFO_CTRL0C, 0x22)
    }
}

/// JPEG PLL parameters `(multiplier, sys_div, pre_div, seld5, pclk_div)`.
///
/// Targets 200 MHz PLL / 10 MHz PCLK; QXGA uses Espressif's slower values.
fn jpeg_pll(xclk_hz: u32, resolution: Resolution) -> (u8, u8, u8, u8, u8) {
    if matches!(resolution, Resolution::Qxga) {
        return (24, 1, 3, 0, 8);
    }
    let xclk_hz = if xclk_hz == 0 { 1 } else { xclk_hz };
    let multiplier = (JPEG_PLL_HZ + xclk_hz / 2) / xclk_hz;
    let multiplier = multiplier.clamp(1, 31) as u8;
    let pll_hz = xclk_hz.saturating_mul(u32::from(multiplier));
    let pclk_div = ((pll_hz + JPEG_PCLK_HZ) / (2 * JPEG_PCLK_HZ)).clamp(1, 31) as u8;
    (multiplier, 1, 0, 0, pclk_div)
}

/// RGB565 PLL: the timing Espressif uses for VGA and below with a 10-16 MHz
/// XCLK. `(multiplier, sys_div, pre_div, seld5, pclk_div)`.
const RGB565_PLL: (u8, u8, u8, u8, u8) = (8, 1, 0, 2, 4);

const JPEG_FORMAT: &[RegWrite] = &[
    (REG_FORMAT_CTRL, 0x00),
    (REG_FORMAT_CTRL00, 0x30),
    (0x3002, 0x00),
    (0x3006, 0xFF),
    (0x471C, 0x50),
];

const RGB565_FORMAT: &[RegWrite] = &[(REG_FORMAT_CTRL, 0x01), (REG_FORMAT_CTRL00, 0x61)];

const SATURATION_LEVELS: [[u8; 11]; 9] = [
    [0x1D, 0x60, 0x03, 0x07, 0x48, 0x4F, 0x4B, 0x40, 0x0B, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x08, 0x54, 0x5C, 0x58, 0x4B, 0x0D, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x0A, 0x60, 0x6A, 0x64, 0x56, 0x0E, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x0B, 0x6C, 0x77, 0x70, 0x60, 0x10, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x0C, 0x78, 0x84, 0x7D, 0x6B, 0x12, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x0D, 0x84, 0x91, 0x8A, 0x76, 0x14, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x0E, 0x90, 0x9E, 0x96, 0x80, 0x16, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x10, 0x9C, 0xAC, 0xA2, 0x8B, 0x17, 0x01, 0x98],
    [0x1D, 0x60, 0x03, 0x11, 0xA8, 0xB9, 0xAF, 0x96, 0x19, 0x01, 0x98],
];

/// Sensor default register table, loaded by [`Ov3660::init`]. Starts with the
/// software reset and the delay required for it.
pub const DEFAULT_REGS: &[RegWrite] = &[
    (REG_SYSTEM_CTRL0, 0x82),
    (REG_DLY, 0x0A),
    (0x3103, 0x13),
    (REG_SYSTEM_CTRL0, 0x42),
    (0x3017, 0xFF),
    (0x3018, 0xFF),
    (0x302C, 0xC3),
    (0x4740, 0x21),
    (0x3611, 0x01),
    (0x3612, 0x2D),
    (0x3032, 0x00),
    (0x3614, 0x80),
    (0x3618, 0x00),
    (0x3619, 0x75),
    (0x3622, 0x80),
    (0x3623, 0x00),
    (0x3624, 0x03),
    (0x3630, 0x52),
    (0x3632, 0x07),
    (0x3633, 0xD2),
    (0x3704, 0x80),
    (0x3708, 0x66),
    (0x3709, 0x12),
    (0x370B, 0x12),
    (0x3717, 0x00),
    (0x371B, 0x60),
    (0x371C, 0x00),
    (0x3901, 0x13),
    (0x3600, 0x08),
    (0x3620, 0x43),
    (0x3702, 0x20),
    (0x3739, 0x48),
    (0x3730, 0x20),
    (0x370C, 0x0C),
    (0x3A18, 0x00),
    (0x3A19, 0xF8),
    (0x3000, 0x10),
    (0x3004, 0xEF),
    (0x6700, 0x05),
    (0x6701, 0x19),
    (0x6702, 0xFD),
    (0x6703, 0xD1),
    (0x6704, 0xFF),
    (0x6705, 0xFF),
    (0x3C01, 0x80),
    (0x3C00, 0x04),
    (0x3A08, 0x00),
    (0x3A09, 0x62),
    (0x3A0E, 0x08),
    (0x3A0A, 0x00),
    (0x3A0B, 0x52),
    (0x3A0D, 0x09),
    (0x3A00, 0x3A),
    (0x3A14, 0x09),
    (0x3A15, 0x30),
    (0x3A02, 0x09),
    (0x3A03, 0x30),
    (0x440E, 0x08),
    (0x4520, 0x0B),
    (0x460B, 0x37),
    (0x4713, 0x02),
    (0x471C, 0xD0),
    (0x5086, 0x00),
    (0x5002, 0x00),
    (0x501F, 0x00),
    (0x3008, 0x02),
    (0x5180, 0xFF),
    (0x5181, 0xF2),
    (0x5182, 0x00),
    (0x5183, 0x14),
    (0x5184, 0x25),
    (0x5185, 0x24),
    (0x5186, 0x16),
    (0x5187, 0x16),
    (0x5188, 0x16),
    (0x5189, 0x68),
    (0x518A, 0x60),
    (0x518B, 0xE0),
    (0x518C, 0xB2),
    (0x518D, 0x42),
    (0x518E, 0x35),
    (0x518F, 0x56),
    (0x5190, 0x56),
    (0x5191, 0xF8),
    (0x5192, 0x04),
    (0x5193, 0x70),
    (0x5194, 0xF0),
    (0x5195, 0xF0),
    (0x5196, 0x03),
    (0x5197, 0x01),
    (0x5198, 0x04),
    (0x5199, 0x12),
    (0x519A, 0x04),
    (0x519B, 0x00),
    (0x519C, 0x06),
    (0x519D, 0x82),
    (0x519E, 0x38),
    (0x5381, 0x1D),
    (0x5382, 0x60),
    (0x5383, 0x03),
    (0x5384, 0x0C),
    (0x5385, 0x78),
    (0x5386, 0x84),
    (0x5387, 0x7D),
    (0x5388, 0x6B),
    (0x5389, 0x12),
    (0x538A, 0x01),
    (0x538B, 0x98),
    (0x5480, 0x01),
    (0x5000, 0xA7),
    (0x5800, 0x0C),
    (0x5801, 0x09),
    (0x5802, 0x0C),
    (0x5803, 0x0C),
    (0x5804, 0x0D),
    (0x5805, 0x17),
    (0x5806, 0x06),
    (0x5807, 0x05),
    (0x5808, 0x04),
    (0x5809, 0x06),
    (0x580A, 0x09),
    (0x580B, 0x0E),
    (0x580C, 0x05),
    (0x580D, 0x01),
    (0x580E, 0x01),
    (0x580F, 0x01),
    (0x5810, 0x05),
    (0x5811, 0x0D),
    (0x5812, 0x05),
    (0x5813, 0x01),
    (0x5814, 0x01),
    (0x5815, 0x01),
    (0x5816, 0x05),
    (0x5817, 0x0D),
    (0x5818, 0x08),
    (0x5819, 0x06),
    (0x581A, 0x05),
    (0x581B, 0x07),
    (0x581C, 0x0B),
    (0x581D, 0x0D),
    (0x581E, 0x12),
    (0x581F, 0x0D),
    (0x5820, 0x0E),
    (0x5821, 0x10),
    (0x5822, 0x10),
    (0x5823, 0x1E),
    (0x5824, 0x53),
    (0x5825, 0x15),
    (0x5826, 0x05),
    (0x5827, 0x14),
    (0x5828, 0x54),
    (0x5829, 0x25),
    (0x582A, 0x33),
    (0x582B, 0x33),
    (0x582C, 0x34),
    (0x582D, 0x16),
    (0x582E, 0x24),
    (0x582F, 0x41),
    (0x5830, 0x50),
    (0x5831, 0x42),
    (0x5832, 0x15),
    (0x5833, 0x25),
    (0x5834, 0x34),
    (0x5835, 0x33),
    (0x5836, 0x24),
    (0x5837, 0x26),
    (0x5838, 0x54),
    (0x5839, 0x25),
    (0x583A, 0x15),
    (0x583B, 0x25),
    (0x583C, 0x53),
    (0x583D, 0xCF),
    (0x3A0F, 0x30),
    (0x3A10, 0x28),
    (0x3A1B, 0x30),
    (0x3A1E, 0x28),
    (0x3A11, 0x60),
    (0x3A1F, 0x14),
    (0x5302, 0x28),
    (0x5303, 0x20),
    (0x5306, 0x1C),
    (0x5307, 0x28),
    (0x4002, 0xC5),
    (0x4003, 0x81),
    (0x4005, 0x12),
    (0x5688, 0x11),
    (0x5689, 0x11),
    (0x568A, 0x11),
    (0x568B, 0x11),
    (0x568C, 0x11),
    (0x568D, 0x11),
    (0x568E, 0x11),
    (0x568F, 0x11),
    (0x5580, 0x06),
    (0x5588, 0x00),
    (0x5583, 0x40),
    (0x5584, 0x2C),
    (0x5001, 0x83),
];
