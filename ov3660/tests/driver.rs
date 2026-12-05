//! Register-level tests against a mock SCCB bus.
//!
//! Pins the 16-bit-register sequences the driver emits.

use core::convert::Infallible;
use std::collections::BTreeMap;
use std::vec::Vec;

use edrv_ov3660::{Config, Error, Ov3660, PixelFormat, Resolution, WhiteBalance};
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::{ErrorType, I2c, Operation};

/// Mock SCCB bus. Records every 8-bit register write and answers reads from a
/// register map, which lets the driver's read-modify-write paths be tested.
#[derive(Default)]
struct MockI2c {
    regs: BTreeMap<u16, u8>,
    writes: Vec<(u16, u8)>,
    pending_reg: Option<u16>,
}

impl MockI2c {
    /// A bus with the OV3660 chip ID and the post-reset values the driver
    /// reads back (ISP control and the brightness/sharpness bit fields).
    fn ov3660() -> Self {
        let mut bus = Self::default();
        bus.regs.insert(0x300A, 0x36);
        bus.regs.insert(0x300B, 0x60);
        bus.regs.insert(0x5001, 0x83);
        bus.regs.insert(0x5588, 0x00);
        bus.regs.insert(0x5308, 0x00);
        bus
    }
}

impl ErrorType for MockI2c {
    type Error = Infallible;
}

impl I2c for MockI2c {
    fn transaction(&mut self, _address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        for operation in operations {
            match operation {
                Operation::Write(bytes) => match bytes.len() {
                    2 => self.pending_reg = Some(u16::from_be_bytes([bytes[0], bytes[1]])),
                    3 => {
                        let reg = u16::from_be_bytes([bytes[0], bytes[1]]);
                        self.writes.push((reg, bytes[2]));
                        self.regs.insert(reg, bytes[2]);
                    }
                    other => panic!("unexpected write length {other}"),
                },
                Operation::Read(buf) => {
                    let reg = self.pending_reg.take().expect("read without a register");
                    for (index, byte) in buf.iter_mut().enumerate() {
                        *byte = *self.regs.get(&(reg + index as u16)).unwrap_or(&0);
                    }
                }
            }
        }
        Ok(())
    }
}

#[derive(Default)]
struct MockDelay {
    ns: u64,
}

impl DelayNs for MockDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.ns += u64::from(ns);
    }
}

fn init(format: PixelFormat, resolution: Resolution) -> (MockI2c, MockDelay) {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());
    camera.init(format, resolution).unwrap();
    camera.release()
}

fn last(bus: &MockI2c, reg: u16) -> Option<u8> {
    bus.writes
        .iter()
        .rev()
        .find_map(|&(written, value)| (written == reg).then_some(value))
}

fn assert_reg(bus: &MockI2c, reg: u16, expected: u8) {
    assert_eq!(
        last(bus, reg),
        Some(expected),
        "register {reg:#06x} should be {expected:#04x}"
    );
}

#[test]
fn init_accepts_the_ov3660_id() {
    let (bus, delay) = init(PixelFormat::Jpeg, Resolution::Qvga);
    // The default table ends by starting the sensor's output stream.
    assert_reg(&bus, 0x3008, 0x02);
    assert_eq!(delay.ns, 110_000_000);
}

#[test]
fn init_rejects_an_unknown_chip() {
    let mut bus = MockI2c::default();
    bus.regs.insert(0x300A, 0x12);
    bus.regs.insert(0x300B, 0x34);
    let mut camera = Ov3660::new(bus, MockDelay::default(), Config::default());

    assert!(matches!(
        camera.init(PixelFormat::Jpeg, Resolution::Qvga),
        Err(Error::WrongChipId(0x1234))
    ));
}

#[test]
fn qvga_jpeg_matches_the_known_good_sequence() {
    let (bus, _) = init(PixelFormat::Jpeg, Resolution::Qvga);

    // 4:3 window, binned total size and 8/2 offsets.
    assert_reg(&bus, 0x3804, 0x08);
    assert_reg(&bus, 0x3805, 0x1F);
    assert_reg(&bus, 0x3806, 0x06);
    assert_reg(&bus, 0x3807, 0x0B);
    assert_reg(&bus, 0x3808, 0x01);
    assert_reg(&bus, 0x3809, 0x40);
    assert_reg(&bus, 0x380A, 0x00);
    assert_reg(&bus, 0x380B, 0xF0);
    assert_reg(&bus, 0x380C, 0x08);
    assert_reg(&bus, 0x380D, 0xFC);
    assert_reg(&bus, 0x380E, 0x03);
    assert_reg(&bus, 0x380F, 0x0F);
    assert_reg(&bus, 0x3811, 0x08);
    assert_reg(&bus, 0x3813, 0x02);

    // Binned mode, JPEG compression, scaling on.
    assert_reg(&bus, 0x5001, 0xA3);
    assert_reg(&bus, 0x3820, 0x01);
    assert_reg(&bus, 0x3821, 0x21);
    assert_reg(&bus, 0x4514, 0xAA);
    assert_reg(&bus, 0x4520, 0x0B);
    assert_reg(&bus, 0x3814, 0x31);
    assert_reg(&bus, 0x3815, 0x31);

    // 10 MHz XCLK -> 200 MHz PLL, 50 MHz SYSCLK, 10 MHz PCLK.
    assert_reg(&bus, 0x303A, 0x00);
    assert_reg(&bus, 0x303B, 0x14);
    assert_reg(&bus, 0x303C, 0x11);
    assert_reg(&bus, 0x303D, 0x00);
    assert_reg(&bus, 0x3824, 0x0A);
    assert_reg(&bus, 0x460C, 0x22);

    // JPEG format table and default quality.
    assert_reg(&bus, 0x501F, 0x00);
    assert_reg(&bus, 0x4300, 0x30);
    assert_reg(&bus, 0x3002, 0x00);
    assert_reg(&bus, 0x3006, 0xFF);
    assert_reg(&bus, 0x471C, 0x50);
    assert_reg(&bus, 0x4407, 0x0C);
}

#[test]
fn vga_only_changes_the_output_size() {
    let (bus, _) = init(PixelFormat::Jpeg, Resolution::Vga);

    assert_reg(&bus, 0x3808, 0x02);
    assert_reg(&bus, 0x3809, 0x80);
    assert_reg(&bus, 0x380A, 0x01);
    assert_reg(&bus, 0x380B, 0xE0);
    assert_reg(&bus, 0x380E, 0x03);
    assert_reg(&bus, 0x380F, 0x0F);
    assert_reg(&bus, 0x3821, 0x21);
}

#[test]
fn qxga_is_full_size_and_uses_the_slow_pll() {
    let (mut bus, delay) = init(PixelFormat::Jpeg, Resolution::Qvga);
    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_resolution(Resolution::Qxga).unwrap();
    (bus, _) = camera.release();

    assert_reg(&bus, 0x3808, 0x08);
    assert_reg(&bus, 0x3809, 0x00);
    assert_reg(&bus, 0x380A, 0x06);
    assert_reg(&bus, 0x380B, 0x00);

    // Full size: no binning, no ISP scaling.
    assert_reg(&bus, 0x5001, 0x83);
    assert_reg(&bus, 0x3820, 0x40);
    assert_reg(&bus, 0x3821, 0x20);
    assert_reg(&bus, 0x4514, 0x88);
    assert_reg(&bus, 0x4520, 0xB0);
    assert_reg(&bus, 0x3814, 0x11);
    assert_reg(&bus, 0x3815, 0x11);
    assert_reg(&bus, 0x3811, 0x10);
    assert_reg(&bus, 0x3813, 0x06);

    // QXGA deliberately runs slower: 24x multiplier, /6 pre-divider, PCLK 8.
    assert_reg(&bus, 0x303B, 0x18);
    assert_reg(&bus, 0x303C, 0x11);
    assert_reg(&bus, 0x303D, 0x30);
    assert_reg(&bus, 0x3824, 0x08);
}

#[test]
fn jpeg_pll_tracks_the_xclk() {
    let camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::new(16_000_000));
    let mut camera = camera;
    camera.init(PixelFormat::Jpeg, Resolution::Vga).unwrap();
    let (bus, _) = camera.release();

    // 200 MHz target / 16 MHz XCLK rounds to 13 -> 208 MHz; PCLK stays 10 MHz.
    assert_reg(&bus, 0x303B, 0x0D);
    assert_reg(&bus, 0x3824, 0x0A);
}

#[test]
fn mirror_and_flip_rewrite_the_image_options() {
    let (mut bus, delay) = init(PixelFormat::Jpeg, Resolution::Qvga);
    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.init(PixelFormat::Jpeg, Resolution::Qvga).unwrap();

    camera.set_mirror_flip(true, false).unwrap();
    (bus, _) = camera.release();
    assert_reg(&bus, 0x3820, 0x01);
    assert_reg(&bus, 0x3821, 0x27);
    assert_reg(&bus, 0x4514, 0xBB);

    let mut camera = Ov3660::new(bus, MockDelay::default(), Config::default());
    camera.set_mirror_flip(true, true).unwrap();
    (bus, _) = camera.release();
    assert_reg(&bus, 0x3820, 0x07);
    assert_reg(&bus, 0x3821, 0x27);
    assert_reg(&bus, 0x4514, 0xAA);

    let mut camera = Ov3660::new(bus, MockDelay::default(), Config::default());
    camera.set_mirror_flip(false, false).unwrap();
    (bus, _) = camera.release();
    assert_reg(&bus, 0x3820, 0x01);
    assert_reg(&bus, 0x3821, 0x21);
    assert_reg(&bus, 0x4514, 0xAA);
}

#[test]
fn quality_is_clamped_to_the_register_range() {
    let (mut bus, delay) = init(PixelFormat::Jpeg, Resolution::Qvga);
    let mut camera = Ov3660::new(bus, delay, Config::default());

    camera.set_quality(0).unwrap();
    (bus, _) = camera.release();
    assert_reg(&bus, 0x4407, 0x01);

    let mut camera = Ov3660::new(bus, MockDelay::default(), Config::default());
    camera.set_quality(100).unwrap();
    (bus, _) = camera.release();
    assert_reg(&bus, 0x4407, 0x3F);

    let mut camera = Ov3660::new(bus, MockDelay::default(), Config::default());
    camera.set_quality(12).unwrap();
    (bus, _) = camera.release();
    assert_reg(&bus, 0x4407, 0x0C);
}

#[test]
fn brightness_sets_the_magnitude_and_sign() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());

    camera.set_brightness(2).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x5587, 0x20);
    assert_reg(&bus, 0x5588, 0x00);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_brightness(-2).unwrap();
    let (bus, _) = camera.release();
    assert_reg(&bus, 0x5587, 0x20);
    assert_reg(&bus, 0x5588, 0x08);
}

#[test]
fn white_balance_writes_fixed_gains() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());

    camera.set_white_balance(WhiteBalance::Sunny).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x3406, 0x01);
    assert_reg(&bus, 0x3400, 0x05);
    assert_reg(&bus, 0x3401, 0xE0);
    assert_reg(&bus, 0x3402, 0x04);
    assert_reg(&bus, 0x3403, 0x10);
    assert_reg(&bus, 0x3404, 0x05);
    assert_reg(&bus, 0x3405, 0x40);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_white_balance(WhiteBalance::Cloudy).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x3400, 0x06);
    assert_reg(&bus, 0x3401, 0x50);
    assert_reg(&bus, 0x3404, 0x04);
    assert_reg(&bus, 0x3405, 0xF0);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_white_balance(WhiteBalance::Auto).unwrap();
    let (bus, _) = camera.release();
    assert_reg(&bus, 0x3406, 0x00);
}

#[test]
fn contrast_uses_the_shifted_level() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());

    camera.set_contrast(1).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x5586, 0x28);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_contrast(-3).unwrap();
    let (bus, _) = camera.release();
    assert_reg(&bus, 0x5586, 0x08);
}

#[test]
fn saturation_uses_the_eleven_byte_table() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());

    camera.set_saturation(4).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x5381, 0x1D);
    assert_reg(&bus, 0x5385, 0xA8);
    assert_reg(&bus, 0x538B, 0x98);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_saturation(-4).unwrap();
    let (bus, _) = camera.release();
    assert_reg(&bus, 0x5385, 0x48);
}

#[test]
fn sharpness_clears_the_auto_bit_and_writes_offsets() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());

    camera.set_sharpness(1).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x5308, 0x00);
    assert_reg(&bus, 0x5302, 0x21);
    assert_reg(&bus, 0x5303, 0x20);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_sharpness(-3).unwrap();
    let (bus, _) = camera.release();
    assert_reg(&bus, 0x5302, 0x01);
    assert_reg(&bus, 0x5303, 0x00);
}

#[test]
fn rgb565_uses_its_format_table_and_no_compression_bit() {
    let (bus, _) = init(PixelFormat::Rgb565, Resolution::Qvga);

    assert_reg(&bus, 0x501F, 0x01);
    assert_reg(&bus, 0x4300, 0x61);
    assert_reg(&bus, 0x3821, 0x01);
    assert_reg(&bus, 0x303B, 0x08);
    assert_reg(&bus, 0x303C, 0x11);
    assert_reg(&bus, 0x303D, 0x02);
    assert_reg(&bus, 0x3824, 0x04);

    // Quality only exists in the JPEG path.
    assert_eq!(last(&bus, 0x4407), None);
}

#[test]
fn changing_format_updates_the_compression_bit() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());
    camera.init(PixelFormat::Jpeg, Resolution::Qvga).unwrap();

    camera.set_format(PixelFormat::Rgb565).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x3821, 0x01);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    camera.set_format(PixelFormat::Jpeg).unwrap();
    let (bus, _) = camera.release();
    assert_reg(&bus, 0x3821, 0x21);
}

#[test]
fn raw_register_access_round_trips() {
    let mut camera = Ov3660::new(MockI2c::ov3660(), MockDelay::default(), Config::default());

    camera.write_reg(0x1234, 0x56).unwrap();
    let (bus, delay) = camera.release();
    assert_reg(&bus, 0x1234, 0x56);

    let mut camera = Ov3660::new(bus, delay, Config::default());
    assert_eq!(camera.read_reg(0x300A).unwrap(), 0x36);
}

#[test]
fn resolution_dimensions_cover_the_4x3_modes() {
    assert_eq!(Resolution::Qvga.dimensions(), (320, 240));
    assert_eq!(Resolution::Vga.dimensions(), (640, 480));
    assert_eq!(Resolution::Svga.dimensions(), (800, 600));
    assert_eq!(Resolution::Xga.dimensions(), (1024, 768));
    assert_eq!(Resolution::Sxga.dimensions(), (1280, 960));
    assert_eq!(Resolution::Uxga.dimensions(), (1600, 1200));
    assert_eq!(Resolution::Qxga.dimensions(), (2048, 1536));
}
