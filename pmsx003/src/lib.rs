//! Driver for Plantower PMSx003 particulate sensors.
//!
//! Covers the PMS1003, PMS5003, PMS7003 and PMS9003 (standard layout) plus the
//! PMS5003T/ST temperature/humidity variants. The mass-only PMS3003 uses a
//! 20-byte payload and is not supported. This is the **async** driver; see
//! [`blocking`] for the blocking one.
//!
//! The sensor only ever transmits. It streams frames continuously (one every
//! ~0.2-1 s) and needs no command. The standard frame is:
//!
//! ```text
//!   [0..2]   0x42 0x4D  header
//!   [2..4]   payload length (bytes after this field, checksum included)
//!   [4..6]   PM1.0  (CF=1)
//!   [6..8]   PM2.5  (CF=1)
//!   [8..10]  PM10   (CF=1)
//!   [10..16] the same three under the atmospheric-environment calibration
//!   [16..28] particle counts per 0.1 L above 0.3/0.5/1.0/2.5/5.0/10 um
//!   [28]     version
//!   [29]     error code
//!   [30..32] checksum = sum of the first 30 bytes, big-endian
//! ```
//!
//! Several "compatible" models reuse words in that layout instead of adding a
//! new one. Select the layout with [`Config`]; the frame length and the
//! interpretation both depend on it:
//!
//! | [`Model`] | example parts | payload | counts | climate |
//! |-----------|---------------|---------|--------|---------|
//! | [`Model::Standard`] | PMS1003/5003/7003/9003/A003 | 28 | 6 bins | - |
//! | [`Model::Pms5003T`] | PMS5003T | 28 | 4 bins | temp/humidity (words 11/12) |
//! | [`Model::Pms5003ST`] | PMS5003ST | 36 | 6 bins | HCHO, temp/humidity |
//!
//! A generic "standard" parser run against a T/ST unit will read temperature and
//! humidity as the last two particle-count bins. The checksum still passes, so
//! the mistake is silent; always configure the real model.
//!
//! # Resynchronisation
//!
//! Because this is a stream, [`Pmsx003::read_frame`] hunts for the `0x42 0x4D`
//! header instead of assuming it is frame-aligned. Reading a fixed number of
//! bytes and trusting it would latch a permanent byte offset after a single
//! dropped byte, and then report every frame as invalid forever.
//!
//! # Field reliability
//!
//! The mass concentrations (`pm1_0`, `pm2_5`, `pm10`) are what these sensors
//! measure directly. The six particle-count bins are cumulative, so each must be
//! less than or equal to the bin for the next smaller diameter;
//! [`Counts::is_monotonic`] checks that. Partially compatible variants can
//! violate it: anonymous clones may leave count fields unimplemented, and the
//! T/ST words are repurposed as described above. Validate the bins rather than
//! trusting them.

#![cfg_attr(not(test), no_std)]

pub mod blocking;

/// Version of this crate, from its own manifest. Handy for `*_info` metrics.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

use embedded_io_async::ReadExactError;

/// Frame header.
pub const HEADER: [u8; 2] = [0x42, 0x4D];

/// Payload length of the standard 32-byte frame.
pub const STANDARD_PAYLOAD_LEN: u16 = 28;

/// Payload length of the extended (PMS5003ST) 40-byte frame.
pub const EXTENDED_PAYLOAD_LEN: u16 = 36;

/// Largest payload this driver accepts.
pub const MAX_PAYLOAD_LEN: usize = EXTENDED_PAYLOAD_LEN as usize;

/// Largest complete frame (header + length field + payload).
pub const MAX_FRAME_LEN: usize = 4 + MAX_PAYLOAD_LEN;

/// Frame layout / interpretation of the connected sensor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Model {
    /// PMS1003/PMS5003/PMS7003/PMS9003/A003: mass concentrations + six counts.
    #[default]
    Standard,
    /// PMS5003T: four counts followed by temperature and humidity.
    Pms5003T,
    /// PMS5003ST: six counts, HCHO, temperature and humidity (40-byte frame).
    Pms5003ST,
}

impl Model {
    /// Payload length this model must report in the frame length field.
    pub const fn payload_len(self) -> u16 {
        match self {
            Self::Standard | Self::Pms5003T => STANDARD_PAYLOAD_LEN,
            Self::Pms5003ST => EXTENDED_PAYLOAD_LEN,
        }
    }

    /// Stable identifier suitable for logs and metric labels.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Standard => "pmsx003",
            Self::Pms5003T => "pms5003t",
            Self::Pms5003ST => "pms5003st",
        }
    }
}

/// Driver configuration. Select the frame layout once at construction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Config {
    pub model: Model,
}

impl Config {
    pub const fn new(model: Model) -> Self {
        Self { model }
    }
}

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The transport failed.
    Transport(E),
    /// The stream ended before a full frame arrived.
    UnexpectedEof,
}

/// Particle-count bins, in particles per 0.1 L above the labeled diameter.
///
/// The standard frame carries six cumulative bins; the T variant carries only
/// four because its last two words are temperature and humidity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Counts {
    Six([u16; 6]),
    Four([u16; 4]),
}

impl Counts {
    /// The bins as a slice, smallest diameter first.
    pub fn as_slice(&self) -> &[u16] {
        match self {
            Self::Six(bins) => bins,
            Self::Four(bins) => bins,
        }
    }

    pub fn len(&self) -> usize {
        self.as_slice().len()
    }

    pub fn is_empty(&self) -> bool {
        self.as_slice().is_empty()
    }

    pub fn get(&self, index: usize) -> Option<u16> {
        self.as_slice().get(index).copied()
    }

    /// The bins are cumulative, so each must be <= the one for the next smaller
    /// diameter. A violation means the words are not six cumulative counts, as
    /// happens with the T/ST temperature variants (which reuse the last two
    /// words) and with partially compatible clones.
    pub fn is_monotonic(&self) -> bool {
        self.as_slice().windows(2).all(|pair| pair[0] >= pair[1])
    }
}

/// One decoded frame, normalised across the supported layouts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// PM1.0 under the factory (CF=1) calibration, ug/m3.
    pub pm1_0_cf1: u16,
    /// PM2.5 under the factory (CF=1) calibration, ug/m3.
    pub pm2_5_cf1: u16,
    /// PM10 under the factory (CF=1) calibration, ug/m3.
    pub pm10_cf1: u16,
    /// PM1.0 under the atmospheric-environment calibration, ug/m3.
    pub pm1_0_atm: u16,
    /// PM2.5 under the atmospheric-environment calibration, ug/m3.
    pub pm2_5_atm: u16,
    /// PM10 under the atmospheric-environment calibration, ug/m3.
    pub pm10_atm: u16,
    /// Particle counts, if this layout has meaningful count words.
    pub counts: Option<Counts>,
    /// Temperature in degrees Celsius (T/ST variants).
    pub temperature_c: Option<f32>,
    /// Relative humidity in percent (T/ST variants).
    pub humidity_percent: Option<f32>,
    /// Raw formaldehyde word (ST variant). Datasheets disagree on whether this
    /// is ug/m3 or mg/m3; libraries commonly divide by 1000, so the driver
    /// exposes the raw value rather than guessing a scale.
    pub hcho_raw: Option<u16>,
    /// Firmware version byte.
    pub version: u8,
    /// Error code byte.
    pub error: u8,
}

impl Reading {
    /// Validate and decode one complete frame for `model`.
    ///
    /// Returns `None` for a bad header, a length that does not match the model,
    /// or a bad checksum.
    pub fn parse(bytes: &[u8], model: Model) -> Option<Self> {
        if bytes.len() < 4 || bytes[0..2] != HEADER {
            return None;
        }

        let payload_len = u16::from_be_bytes([bytes[2], bytes[3]]);
        if payload_len != model.payload_len() || bytes.len() != 4 + payload_len as usize {
            return None;
        }
        if !checksum_ok(bytes) {
            return None;
        }

        let be16 = |at: usize| u16::from_be_bytes([bytes[at], bytes[at + 1]]);
        let temp = |at: usize| f32::from(i16::from_be_bytes([bytes[at], bytes[at + 1]])) / 10.0;
        let hum = |at: usize| f32::from(be16(at)) / 10.0;

        let (counts, temperature_c, humidity_percent, hcho_raw, version_at) = match model {
            Model::Standard => (
                Some(Counts::Six([
                    be16(16),
                    be16(18),
                    be16(20),
                    be16(22),
                    be16(24),
                    be16(26),
                ])),
                None,
                None,
                None,
                28,
            ),
            Model::Pms5003T => (
                Some(Counts::Four([be16(16), be16(18), be16(20), be16(22)])),
                Some(temp(24)),
                Some(hum(26)),
                None,
                28,
            ),
            Model::Pms5003ST => (
                Some(Counts::Six([
                    be16(16),
                    be16(18),
                    be16(20),
                    be16(22),
                    be16(24),
                    be16(26),
                ])),
                Some(temp(30)),
                Some(hum(32)),
                Some(be16(28)),
                36,
            ),
        };

        Some(Self {
            pm1_0_cf1: be16(4),
            pm2_5_cf1: be16(6),
            pm10_cf1: be16(8),
            pm1_0_atm: be16(10),
            pm2_5_atm: be16(12),
            pm10_atm: be16(14),
            counts,
            temperature_c,
            humidity_percent,
            hcho_raw,
            version: bytes[version_at],
            error: bytes[version_at + 1],
        })
    }
}

/// Sum of all bytes except the trailing checksum must equal that checksum.
fn checksum_ok(bytes: &[u8]) -> bool {
    let sum = bytes[..bytes.len() - 2]
        .iter()
        .fold(0u16, |acc, byte| acc.wrapping_add(*byte as u16));
    sum == u16::from_be_bytes([bytes[bytes.len() - 2], bytes[bytes.len() - 1]])
}

/// Header synchroniser.
///
/// Feed it one byte at a time; `push` returns `true` when the `0x42 0x4D`
/// header has just been matched. A repeated `0x42` (`0x42 0x42 0x4D`) is handled
/// by keeping it as a possible new start rather than discarding it.
#[derive(Default)]
pub(crate) struct HeaderSync {
    seen_start: bool,
}

impl HeaderSync {
    pub(crate) fn push(&mut self, byte: u8) -> bool {
        if !self.seen_start {
            self.seen_start = byte == HEADER[0];
            return false;
        }

        if byte == HEADER[1] {
            self.seen_start = false;
            return true;
        }

        // Not a continuation: either this byte starts a new header or we lose
        // sync entirely.
        self.seen_start = byte == HEADER[0];
        false
    }
}

/// PMSx003 driver.
pub struct Pmsx003<UART> {
    uart: UART,
    config: Config,
    buffer: [u8; MAX_FRAME_LEN],
}

impl<UART> Pmsx003<UART>
where
    UART: embedded_io_async::Read,
{
    /// Create a driver from any byte-stream transport.
    pub fn new(uart: UART, config: Config) -> Self {
        Self {
            uart,
            config,
            buffer: [0; MAX_FRAME_LEN],
        }
    }

    /// Consume the driver and return the transport.
    pub fn release(self) -> UART {
        self.uart
    }

    /// Read the next valid frame, resynchronising on the header as needed.
    ///
    /// Frames that fail validation are skipped rather than returned, so this
    /// keeps reading until it has a good one. There is no timeout: a sensor that
    /// never sends anything blocks forever, so wrap the transport or the future
    /// in one if that matters.
    pub async fn read_frame(&mut self) -> Result<Reading, Error<UART::Error>> {
        loop {
            self.sync().await?;

            self.buffer[0] = HEADER[0];
            self.buffer[1] = HEADER[1];
            self.uart
                .read_exact(&mut self.buffer[2..4])
                .await
                .map_err(map_read_exact_error)?;

            let payload_len = u16::from_be_bytes([self.buffer[2], self.buffer[3]]);
            // An unknown length cannot be trusted; drop sync and hunt for the
            // next header instead of blocking on a bogus byte count.
            if payload_len as usize > MAX_PAYLOAD_LEN {
                continue;
            }

            let end = 4 + payload_len as usize;
            self.uart
                .read_exact(&mut self.buffer[4..end])
                .await
                .map_err(map_read_exact_error)?;

            if let Some(reading) = Reading::parse(&self.buffer[..end], self.config.model) {
                return Ok(reading);
            }
            // Bad frame: drop sync and hunt for the next header.
        }
    }

    /// Consume bytes until the `0x42 0x4D` header has been seen.
    async fn sync(&mut self) -> Result<(), Error<UART::Error>> {
        let mut sync = HeaderSync::default();
        let mut byte = [0u8; 1];

        loop {
            let read = self.uart.read(&mut byte).await.map_err(Error::Transport)?;
            if read == 0 {
                continue;
            }
            if sync.push(byte[0]) {
                return Ok(());
            }
        }
    }
}

fn map_read_exact_error<E>(error: ReadExactError<E>) -> Error<E> {
    match error {
        ReadExactError::UnexpectedEof => Error::UnexpectedEof,
        ReadExactError::Other(error) => Error::Transport(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seal(frame: &mut [u8]) {
        let sum = frame[..frame.len() - 2]
            .iter()
            .fold(0u16, |acc, byte| acc.wrapping_add(*byte as u16));
        let n = frame.len();
        frame[n - 2..].copy_from_slice(&sum.to_be_bytes());
    }

    fn base(payload_len: u16, pm: [u16; 6]) -> Vec<u8> {
        let mut f = vec![0u8; 4 + payload_len as usize];
        f[0] = 0x42;
        f[1] = 0x4D;
        f[2..4].copy_from_slice(&payload_len.to_be_bytes());
        for (i, value) in pm.iter().enumerate() {
            f[4 + i * 2..6 + i * 2].copy_from_slice(&value.to_be_bytes());
        }
        f
    }

    fn standard(pm: [u16; 6], bins: [u16; 6]) -> Vec<u8> {
        let mut f = base(28, pm);
        for (i, value) in bins.iter().enumerate() {
            f[16 + i * 2..18 + i * 2].copy_from_slice(&value.to_be_bytes());
        }
        f[28] = 0x80; // version
        f[29] = 0x00; // error code
        seal(&mut f);
        f
    }

    fn t_frame(pm: [u16; 6], bins: [u16; 4], temp_x10: i16, hum_x10: u16) -> Vec<u8> {
        let mut f = base(28, pm);
        for (i, value) in bins.iter().enumerate() {
            f[16 + i * 2..18 + i * 2].copy_from_slice(&value.to_be_bytes());
        }
        f[24..26].copy_from_slice(&temp_x10.to_be_bytes());
        f[26..28].copy_from_slice(&hum_x10.to_be_bytes());
        f[28] = 0x80;
        f[29] = 0x00;
        seal(&mut f);
        f
    }

    fn st_frame(pm: [u16; 6], bins: [u16; 6], hcho_raw: u16, temp_x10: i16, hum_x10: u16) -> Vec<u8> {
        let mut f = base(36, pm);
        for (i, value) in bins.iter().enumerate() {
            f[16 + i * 2..18 + i * 2].copy_from_slice(&value.to_be_bytes());
        }
        f[28..30].copy_from_slice(&hcho_raw.to_be_bytes());
        f[30..32].copy_from_slice(&temp_x10.to_be_bytes());
        f[32..34].copy_from_slice(&hum_x10.to_be_bytes());
        f[36] = 0x80;
        f[37] = 0x00;
        seal(&mut f);
        f
    }

    #[test]
    fn standard_frame_parses_mass_and_six_counts() {
        let raw = standard([4, 7, 9, 5, 8, 10], [1000, 100, 50, 10, 5, 1]);
        let reading = Reading::parse(&raw, Model::Standard).expect("valid frame");

        assert_eq!(reading.pm1_0_cf1, 4);
        assert_eq!(reading.pm2_5_cf1, 7);
        assert_eq!(reading.pm10_cf1, 9);
        assert_eq!(reading.pm1_0_atm, 5);
        assert_eq!(reading.pm2_5_atm, 8);
        assert_eq!(reading.pm10_atm, 10);
        assert_eq!(reading.counts, Some(Counts::Six([1000, 100, 50, 10, 5, 1])));
        assert_eq!(reading.temperature_c, None);
        assert_eq!(reading.humidity_percent, None);
        assert_eq!(reading.hcho_raw, None);
        assert_eq!(reading.version, 0x80);
        assert_eq!(reading.error, 0);
    }

    #[test]
    fn t_variant_parses_four_counts_and_signed_climate() {
        let raw = t_frame([4, 7, 9, 5, 8, 10], [1000, 100, 50, 10], -50, 555);
        let reading = Reading::parse(&raw, Model::Pms5003T).expect("valid frame");

        assert_eq!(reading.counts, Some(Counts::Four([1000, 100, 50, 10])));
        assert_eq!(reading.temperature_c, Some(-5.0));
        assert_eq!(reading.humidity_percent, Some(55.5));
        assert_eq!(reading.hcho_raw, None);
        assert_eq!(reading.version, 0x80);
    }

    #[test]
    fn st_variant_parses_hcho_and_climate() {
        let raw = st_frame([4, 7, 9, 5, 8, 10], [1000, 100, 50, 10, 5, 1], 123, 213, 487);
        let reading = Reading::parse(&raw, Model::Pms5003ST).expect("valid frame");

        assert_eq!(reading.counts, Some(Counts::Six([1000, 100, 50, 10, 5, 1])));
        assert_eq!(reading.hcho_raw, Some(123));
        assert_eq!(reading.temperature_c, Some(21.3));
        assert_eq!(reading.humidity_percent, Some(48.7));
        assert_eq!(reading.version, 0x80);
        assert_eq!(reading.error, 0);
    }

    #[test]
    fn rejects_frame_whose_length_does_not_match_the_model() {
        let standard = standard([4, 7, 9, 5, 8, 10], [10, 5, 2, 1, 0, 0]);
        let extended = st_frame([4, 7, 9, 5, 8, 10], [10, 5, 2, 1, 0, 0], 0, 213, 487);

        assert!(Reading::parse(&standard, Model::Pms5003ST).is_none());
        assert!(Reading::parse(&extended, Model::Standard).is_none());
        assert!(Reading::parse(&extended, Model::Pms5003T).is_none());
    }

    #[test]
    fn rejects_a_flipped_byte() {
        let mut raw = standard([4, 7, 9, 5, 8, 10], [1000, 100, 50, 10, 5, 1]);
        raw[7] ^= 0x01;
        assert!(Reading::parse(&raw, Model::Standard).is_none());
    }

    #[test]
    fn rejects_a_wrong_payload_length_field() {
        let mut raw = standard([4, 7, 9, 5, 8, 10], [1000, 100, 50, 10, 5, 1]);
        raw[3] = 0x24;
        // The checksum still covers the mutated byte, so this must be caught by
        // the length check, not the checksum.
        seal(&mut raw);
        assert!(Reading::parse(&raw, Model::Standard).is_none());
    }

    #[test]
    fn detects_non_monotonic_counts() {
        // >2.5um larger than >1.0um is physically impossible for cumulative bins.
        let counts = Counts::Six([18890, 1162, 107, 136, 0, 124]);
        assert!(!counts.is_monotonic());
        assert!(Counts::Four([1000, 100, 50, 10]).is_monotonic());
    }

    #[test]
    fn header_sync_handles_noise_and_repeated_start() {
        let mut sync = HeaderSync::default();
        for byte in [0x00, 0x42] {
            assert!(!sync.push(byte));
        }
        assert!(sync.push(0x4D));

        // 0x42 0x42 0x4D: the first 0x42 must be kept as a possible start.
        let mut sync = HeaderSync::default();
        assert!(!sync.push(0x42));
        assert!(!sync.push(0x42));
        assert!(sync.push(0x4D));

        // A false start followed by the real header.
        let mut sync = HeaderSync::default();
        assert!(!sync.push(0x42));
        assert!(!sync.push(0x00));
        assert!(!sync.push(0x42));
        assert!(sync.push(0x4D));
    }

    struct SliceReader {
        data: Vec<u8>,
        pos: usize,
    }

    impl embedded_io::ErrorType for SliceReader {
        type Error = embedded_io::ErrorKind;
    }

    impl embedded_io::Read for SliceReader {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            if self.pos == self.data.len() {
                return Err(embedded_io::ErrorKind::Other);
            }
            let n = buf.len().min(self.data.len() - self.pos);
            buf[..n].copy_from_slice(&self.data[self.pos..self.pos + n]);
            self.pos += n;
            Ok(n)
        }
    }

    #[test]
    fn blocking_read_skips_noise_and_bad_frames() {
        let mut data = vec![0x00, 0x42, 0x00];
        let mut bad = standard([9, 9, 9, 9, 9, 9], [10, 5, 2, 1, 0, 0]);
        bad[7] ^= 0x01;
        data.extend_from_slice(&bad);

        let good = standard([4, 7, 9, 5, 8, 10], [1000, 100, 50, 10, 5, 1]);
        data.extend_from_slice(&good);

        let reader = SliceReader { data, pos: 0 };
        let mut sensor = blocking::Pmsx003::new(reader, Config::default());
        let reading = sensor.read_frame().expect("good frame after noise");
        assert_eq!(reading.pm2_5_cf1, 7);
        assert_eq!(reading.counts, Some(Counts::Six([1000, 100, 50, 10, 5, 1])));
    }
}
