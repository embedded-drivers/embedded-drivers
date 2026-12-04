//! Driver for the Winsen MH-Z19 / MH-Z19B NDIR CO2 sensor.
//!
//! This is the **async** driver. See [`blocking`] for the blocking one.
//!
//! The sensor speaks a request/response protocol over a 9600 8N1 UART. Both
//! directions are 9-byte packets:
//!
//! ```text
//!   [0] 0xFF  start byte
//!   [1] 0x01  sensor address (command) / command echo (response)
//!   [2] command
//!   [3..8] data, checksum in [8]
//! ```
//!
//! Checksum = `255 - sum(bytes[1..8]) + 1`.
//!
//! # Transport
//!
//! The driver is generic over [`embedded_io_async::Read`] +
//! [`embedded_io_async::Write`], so it works with any HAL that implements the
//! standard serial traits.
//!
//! # No timeouts here
//!
//! `embedded-io` has no notion of a timeout, so every read blocks until the
//! transport delivers. `read_co2` on a sensor that is unpowered or mis-wired
//! therefore blocks forever rather than returning an error: wrap the transport
//! (or the future) with a timeout in the application if that matters.
//!
//! For the same reason the calibration commands, which the Winsen datasheet
//! specifies as commands the sensor does not answer, are send-only here. A
//! sensor that does not answer them would otherwise hang the caller.
//!
//! # Resynchronising
//!
//! Responses are found byte by byte: junk before a `0xFF` start byte is
//! skipped, and an invalid candidate slides the window one byte instead of
//! losing the frame. `README.md` has the details and the remaining limits.

#![cfg_attr(not(test), no_std)]

pub mod blocking;

/// Version of this crate, from its own manifest. Handy for `*_info` metrics.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// The sensor's address byte. MH-Z19 sensors are point-to-point, so this is a
/// constant rather than something to configure.
pub const ADDRESS: u8 = 0x01;

/// Packet framing.
pub const START_BYTE: u8 = 0xFF;
pub const PACKET_LEN: usize = 9;

/// Upper bound on bytes scanned for one response. A real frame needs 9; the rest
/// covers skipping a partial stale frame at 9600 baud without hanging forever.
const MAX_SCAN_BYTES: u32 = 64;

/// Byte-at-a-time frame finder; see `README.md` for the resync strategy.
pub(crate) struct FrameSync {
    buf: [u8; PACKET_LEN],
    filled: usize,
    scanned: u32,
    /// Echo byte a valid frame must carry.
    command: u8,
    last_error: FrameError,
}

/// A framing problem, independent of the transport's error type so the finder
/// stays non-generic and `Copy`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FrameError {
    BadStartByte(u8),
    WrongCommand { expected: u8, got: u8 },
    BadChecksum { expected: u8, got: u8 },
}

impl<E> From<FrameError> for Error<E> {
    fn from(error: FrameError) -> Self {
        match error {
            FrameError::BadStartByte(byte) => Error::BadStartByte(byte),
            FrameError::WrongCommand { expected, got } => Error::WrongCommand { expected, got },
            FrameError::BadChecksum { expected, got } => Error::BadChecksum { expected, got },
        }
    }
}

/// Outcome of the frame search: a whole packet, or the last framing error seen.
pub(crate) type SyncResult = Result<[u8; PACKET_LEN], FrameError>;

impl FrameSync {
    pub(crate) fn new(command: u8) -> Self {
        Self {
            buf: [0u8; PACKET_LEN],
            filled: 0,
            scanned: 0,
            command,
            last_error: FrameError::BadStartByte(0),
        }
    }

    /// Feed one byte. `None` means keep reading; `Some` is the outcome.
    pub(crate) fn push(&mut self, byte: u8) -> Option<SyncResult> {
        self.scanned += 1;
        if self.scanned > MAX_SCAN_BYTES {
            return Some(Err(self.last_error));
        }

        if self.filled == PACKET_LEN {
            self.buf.copy_within(1.., 0);
            self.filled -= 1;
        }
        self.buf[self.filled] = byte;
        self.filled += 1;

        // Only a window that starts at a start byte is a candidate frame; any
        // other window is just junk sliding through.
        if self.filled < PACKET_LEN || self.buf[0] != START_BYTE {
            return None;
        }

        match validate_frame(&self.buf, self.command) {
            Ok(()) => Some(Ok(self.buf)),
            Err(e) => {
                self.last_error = e;
                None
            }
        }
    }
}

/// Command bytes.
pub mod cmds {
    /// Read the CO2 concentration.
    pub const READ_CO2: u8 = 0x86;
    /// Zero point calibration (assumes the sensor sits in ~400 ppm air).
    pub const CALIBRATE_ZERO: u8 = 0x87;
    /// Span point calibration.
    pub const CALIBRATE_SPAN: u8 = 0x88;
    /// Automatic baseline correction on/off.
    pub const ABC: u8 = 0x79;
    /// Detection range.
    pub const RANGE: u8 = 0x99;
}

/// Detection range values the sensor accepts.
pub const RANGE_MIN_PPM: u16 = 1000;
pub const RANGE_MAX_PPM: u16 = 10000;

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The transport failed.
    Transport(E),
    /// The stream ended before a full packet arrived.
    UnexpectedEof,
    /// The packet did not begin with `0xFF`.
    BadStartByte(u8),
    /// The packet did not echo the command that was sent.
    WrongCommand { expected: u8, got: u8 },
    /// The checksum did not match.
    BadChecksum { expected: u8, got: u8 },
    /// An argument was outside the range the sensor accepts.
    InvalidArgument,
}

/// Checksum over bytes 1..=7, as specified by the Winsen datasheet
/// (`255 - sum; sum++`).
pub fn checksum(packet: &[u8; PACKET_LEN]) -> u8 {
    let sum = packet[1..PACKET_LEN - 1]
        .iter()
        .fold(0u8, |acc, byte| acc.wrapping_add(*byte));
    0xFFu8.wrapping_sub(sum).wrapping_add(1)
}

/// Build a command packet with the correct header and checksum.
pub fn build_command(command: u8, b3: u8, b4: u8, b5: u8, b6: u8, b7: u8) -> [u8; PACKET_LEN] {
    let mut packet = [START_BYTE, ADDRESS, command, b3, b4, b5, b6, b7, 0x00];
    packet[PACKET_LEN - 1] = checksum(&packet);
    packet
}

/// Check start byte, command echo and checksum of a candidate frame.
pub(crate) fn validate_frame(packet: &[u8; PACKET_LEN], command: u8) -> Result<(), FrameError> {
    if packet[0] != START_BYTE {
        return Err(FrameError::BadStartByte(packet[0]));
    }
    if packet[1] != command {
        return Err(FrameError::WrongCommand {
            expected: command,
            got: packet[1],
        });
    }

    let expected = checksum(packet);
    if packet[PACKET_LEN - 1] != expected {
        return Err(FrameError::BadChecksum {
            expected,
            got: packet[PACKET_LEN - 1],
        });
    }

    Ok(())
}

/// A decoded `0x86` response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reading {
    /// CO2 concentration in ppm.
    pub co2_ppm: u16,
    /// The sensor's internal temperature, in degrees Celsius.
    ///
    /// This is `response[4] - 40`; on several MH-Z19B firmware revisions that
    /// byte is zero or unused, which shows up as a constant -40 C.
    pub temperature_c: i16,
    /// The status/accuracy byte, `response[5]`.
    pub status: u8,
    /// `response[6..8]`. The datasheet does not define this field, and community
    /// documentation reports that it needs further calculation before it means
    /// anything, so treat it as diagnostic only.
    pub min_co2_ppm: u16,
}

impl Reading {
    /// Decode the fields of a `0x86` response. The packet is assumed to have
    /// been validated already.
    pub fn from_packet(packet: &[u8; PACKET_LEN]) -> Self {
        Self {
            co2_ppm: u16::from_be_bytes([packet[2], packet[3]]),
            temperature_c: packet[4] as i16 - 40,
            status: packet[5],
            min_co2_ppm: u16::from_be_bytes([packet[6], packet[7]]),
        }
    }
}

/// MH-Z19 driver.
pub struct MHZ19<UART> {
    uart: UART,
    /// Last command sent, checked against the response's echo byte.
    command: u8,
    /// Last response packet.
    response: [u8; PACKET_LEN],
}

impl<UART> MHZ19<UART>
where
    UART: embedded_io_async::Read + embedded_io_async::Write,
{
    /// Create a driver from any byte-stream transport.
    pub fn new(uart: UART) -> Self {
        Self {
            uart,
            command: 0,
            response: [0; PACKET_LEN],
        }
    }

    /// Consume the driver and return the transport.
    pub fn release(self) -> UART {
        self.uart
    }

    /// The raw packet from the last exchange.
    pub fn last_response(&self) -> &[u8; PACKET_LEN] {
        &self.response
    }

    /// Send a command and read its response, validating framing.
    async fn exchange(
        &mut self,
        command: u8,
        b3: u8,
        b4: u8,
        b5: u8,
        b6: u8,
        b7: u8,
    ) -> Result<(), Error<UART::Error>> {
        self.command = command;
        let packet = build_command(command, b3, b4, b5, b6, b7);
        self.uart.write_all(&packet).await.map_err(Error::Transport)?;
        self.receive().await
    }

    /// Send a command that the sensor does not acknowledge.
    async fn send_only(
        &mut self,
        command: u8,
        b3: u8,
        b4: u8,
        b5: u8,
        b6: u8,
        b7: u8,
    ) -> Result<(), Error<UART::Error>> {
        let packet = build_command(command, b3, b4, b5, b6, b7);
        self.uart.write_all(&packet).await.map_err(Error::Transport)
    }

    /// Read one response packet and validate it.
    async fn receive(&mut self) -> Result<(), Error<UART::Error>> {
        use embedded_io_async::ReadExactError;

        let mut sync = FrameSync::new(self.command);
        let mut byte = [0u8; 1];
        loop {
            self.uart.read_exact(&mut byte).await.map_err(|e| match e {
                ReadExactError::UnexpectedEof => Error::UnexpectedEof,
                ReadExactError::Other(e) => Error::Transport(e),
            })?;

            match sync.push(byte[0]) {
                None => {}
                Some(Ok(frame)) => {
                    self.response = frame;
                    return Ok(());
                }
                Some(Err(e)) => return Err(e.into()),
            }
        }
    }

    /// Read the CO2 concentration (`0x86`).
    pub async fn read_co2(&mut self) -> Result<Reading, Error<UART::Error>> {
        self.exchange(cmds::READ_CO2, 0x00, 0x00, 0x00, 0x00, 0x00).await?;
        Ok(Reading::from_packet(&self.response))
    }

    /// Zero point calibration (`0x87`).
    ///
    /// The datasheet requires the sensor to have sat in **fresh air at about
    /// 400 ppm for at least 20 minutes** first. "Zero" means 400 ppm, not
    /// 0 ppm; running this in an occupied room bakes a wrong baseline into the
    /// sensor. Send-only, because the sensor does not acknowledge it.
    pub async fn calibrate_zero(&mut self) -> Result<(), Error<UART::Error>> {
        self.send_only(cmds::CALIBRATE_ZERO, 0x00, 0x00, 0x00, 0x00, 0x00).await
    }

    /// Span point calibration (`0x88`) against a known reference gas.
    ///
    /// Do the zero calibration first. Rejects spans below 1000 ppm, which is the
    /// lowest span the sensor documents. Send-only.
    pub async fn calibrate_span(&mut self, span_ppm: u16) -> Result<(), Error<UART::Error>> {
        if span_ppm < RANGE_MIN_PPM {
            return Err(Error::InvalidArgument);
        }
        let [msb, lsb] = span_ppm.to_be_bytes();
        self.send_only(cmds::CALIBRATE_SPAN, msb, lsb, 0x00, 0x00, 0x00).await
    }

    /// Turn automatic baseline correction on or off (`0x79`). Send-only.
    /// ABC ships enabled and is wrong for sensors that never see fresh air, where
    /// it drags readings down to 400 ppm; see `README.md` for the caveats.
    pub async fn set_auto_calibration(&mut self, enabled: bool) -> Result<(), Error<UART::Error>> {
        let value = if enabled { 0xA0 } else { 0x00 };
        self.send_only(cmds::ABC, value, 0x00, 0x00, 0x00, 0x00).await
    }

    /// Set the detection range (`0x99`). Send-only.
    ///
    /// The value goes big-endian in bytes 6..8; 2000 ppm is what the sensor is
    /// most accurate at.
    pub async fn set_detection_range(&mut self, range_ppm: u16) -> Result<(), Error<UART::Error>> {
        if !(RANGE_MIN_PPM..=RANGE_MAX_PPM).contains(&range_ppm) {
            return Err(Error::InvalidArgument);
        }
        let [msb, lsb] = range_ppm.to_be_bytes();
        self.send_only(cmds::RANGE, 0x00, 0x00, 0x00, msb, lsb).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_co2_command_matches_the_known_good_packet() {
        // 0xFF 01 86 00 00 00 00 00 79 is the packet every MH-Z19 datasheet and
        // driver implementation agrees on.
        assert_eq!(
            build_command(cmds::READ_CO2, 0, 0, 0, 0, 0),
            [0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79]
        );
    }

    #[test]
    fn checksum_matches_reference_vectors() {
        assert_eq!(checksum(&[0xFF, 0x01, 0x86, 0, 0, 0, 0, 0, 0]), 0x79);
        assert_eq!(checksum(&[0xFF, 0x01, 0x87, 0, 0, 0, 0, 0, 0]), 0x78);
        // Span 2000 ppm: FF 01 88 07 D0 00 00 00 A0
        assert_eq!(checksum(&[0xFF, 0x01, 0x88, 0x07, 0xD0, 0, 0, 0, 0]), 0xA0);
    }

    #[test]
    fn decodes_a_reading() {
        // 0x019A = 410 ppm, byte[4] = 0x48 -> 32 C.
        let mut packet = [0xFF, 0x86, 0x01, 0x9A, 0x48, 0x00, 0x00, 0x00, 0x00];
        packet[8] = checksum(&packet);
        assert_eq!(packet[8], 0x97);

        let reading = Reading::from_packet(&packet);
        assert_eq!(reading.co2_ppm, 410);
        assert_eq!(reading.temperature_c, 32);
        assert_eq!(reading.status, 0);
    }

    fn frame_bytes(ppm: u16) -> [u8; PACKET_LEN] {
        let [high, low] = ppm.to_be_bytes();
        let mut packet = [0xFF, cmds::READ_CO2, high, low, 0x48, 0x00, 0x00, 0x00, 0x00];
        packet[8] = checksum(&packet);
        packet
    }

    /// Feed a byte stream to a fresh `FrameSync` and return the first outcome.
    fn sync_stream(bytes: &[u8]) -> Option<SyncResult> {
        let mut sync = FrameSync::new(cmds::READ_CO2);
        for &byte in bytes {
            if let Some(outcome) = sync.push(byte) {
                return Some(outcome);
            }
        }
        None
    }

    #[test]
    fn accepts_a_clean_frame() {
        let frame = frame_bytes(410);
        let found = sync_stream(&frame).expect("frame must be found").unwrap();
        assert_eq!(found, frame);
    }

    #[test]
    fn skips_leading_garbage() {
        // A partially drained stale frame, then a complete valid one.
        let frame = frame_bytes(410);
        let mut stream = [0x00u8, 0x86, 0x01].to_vec();
        stream.extend_from_slice(&frame);

        let found = sync_stream(&stream).expect("frame must be found").unwrap();
        assert_eq!(found, frame);
    }

    #[test]
    fn survives_a_start_byte_inside_the_data() {
        // 511 ppm is 0x01FF, so the low data byte is a start byte. A finder that
        // resynchronised on it would lose the real frame.
        let frame = frame_bytes(511);
        assert_eq!(frame[3], 0xFF);

        let found = sync_stream(&frame).expect("frame must be found").unwrap();
        assert_eq!(Reading::from_packet(&found).co2_ppm, 511);
    }

    #[test]
    fn skips_a_frame_for_another_command() {
        let mut stale = frame_bytes(410);
        stale[1] = cmds::ABC;
        stale[8] = checksum(&stale);

        let frame = frame_bytes(612);
        let mut stream = stale.to_vec();
        stream.extend_from_slice(&frame);

        let found = sync_stream(&stream).expect("frame must be found").unwrap();
        assert_eq!(Reading::from_packet(&found).co2_ppm, 612);
    }

    #[test]
    fn reports_the_last_framing_error_when_the_budget_runs_out() {
        let mut frame = frame_bytes(410);
        frame[1] = cmds::ABC;
        frame[8] = checksum(&frame);

        // A lone stale frame, then silence: the finder shifts it byte by byte
        // and, with no real frame to find, must report what went wrong.
        let mut stream = frame.to_vec();
        stream.resize(MAX_SCAN_BYTES as usize + 8, 0);

        match sync_stream(&stream) {
            Some(Err(FrameError::WrongCommand { expected, got })) => {
                assert_eq!(expected, cmds::READ_CO2);
                assert_eq!(got, cmds::ABC);
            }
            other => panic!("expected WrongCommand, got {other:?}"),
        }
    }

    #[test]
    fn gives_up_after_the_scan_budget() {
        // No start byte anywhere: the search must terminate rather than spin.
        let stream = [0u8; MAX_SCAN_BYTES as usize + 8];
        assert!(sync_stream(&stream).is_some_and(|r| r.is_err()));
    }
}
