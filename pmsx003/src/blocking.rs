//! Blocking-mode driver for Plantower PMSx003 particulate sensors.
//!
//! See the [crate documentation](crate) for the frame layouts, the supported
//! models and the notes on field reliability.

use embedded_io::{Read, ReadExactError};

use crate::{Config, Error, HEADER, HeaderSync, MAX_FRAME_LEN, MAX_PAYLOAD_LEN, Reading};

/// PMSx003 driver, blocking.
pub struct Pmsx003<UART> {
    uart: UART,
    config: Config,
    buffer: [u8; MAX_FRAME_LEN],
}

impl<UART> Pmsx003<UART>
where
    UART: Read,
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
    /// never sends anything blocks forever.
    pub fn read_frame(&mut self) -> Result<Reading, Error<UART::Error>> {
        loop {
            self.sync()?;

            self.buffer[0] = HEADER[0];
            self.buffer[1] = HEADER[1];
            self.uart
                .read_exact(&mut self.buffer[2..4])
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
                .map_err(map_read_exact_error)?;

            if let Some(reading) = Reading::parse(&self.buffer[..end], self.config.model) {
                return Ok(reading);
            }
            // Bad frame: drop sync and hunt for the next header.
        }
    }

    /// Consume bytes until the `0x42 0x4D` header has been seen.
    fn sync(&mut self) -> Result<(), Error<UART::Error>> {
        let mut sync = HeaderSync::default();
        let mut byte = [0u8; 1];

        loop {
            let read = self.uart.read(&mut byte).map_err(Error::Transport)?;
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
