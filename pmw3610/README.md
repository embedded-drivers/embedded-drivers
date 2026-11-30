# edrv-pmw3610

Rust driver for the PixArt PMW3610DM-SUDU low-power laser mouse sensor.

## Overview

The PMW3610 is a low-power laser mouse sensor with a 3-wire SPI interface: a
single half-duplex `SDIO` data line, `SCLK` and `NCS`. The bus must be
configured for SPI mode 3 (CPOL = 1, CPHA = 1), MSB first. Reads insert the
datasheet's `tSRAD` gap between the address and data bytes with
`embedded_hal::spi::Operation::DelayNs`, so the `SpiDevice` must support that
variant. Writes are bracketed by the sensor's SPI clock request and need a
`DelayNs`.

The part number is frequently mistyped as "PWM3610"; this crate uses the
correct "PMW3610". The register map and power-up sequence follow the
PMW3610DM-SUDU datasheet (PMS0003-PMW3610DM-SUDU-DS-R2.4).

This crate provides an asynchronous API (`edrv_pmw3610::PMW3610`) and a
blocking one (`edrv_pmw3610::blocking::PMW3610`) built on `embedded-hal` v1
and `embedded-hal-async` v1.

## Maintenance

This project is maintained by the embedded-drivers team. Our organization's goal is to provide consistent driver access interfaces for embedded Rust and to maintain these drivers collectively to avoid orphaned crates.

## Features

- Power-up sequence and sensor self-test
- Motion burst read: motion flag, signed X/Y deltas
- Resolution from 200 to 3200 CPI in steps of 200
- X/Y swap and inversion
- Suspend and resume
- Raw register access

## Usage

```rust,ignore
use edrv_pmw3610::{Config, PMW3610};

let mut sensor = PMW3610::new(spi);
sensor.init(Config::default(), &mut delay).await?;

let motion = sensor.read_motion().await?;
if motion.detected {
    // motion.dx, motion.dy
}
```

## Documentation

[Docs.rs link](https://docs.rs/edrv-pmw3610/)

## Contributing & License

Please refer to [embedded-drivers](https://github.com/embedded-drivers/embedded-drivers)
