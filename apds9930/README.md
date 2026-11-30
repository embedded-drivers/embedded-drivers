# edrv-apds9930

Rust driver for the APDS9930 ambient light and proximity sensor.

## Overview

The APDS9930 combines an ambient light sensor (ALS) with an infrared proximity
detector in a single package with an I2C interface at address `0x39`.

This crate provides an asynchronous API (`edrv_apds9930::APDS9930`) and a
blocking one (`edrv_apds9930::blocking::APDS9930`) built on `embedded-hal` v1
and `embedded-hal-async` v1.

## Maintenance

This project is maintained by the embedded-drivers team. Our organization's goal is to provide consistent driver access interfaces for embedded Rust and to maintain these drivers collectively to avoid orphaned crates.

## Features

- Ambient light: raw channel data and lux conversion
- Proximity: raw proximity count
- ALS gain of 1x, 8x, 16x or 120x
- Proximity gain of 1x, 2x, 4x or 8x
- Configurable integration and wait times
- Raw register access

## Usage

```rust,ignore
use edrv_apds9930::{APDS9930, Config};

let mut sensor = APDS9930::new_primary(i2c);
sensor.init(Config::default(), &mut delay).await?;
let lux = sensor.read_lux().await?;
let proximity = sensor.read_proximity().await?;
```

## Documentation

[Docs.rs link](https://docs.rs/edrv-apds9930/)

## Contributing & License

Please refer to [embedded-drivers](https://github.com/embedded-drivers/embedded-drivers)
