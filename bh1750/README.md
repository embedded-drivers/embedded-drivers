# edrv-bh1750

Rust driver for the BH1750FVI ambient light sensor.

## Overview

The BH1750 is a 16-bit digital ambient light sensor with an I2C interface. Its
7-bit address is selected by the `ADDR` pin: `0x23` when `ADDR` is low and
`0x5C` when it is high.

This crate provides an asynchronous API (`edrv_bh1750::BH1750`) and a blocking
one (`edrv_bh1750::blocking::BH1750`) built on `embedded-hal` v1 and
`embedded-hal-async` v1.

## Maintenance

This project is maintained by the embedded-drivers team. Our organization's goal is to provide consistent driver access interfaces for embedded Rust and to maintain these drivers collectively to avoid orphaned crates.

## Features

- Continuous or one-time measurement
- Three resolutions: 1 lx, 0.5 lx and 4 lx
- Raw readings and lux conversion
- Dark-threshold helper

## Usage

```rust,ignore
use edrv_bh1750::{BH1750, Config};

let mut sensor = BH1750::new_primary(i2c);
sensor.init(Config::default(), &mut delay).await?;
let lux = sensor.read_lux(&mut delay).await?;
```

## Documentation

[Docs.rs link](https://docs.rs/edrv-bh1750/)

## Contributing & License

Please refer to [embedded-drivers](https://github.com/embedded-drivers/embedded-drivers)
