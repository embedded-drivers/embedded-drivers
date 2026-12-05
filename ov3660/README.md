# edrv-ov3660

Rust driver for the OmniVision OV3660 3-megapixel camera sensor.

## Overview

The OV3660 is a 2048x1536 CMOS image sensor with a DVP parallel interface and
an SCCB control interface (I2C-compatible, 16-bit register addresses, 7-bit
address `0x3C`). This crate programs the sensor: reset and defaults, pixel
format, resolution, JPEG quality, white balance, brightness, contrast,
saturation, sharpness and mirror/flip.

Pixel capture is deliberately out of scope. DVP reception, DMA buffers and
frame assembly are platform-specific and belong to the HAL; on ESP32-S3 that is
`esp-hal`'s `lcd_cam::cam` peripheral.

The API is blocking, built on `embedded-hal` v1. Camera configuration is a
handful of register writes, so an asynchronous API would add little; the
capture path is where concurrency matters.

## Maintenance

This project is maintained by the embedded-drivers team. Our organization's goal is to provide consistent driver access interfaces for embedded Rust and to maintain these drivers collectively to avoid orphaned crates.

## Features

- Probe and reset, then apply the sensor's default register table.
- JPEG and RGB565 output.
- 4:3 resolutions from 320x240 (QVGA) up to 2048x1536 (QXGA).
- JPEG quality from 1 to 63.
- White-balance presets: auto, sunny, cloudy, office, home.
- Brightness, contrast, saturation and sharpness adjustment.
- Horizontal mirror and vertical flip.
- Raw 16-bit-address register read/write and register-table application.

## Usage

```rust,ignore
use edrv_ov3660::{Config, Ov3660, PixelFormat, Resolution, WhiteBalance};

let mut camera = Ov3660::new(sccb, delay, Config::new(10_000_000));
camera.init(PixelFormat::Jpeg, Resolution::Qvga)?;
camera.set_quality(12)?;

// Later, for a larger frame:
camera.set_resolution(Resolution::Vga)?;

// Adjust the picture:
camera.set_white_balance(WhiteBalance::Sunny)?;
camera.set_brightness(1)?;
camera.set_mirror_flip(true, false)?;
```

`Config::xclk_hz` must match the XCLK the HAL actually drives into the sensor;
the driver derives its PLL dividers from it. The default is 10 MHz, which
produces a 50 MHz SYSCLK and a 10 MHz PCLK in JPEG mode. QXGA uses a slower PLL
so the full-resolution JPEG pipeline can keep up.

JPEG frames have a scene-dependent length. The capture side should locate the
`FF D8` (SOI) and `FF D9` (EOI) markers inside the DMA buffer instead of
assuming a fixed frame size. QXGA JPEG needs a capture buffer large enough for
the scene; plan for several hundred kilobytes.

## Wiring

SCCB uses the sensor's SIO_C/SIO_D pins. The sensor also needs XCLK, a power
enable if the board has one, and the DVP bus (PCLK, VSYNC, HREF, D0..D7) for
capture. Check the board schematic: some modules gate the camera's 3.3 V rail
behind a MOSFET controlled by a GPIO, and the sensor will not answer SCCB until
that rail is enabled.

## Attribution

The register tables are adapted from Espressif's
[esp32-camera](https://github.com/espressif/esp32-camera) OV3660 driver, which
descends from the OpenMV project (MIT). This crate is distributed under
`MIT OR Apache-2.0`.

## Documentation

[Docs.rs link](https://docs.rs/edrv-ov3660/)

## Contributing & License

Please refer to [embedded-drivers](https://github.com/embedded-drivers/embedded-drivers)
