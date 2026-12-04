# edrv-mhz19

Rust driver for the Winsen MH-Z19 / MH-Z19B NDIR CO2 sensor.

## Overview

The MH-Z19 is a CO2 sensor with a request/response UART protocol at 9600 8N1.
Both directions use 9-byte packets; the driver validates the start byte, the
command echo and the checksum of every response.

Both an async and a blocking API are provided:

| module | traits required |
|---|---|
| `edrv_mhz19::MHZ19` | `embedded_io_async::Read + Write` |
| `edrv_mhz19::blocking::MHZ19` | `embedded_io::Read + Write` |

Being generic over the standard `embedded-io` traits means the driver works with
any HAL that implements them.

## Calibration

`calibrate_zero` assumes the sensor has been sitting in **fresh air of about
400 ppm for at least 20 minutes** - "zero" is 400 ppm, not 0 ppm. `calibrate_span`
needs a known reference gas and should follow the zero calibration.

### Automatic baseline correction (ABC)

ABC is enabled in the sensor firmware and left alone by this driver. Every 24
hours the sensor treats that period's lowest reading as 400 ppm. In a room that
never sees fresh air the "daily minimum" is the room's own level, so ABC drags
every reading down - a steady ~1000 ppm collapsing to 400 ppm. If exhaled breath
no longer pushes a reading well over 2000 ppm for a few seconds, the baseline has
drifted.

For such a sensor, disable ABC once with `set_auto_calibration(false)` and
calibrate the zero point in fresh air. Disabling stops further drift but does not
repair a baseline that has already shifted, so calibrate first (or immediately
after). Sensors that do see fresh air daily should keep ABC enabled.

All three commands (`0x79`, `0x87`, `0x88`) are **send-only** in this driver,
because the datasheet specifies that the sensor does not acknowledge them. A
successful call means the bytes reached the UART, not that the sensor applied
them; confirm the effect by watching later readings.

```rust
sensor.set_auto_calibration(false).await?; // 0x79 0x00, ABC off
sensor.set_auto_calibration(true).await?;  // 0x79 0xA0, ABC on
sensor.calibrate_zero().await?;            // 0x87, only in ~400 ppm air
```

The setting persists in the sensor's EEPROM, though some clone firmwares reset
it, so re-sending at boot is harmless. Calibration writes persistent state, so
keep it out of periodic read loops.

## Timeouts

`embedded-io` has no timeout concept, so `read_co2` blocks until the transport
delivers nine bytes. Wrap the transport or the call in a timeout in the
application if a missing sensor must not hang the caller.

## Maintenance

This project is maintained by the embedded-drivers team. Our organization's goal
is to provide consistent driver access interfaces for embedded Rust and to
maintain these drivers collectively to avoid orphaned crates.

## License

Licensed under either of MIT or Apache-2.0, at your option.
