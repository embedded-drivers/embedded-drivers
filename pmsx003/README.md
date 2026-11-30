# edrv-pmsx003

Rust driver for Plantower PMSx003 particulate sensors (PMS1003, PMS5003,
PMS7003, PMS9003) and their temperature/humidity variants. The mass-only
PMS3003 (20-byte payload) is not supported.

## Overview

These sensors stream frames over a 9600 8N1 UART without needing any command.
The driver validates the `0x42 0x4D` header, the payload length and the checksum
of every frame, and resynchronises on the header when the stream is misaligned.

"Compatible" models do not all use the same payload. Select the layout once at
construction:

```rust
use edrv_pmsx003::{Config, Model, Pmsx003};

let mut sensor = Pmsx003::new(uart, Config::new(Model::Standard));
```

| `Model` | example parts | payload | counts | climate |
|---------|---------------|---------|--------|---------|
| `Standard` | PMS1003/5003/7003/9003/A003 | 28 | 6 bins | - |
| `Pms5003T` | PMS5003T | 28 | 4 bins | temperature/humidity |
| `Pms5003ST` | PMS5003ST | 36 | 6 bins | HCHO, temperature/humidity |

`read_frame` returns a normalised `Reading`: the six mass concentrations plus
`counts`, `temperature_c`, `humidity_percent` and `hcho_raw` where the selected
layout provides them.

Both an async and a blocking API are provided:

| module | traits required |
|---|---|
| `edrv_pmsx003::Pmsx003` | `embedded_io_async::Read` |
| `edrv_pmsx003::blocking::Pmsx003` | `embedded_io::Read` |

Being generic over the standard `embedded-io` traits means the driver works with
any HAL that implements them.

## Field reliability

`pm1_0`, `pm2_5` and `pm10` are the measurements to use. The particle-count bins
are cumulative, so each must be less than or equal to the bin for the next
smaller diameter; `Counts::is_monotonic` checks that. Partially compatible
variants can violate it: anonymous clones may leave count fields unimplemented,
and the T/ST layouts reuse words for climate data, so configuring the wrong
model silently turns temperature/humidity into the last two "counts". Validate
the bins rather than trusting them.

## Timeouts

`embedded-io` has no timeout concept, so `read_frame` blocks until a valid frame
arrives. Wrap the transport or the call in a timeout in the application.

## Maintenance

This project is maintained by the embedded-drivers team. Our organization's goal
is to provide consistent driver access interfaces for embedded Rust and to
maintain these drivers collectively to avoid orphaned crates.

## License

Licensed under either of MIT or Apache-2.0, at your option.
