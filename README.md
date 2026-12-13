# MonitorAcquisition

Real-time vital-signs acquisition for an embedded Linux board (Raspberry Pi 4 built with Yocto).
It reads a **MAX30100** pulse oximeter (PPG) and an **ADS1115** ADC (ECG) over I2C, detects heart
rate and SpO2, and streams batches of samples and results to a Qt/C++ client through a Unix-domain
socket.

Written in C11 for a Linux course project. The program has no built-in knowledge of the board:
I2C bus, sensor addresses, GPIO lines and socket path come from a configuration file or the
command line.

## Features

- MAX30100 driver: SpO2 mode, FIFO read, sample rate selectable at build time.
- ADS1115 driver: continuous conversion at 250 SPS, ALERT/RDY used as the data-ready signal.
- Event-driven acquisition: GPIO falling-edge events (libgpiod) trigger each read, no polling.
- PPG processing: signal filtering, heart rate and SpO2.
- ECG processing: R-peak detection and heart rate.
- Binary protocol over an `AF_UNIX`/`SOCK_STREAM` socket (see `communication/inc/monitor_protocol.h`).
- Clean shutdown on `SIGINT`/`SIGTERM`.
- Optional instrumentation and CSV debug logs, disabled by default.

## Architecture

```
main.c                    parses the configuration, starts the acquisition
config/                   configuration file and command-line parsing
acquisition/              acquisition lifecycle and main event loop
interfaces/               i2c_bus (I2C access), gpio_events (libgpiod edge events)
drivers/                  max30100 (PPG), ads1115 (ECG)
processing/               ppg_processing (heart rate, SpO2), ecg_processing (heart rate)
communication/            monitor_interface (socket server, batching), monitor_protocol.h
debug/                    instrumentation, sample-rate monitor, raw PPG logger
```

```
 MAX30100 --I2C--+                                     +--> PPG processing --+
                 +--> acquisition loop <-- GPIO events |                     +--> socket --> Qt client
 ADS1115  --I2C--+                                     +--> ECG processing --+
```

Each module has an `inc/` and a `src/` directory.

## Requirements

- Yocto SDK for the target (the Makefile sources it; edit `SDK_ENV` at the top of the `Makefile`
  to match your installation).
- Target libraries: `libgpiod`, `libm`.
- Kernel I2C and GPIO character-device support (`/dev/i2c-*`, `/dev/gpiochip*`).

## Build

```sh
make            # builds build/release/monitor-acquisition
make clean
```

Build options (passed as `make CPPFLAGS=...`):

| Option                                       | Effect                                        |
| -------------------------------------------- | --------------------------------------------- |
| `-DPPG_SAMPLE_RATE_SPS=400`                  | MAX30100 sample rate (default 100)            |
| `-DINSTRUMENTATION_ENABLED=1`                | FIFO overflow and sample-rate diagnostics     |
| `-DINSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED=1` | Enables the raw/filtered PPG CSV logs         |

## Configuration

```sh
monitor-acquisition /etc/monitor-acquisition.conf
monitor-acquisition /etc/monitor-acquisition.conf --gpio-ppg-line 17
monitor-acquisition --i2c-device /dev/i2c-1 --ppg-i2c-address 0x57 ... (all required options)
```

Precedence: configuration file, then command-line options (a CLI option always wins). Every
setting is both a file key (`key = value`, `#` comments) and a `--key value` / `--key=value`
option. Numbers accept decimal or `0x` hexadecimal. Run with `--help` for the usage text.
A sample file is in [config/monitor-acquisition.conf](config/monitor-acquisition.conf).

Required (no default; startup fails and lists every missing key):

| Key               | Meaning                                         |
| ----------------- | ----------------------------------------------- |
| `i2c-device`      | I2C bus shared by both sensors, e.g. `/dev/i2c-5` |
| `ppg-i2c-address` | 7-bit MAX30100 address, e.g. `0x57`             |
| `ecg-i2c-address` | 7-bit ADS1115 address, `0x48`..`0x4B` by ADDR wiring |
| `gpio-chip`       | GPIO chip, e.g. `/dev/gpiochip0`                |
| `gpio-ppg-line`   | Data-ready line offset of the MAX30100          |
| `gpio-ecg-line`   | ALERT/RDY line offset of the ADS1115            |
| `socket`          | Unix socket path the Qt client connects to      |

Optional:

| Key                | Meaning                                          |
| ------------------ | ------------------------------------------------ |
| `ppg-raw-log`      | Raw IR CSV log (needs the logger build option)   |
| `ppg-filtered-log` | Filtered IR CSV log (needs the logger build option) |

## Hardware used in the sample configuration

| Device   | Purpose | I2C address | Data-ready GPIO line |
| -------- | ------- | ----------- | -------------------- |
| MAX30100 | PPG, SpO2 | `0x57`    | 16                   |
| ADS1115  | ECG       | `0x48`    | 20                   |

Both sensors share `/dev/i2c-5`; GPIO chip `/dev/gpiochip0`.

## Protocol

Every message starts with a `monitor_message_header_t` (`version`, `type`, `payloadSize`,
`sequence`). The two message types are an ECG batch (up to 32 samples plus heart rate) and a PPG
batch (up to 16 IR/red samples plus heart rate and SpO2). Messages are raw C structs: the
acquisition and the client must be built for the same architecture and protocol version. The
client must accumulate bytes until a whole message has been received.

The Qt client is in a separate repository, `QtPatientMonitor`, and must connect to the same
socket path configured here.

## Run

```sh
./monitor-acquisition /etc/monitor-acquisition.conf
```

It runs until `Ctrl+C` or `SIGTERM`, then releases the sensors, GPIO lines and socket.

## Code style

C11 built with `-Wall -Wextra -Wpedantic`. camelCase for functions, variables and fields; Doxygen
comment on every function; one signature format (return type on its own line, one parameter per
line); single-statement bodies without braces; no `goto`.
