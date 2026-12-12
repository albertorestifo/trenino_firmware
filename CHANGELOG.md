# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [3.7.0] - 2026-12-12

### Added
- **Resend input state on connect.** A host that sets bit 1 of the
  `IdentityRequest` flags gets every input's current state right after the
  response: analog values, every pressed button and matrix button, and
  active faults. Before, a switch that was already on when the app connected stayed
  unknown until it was moved.
- **Device serial.** A host that sets bit 2 gets a 17-byte `IdentityResponse`
  ending in a random 32-bit serial the device makes once and keeps in EEPROM,
  so the app can tell apart two boards that share a configuration. See
  [PROTOCOL.md](docs/PROTOCOL.md#identityrequest-0).

### Changed
- **About 1.4 KB more free flash on 32U4 boards** (Pro Micro, Leonardo, Micro;
  similar on the Uno, Nano and Mega), with no change to the protocol or to what
  the device does. AVR builds use `-mcall-prologues` and linker relaxation,
  incoming messages are decoded only for the types the device handles, all
  outgoing messages share one send path, and EEPROM access shares one byte loop.
  The cost: the main loop runs about 1% slower and peak stack use is about
  26 bytes higher.

## [3.6.0] - 2026-12-04

### Added
- **InputFault (message 22).** An analog input with nothing on its pin (signal
  wire off) is found by a probe every 100 ms and reported as open; an MT6701
  that stops answering is reported as not responding, and both report when they
  work again. A faulty input sends no values. Active faults repeat every 2 s.
  See docs/PROTOCOL.md.
- **The device reports its board.** A host that sets bit 0 of the new optional
  flags byte in `IdentityRequest` gets a 13-byte `IdentityResponse` whose last
  byte is the board the image was built for (`TRENINO_BOARD_ID`, one per
  environment), so a host can update firmware without asking which board a
  device is. Hosts that send the 5-byte request get the 12-byte response as
  before. See [PROTOCOL.md](docs/PROTOCOL.md#identityrequest-0).

### Fixed
- **Flashing a Pro Micro no longer needs the reset button.** Its bootloader looks
  for the reset key at RAM address 0x0800, which the inputs' memory covered once
  enough of them were configured, so the app's reset into the bootloader
  restarted the firmware instead. That address is now kept free, and the firmware
  finishes the reset itself.
- Running out of memory while applying a configuration no longer crashes the
  board: the module is skipped and reported as a ModuleError.

### Changed
- **Leaner firmware on the small boards** (figures measured before the input
  fault and board id additions, which take back about 1 KB of flash). On the Uno and Nano, flash drops from
  22928 to 20486 bytes and static RAM from 1244 to 854 bytes; on the Pro Micro,
  Leonardo and Micro, flash drops from 25010 to 22584 bytes (87% to 79% full) and
  RAM from 1207 to 817 bytes. The worst-case stack is about 300 bytes smaller, so
  more modules fit before the stack meets the heap.
  - Receive buffer 256 to 64 bytes, send buffer 128 to 16 bytes. Both are checked
    against the largest messages by a test.
  - The current configuration shares the Configure staging array instead of
    keeping a second copy. After a Configure that started and then failed or
    timed out, it reports no modules (the id is kept) until the next one
    completes or the device restarts; the modules already running are unaffected.
  - The heartbeat is a timestamp instead of a heap object.
  - Gauge setup uses 32-bit integer maths instead of 64-bit division and float
    `sqrt`, with identical results.
  - EEPROM records are written and read by one byte loop; the layout is unchanged.
  - AVR builds set `TWI_BUFFER_LENGTH=18` (the longest I2C write is 17 bytes).
- **The gauge interrupt pauses while every needle is at rest** (AVR). It ran at
  10 kHz whenever a gauge was configured, costing roughly 10% of the CPU with one
  gauge and more with several, even with nothing moving. It now masks itself once
  no gauge has work left and is unmasked by the next `SetGaugePosition` or
  `ZeroGauge`.

## [3.5.0] - 2026-12-03

### Changed
- **Analog inputs and MT6701 sensors are filtered; `sensitivity` is gone.** It only
  set a gap of 1-11 unpaced loop passes between sends, so noise passed through. Each
  input now takes a median of 3 raw samples (ADC only), averages them into 4 ms
  ticks (circular for the MT6701), and runs an integer filter with two parameters:
  `hysteresis` (1-64 counts) and `smoothing` (0-6). Movement is followed with about
  16 ms of lag; at rest the value stays put. The keep-alive is now 500 ticks (about
  2 s, 2.5 s at most on a slow main loop) and repeats the last sent value. The filter is bit-exact with the host's
  reference, which chooses the parameters from a noise measurement.
- Configure payloads: analog `[pin][hysteresis][smoothing]`, MT6701
  `[i2c_address][pin][hysteresis][smoothing]`. The old payloads are still accepted
  with the defaults (hysteresis 3, smoothing 5). Out-of-range values give
  `ConfigurationError`.
- EEPROM format 6. A format 5 configuration is converted on boot with the defaults
  and keeps its config_id, so a controller keeps working after the update. The magic
  number is now written last, so a write cut short by a reset reads as no
  configuration instead of a damaged one.

### Added
- `SetRawStream` (20) and `RawSample` (21): while a host keeps an input's raw stream
  on, every 4 ms tick value is also sent unfiltered, for calibration. The stream turns
  itself off 5 s after the last enable. Hosts gate it on version >= 3.5.0.

## [3.4.0] - 2026-11-24

### Added
- **MT6701 magnetic angle sensor over I2C (module type 8).** Reads the chip's
  14-bit angle (0-16383 per turn) from registers 0x03/0x04 and reports it in
  `InputValue` under a report pin the host chooses, so a lever gets about 0.022°
  per count instead of the 10-bit ADC's 1023 steps. The payload is
  `[i2c_address][pin][sensitivity]`; the MT6701 answers at 0x06, or 0x46 once that
  is saved in its EEPROM, so one bus holds two sensors. Sensitivity and the
  2-second keep-alive send work as for analog inputs; the dead zone is 3 counts,
  measured across the 16383/0 wrap. A sensor that doesn't answer at start-up is
  reported as `ModuleError` with its address. A sensor that fails 3 reads in a
  row goes quiet (no stale keep-alive, so the host sees it is missing) and is
  retried every 500 ms, so a stuck bus doesn't slow the rest of the
  controller; its first good read is sent at once.
  Hosts gate it on version >= 3.4.0. Not yet tested on hardware.

### Changed
- Firmware version is 3.4.0. The EEPROM format is unchanged.

## [3.3.2] - 2026-11-16

### Fixed
- **VID6606 gauge zero bounced off the stop and ran the wrong way.** The zero sweep
  hit the end stop at 200°/s. The needle lost sync, bounced back by a random amount
  and kept turning away from the stop at full speed for the rest of the sweep, so
  the slow approach never reached the stop and 0 landed somewhere different each
  time. The VID6606 sweep now runs at 100°/s (1200 steps/s). A full sweep takes
  about 3.3 s instead of 1.6 s. Direct drive is unchanged.

### Changed
- **Zeroing approaches the stop three times.** Like a 3D printer homing, after the
  fast sweep the gauge backs off 4° and creeps back into the stop at 20°/s three
  times instead of once, then holds it. Every approach ends on the same electrical
  phase. Zeroing takes about 1 s longer.
- Firmware version is 3.3.2.

## [3.3.1] - 2026-11-09

### Fixed
- **Gauge zero landed on a different angle each time.** The zero sweep hit the end
  stop at 200°/s, so the needle bounced off it, and it ended on whatever electrical
  phase its starting position left, so `ZeroGauge` and every `Configure` could put
  0 up to 2° away from the previous zero. The sweep now backs off 4°, creeps into
  the stop at 20°/s, ends on the same phase every time and holds the stop for
  50 ms before calling it 0. It also covers 10° more than the full dial in case the
  needle lost steps. A VID6606 without RESET_N keeps its phase across `Configure`.
  Zeroing takes about 0.5 s longer.

### Changed
- Firmware version is 3.3.1.

## [3.3.0] - 2026-11-08

### Added
- **X27 gauge module** (`MODULE_TYPE_GAUGE = 7`) for X27.168 gauge steppers and
  clones, stored in EEPROM like other modules. Two drivers: a VID6606 /
  AX1201728SG / STI6606Z channel (STEP/DIR, 1/12° per step, all boards), and
  direct drive from four pins with the Switec six-state pattern (1/3° per step,
  AVR boards only). Up to 4 gauges, stepped from a 10 kHz timer interrupt with
  acceleration ramps. Each gauge sweeps into its end stop when it starts.
- VID6606 gauges can name the chip's RESET_N pin; the first gauge on a chip holds
  it low for 2 ms, then raises it.
- `Configure` rejects a gauge configuration with more than 4 gauges, two gauges
  sharing a STEP, DIR or coil pin, or direct drive on a Due or ESP32 (Due pins are
  rated 3 mA; ESP32's 3.3 V gives an X27 coil too little current). A gauge pin the
  board doesn't have fails at start-up and is reported as `ModuleError` with
  `i2c_address` 0.
- `SetGaugePosition` (18) and `ZeroGauge` (19) messages. See
  [protocol](docs/PROTOCOL.md#x27-gauge-module-type-7).
- [Gauge wiring guide](docs/GAUGE_WIRING.md) with a direct-mode diagram per board,
  VID6606 wiring for the Due and ESP32, and the pin map for the train-lever gauge
  driver board (rev 3). Diagrams are generated by `docs/wiring/make_diagrams.py`.

### Removed
- **The stepper axis extension** (message types 16 and 17, PCA9685/TB6612 motor
  shield driver, shield address registration). Types 16 and 17 are reserved and
  now ignored like any unknown message; hosts must not infer the extension from
  the version number. EEPROM bytes 500–504, which held the shield registration,
  are reserved and no longer read or written. The empty `Configure` deployment
  (`MODULE_TYPE_EMPTY`) stays.

### Changed
- Firmware version is 3.3.0. `EEPROM_FORMAT_VERSION` stays 5: firmware before 3.3.0
  fails to load a stored configuration that contains a gauge and boots unconfigured.
- On ATmega32U4 and ATmega2560 the firmware turns JTAG off at startup, so the JTAG
  pins (32U4 A0–A3, 2560 A4–A7) work as GPIO even when the fuses enable JTAG. The
  train-lever gauge board's gauge C needs this.
- `SetOutput` ignores pins that a configured gauge uses.
- Every completed `Configure` re-zeros every gauge.
- A gauge uses Timer1 on AVR, TC1 channel 0 on Due and hardware timer 0 on ESP32.
  On AVR that removes PWM from the Timer1 pins while a gauge is configured.
  The ESP32 timer code supports Arduino core 2.x (`espressif32` 6.x) and 3.x
  (`espressif32` 8.x).

### Known limitations
- Not yet run on hardware. The four-gauge limit stays until the timer interrupt's
  cost is measured on a 16 MHz AVR; see [wiring guide](docs/GAUGE_WIRING.md#hardware-verification).

## [3.2.1] - 2026-11-03

### Removed
- **MCP23017 and ADS1115 input modules** (module types 5 and 6), together with
  `ModuleError` codes 1-3 and the errors repeated in the reply to
  `IdentityRequest`. Use more boards instead of I2C expansion chips. `Configure`
  rejects module types 5 and 6, and a stored configuration containing them is
  discarded on boot, so the board starts unconfigured until the app sends its
  configuration again.

### Changed
- Firmware version is 3.2.1. Nothing used the removed module types, so this is a
  patch release even though it changes the protocol. `EEPROM_FORMAT_VERSION`
  stays 5.

## [3.2.0] - 2026-11-02

### Added
- **MCP23017 input module** (`MODULE_TYPE_MCP23017 = 5`): up to 14 direct buttons
  (GPA7/GPB7 are output-only) plus an optional button matrix of up to 8x8 on the
  remaining pins, reported as `InputValue` on virtual pins.
  Detects chip resets and recovers by rewriting its registers.
- **ADS1115 input module** (`MODULE_TYPE_ADS1115 = 6`): up to 4 single-ended analog
  channels (0-1023), optionally scaled against a supply reference channel.
- `ModuleError` codes 1 (communication lost), 2 (recovered) and 3 (supply reference
  lost), sent at run time and repeated in the reply to `IdentityRequest` while active.
  See [protocol](docs/PROTOCOL.md).
- `ModuleManager::getNextRuntimeError()` and `getActiveErrors()`.

### Changed
- `Configure` rejects an MCP23017 with no enabled pins and an ADS1115 with
  `channel_mask` 0. Both payloads must have their exact length.
- Firmware version is 3.2.0. `EEPROM_FORMAT_VERSION` stays 5.

### Fixed
- A matrix whose row and column counts add up past 255 (for example 250 + 10)
  wrapped in a `uint8_t` and passed the pin limit in `Configure` and EEPROM load.

### Known limitations
- ATmega328P boards (Uno, Nano) have room for one matrix chip, because of their 2 KB
  of RAM. Boards with more RAM, such as the Pro Micro, take two. See
  [architecture](docs/ARCHITECTURE.md#board-limits).

## [3.1.0] - 2026-10-30

### Added
- Canonical empty legacy Configure command for axis-only deployments, retaining
  config_id across reboot without dummy modules and preserving legacy format5.
- Configurable stepper axis extension (wire revision1, firmware3.1.0): two axes on
  one Adafruit PCA9685/TB6612 shield, Switec six-state and conventional bipolar
  full/half-step modes, bounded asynchronous home/backoff, limits, acceleration,
  host lease and reference-aware status. Host retains application calibration.
- Explicit persistent shield address registration for safe startup before0x70
  displays; legacy EEPROM module format5 remains compatible. See
  the stepper protocol document (removed in 3.3.0) for commissioning and limitations.

## [3.0.0] - 2026-05-03

### Added

- **HT16K33 14-segment LED display support** — new I2C-attached module type (`MODULE_TYPE_HT16K33 = 4`) for driving Holtek HT16K33-based 14-segment LED displays.
  - Configured via the existing `Configure` message with `i2c_address`, initial `brightness` (0–15), and `num_digits` (4 or 8).
  - Three new wire-level messages: `WriteSegments` (13), `SetModuleBrightness` (14), `ModuleError` (15). See `docs/PROTOCOL.md` for full wire format and the new "Driving an HT16K33 from the Host" guide for implementation walkthroughs.
  - Configuration persists across reboots via EEPROM; the chip is re-initialized automatically on power-up.
  - Resilient to transient I2C bus noise: a single retry after ~1 ms on NACK; after three consecutive write failures the firmware silently re-initializes the chip and replays the last cached segment write before retrying.
  - Brightness updates persist through auto-reinit (the cached value is used during the chip's brightness step).

- **I2C-addressable modules** — modules can now be identified by I2C address (the new `i2c_address` field) in addition to hardware pin. This generalizes the configuration pipeline to accept future I2C-attached modules (e.g. MCP23017 GPIO expanders, ADS1115 ADCs) without further architectural changes. Documented in the new "Addressing Scheme" section of `docs/PROTOCOL.md`.

- **`ModuleError (15)` message** — Device → Host. Sent after `applyConfiguration` for each module whose `begin()` failed (e.g. an HT16K33 chip that NACKed because it isn't on the bus or has a wrong address). Lets hosts surface a meaningful error to the user instead of silently leaving the module inoperative.

### Changed

- **BREAKING (protocol)**: terminology renamed throughout from "input" to "module".
  - `INPUT_TYPE_*` constants → `MODULE_TYPE_*`.
  - `input_type` field on `Configure` → `module_type`.
  - The internal `Sensors::` namespace, `ISensor` interface, and `SensorManager` are renamed to `Modules::`, `IModule`, and `ModuleManager`. The header `sensor.h` is now `module.h`.
  - `MAX_INPUTS` / `MAX_SENSORS` constants unified as `MAX_MODULES` (still 8).
- **BREAKING (storage)**: EEPROM format version incremented from 4 to 5. Existing configurations are discarded on upgrade; reconfigure each device after flashing.
- **`IModule` interface (`begin()` now returns `bool`)** — modules whose initialization can fail (currently HT16K33; future I2C input modules) signal failure; modules that cannot fail simply `return true`. Default empty implementations of `scan()` and `getReading()` mean output-only modules don't need stub overrides.
- **`ModuleManager`** gained `getModuleByI2CAddress(addr)` (used to dispatch `WriteSegments` / `SetModuleBrightness`) and `getInitErrors(out, max)` (drained by the message handler after `applyConfiguration` to emit `ModuleError` messages).
- Configuration sequence: after `ConfigurationStored`, the device may now emit zero or more `ModuleError` messages — one per module whose `begin()` failed.

### Removed

- **BLDC haptic lever** — the `BLDCLever` class, `BLDCManager`, SimpleFOC dependency, and all related test mocks have been removed. This was a failed experiment that never tagged a release; everything was on `[Unreleased]` and is now reverted.
  - The wire-level protocol stubs `EncoderError (10)`, `LoadBLDCProfile (11)`, and `DeactivateBLDCProfile (12)` are retained for backwards compatibility — the firmware decodes them but performs no action. Hosts may continue to emit them harmlessly.
  - `MODULE_TYPE_BLDC_LEVER` (was type ID 3) is no longer accepted in `Configure`; type ID 3 is now reserved. The HT16K33 module uses type ID 4 to keep the historical numbering.
  - SimpleFOC is no longer required for any build; the `megaatmega2560` environment no longer pulls it in. All eight supported environments build cleanly without it.

### Protocol Migration

To upgrade an existing host implementation:

1. **Reconfigure devices after flashing.** EEPROM format version went 4 → 5; old configurations are erased.
2. **Update protocol constants.** Rename `INPUT_TYPE_*` → `MODULE_TYPE_*` and `input_type` → `module_type` in your host code. Wire-level layout of `Configure` is otherwise unchanged for analog/button/matrix variants — only the field/constant names changed.
3. **Stop sending `MODULE_TYPE_BLDC_LEVER` (3) Configures.** The firmware no longer accepts BLDC configuration. If your host still sends `LoadBLDCProfile` / `DeactivateBLDCProfile` they will be silently ignored — no harm, but no effect either.
4. **(Optional) Add HT16K33 support.** Send `Configure` with `module_type = 4` and the HT16K33 payload (`i2c_address`, `brightness`, `num_digits`); then drive the display with `WriteSegments`. See the "Driving an HT16K33 from the Host" section in `docs/PROTOCOL.md` for a concrete walkthrough including the segment bit mapping.
5. **(Optional) Handle `ModuleError`.** Hosts that configure I2C modules should listen for type-15 messages after `ConfigurationStored` and surface failures (e.g. wrong I2C address, chip not connected) to the user.

## [2.2.1] - 2026-01-31

### Added

- **Release manifest uploadConfig**: Added upload configuration to release.json manifest
  - Includes upload protocol, MCU identifier, baud rate, and 1200bps touch requirement
  - Enables flashing applications to automatically configure upload parameters
  - Updated RELEASE_MANIFEST.md documentation with uploadConfig schema

## [2.2.0] - 2026-01-17

### Added

- **Arduino Due support**: Added `due` environment for ARM Cortex-M3 based Arduino Due
  - Uses Preferences library for configuration storage instead of EEPROM
  - Cross-platform configuration manager abstraction

- **ESP32 support**: Added `esp32dev` environment for ESP32-based boards
  - Uses Preferences library for configuration storage
  - Supports ESP32 DevKit and compatible boards

- **Release manifest**: Automated generation of `release.json` during GitHub releases
  - Contains firmware metadata for all supported boards
  - Includes download URLs, checksums, and board specifications
  - Documented in docs/RELEASE_MANIFEST.md

### Changed

- **Configuration storage**: Refactored `ConfigManager` to support multiple storage backends
  - AVR boards (Uno, Nano, Mega, Pro Micro, Leonardo, Micro) continue using EEPROM
  - ARM/ESP32 boards (Due, ESP32) use Preferences library
  - Transparent abstraction layer maintains compatibility

- **CI/CD**: Updated workflows to build for all supported platforms including Due and ESP32

### Removed

- **Old bootloader Nano**: Removed `nanoatmega328` environment (old bootloader variant)
  - Use `nanoatmega328new` instead for Arduino Nano boards

## [2.1.0] - 2026-01-07

### Fixed

- **Analog sensor on ATmega328P boards (Nano/Uno)**: Removed erroneous `pinMode()` call in `AnalogSensor::begin()` that was configuring digital pins 0/1 (RX/TX) instead of analog pins when using channel numbers. This was interfering with serial communication on boards that use hardware UART (Nano, Uno, Mega) while working correctly on native USB boards (Pro Micro, Leonardo). `analogRead()` handles analog pin configuration automatically.

## [2.0.0] - 2025-12-16

### Added

- **Button input support**: Single digital button with configurable debounce
  - Active-low with internal pullup
  - Reports edge events: press (value=1) and release (value=0)
  - Configurable debounce threshold (number of scan cycles)

- **Matrix input support**: Row/column button grid with N-key rollover
  - Supports arbitrary matrix sizes (limited by 64-byte protocol payload)
  - Virtual pin scheme: `pin = 128 + (row * num_cols + col)`
  - Per-button debouncing
  - Event queue for simultaneous key changes (NKRO)

- **Protocol**: New input type constants
  - `INPUT_TYPE_ANALOG = 0`
  - `INPUT_TYPE_BUTTON = 1`
  - `INPUT_TYPE_MATRIX = 2`

- **LED output support**: Control output pins directly from host
  - New `SetOutput` message (type 7): `[type: u8 = 7] [pin: u8] [value: u8]`
  - Fire-and-forget (no acknowledgment) for low latency
  - Automatic pinMode configuration on first use
  - No configuration required - device acts as "dumb" output controller

### Changed

- **BREAKING**: `Configure` message format changed to discriminated union
  - Common header: `[type: u8 = 2] [config_id: u32] [total_parts: u8] [part_number: u8] [input_type: u8]`
  - Payload varies by `input_type`:
    - Analog: `[pin: u8] [sensitivity: u8]`
    - Button: `[pin: u8] [debounce: u8]`
    - Matrix: `[num_row_pins: u8] [num_col_pins: u8] [row_pins...] [col_pins...]`

- **BREAKING**: EEPROM format version incremented to 2
  - Existing configurations will be invalidated on firmware upgrade
  - Devices will require reconfiguration after update

### Protocol Migration

**Old Configure format (v1.0.x):**
```
[type: u8 = 2] [config_id: u32] [total_parts: u8] [part_number: u8] [pin: u8] [sensitivity: u8]
```

**New Configure format (v2.0.0):**
```
[type: u8 = 2] [config_id: u32] [total_parts: u8] [part_number: u8] [input_type: u8] [payload...]
```

Hosts must update their protocol implementation to:
1. Include `input_type` field in Configure messages
2. Handle type-specific payloads for analog, button, and matrix inputs
3. Use virtual pins (128+) when receiving InputValue from matrix buttons
4. (Optional) Use new `SetOutput` message to control output pins

## [1.0.1] - 2025-12-10

### Changed

- **BREAKING**: `IdentityResponse` protocol message format changed
  - Version field changed from single `u8` to three separate fields: `version_major`, `version_minor`, `version_patch` (all `u8`)
  - Removed `device_id` field entirely
  - Message size changed from 11 bytes to 12 bytes

### Protocol Migration

**Old format (v1.0.0):**
```
[type: u8 = 1] [request_id: u32] [version: u8] [device_id: u8] [config_id: u32]
```

**New format (v1.0.1):**
```
[type: u8 = 1] [request_id: u32] [version_major: u8] [version_minor: u8] [version_patch: u8] [config_id: u32]
```

Hosts communicating with devices running this firmware version must update their protocol parsers accordingly.

## [1.0.0] - 2025-12-10

### Added

- Initial release
- Binary protocol over serial using COBS framing
- Message types: IdentityRequest, IdentityResponse, Configure, ConfigurationStored, ConfigurationError, InputValue, Heartbeat
- Analog sensor input support with configurable sensitivity
- EEPROM configuration persistence
- Heartbeat keep-alive mechanism
