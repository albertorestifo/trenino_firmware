# Protocol Specification

Message types 16 and 17 are reserved. Firmware 3.1.0 to 3.2.1 used them for an
experimental stepper axis extension, removed in 3.3.0. Firmware 3.3.0 and later
ignores them like any unknown message, and the numbers are never reused. Hosts
must not assume that extension from the version number. Gauge steppers are now a
normal module type; see [X27 gauges](#x27-gauge-module-type-7).

Firmware 3.1.0 also added an explicit empty module deployment. Its entire
decoded packet is exactly 8 bytes:
`02 <config_id:u32 little endian> 00 00 ff`.
The fields are Configure (type 2), config_id, total_parts 0, part_number 0 and the
Configure-only empty discriminator 0xff. There is no payload and no dummy module.
Any other total_parts/part_number paired with 0xff, a different discriminator
paired with total_parts 0, truncation or trailing bytes is invalid.

An accepted empty deployment cancels pending multipart configuration, removes
all module instances, persists the supplied config_id with zero modules,
and sends ConfigurationStored (type 3) with that ID. Identity retains that ID
after reboot.

This configures the **module list**, not every physical output: independent
SetOutput pins retain their last state, and removing a display does not blank
its hardware. Hosts must send explicit output/display commands before removal
if that behaviour is required. Old firmware does not support the empty command;
gate it on version >= 3.1.0.

Binary protocol over serial using COBS framing (PacketSerial library).

## Transport

- **Baud rate**: 115200
- **Framing**: COBS (Consistent Overhead Byte Stuffing)
- **Byte order**: Little-endian for multi-byte integers

## Message Format

All messages start with a 1-byte message type.

```
[message_type: u8] [payload...]
```

## Message Types

| Type | ID | Direction | Description |
|------|----|-----------|-------------|
| IdentityRequest | 0 | Host → Device | Request device identity |
| IdentityResponse | 1 | Device → Host | Device identity |
| Configure | 2 | Host → Device | Configure a module |
| ConfigurationStored | 3 | Device → Host | Configuration saved |
| ConfigurationError | 4 | Device → Host | Configuration failed |
| InputValue | 5 | Device → Host | Module reading |
| Heartbeat | 6 | Device → Host | Keep-alive |
| SetOutput | 7 | Host → Device | Control an output pin |
| (reserved) | 8 | — | Reserved (formerly RetryCalibration) |
| (reserved) | 9 | — | Reserved (formerly CalibrationError) |
| EncoderError | 10 | Device → Host | Legacy stub; firmware never sends |
| LoadBLDCProfile | 11 | Host → Device | Legacy stub; firmware ignores |
| DeactivateBLDCProfile | 12 | Host → Device | Legacy stub; firmware ignores |
| WriteSegments | 13 | Host → Device | Write segments to I2C display module |
| SetModuleBrightness | 14 | Host → Device | Set brightness on I2C display module |
| ModuleError | 15 | Device → Host | Per-module error (e.g. I2C init failure) |
| (reserved) | 16 | — | Reserved (formerly stepper axis command, 3.1.0–3.2.1) |
| (reserved) | 17 | — | Reserved (formerly stepper axis status, 3.1.0–3.2.1) |
| SetGaugePosition | 18 | Host → Device | Move an X27 gauge (3.3.0) |
| ZeroGauge | 19 | Host → Device | Re-zero an X27 gauge (3.3.0) |
| SetRawStream | 20 | Host → Device | Turn an analog input's raw stream on or off (3.5.0) |
| RawSample | 21 | Device → Host | One unfiltered value of an analog input (3.5.0) |
| InputFault | 22 | Device → Host | An input went faulty, or works again (3.6.0) |

## Message Definitions

### IdentityRequest (0)

```
[type: u8 = 0] [request_id: u32] [flags: u8, optional]
```

| Field | Description |
|-------|-------------|
| flags | Optional. Bit 0 (`0x01`): reply with the board id. Bit 1 (`0x02`, 3.7.0): resend input state. Bit 2 (`0x04`, 3.7.0): reply with the board id and the device serial. Other bits are reserved, send 0. |

The firmware has always ignored bytes after `request_id`, and ignores flag bits it does not know, so a host can send `flags` to any firmware version. Firmware that knows bit 0 (3.6.0 and later) answers with the 13-byte IdentityResponse; older firmware answers with the 12-byte form. A host that sends 5 bytes always gets the 12-byte form.

**Resend input state (bit 1).** Inputs report only when they change, so a host that connects to a running device (native-USB boards do not reset when the port opens) would not learn the state of a switch already on. With bit 1 set, right after the IdentityResponse the device sends an `InputValue` for every analog and MT6701 input that has a value, for every button and matrix button that is pressed (released ones are not sent: a host should assume released until told), and an `InputFault` for every faulty input. The faults come first, with the response; the values follow from the next main loop pass, after any input events already queued, with at most one matrix button per pass so a large matrix doesn't hold up serial input. A lost MT6701 sends nothing (it has no fresh angle). Every held matrix button is resent, however many.

**Device serial (bit 2).** A random 32-bit id the device makes the first time a host asks for it, kept in EEPROM (bytes 490 to 494) and never changed by configuring or by firmware updates that keep EEPROM. On the Due, whose EEPROM is emulated in program flash, an upload erases it along with the configuration, so a Due gets a new serial after each firmware update. It is mixed from the request id and the time since boot, so a host should send a random `request_id` with this bit. It is never 0 or `0xFFFFFFFF`. A one-byte CRC after it catches a write cut short by power loss, in which case a new serial is made. If the EEPROM write fails, the device keeps the serial it made in RAM and reports it until it is reset. Two devices with the same configuration have different serials.

### IdentityResponse (1)

```
[type: u8 = 1] [request_id: u32] [version_major: u8] [version_minor: u8] [version_patch: u8] [config_id: u32] [board: u8, only if requested] [serial: u32, only if requested]
```

| Field | Description |
|-------|-------------|
| version_major | Major version number (semantic versioning) |
| version_minor | Minor version number (semantic versioning) |
| version_patch | Patch version number (semantic versioning) |
| board | Present when the request set flag bit 0 or bit 2. The board the running image was built for (table below). |
| serial | Present (17 bytes in all) when the request set flag bit 2 and the firmware knows it (3.7.0). The device serial, little endian. |

Hosts must accept 12 bytes (no board), 13 to 16 (board only) and 17 or more (board and serial), ignoring any bytes after `serial` so the response can grow. A host that gets an id it does not know should treat the board as unknown rather than guess it from other hints such as the USB id.

| Board id | PlatformIO environment |
|----------|------------------------|
| 0 | Unknown (image built without `TRENINO_BOARD_ID`) |
| 1 | `sparkfun_promicro16` |
| 2 | `leonardo` |
| 3 | `micro` |
| 4 | `uno` |
| 5 | `nanoatmega328new` |
| 6 | `megaatmega2560` |
| 7 | `due` |
| 8 | `esp32dev` |

Ids are never reused. Each environment sets its id with `-D TRENINO_BOARD_ID=n` in `platformio.ini`.

### Configure (2)

Multi-part message to configure device modules. Send one message per module.
The message uses a discriminated union based on `module_type`.

**Common Header (8 bytes)**

```
[type: u8 = 2] [config_id: u32] [total_parts: u8] [part_number: u8] [module_type: u8]
```

| Field | Description |
|-------|-------------|
| config_id | Unique configuration identifier |
| total_parts | Total number of modules to configure |
| part_number | This module's index (0-based) |
| module_type | 0 = Analog, 1 = Button, 2 = Matrix, 3 = reserved, 4 = HT16K33, 5–6 = reserved, 7 = Gauge, 8 = MT6701 |

**Analog Payload (module_type = 0)**

```
[pin: u8] [hysteresis: u8] [smoothing: u8]
```

| Field | Description |
|-------|-------------|
| pin | Hardware pin number |
| hysteresis | 1–64 counts. See [Analog filter](#analog-filter) |
| smoothing | 0–6. See [Analog filter](#analog-filter) |

An out-of-range `hysteresis` or `smoothing` gives `ConfigurationError`. The legacy payload of hosts before firmware 3.5.0, `[pin][sensitivity]` (2 bytes), is still accepted: the sensitivity byte is ignored and the defaults apply (hysteresis 3, smoothing 5).

**Button Payload (module_type = 1)**

```
[pin: u8] [debounce: u8]
```

| Field | Description |
|-------|-------------|
| pin | Hardware pin number |
| debounce | Debounce threshold: consecutive differing reads before the state changes, one read per main-loop pass. The loop is not paced, so the time per count depends on the configured modules |

**Matrix Payload (module_type = 2)**

```
[num_row_pins: u8] [num_col_pins: u8] [row_pins: u8[num_row_pins]] [col_pins: u8[num_col_pins]]
```

| Field | Description |
|-------|-------------|
| num_row_pins | Number of row pins |
| num_col_pins | Number of column pins |
| row_pins | Array of row pin numbers |
| col_pins | Array of column pin numbers |

Matrix buttons are reported using virtual pins: `pin = 128 + (row * num_cols + col)`

**HT16K33 Payload (module_type = 4)**

```
[i2c_address: u8] [brightness: u8] [num_digits: u8]
```

| Field | Description |
|-------|-------------|
| i2c_address | I2C bus address of the HT16K33 chip (e.g. 0x70) |
| brightness | Initial display brightness (0–15) |
| num_digits | Number of 14-segment digits driven (determines how many display RAM bytes are valid) |

**Gauge Payload (module_type = 7)**: see [X27 gauge module](#x27-gauge-module-type-7).

**MT6701 Payload (module_type = 8, firmware 3.4.0)**

```
[i2c_address: u8] [pin: u8] [hysteresis: u8] [smoothing: u8]
```

| Field | Description |
|-------|-------------|
| i2c_address | The sensor's 7-bit address: 0x06 (factory) or 0x46 (alternate, saved in the chip's EEPROM). Accepted: 0x06 and 0x08–0x77 |
| pin | Report pin: the `pin` the device puts in this sensor's `InputValue` messages. The host picks a number no other input uses |
| hysteresis | 1–64 counts, as for analog inputs |
| smoothing | 0–6, as for analog inputs |

The packet must be exactly 12 bytes. An invalid address, hysteresis or smoothing gives `ConfigurationError`. The 3.4.0 payload `[i2c_address][pin][sensitivity]` (exactly 11 bytes) is still accepted: the sensitivity byte is ignored and the defaults apply (hysteresis 3, smoothing 5).

The device reads the 14-bit angle from registers 0x03/0x04 every scan and sends it as `InputValue` with `value` 0–16383 (one full turn), filtered like an analog input (see [Analog filter](#analog-filter)) but with circular maths, so 16383 → 0 is a step of one count, and without the median. A failed read adds no sample. After 3 failed reads in a row the sensor counts as lost: it has no samples, so the device stops sending it, including the 2 s keep-alive and any raw samples, so the host can tell a missing sensor from a still lever by its silence. A lost sensor is retried every 500 ms (by `millis()`, since the main loop is not paced), because on a stuck bus each attempt can block for the 25 ms Wire timeout; the filter starts over when it is back, so its first good read is sent at once. A sensor that doesn't answer when the configuration starts is also reported as `ModuleError` with its `i2c_address`, and starts out lost. The 0/16383 wrap is left to the host, which calibrates the lever's travel.

### ConfigurationStored (3)

```
[type: u8 = 3] [config_id: u32]
```

### ConfigurationError (4)

```
[type: u8 = 4] [config_id: u32]
```

### InputValue (5)

```
[type: u8 = 5] [pin: u8] [value: i16]
```

For an analog input, `value` is the filtered ADC reading in ADC counts (0-1023 for a 10-bit ADC, 0-4095 for a 12-bit one), or the filtered 14-bit angle (0-16383) for an MT6701; see [Analog filter](#analog-filter). An analog input sends its first value at once when it starts, then when it moved, and repeats the last sent value as a keep-alive after 500 ticks (about 2 s) without a send, and after 2.5 s at the latest when a slow main loop stretches the ticks. The keep-alive never carries a new value.

### Heartbeat (6)

```
[type: u8 = 6]
```

Sent periodically to indicate device is alive.

### SetOutput (7)

```
[type: u8 = 7] [pin: u8] [value: u8]
```

| Field | Description |
|-------|-------------|
| pin | Output pin number |
| value | 0 = OFF (LOW), 1 = ON (HIGH) |

Controls an output pin directly. The device automatically configures the pin as OUTPUT on first use. No acknowledgment is sent (fire-and-forget for low latency).

### EncoderError (10)

```
[type: u8 = 10] [pin: u8]
```

**Legacy wire-level stub.** The firmware never sends this message. Retained for backwards compatibility with existing host implementations.

### LoadBLDCProfile (11)

```
[type: u8 = 11] [pin: u8] [...]
```

**Legacy wire-level stub.** The firmware ignores this message. Retained for backwards compatibility with existing host implementations.

### DeactivateBLDCProfile (12)

```
[type: u8 = 12] [pin: u8]
```

**Legacy wire-level stub.** The firmware ignores this message. Retained for backwards compatibility with existing host implementations.

### WriteSegments (13)

```
[type: u8 = 13] [i2c_address: u8] [num_bytes: u8] [data: u8[num_bytes]]
```

| Field | Description |
|-------|-------------|
| i2c_address | I2C address of the target display module |
| num_bytes | Number of segment bytes to write (≤ 16) |
| data | Raw segment bytes, written to display RAM starting at register 0x00 |

The firmware silently truncates `data` to `num_digits * 2` bytes (as configured). The host should send no more than 16 bytes regardless of truncation.

### SetModuleBrightness (14)

```
[type: u8 = 14] [i2c_address: u8] [brightness: u8]
```

| Field | Description |
|-------|-------------|
| i2c_address | I2C address of the target display module |
| brightness | New brightness level (0–15) |

Updates the brightness immediately and caches the value so re-initialization uses the latest setting.

### ModuleError (15)

```
[type: u8 = 15] [i2c_address: u8] [error_code: u8]
```

| Field | Description |
|-------|-------------|
| i2c_address | I2C address of the module that failed |
| error_code | 0 = init_failed (chip NACKed during begin()); 1+ reserved |

Sent by the device after `applyConfiguration` completes if one or more I2C modules failed to initialize. The module is registered but inactive; the host may retry by sending a new `Configure` message.

### SetGaugePosition (18)

```
[type: u8 = 18] [pin: u8] [position: u16 LE]
```

| Field | Description |
|-------|-------------|
| pin | The gauge's first configured pin (`pins[0]`) |
| position | Steps from the end stop. Values above the gauge's `travel` are clamped to it. |

Fire-and-forget, like `SetOutput`: no reply. The latest position wins. A pin that is not a gauge is ignored. The packet must be exactly 4 bytes.

### ZeroGauge (19)

```
[type: u8 = 19] [pin: u8]
```

Runs the zero sequence again (see below), then moves back to the latest position. No reply. The packet must be exactly 2 bytes.

### SetRawStream (20)

```
[type: u8 = 20] [pin: u8] [enable: u8]
```

| Field | Description |
|-------|-------------|
| pin | An analog input's pin, or an MT6701's report pin |
| enable | 1 turns the stream on, or renews it; 0 turns it off |

While the stream of an input is on, the device sends every tick value of it as `RawSample`, in addition to (never instead of) the normal filtered `InputValue` messages, which are unchanged. The stream turns itself off 5 s after the last enable, so a crashed host cannot leave it on: renew it every 2 s or so. A `pin` that is not an analog or MT6701 input is ignored. No reply. The packet must be exactly 3 bytes. Hosts gate it on version >= 3.5.0.

### RawSample (21)

```
[type: u8 = 21] [pin: u8] [value: i16 LE]
```

One tick value (see [Analog filter](#analog-filter)) of an input whose raw stream is on: the sampler's output before the filter core, in the same counts as `InputValue`. About 250 per second per input, one per tick; fewer when the main loop is slower than 4 ms.

### InputFault (22)

```
[type: u8 = 22] [pin: u8] [code: u8]
```

An input on `pin` (the pin it reports `InputValue` under) went faulty, or works again. Exactly 3 bytes. Sent when the state changes, and again every 2 s for every input that is still faulty, so a host that connects (or starts listening) later learns of it. While an input is faulty the device sends no `InputValue` or `RawSample` for it, keep-alive included.

| code | Meaning | Detected by |
|------|---------|-------------|
| 0 | Works again | |
| 1 | Open: nothing on the analog pin (signal wire off) | Analog input (type 0), AVR boards, pins with a pull-up |
| 2 | Not responding: the I2C sensor does not answer | MT6701 (type 8): missing at start, or 3 failed reads in a row |

**Open-wire probe (code 1).** On its first scan and every 100 ms after, each analog input reads its pin twice more, outside the filter: once right after the ADC's sample-and-hold capacitor was emptied through the 0 V channel, and once with the pin's internal pull-up on (after 50 µs, so a cable left on the pin charges). The scan after a probe is dropped from the filter. A wired potentiometer is not pulled to the top rail unless it already reads near it: its source resistance is at most a quarter of its track (25 kΩ for 100 kΩ), so the pull-up cannot lift a pot reading 870 or less to the rail. A probe is open when the pull-up takes the pin to the rail (990 or more) and it rose at least 250 counts from the discharge, or the sample before it read 870 or less; wired when the pin stays below 990, or rises at most 150 with no open probe pending; otherwise undecided. After an open probe, the pull-up has charged any cable left on the pin, so a pin still at the rail counts as open again: only leaving the rail proves a wire. From the first open probe the input sends nothing, until a wired probe. After 3 open probes in a row it is reported open. After 5 wired probes in a row it works again: code 0, and the current value is sent at once. A pin that floats near the top rail with a cable still on it cannot be told from a pot at its top end, and a broken ground or 5 V wire is not caught here either: the pin then reads a steady rail, which only the host can tell from a lever at its end stop (it knows the calibrated range). The pull-up current briefly flows through the pot, which is harmless. Not available on A6/A7 of a Nano (no pull-up) or on non-AVR boards; those inputs never report code 1.

A new configuration starts every input at code 0 without sending it, so hosts drop the faults they hold for a device when they send `Configure` or receive `ConfigurationStored`. Hosts before this message log it as unknown (about one line every 2 s per faulty input) and otherwise ignore it.

## Analog filter

Firmware 3.5.0 filters analog inputs (type 0) and MT6701 sensors (type 8) in three stages. Earlier firmware sent single raw samples, paced by `sensitivity`.

1. **Sampler.** Each scan reads one raw sample. Analog inputs take the median of the last 3 raw samples, which removes single-sample wiper spikes. The samples are averaged in blocks of 4 ms (by `millis()`): the first sample at least 4 ms after a block started closes it, and the rounded (half up) average is one **tick value**. For the MT6701 the average is circular: the shortest signed distances to the block's first sample are averaged and added back modulo 16384. The first sample after an input starts (or an MT6701 comes back) is a tick on its own, so the input reports at once.
2. **Filter core.** Per tick, integer maths in Q8 fixed point, exactly `FilterCore` in the reference implementation the host uses to choose the parameters:
   - A fast stage follows the ticks with a shift of `min(2, smoothing)` (about 4 ticks).
   - The output follows the fast stage at once when they are `hysteresis` counts or more apart (real movement, about 16 ms of lag), and otherwise slowly, with a shift of `smoothing`.
   - A value is sent when the output is `hysteresis` counts from the last sent value, or `fine = max(1, hysteresis / 2)` counts from it and nothing was sent for 38 ticks (about 150 ms). So the input is quiet at rest, and its resolution at rest is `fine` counts.
   - After 500 ticks (about 2 s) without a send, the last sent value is repeated.
3. **Raw stream.** See `SetRawStream (20)`.

The host measures the noise of an input during calibration and chooses `hysteresis` and `smoothing`; hosts that don't measure send the defaults, hysteresis 3 and smoothing 5.

## X27 gauge module (type 7)

Firmware 3.3.0 drives X27.168 gauge steppers (and pin-compatible clones) as a normal module: configured with `Configure`, stored in EEPROM, driven with `SetGaugePosition`. Hosts gate it on version >= 3.3.0. Wiring for every board is in [GAUGE_WIRING.md](GAUGE_WIRING.md).

**Payload: exactly 12 bytes** (stricter than the older payloads, which accept trailing bytes):

```
[driver: u8] [pins: u8[4]] [travel: u16 LE] [max_speed: u16 LE] [acceleration: u16 LE] [flags: u8]
```

| Field | Accepted values |
|-------|-----------------|
| driver | 0 = VID6606 (or AX1201728SG, STI6606Z) channel, STEP/DIR; 1 = direct from four MCU pins |
| pins | VID6606: `STEP, DIR, RESET_N, 0xff`; RESET_N may be `0xff` if the board releases reset itself. Direct: X27 contacts `1, 2, 3, 4`. Used pins must differ. |
| travel | Steps from the end stop to full scale, 1–4000. A 315° X27 is 3780 VID6606 microsteps or 945 direct steps. |
| max_speed | Steps/s: 1–5000 for VID6606 (about 417°/s), 1–1800 for direct (600°/s) |
| acceleration | Steps/s², 1–60000. Starting points: 50000 for VID6606, 1500 for direct; tune on the real gauge. |
| flags | bit 0 reverses the direction; other bits must be 0 |

`ConfigurationError` is sent for an invalid gauge payload, for more than **4 gauges** in one configuration, for two gauges sharing a STEP, DIR or coil pin (a shared RESET_N is fine), and for `driver = 1` on Arduino Due or ESP32 (Due pins are rated 3 mA; ESP32's 3.3 V gives an X27 coil too little current). A pin the board doesn't have, or one that can't drive an output, fails when the gauge starts and is reported as `ModuleError` with `i2c_address` 0.

**Behaviour**

- When the gauge starts (boot, or every completed `Configure`), and on `ZeroGauge`, it runs the zero sequence. Positions sent meanwhile are applied afterwards.
  1. Sweep into the end stop with no ramp: 100°/s for VID6606 (1200 steps/s), 200°/s for direct (600 steps/s), or `max_speed` if lower. The sweep covers 325°: the full 315° (3780 or 945 steps, or `travel` if larger) plus 10° (120 or 30 steps), so it works from any starting position. The needle may bounce off the stop here.
  2. Back off 4° (two electrical cycles: 48 or 12 steps) at 20°/s (240 or 60 steps/s, or `max_speed` if lower).
  3. Creep back into the stop at 20°/s, 2° past the starting point of the back-off plus up to one more cycle, so the sequence ends on the same electrical phase every time.
  4. Repeat steps 2 and 3 twice more (three slow approaches in all), like a 3D printer homing, so the needle seats cleanly against the stop.
  5. Hold the stop for 50 ms, then call that position 0.
- Ending on the same phase is what makes 0 the same needle angle each time: pressed against the stop, the rotor rests where the energized phase pulls it. A VID6606 whose RESET_N is wired starts each `Configure` from the chip's reset phase; without RESET_N the firmware remembers the chip's phase across `Configure` by STEP pin.
- **Every completed `Configure` re-zeros every gauge**, because all modules are recreated.
- Moves ramp up and down with `acceleration`. A new position behind the needle, or closer than the braking distance, brakes, overshoots if it has to, and comes back.
- The position is open-loop: there is no feedback, so send `ZeroGauge` if a needle was knocked or stalled.
- VID6606 gauges that share a RESET_N pin (the four channels of one chip) pulse it once: the first gauge to start holds it low for 2 ms, then high.
- `SetOutput` to a pin a gauge uses is ignored.
- Steps come from a 10 kHz timer interrupt (Timer1 on AVR, TC1 channel 0 on Due, hardware timer 0 on ESP32), running only while a gauge is configured. On AVR this disables Timer1 PWM on its pins (Uno/Nano 9, 10; Leonardo/Micro/Pro Micro 9, 10; Mega 11, 12, 13); the firmware does not use PWM.
- At startup the firmware turns JTAG off on ATmega32U4 and ATmega2560, so their JTAG pins (A0–A3 on the 32U4, A4–A7 on the 2560) work as GPIO.

## Configuration Sequence

```
Host                              Device
  |                                  |
  |-- Configure (part 0/3) --------->|
  |-- Configure (part 1/3) --------->|
  |-- Configure (part 2/3) --------->|
  |<-------- ConfigurationStored ----|
  |                                  |
```

If all parts aren't received within 5 seconds, the device sends `ConfigurationError` and discards partial configuration.

After a successful `ConfigurationStored`, the device may send one `ModuleError (15)` per I2C module that failed to initialize.

## Addressing Scheme

Modules are addressed in two ways depending on their type:

- **Hardware-pin modules** (Analog, Button, Matrix, Gauge): identified by the `pin` field in `Configure` and `InputValue`, or `pins[0]` for a gauge. Matrix buttons use virtual pin numbers (`128 + row * num_cols + col`).
- **MT6701 sensors**: configured by `i2c_address`, reported in `InputValue` and `RawSample` under their report `pin` (also used by `SetRawStream`), and in `ModuleError` by `i2c_address`.
- **I2C-addressed modules** (HT16K33): identified by the `i2c_address` field in `Configure`, `WriteSegments`, `SetModuleBrightness`, and `ModuleError`.

**Only one I2C bus is supported.** All I2C modules share the same bus. Each must have a distinct I2C address.

## Driving an HT16K33 from the Host

This section walks through the message sequence a host needs to issue to drive an HT16K33 14-segment display. All multi-byte integers are little-endian; messages are framed using COBS as described in the Transport section.

### 1. Configure the module (once per session, persisted to EEPROM)

Send a `Configure` message (type 2) with `module_type = 4`. The payload after the 8-byte header is 3 bytes:

```
[type=2] [config_id: u32]
[total_parts: u8] [part_number: u8]
[module_type: u8 = 4]
[i2c_address: u8] [brightness: u8] [num_digits: u8]
```

| Field | Recommended value |
|-------|-------------------|
| i2c_address | `0x70` (default for Adafruit/SparkFun breakouts; A0/A1/A2 jumpers select 0x70–0x77) |
| brightness | `0x08` for half-brightness; full range 0–15 |
| num_digits | `4` for the typical 4-character breakout; `8` for 8-character variants |

The device responds with `ConfigurationStored` (type 3) once all parts of the configuration have arrived. If the chip is not present on the bus (NACK during init), the device additionally emits one `ModuleError` (type 15) with `error_code = 0`. Listen for both.

### 2. Write segments

Once configured, send `WriteSegments` (type 13) any time you want to update the display:

```
[type=13] [i2c_address: u8] [num_bytes: u8] [data: u8[num_bytes]]
```

`data` is written verbatim to HT16K33 display RAM starting at register `0x00`. The chip auto-increments. Each character occupies **two bytes** — the lower 8 segment bits in the first byte, the upper 6 bits (plus optional decimal point) in the second.

For a 4-digit display, send 8 bytes (4 characters × 2 bytes). For an 8-digit display, send 16 bytes. The firmware silently caps `num_bytes` at `num_digits * 2`, so a host can safely send 16 bytes regardless and let the firmware truncate.

#### Segment bit mapping

The HT16K33 maps each character's 14 segments + decimal point into a 16-bit word laid out in two consecutive RAM bytes (low byte then high byte):

```
Byte 0 (low):  [dp] [N] [M] [L] [K] [J] [H] [G2]
Byte 1 (high): [-]  [-] [G1] [F] [E] [D] [C] [B] [A]
```

(Bit names follow the standard 14-segment naming: A–G2 are the seven primary segments and the split middle bar, H/J/K/M are the diagonals, I/L are vertical splits, N is the second middle, dp is the decimal point. Several common 14-segment products use slightly different naming — consult your specific display's datasheet for the authoritative mapping.)

In practice, hosts typically use a precomputed ASCII-to-segments table. The Adafruit LED Backpack library's `alphafonttable[]` (in `Adafruit_LEDBackpack.cpp`) is a widely used reference. A few entries for orientation:

| Character | low byte | high byte | bytes (LE) |
|-----------|----------|-----------|------------|
| ` ` (space) | `0x00` | `0x00` | `0x00 0x00` |
| `0` | `0x3F` | `0x12` | `0x3F 0x12` |
| `1` | `0x06` | `0x10` | `0x06 0x10` |
| `2` | `0xDB` | `0x00` | `0xDB 0x00` |
| `A` | `0xF7` | `0x00` | `0xF7 0x00` |
| `-` | `0xC0` | `0x00` | `0xC0 0x00` |

To display `"42KM"` on a 4-digit module at I2C address 0x70 you would send a `WriteSegments` with `num_bytes = 8` and `data` constructed by concatenating the LE byte pairs for `4`, `2`, `K`, `M`.

`WriteSegments` is fire-and-forget — the device sends no acknowledgment. If the chip NACKs at runtime, the firmware retries once internally; persistent failure triggers a transparent re-initialization on the next write. The host does not need to handle these cases.

### 3. Update brightness at runtime

```
[type=14] [i2c_address: u8] [brightness: u8]
```

The firmware clamps `brightness` to 0–15 and updates the chip immediately. The new value is also cached so any future auto-reinit uses it.

Fire-and-forget; no acknowledgment.

### 4. Handle `ModuleError`

After every `ConfigurationStored`, the device emits zero or more `ModuleError` messages — one per I2C module whose initialization failed. Treat these as actionable: the most common cause is a wrong I2C address or a chip that's not powered/connected. The module remains registered (so subsequent writes attempt to re-initialize), but the host should typically surface the failure to the user.

```
[type=15] [i2c_address: u8] [error_code: u8]
```

Currently only `error_code = 0` (init_failed) is defined. Future codes are reserved.

### Reset / reconnect behavior

If the device is power-cycled (or the host disconnects and reconnects), the device:

- Re-loads the configuration from EEPROM.
- Re-initializes each configured HT16K33 (oscillator on, display on, brightness, zero display RAM).
- Emits `ModuleError` for any chip that fails to initialize.

The display content is **not** restored from EEPROM (segments are not persisted). If your host wants the display to show specific content after a reconnect, re-send `WriteSegments` after observing `IdentityResponse` or after a fresh `ConfigurationStored`.

### Working reference implementation

A working Python host implementation lives at
[`examples/ht16k33_host_demo.py`](../examples/ht16k33_host_demo.py).
It includes COBS encode/decode, the configure / write-segments /
brightness / module-error handling, the 14-segment font table, and a
short visual demo. See the file's docstring for run instructions.

### Minimal pseudocode example

```
# Configure once
send Configure(config_id=1, total_parts=1, part_number=0,
               module_type=4, i2c_address=0x70,
               brightness=8, num_digits=4)
wait_for ConfigurationStored
on ModuleError(addr=0x70, err=0):
    log "HT16K33 at 0x70 not responding; check wiring/address"

# Show "42  "
segments = encode_ascii("42  ")  # 8 bytes per the segment table
send WriteSegments(i2c_address=0x70, num_bytes=8, data=segments)

# Dim the display for night-mode
send SetModuleBrightness(i2c_address=0x70, brightness=2)
```

## Adding New Message Types

### Hardware-pin modules

1. Add `MODULE_TYPE_*` constant in `protocol.h`
2. Add a payload variant to the `Configure` union (struct with `pin` + type-specific fields)
3. Create a class implementing `IModule` in a new `*_sensor.h/cpp` (or `*_module.h/cpp`) file
4. Implement `begin()`, `scan()`, `getReading()`, `getType()`, `getPin()`
5. Update `ModuleManager::applyConfiguration()` to instantiate the new type
6. Add the new message struct to `protocol.h`, encode/decode to `protocol.cpp`, and the union to `Message`
7. Add handler in `message_handler.cpp`
8. Add tests in `test/test_protocol.cpp`

### I2C-addressed modules

Follow the hardware-pin steps above, with these differences:

- The `Configure` payload uses `i2c_address` instead of `pin`
- Implement `getPin()` returning `0` and `getI2CAddress()` returning the address
- In `begin()`, call `Wire.begin()` lazily on first use (guard with a static flag)
- Register the module so `ModuleManager::getModuleByI2CAddress()` can find it
- Emit `ModuleError (15)` (via `getInitErrors`) if `begin()` returns false
- Only one I2C bus is supported; do not instantiate `Wire1` or other bus objects
