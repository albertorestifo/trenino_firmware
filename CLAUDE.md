# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Arduino firmware for Trenino, targeting multiple Arduino-compatible boards. Uses PlatformIO for build management.

## Build Commands

```bash
# Build for default target (SparkFun Pro Micro)
pio run

# Build for specific board
pio run -e uno
pio run -e leonardo
pio run -e megaatmega2560

# Build and upload
pio run -e sparkfun_promicro16 -t upload

# Run unit tests
pio test -e native

# Run specific test file
pio test -e native -f test_protocol
```

## Supported Environments

- `sparkfun_promicro16` - SparkFun Pro Micro (default)
- `leonardo` - Arduino Leonardo
- `micro` - Arduino Micro
- `uno` - Arduino Uno
- `nanoatmega328new` - Arduino Nano
- `megaatmega2560` - Arduino Mega 2560
- `due` - Arduino Due
- `esp32dev` - ESP32 DevKit
- `native` - Unit testing

## Architecture

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for module overview and data flow.

See [docs/PROTOCOL.md](docs/PROTOCOL.md) for the serial communication protocol specification.

### Key Files

- **main.cpp** - Entry point, main loop
- **protocol.h/cpp** - Binary message encoding/decoding
- **message_handler.h/cpp** - Serial communication via PacketSerial
- **config_manager.h/cpp** - Configuration and EEPROM persistence
- **sensor_manager.h/cpp** - Sensor lifecycle management
- **analog_sensor.h/cpp** - Analog input implementation
- **analog_filter.h/cpp** - Analog filtering (median, 4 ms blocks, hysteresis/smoothing core) and raw stream, shared by analog and MT6701 inputs; hardware-free. `FilterCore` must stay bit-exact with the host's reference (`test/test_analog_filter/filter_vectors.h`)
- **input_fault.h** - Input fault state and the open-wire detector (hardware-free); `analog_sensor.cpp` does the AVR probe
- **bootloader_touch.h/cpp** - Finishes the 1200-baud reset into the bootloader on native-USB boards (old Caterina bootloaders look for their key at RAM 0x0800, which the heap otherwise covers)
- **mt6701_module.h/cpp** - MT6701 angle sensor over I2C, 14-bit, reported like an analog input
- **gauge_module.h/cpp**, **gauge_motion.h/cpp**, **gauge_scheduler.h/cpp**, **gauge_hal*.{h,cpp}** - X27 gauge steppers on a 10 kHz timer interrupt; wiring in [docs/GAUGE_WIRING.md](docs/GAUGE_WIRING.md)

## Testing

Tests run on the native platform using mock Arduino headers in `test/`. The native environment excludes hardware-dependent files.

Mock headers:
- `test/Arduino.h` - millis(), analogRead() stubs
- `test/EEPROM.h` - In-memory EEPROM simulation
