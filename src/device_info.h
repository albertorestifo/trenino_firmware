#pragma once

#include <stdint.h>

// Device version (semantic versioning)
constexpr uint8_t DEVICE_VERSION_MAJOR = 3;
constexpr uint8_t DEVICE_VERSION_MINOR = 5;
constexpr uint8_t DEVICE_VERSION_PATCH = 0;

// EEPROM format version - increment when EEPROM layout changes
// Version 4: BLDC lever simplified to single motor_enable pin
// Version 5: input/sensor terminology renamed to module; BLDC removed; HT16K33 module added
// Version 6: analog and MT6701 records hold hysteresis and smoothing instead of
//            sensitivity. A version 5 image is converted on boot.
constexpr uint8_t EEPROM_FORMAT_VERSION = 6;
constexpr uint8_t EEPROM_FORMAT_VERSION_SENSITIVITY = 5;
