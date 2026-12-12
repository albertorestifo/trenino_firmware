#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Protocol {

// Message Type constants
constexpr uint8_t MESSAGE_TYPE_IDENTITY_REQUEST = 0;
constexpr uint8_t MESSAGE_TYPE_IDENTITY_RESPONSE = 1;
constexpr uint8_t MESSAGE_TYPE_CONFIGURE = 2;
constexpr uint8_t MESSAGE_TYPE_CONFIGURATION_STORED = 3;
constexpr uint8_t MESSAGE_TYPE_CONFIGURATION_ERROR = 4;
constexpr uint8_t MESSAGE_TYPE_INPUT_VALUE = 5;
constexpr uint8_t MESSAGE_TYPE_HEARTBEAT = 6;
constexpr uint8_t MESSAGE_TYPE_SET_OUTPUT = 7;
// Message types 8 and 9 are reserved (formerly RetryCalibration and CalibrationError)
constexpr uint8_t MESSAGE_TYPE_ENCODER_ERROR = 10;
constexpr uint8_t MESSAGE_TYPE_LOAD_BLDC_PROFILE = 11;
constexpr uint8_t MESSAGE_TYPE_DEACTIVATE_BLDC_PROFILE = 12;
constexpr uint8_t MESSAGE_TYPE_WRITE_SEGMENTS = 13;
constexpr uint8_t MESSAGE_TYPE_SET_MODULE_BRIGHTNESS = 14;
constexpr uint8_t MESSAGE_TYPE_MODULE_ERROR = 15;
// Message types 16 and 17 are reserved (formerly stepper axis command/status, 3.1.0-3.2.1)
constexpr uint8_t MESSAGE_TYPE_SET_GAUGE_POSITION = 18;
constexpr uint8_t MESSAGE_TYPE_ZERO_GAUGE = 19;
constexpr uint8_t MESSAGE_TYPE_SET_RAW_STREAM = 20; // 3.5.0
constexpr uint8_t MESSAGE_TYPE_RAW_SAMPLE = 21; // 3.5.0
constexpr uint8_t MESSAGE_TYPE_INPUT_FAULT = 22; // 3.6.0

// InputFault codes
constexpr uint8_t INPUT_FAULT_NONE = 0; // the input works again
constexpr uint8_t INPUT_FAULT_OPEN = 1; // analog input with nothing on its pin (signal wire off)
constexpr uint8_t INPUT_FAULT_NO_RESPONSE = 2; // I2C sensor (MT6701) does not answer

// Module Type constants for Configure message
constexpr uint8_t MODULE_TYPE_ANALOG = 0;
constexpr uint8_t MODULE_TYPE_BUTTON = 1;
constexpr uint8_t MODULE_TYPE_MATRIX = 2;
// Note: 3 is reserved (formerly BLDC)
constexpr uint8_t MODULE_TYPE_HT16K33 = 4;
// Note: 5 and 6 are reserved (formerly MCP23017 and ADS1115)
constexpr uint8_t MODULE_TYPE_GAUGE = 7;
constexpr uint8_t MODULE_TYPE_MT6701 = 8; // MT6701 angle sensor over I2C (3.4.0)
// Configure-only sentinel for an explicit empty legacy module deployment.
// Canonical header: total_parts=0, part_number=0, no payload.
constexpr uint8_t MODULE_TYPE_EMPTY = 0xff;

// Maximum number of pins for matrix configuration (row_pins + col_pins)
constexpr uint8_t MAX_MATRIX_PINS = 16;

// X27.168 gauge stepper (MODULE_TYPE_GAUGE)
constexpr uint8_t GAUGE_DRIVER_VID6606 = 0; // STEP/DIR per motor, 1/12 degree per pulse
constexpr uint8_t GAUGE_DRIVER_DIRECT = 1; // four MCU pins, Switec six-state, 1/3 degree per step
constexpr uint8_t GAUGE_NO_PIN = 0xff;
constexpr uint8_t GAUGE_FLAG_REVERSE = 0x01;
constexpr uint8_t GAUGE_PAYLOAD_SIZE = 12;
constexpr uint8_t MAX_GAUGES = 4;
constexpr uint16_t GAUGE_MAX_TRAVEL = 4000;
constexpr uint16_t GAUGE_MAX_SPEED_VID6606 = 5000; // one pulse every second 10 kHz tick
constexpr uint16_t GAUGE_MAX_SPEED_DIRECT = 1800; // 600 degrees/s
constexpr uint16_t GAUGE_MAX_ACCELERATION = 60000;

// VID6606 pins: STEP, DIR, RESET_N (GAUGE_NO_PIN if wired elsewhere), GAUGE_NO_PIN.
// Direct pins: X27 contacts 1, 2, 3, 4.
struct GaugeConfig {
    uint8_t driver;
    uint8_t pins[4];
    uint16_t travel; // steps from the end stop to full scale
    uint16_t max_speed; // steps/s
    uint16_t acceleration; // steps/s^2
    uint8_t flags;
};

// Range and pin checks shared by Configure handling and EEPROM load.
// Does not check board support for the direct driver (ConfigManager does).
bool isValidGaugeConfig(const GaugeConfig& gauge);

// Analog filter parameters (analog and MT6701 inputs, 3.5.0). The legacy
// payloads carried a sensitivity byte instead; it is ignored and the
// defaults apply.
constexpr uint8_t FILTER_HYSTERESIS_MIN = 1;
constexpr uint8_t FILTER_HYSTERESIS_MAX = 64;
constexpr uint8_t FILTER_SMOOTHING_MAX = 6;
constexpr uint8_t FILTER_DEFAULT_HYSTERESIS = 3;
constexpr uint8_t FILTER_DEFAULT_SMOOTHING = 5;

inline bool isValidFilterConfig(uint8_t hysteresis, uint8_t smoothing)
{
    return hysteresis >= FILTER_HYSTERESIS_MIN && hysteresis <= FILTER_HYSTERESIS_MAX
        && smoothing <= FILTER_SMOOTHING_MAX;
}

// Analog payload: [pin][hysteresis][smoothing]; legacy [pin][sensitivity]
constexpr uint8_t ANALOG_PAYLOAD_SIZE = 3;
constexpr uint8_t ANALOG_LEGACY_PAYLOAD_SIZE = 2;

// MT6701 payload: [i2c_address][pin][hysteresis][smoothing];
// legacy [i2c_address][pin][sensitivity]
constexpr uint8_t MT6701_PAYLOAD_SIZE = 4;
constexpr uint8_t MT6701_LEGACY_PAYLOAD_SIZE = 3;

// 7-bit address 0x08-0x77 and valid filter parameters.
inline bool isValidMT6701Config(uint8_t i2c_address, uint8_t hysteresis, uint8_t smoothing)
{
    // 0x06 is reserved in the I2C spec but is the MT6701's factory address.
    return (i2c_address == 0x06 || (i2c_address >= 0x08 && i2c_address <= 0x77))
        && isValidFilterConfig(hysteresis, smoothing);
}

// Maximum payload size
constexpr size_t MAX_PAYLOAD_SIZE = 64;

// Maximum payload size for WriteSegments data (HT16K33 has 16 bytes of display RAM)
constexpr uint8_t MAX_SEGMENT_BYTES = 16;

// Identity Request message
// Host flags in the optional sixth byte of IdentityRequest.
constexpr uint8_t IDENTITY_FLAG_BOARD = 0x01; // reply with the board id byte
constexpr uint8_t IDENTITY_FLAG_RESEND_STATE = 0x02; // send every input's current state after the reply
constexpr uint8_t IDENTITY_FLAG_SERIAL = 0x04; // reply with the board id and the device serial

// Board ids sent in IdentityResponse when the host sets IDENTITY_FLAG_BOARD.
// One per PlatformIO environment; see docs/PROTOCOL.md. Never reuse a value.
constexpr uint8_t BOARD_UNKNOWN = 0;
constexpr uint8_t BOARD_SPARKFUN_PROMICRO16 = 1;
constexpr uint8_t BOARD_LEONARDO = 2;
constexpr uint8_t BOARD_MICRO = 3;
constexpr uint8_t BOARD_UNO = 4;
constexpr uint8_t BOARD_NANO_ATMEGA328_NEW = 5;
constexpr uint8_t BOARD_MEGA_ATMEGA2560 = 6;
constexpr uint8_t BOARD_DUE = 7;
constexpr uint8_t BOARD_ESP32DEV = 8;

struct IdentityRequest {
    uint32_t request_id;
    uint8_t flags; // 0 when the host sent the 5-byte form

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// Identity Response message
struct IdentityResponse {
    uint32_t request_id;
    uint8_t version_major;
    uint8_t version_minor;
    uint8_t version_patch;
    uint32_t config_id;
    bool has_board; // append board (13 bytes) instead of the 12-byte form
    uint8_t board;
    bool has_serial; // append serial after board (17 bytes); implies has_board
    uint32_t serial;

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// Configure message - sent by host to configure device inputs
// Uses a discriminated union based on module_type
struct Configure {
    uint32_t config_id;
    uint8_t total_parts;
    uint8_t part_number;
    uint8_t module_type;

    // Type-specific payload (discriminated by module_type)
    union {
        // MODULE_TYPE_ANALOG
        struct {
            uint8_t pin;
            uint8_t hysteresis;
            uint8_t smoothing;
        } analog;

        // MODULE_TYPE_BUTTON
        struct {
            uint8_t pin;
            uint8_t debounce;
        } button;

        // MODULE_TYPE_MATRIX
        struct {
            uint8_t num_row_pins;
            uint8_t num_col_pins;
            uint8_t pins[MAX_MATRIX_PINS]; // row_pins followed by col_pins
        } matrix;

        // MODULE_TYPE_HT16K33
        struct {
            uint8_t i2c_address;
            uint8_t brightness;
            uint8_t num_digits;
        } ht16k33;

        // MODULE_TYPE_GAUGE
        GaugeConfig gauge;

        // MODULE_TYPE_MT6701
        struct {
            uint8_t i2c_address;
            uint8_t pin; // report pin: InputValue messages carry it
            uint8_t hysteresis;
            uint8_t smoothing;
        } mt6701;
    };

    Configure()
        : config_id(0)
        , total_parts(0)
        , part_number(0)
        , module_type(MODULE_TYPE_ANALOG)
    {
        analog.pin = 0;
        analog.hysteresis = FILTER_DEFAULT_HYSTERESIS;
        analog.smoothing = FILTER_DEFAULT_SMOOTHING;
    }

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// ConfigurationStored message - sent by device when configuration is successfully stored
struct ConfigurationStored {
    uint32_t config_id;

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// ConfigurationError message - sent by device when configuration fails
struct ConfigurationError {
    uint32_t config_id;

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// InputValue message - sent by device when sensor has a value to report
struct InputValue {
    uint8_t pin;
    int16_t value;

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// Heartbeat message - sent periodically by device to keep connection alive
struct Heartbeat {
    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// SetOutput message - sent by host to control an output pin
struct SetOutput {
    uint8_t pin;
    uint8_t value; // 0 = OFF (LOW), 1 = ON (HIGH)

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// EncoderError message - sent by device when encoder error is detected
struct EncoderError {
    uint8_t pin;

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// LoadBLDCProfile message - sent by host to load haptic profile for BLDC lever
struct LoadBLDCProfile {
    uint8_t pin;
    uint8_t num_detents;
    uint8_t num_linear_ranges;
    uint8_t snap_point;          // 50-150 -> 0.50-1.50 hysteresis threshold
    uint8_t endstop_strength;    // 0-255: virtual endstop P gain
    int16_t position_start;      // encoder angle at 0% (milliradians, LE)
    int16_t position_end;        // encoder angle at 100% (milliradians, LE)
    // Followed by detent data and range data in subsequent bytes

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// DeactivateBLDCProfile message - sent by host to deactivate BLDC profile
struct DeactivateBLDCProfile {
    uint8_t pin;

    // Encode to buffer (returns number of bytes written, 0 on error)
    size_t encode(uint8_t* buffer, size_t buffer_size) const;

    // Decode from buffer (returns true on success)
    bool decode(const uint8_t* buffer, size_t length);
};

// WriteSegments message - sent by host to write segment data to an I2C display module
struct WriteSegments {
    uint8_t i2c_address;
    uint8_t num_bytes;
    uint8_t data[MAX_SEGMENT_BYTES];

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// SetModuleBrightness - host sets brightness on an I2C display module
struct SetModuleBrightness {
    uint8_t i2c_address;
    uint8_t brightness;

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// ModuleError - device reports a module-level error to host
struct ModuleError {
    uint8_t i2c_address;
    uint8_t error_code; // 0 = init_failed, 1+ reserved

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// SetGaugePosition - host moves a gauge, identified by its first pin, to a
// position in steps from zero. Clamped to the gauge's travel. No reply.
struct SetGaugePosition {
    uint8_t pin;
    uint16_t position;

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// ZeroGauge - host asks a gauge to sweep into its end stop again. No reply.
struct ZeroGauge {
    uint8_t pin;

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// SetRawStream - host turns the raw stream of an analog or MT6701 input on
// (enable 1, also renews it) or off (0). The device turns it off by itself
// 5 s after the last enable. Exactly 3 bytes. No reply.
struct SetRawStream {
    uint8_t pin;
    uint8_t enable;

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// RawSample - device sends one unfiltered tick value (about every 4 ms) of
// an input whose raw stream is on. Same layout as InputValue.
struct RawSample {
    uint8_t pin;
    int16_t value;

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// InputFault - device reports that an input went faulty, or works again
// (code INPUT_FAULT_NONE). While an input is faulty the device sends no
// InputValue or RawSample for it. Sent when the state changes, and again
// every 2 s while it is faulty. Exactly 3 bytes.
struct InputFault {
    uint8_t pin;
    uint8_t code;

    size_t encode(uint8_t* buffer, size_t buffer_size) const;
    bool decode(const uint8_t* buffer, size_t length);
};

// Generic message union for decoding
struct Message {
    uint8_t message_type;

    union {
        IdentityRequest identity_request;
        IdentityResponse identity_response;
        Configure configure;
        ConfigurationStored configuration_stored;
        ConfigurationError configuration_error;
        InputValue input_value;
        Heartbeat heartbeat;
        SetOutput set_output;
        EncoderError encoder_error;
        LoadBLDCProfile load_bldc_profile;
        DeactivateBLDCProfile deactivate_bldc_profile;
        WriteSegments write_segments;
        SetModuleBrightness set_module_brightness;
        ModuleError module_error;
        SetGaugePosition set_gauge_position;
        ZeroGauge zero_gauge;
        SetRawStream set_raw_stream;
        RawSample raw_sample;
        InputFault input_fault;
    };

    Message()
        : message_type(MESSAGE_TYPE_IDENTITY_REQUEST)
    {
        identity_request.request_id = 0;
    }

    // Decode message from buffer (returns true on success)
    // Sets message_type and populates the appropriate union member
    bool decode(const uint8_t* buffer, size_t length);

    // Check if this is an IdentityRequest
    bool isIdentityRequest() const { return message_type == MESSAGE_TYPE_IDENTITY_REQUEST; }

    // Check if this is an IdentityResponse
    bool isIdentityResponse() const { return message_type == MESSAGE_TYPE_IDENTITY_RESPONSE; }

    // Check if this is a Configure message
    bool isConfigure() const { return message_type == MESSAGE_TYPE_CONFIGURE; }

    // Check if this is a ConfigurationStored message
    bool isConfigurationStored() const { return message_type == MESSAGE_TYPE_CONFIGURATION_STORED; }

    // Check if this is a ConfigurationError message
    bool isConfigurationError() const { return message_type == MESSAGE_TYPE_CONFIGURATION_ERROR; }

    // Check if this is an InputValue message
    bool isInputValue() const { return message_type == MESSAGE_TYPE_INPUT_VALUE; }

    // Check if this is a Heartbeat message
    bool isHeartbeat() const { return message_type == MESSAGE_TYPE_HEARTBEAT; }

    // Check if this is a SetOutput message
    bool isSetOutput() const { return message_type == MESSAGE_TYPE_SET_OUTPUT; }

    // Check if this is an EncoderError message
    bool isEncoderError() const { return message_type == MESSAGE_TYPE_ENCODER_ERROR; }

    // Check if this is a LoadBLDCProfile message
    bool isLoadBLDCProfile() const { return message_type == MESSAGE_TYPE_LOAD_BLDC_PROFILE; }

    // Check if this is a DeactivateBLDCProfile message
    bool isDeactivateBLDCProfile() const { return message_type == MESSAGE_TYPE_DEACTIVATE_BLDC_PROFILE; }

    // Check if this is a WriteSegments message
    bool isWriteSegments() const { return message_type == MESSAGE_TYPE_WRITE_SEGMENTS; }

    // Check if this is a SetModuleBrightness message
    bool isSetModuleBrightness() const { return message_type == MESSAGE_TYPE_SET_MODULE_BRIGHTNESS; }

    // Check if this is a ModuleError message
    bool isModuleError() const { return message_type == MESSAGE_TYPE_MODULE_ERROR; }

    bool isSetGaugePosition() const { return message_type == MESSAGE_TYPE_SET_GAUGE_POSITION; }

    bool isZeroGauge() const { return message_type == MESSAGE_TYPE_ZERO_GAUGE; }

    bool isSetRawStream() const { return message_type == MESSAGE_TYPE_SET_RAW_STREAM; }

    bool isRawSample() const { return message_type == MESSAGE_TYPE_RAW_SAMPLE; }

    bool isInputFault() const { return message_type == MESSAGE_TYPE_INPUT_FAULT; }
};

} // namespace Protocol
