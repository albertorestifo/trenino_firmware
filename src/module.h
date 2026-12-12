#pragma once

#include <stdint.h>

namespace Modules {

// Module types (matches protocol MODULE_TYPE_* constants)
enum class ModuleType : uint8_t {
    Analog = 0,
    Button = 1,
    Matrix = 2,
    // 3 = reserved (formerly BLDCLever)
    HT16K33 = 4,
    // 5, 6 = reserved (formerly MCP23017, ADS1115)
    Gauge = 7,
    MT6701 = 8
};

// Module reading result
struct Reading {
    bool has_value; // True if module has a value to report
    int16_t value; // Normalized integer value
    ModuleType type; // Type of module
    uint8_t pin; // Pin number

    Reading()
        : has_value(false)
        , value(0)
        , type(ModuleType::Analog)
        , pin(0)
    {
    }

    Reading(int16_t val, ModuleType t, uint8_t p)
        : has_value(true)
        , value(val)
        , type(t)
        , pin(p)
    {
    }
};

// Base module interface
class IModule {
public:
    virtual ~IModule() { }

    // Initialize the module. Returns true on success, false if init failed.
    // Modules that cannot fail at init (analog, button, matrix) return true
    // unconditionally. I2C modules return false if the chip NACKed.
    virtual bool begin() = 0;

    // Scan the module (read current value, update state).
    // Default: no-op for output-only modules.
    virtual void scan() { }

    // Check if module has a value to report. Default: never has a value
    // (suitable for output-only modules).
    virtual Reading getReading() { return Reading(); }

    // Raw stream (analog inputs only): an unfiltered tick value to send as
    // RawSample. Separate from getReading() so one scan can yield both.
    virtual bool getRawSample(Reading& sample)
    {
        (void)sample;
        return false;
    }

    // Turn the raw stream on (or renew it) or off. Returns false if the
    // module has no raw stream.
    virtual bool setRawStream(bool enable)
    {
        (void)enable;
        return false;
    }

    // Input faults (Protocol::INPUT_FAULT_*). Returns true and sets `code`
    // when the fault state changed since the last call (code NONE once it is
    // fixed). With `repeat`, also returns the current fault unchanged (so a
    // host that missed it learns of it). Default: never faulty.
    virtual bool takeFault(uint8_t& code, bool repeat)
    {
        (void)code;
        (void)repeat;
        return false;
    }

    // Report the current state again on the next getReading() calls, for a
    // host that just connected: inputs otherwise report only on change.
    // Buttons report only when pressed (a host assumes released until told).
    virtual void resendState() { }

    // Get the module type
    virtual ModuleType getType() const = 0;

    // Get the pin number (0 for I2C-only modules)
    virtual uint8_t getPin() const = 0;

    // Get the I2C address (0 for hardware-pin modules)
    virtual uint8_t getI2CAddress() const { return 0; }
};

} // namespace Modules
