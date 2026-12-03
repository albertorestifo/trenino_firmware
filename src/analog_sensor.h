#pragma once

#include "analog_filter.h"
#include "module.h"
#include <Arduino.h>

namespace Modules {

// Analog input (potentiometer on an ADC pin).
// Each scan reads one sample; AnalogFilter turns the samples into reported
// values (median of 3, 4 ms blocks, then hysteresis and smoothing).
class AnalogSensor : public IModule {
private:
    uint8_t pin; // Arduino pin number
    AnalogFilter::AnalogChannel channel;

public:
    // hysteresis 1-64 counts, smoothing 0-6 (validated by ConfigManager).
    AnalogSensor(uint8_t pin_number, uint8_t hysteresis, uint8_t smoothing);

    // IModule interface implementation
    bool begin() override;
    void scan() override;
    Reading getReading() override;
    bool getRawSample(Reading& sample) override;
    bool setRawStream(bool enable) override;
    ModuleType getType() const override { return ModuleType::Analog; }
    uint8_t getPin() const override { return pin; }
};

} // namespace Modules
