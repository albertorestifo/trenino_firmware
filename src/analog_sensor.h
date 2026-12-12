#pragma once

#include "analog_filter.h"
#include "input_fault.h"
#include "module.h"
#include <Arduino.h>

namespace Modules {

// Takes one open-wire probe of an analog pin (see OpenWireDetector) and
// leaves the pin as analogRead() expects it. Returns false where it cannot
// probe: boards other than AVR, and pins without a pull-up (A6/A7 on a Nano).
// The native tests provide their own.
bool analogOpenProbe(uint8_t pin, uint16_t& discharged, uint16_t& pulled);

// Analog input (potentiometer on an ADC pin).
// Each scan reads one sample; AnalogFilter turns the samples into reported
// values (median of 3, 4 ms blocks, then hysteresis and smoothing).
//
// On the first scan and every PROBE_MS after it also probes the pin for a
// disconnected signal wire, and drops the sample after each probe. From
// the first open probe it sends nothing (a floating pin reads noise), and
// after OpenWireDetector::FAULT_AFTER it reports INPUT_FAULT_OPEN. Once the
// pin reads as wired again the filter is re-primed, so the current value is
// sent at once, and the fault is cleared.
class AnalogSensor : public IModule {
public:
    static constexpr uint8_t PROBE_MS = 100;

    // hysteresis 1-64 counts, smoothing 0-6 (validated by ConfigManager).
    AnalogSensor(uint8_t pin_number, uint8_t hysteresis, uint8_t smoothing);

    // IModule interface implementation
    bool begin() override;
    void scan() override;
    Reading getReading() override;
    void resendState() override { channel.resend(); }
    bool getRawSample(Reading& sample) override;
    bool setRawStream(bool enable) override;
    bool takeFault(uint8_t& code, bool repeat) override { return fault.take(code, repeat); }
    ModuleType getType() const override { return ModuleType::Analog; }
    uint8_t getPin() const override { return pin; }

private:
    uint8_t pin; // Arduino pin number
    bool probing; // false where analogOpenProbe() cannot probe
    bool skip_sample; // the next sample follows a probe
    uint16_t probe_ms; // low 16 bits of millis() at the last probe
    AnalogFilter::AnalogChannel channel;
    OpenWireDetector wire;
    FaultState fault;

    void probe(unsigned long now, uint16_t before);
};

} // namespace Modules
