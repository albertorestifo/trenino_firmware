#pragma once

#include "analog_filter.h"
#include "input_fault.h"
#include "module.h"
#include <stdint.h>

namespace Modules {

// MT6701 magnetic angle sensor read over I2C (module type 8).
//
// Reads the 14-bit angle (0-16383 for one turn) from registers 0x03/0x04
// and reports it like an analog input, under the host-chosen report pin,
// filtered by AnalogFilter (circular, no median: it is a digital sensor).
// The MT6701 answers at 0x06 by default, or at 0x46 once that is saved in
// its EEPROM, so one I2C bus holds two sensors.
//
// A failed read adds no sample. After LOST_AFTER failed reads in a row the
// sensor counts as lost: no samples means no ticks, so it sends nothing (no
// stale keep-alive, so the host sees it go quiet), and it is retried only
// every RETRY_MS, since a stuck bus can block each attempt for the Wire
// timeout. The filter is re-primed when it is back, so its first good read
// is sent at once. Lost and back are reported as INPUT_FAULT_NO_RESPONSE and
// INPUT_FAULT_NONE (a sensor missing at begin() is also a ModuleError).
class MT6701Module : public IModule {
public:
    static constexpr uint8_t REG_ANGLE_H = 0x03; // Angle<13:6>
    static constexpr uint8_t REG_ANGLE_L = 0x04; // Angle<5:0> in bits 7:2
    static constexpr uint16_t MAX_VALUE = 16383;
    static constexpr uint8_t LOST_AFTER = 3; // failed reads in a row
    static constexpr uint16_t RETRY_MS = 500; // between reads while lost

    // hysteresis 1-64 counts, smoothing 0-6 (validated by ConfigManager).
    MT6701Module(uint8_t i2c_address, uint8_t report_pin, uint8_t hysteresis, uint8_t smoothing);

    bool begin() override;
    void scan() override;
    Reading getReading() override;
    void resendState() override { if (!lost_) channel_.resend(); }
    bool getRawSample(Reading& sample) override;
    bool setRawStream(bool enable) override;
    bool takeFault(uint8_t& code, bool repeat) override { return fault_.take(code, repeat); }
    ModuleType getType() const override { return ModuleType::MT6701; }
    uint8_t getPin() const override { return report_pin_; }
    uint8_t getI2CAddress() const override { return i2c_address_; }

#ifdef UNIT_TEST
    bool isLost() const { return lost_; }
#endif

    // 14-bit angle from the two register bytes.
    static uint16_t decodeAngle(uint8_t high, uint8_t low)
    {
        return (uint16_t)(((uint16_t)high << 6) | (low >> 2));
    }

private:
    uint8_t i2c_address_;
    uint8_t report_pin_;
    bool lost_;
    uint8_t failed_reads_;
    unsigned long last_try_ms_;
    AnalogFilter::AnalogChannel channel_;
    FaultState fault_;

    bool readAngle(uint16_t& angle);
};

} // namespace Modules
