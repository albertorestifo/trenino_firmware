#include "mt6701_module.h"
#include "protocol.h"
#include <Arduino.h>
#include <Wire.h>

namespace Modules {

namespace {
bool g_mt6701_wire_initialized = false;
}

#ifdef UNIT_TEST
void mt6701_reset_wire_state() { g_mt6701_wire_initialized = false; }
#endif

MT6701Module::MT6701Module(uint8_t i2c_address, uint8_t report_pin, uint8_t hysteresis, uint8_t smoothing)
    : i2c_address_(i2c_address)
    , report_pin_(report_pin)
    , lost_(false)
    , failed_reads_(0)
    , last_try_ms_(0)
    , channel_(hysteresis, smoothing, false, true)
{
}

bool MT6701Module::begin()
{
    if (!g_mt6701_wire_initialized) {
        // Wire.begin() again after another I2C module has called it is harmless.
        Wire.begin();
#ifdef ARDUINO_ARCH_AVR
        // A stuck or unplugged bus must not hang the firmware.
        Wire.setWireTimeout(25000, true);
#endif
        g_mt6701_wire_initialized = true;
    }

    channel_.reset();
    failed_reads_ = 0;
    lost_ = false;
    last_try_ms_ = millis();

    uint16_t angle;
    if (!readAngle(angle)) {
        // Reported to the host as a ModuleError; scan() keeps trying, slowly.
        lost_ = true;
        fault_.set(Protocol::INPUT_FAULT_NO_RESPONSE);
        return false;
    }
    channel_.addSample(angle, millis());
    return true;
}

bool MT6701Module::readAngle(uint16_t& angle)
{
    // The datasheet asks for 0x03 to be read before 0x04; a two-byte read
    // starting at 0x03 does that.
    Wire.beginTransmission(i2c_address_);
    Wire.write(REG_ANGLE_H);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(i2c_address_, (uint8_t)2) != 2) {
        return false;
    }
    int high = Wire.read();
    int low = Wire.read();
    if (high < 0 || low < 0) {
        return false;
    }
    angle = decodeAngle((uint8_t)high, (uint8_t)low);
    return true;
}

void MT6701Module::scan()
{
    unsigned long now = millis();
    if (lost_ && now - last_try_ms_ < RETRY_MS) {
        return;
    }
    last_try_ms_ = now;

    uint16_t angle;
    if (readAngle(angle)) {
        failed_reads_ = 0;
        if (lost_) {
            // Back: re-prime so the first good value is sent at once.
            lost_ = false;
            channel_.reset();
            fault_.set(Protocol::INPUT_FAULT_NONE);
        }
        channel_.addSample(angle, now);
        return;
    }

    if (!lost_ && ++failed_reads_ >= LOST_AFTER) {
        lost_ = true;
        fault_.set(Protocol::INPUT_FAULT_NO_RESPONSE);
    }
}

Reading MT6701Module::getReading()
{
    uint16_t value;
    if (!channel_.takeValue(value)) {
        return Reading();
    }
    return Reading((int16_t)value, ModuleType::MT6701, report_pin_);
}

bool MT6701Module::getRawSample(Reading& sample)
{
    uint16_t value;
    if (!channel_.takeRawSample(value)) return false;
    sample = Reading((int16_t)value, ModuleType::MT6701, report_pin_);
    return true;
}

bool MT6701Module::setRawStream(bool enable)
{
    channel_.setRawStream(enable, millis());
    return true;
}

} // namespace Modules
