#include "analog_sensor.h"

namespace Modules {

AnalogSensor::AnalogSensor(uint8_t pin_number, uint8_t hysteresis, uint8_t smoothing)
    : pin(pin_number)
    , channel(hysteresis, smoothing, true, false)
{
}

bool AnalogSensor::begin()
{
    // No pinMode needed for analog inputs - analogRead() handles pin configuration.
    // Calling pinMode(channel, INPUT) with a channel number (0, 1, etc.) would
    // incorrectly configure the wrong digital pin (e.g., RX/TX on Nano).

    channel.reset();
    return true;
}

void AnalogSensor::scan()
{
    channel.addSample((uint16_t)analogRead(pin), millis());
}

Reading AnalogSensor::getReading()
{
    uint16_t value;
    if (!channel.takeValue(value)) {
        return Reading();
    }
    return Reading((int16_t)value, ModuleType::Analog, pin);
}

bool AnalogSensor::getRawSample(Reading& sample)
{
    uint16_t value;
    if (!channel.takeRawSample(value)) return false;
    sample = Reading((int16_t)value, ModuleType::Analog, pin);
    return true;
}

bool AnalogSensor::setRawStream(bool enable)
{
    channel.setRawStream(enable, millis());
    return true;
}

} // namespace Modules
