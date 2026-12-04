#include "analog_sensor.h"
#include "protocol.h"

namespace Modules {

#if defined(ARDUINO_ARCH_AVR) && !defined(UNIT_TEST)

// The Leonardo variant does not define it; its A0-A11 are digital 18-29.
#ifndef analogInputToDigitalPin
#if defined(__AVR_ATmega32U4__)
#define analogInputToDigitalPin(p) (((p) < 12) ? (p) + 18 : -1)
#else
#define analogInputToDigitalPin(p) (-1)
#endif
#endif

bool analogOpenProbe(uint8_t pin, uint16_t& discharged, uint16_t& pulled)
{
    // The ADC channel, accepting a channel or a pin number like analogRead().
    uint8_t ch = pin;
#if defined(__AVR_ATmega32U4__)
    if (ch >= 18) ch -= 18;
#elif defined(__AVR_ATmega1280__) || defined(__AVR_ATmega2560__)
    if (ch >= 54) ch -= 54;
#else
    if (ch >= 14) ch -= 14;
#endif
    int digital = analogInputToDigitalPin(ch);
    if (digital < 0) return false; // an analog-only pin has no pull-up

    // Empty the sample-and-hold capacitor through the 0 V channel. A wired
    // pin recharges it while analogRead() samples; a floating one cannot.
#if defined(MUX5)
    ADCSRB &= (uint8_t)~_BV(MUX5);
    ADMUX = _BV(REFS0) | 0x1F; // MUX5:0 = 011111, 0 V
#else
    ADMUX = _BV(REFS0) | 0x0F; // MUX3:0 = 1111, 0 V
#endif
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) {
    }
    discharged = (uint16_t)analogRead(pin);

    // Let the pull-up charge a cable left on a bare pin (100-200 pF) before
    // sampling; a wired pot settles at once.
    pinMode(digital, INPUT_PULLUP);
    delayMicroseconds(50);
    pulled = (uint16_t)analogRead(pin);
    pinMode(digital, INPUT);
    return true;
}

#elif !defined(UNIT_TEST)

bool analogOpenProbe(uint8_t pin, uint16_t& discharged, uint16_t& pulled)
{
    (void)pin;
    (void)discharged;
    (void)pulled;
    return false;
}

#endif

AnalogSensor::AnalogSensor(uint8_t pin_number, uint8_t hysteresis, uint8_t smoothing)
    : pin(pin_number)
    , probing(true)
    , skip_sample(false)
    , probe_ms(0)
    , channel(hysteresis, smoothing, true, false)
{
}

bool AnalogSensor::begin()
{
    // No pinMode needed for analog inputs - analogRead() handles pin configuration.
    // Calling pinMode(channel, INPUT) with a channel number (0, 1, etc.) would
    // incorrectly configure the wrong digital pin (e.g., RX/TX on Nano).

    channel.reset();
    probing = true;
    skip_sample = false;
    // Probe on the first scan, before any value is sent: a pin with its wire
    // off at power-up never reports a floating value as a lever position.
    probe_ms = (uint16_t)((uint16_t)millis() - PROBE_MS);
    return true;
}

void AnalogSensor::probe(unsigned long now, uint16_t before)
{
    probe_ms = (uint16_t)now;
    uint16_t discharged, pulled;
    if (!analogOpenProbe(pin, discharged, pulled)) {
        probing = false;
        return;
    }
    // The pull-up may have nudged a pin with a filter capacitor: drop the
    // next sample.
    skip_sample = true;
    bool was_suspect = wire.suspect();
    wire.probe(before, discharged, pulled);
    if (wire.faulty()) {
        fault.set(Protocol::INPUT_FAULT_OPEN);
    } else if (was_suspect && !wire.suspect()) {
        // Wired again: start over, so the current value is sent at once.
        channel.reset();
        fault.set(Protocol::INPUT_FAULT_NONE);
    }
}

void AnalogSensor::scan()
{
    unsigned long now = millis();
    uint16_t sample = (uint16_t)analogRead(pin);
    if (skip_sample) {
        skip_sample = false;
    } else {
        channel.addSample(sample, now);
    }
    if (probing && (uint16_t)((uint16_t)now - probe_ms) >= PROBE_MS) {
        probe(now, sample);
    }
}

Reading AnalogSensor::getReading()
{
    uint16_t value;
    if (!channel.takeValue(value) || wire.suspect()) {
        return Reading();
    }
    return Reading((int16_t)value, ModuleType::Analog, pin);
}

bool AnalogSensor::getRawSample(Reading& sample)
{
    uint16_t value;
    if (!channel.takeRawSample(value) || wire.suspect()) return false;
    sample = Reading((int16_t)value, ModuleType::Analog, pin);
    return true;
}

bool AnalogSensor::setRawStream(bool enable)
{
    channel.setRawStream(enable, millis());
    return true;
}

} // namespace Modules
