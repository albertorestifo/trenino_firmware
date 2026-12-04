#pragma once

#include <stdint.h>

// Input fault bookkeeping, free of Arduino calls so the native tests can
// drive it. Codes are Protocol::INPUT_FAULT_*.
namespace Modules {

// The fault state of one input, as IModule::takeFault() reports it.
class FaultState {
public:
    FaultState()
        : code_(0)
        , pending_(false)
    {
    }

    void set(uint8_t code)
    {
        if (code == code_) return;
        code_ = code;
        pending_ = true;
    }

    uint8_t code() const { return code_; }

    bool take(uint8_t& code, bool repeat)
    {
        bool changed = pending_;
        pending_ = false;
        if (!changed && !(repeat && code_ != 0)) return false;
        code = code_;
        return true;
    }

private:
    uint8_t code_;
    bool pending_;
};

// Tells a potentiometer (or other low-impedance source) on an analog pin from
// a pin with nothing on it, from periodic probes. Each probe gives two
// readings of the pin (AnalogSensor does the measuring):
//   discharged - right after the ADC's sample-and-hold capacitor was emptied
//                through its 0 V channel, which drags a floating pin down;
//   pulled     - with the pin's internal pull-up on.
// A wired pot holds its voltage against both: its source resistance is at
// most a quarter of its track (2.5k for 10k), so the pull-up (20-50k) moves it
// by under about 120 counts. A pin with nothing on it is pulled to the top
// rail, far from where the discharge left it.
class OpenWireDetector {
public:
    static constexpr uint16_t PULLED_HIGH = 990; // 10-bit counts
    static constexpr uint16_t OPEN_RISE = 250;
    static constexpr uint16_t CONNECTED_RISE = 150;
    static constexpr uint8_t FAULT_AFTER = 3; // open probes, none connected between
    static constexpr uint8_t CLEAR_AFTER = 5; // connected probes in a row

    OpenWireDetector()
        : open_(0)
        , connected_(0)
        , faulty_(false)
    {
    }

    void probe(uint16_t discharged, uint16_t pulled)
    {
        uint16_t rise = pulled > discharged ? (uint16_t)(pulled - discharged) : 0;
        if (pulled >= PULLED_HIGH && rise >= OPEN_RISE) {
            connected_ = 0;
            if (open_ < FAULT_AFTER) open_++;
            if (open_ >= FAULT_AFTER) faulty_ = true;
        } else if (rise <= CONNECTED_RISE) {
            open_ = 0;
            if (connected_ < CLEAR_AFTER) connected_++;
            if (connected_ >= CLEAR_AFTER) faulty_ = false;
        }
        // Otherwise undecided (a pot near the top rail, or a high-impedance
        // source): no change.
    }

    // Confirmed: the pin has nothing on it.
    bool faulty() const { return faulty_; }

    // Faulty, or an open probe not yet contradicted: its values are not to be
    // trusted.
    bool suspect() const { return faulty_ || open_ > 0; }

private:
    uint8_t open_;
    uint8_t connected_;
    bool faulty_;
};

} // namespace Modules
