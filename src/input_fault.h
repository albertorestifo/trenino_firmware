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
// a pin with nothing on it, from periodic probes. Each probe gives three
// readings of the pin (AnalogSensor does the measuring):
//   before     - the normal sample taken just before the probe;
//   discharged - right after the ADC's sample-and-hold capacitor was emptied
//                through its 0 V channel, which drags a bare floating pin down;
//   pulled     - with the pin's internal pull-up on.
// The pull-up (20-50k) moves a wired pot by a fraction of its distance to the
// top rail: its source resistance is at most a quarter of its track (25k for
// a 100k pot), so it never lifts a pot reading 870 or less to the rail. A pin
// with nothing on it is pulled to the top rail. Two signs of an open pin, so
// a cable still hanging on the pin (whose capacitance survives the discharge)
// is caught too when it last read low:
//   pulled to the rail, at least OPEN_RISE above the discharged reading; or
//   pulled to the rail from a sample of at most LOW_BEFORE.
// Once a probe was open, a pin at the rail stays suspect: the pull-up charged
// any cable on it. Wired: the pull-up does not reach the rail, or (with no
// open probe pending) moves it by at most CONNECTED_RISE. Anything else (a
// pot near the top rail with a long track) is undecided. A wired pot reading
// near the top after an open wire is only cleared once it leaves the top.
class OpenWireDetector {
public:
    static constexpr uint16_t PULLED_HIGH = 990; // 10-bit counts
    static constexpr uint16_t OPEN_RISE = 250;
    static constexpr uint16_t LOW_BEFORE = 870;
    static constexpr uint16_t CONNECTED_RISE = 150;
    static constexpr uint8_t FAULT_AFTER = 3; // open probes in a row
    static constexpr uint8_t CLEAR_AFTER = 5; // wired probes in a row

    OpenWireDetector()
        : open_(0)
        , connected_(0)
        , faulty_(false)
    {
    }

    void probe(uint16_t before, uint16_t discharged, uint16_t pulled)
    {
        uint16_t rise = pulled > discharged ? (uint16_t)(pulled - discharged) : 0;
        bool at_rail = pulled >= PULLED_HIGH;
        if (!at_rail) {
            wired();
        } else if (rise >= OPEN_RISE || before <= LOW_BEFORE || open_ > 0 || faulty_) {
            // Open; or at the rail after an open probe. The pull-up of that probe
            // charged any cable left on the pin, so its discharge no longer shows:
            // only leaving the rail proves a wire again.
            connected_ = 0;
            if (open_ < FAULT_AFTER) open_++;
            if (open_ >= FAULT_AFTER) faulty_ = true;
        } else if (rise <= CONNECTED_RISE) {
            wired();
        } else {
            connected_ = 0; // undecided
        }
    }

    // Confirmed: the pin has nothing on it.
    bool faulty() const { return faulty_; }

    // Faulty, or an open probe not yet contradicted: its values are not to be
    // trusted.
    bool suspect() const { return faulty_ || open_ > 0; }

private:
    void wired()
    {
        open_ = 0;
        if (connected_ < CLEAR_AFTER) connected_++;
        if (connected_ >= CLEAR_AFTER) faulty_ = false;
    }

    uint8_t open_;
    uint8_t connected_;
    bool faulty_;
};

} // namespace Modules
