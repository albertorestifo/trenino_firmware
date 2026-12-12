#pragma once

#include <stdint.h>

// Filtering for analog inputs (ADC pot and MT6701), free of Arduino calls so
// the native tests can drive it, including time.
//
// Three stages per input:
//   Sampler     - optional median of 3, then averages the samples of each
//                 TICK_MS block into one integer tick value.
//   FilterCore  - tick based and deterministic. Must stay bit-exact with
//                 FilterCore in the app's reference_filter.py, which replays
//                 raw captures through it to choose hysteresis and smoothing.
//   AnalogChannel - both of the above plus the raw stream, for a module.
namespace AnalogFilter {

constexpr uint8_t TICK_MS = 4;
constexpr uint8_t FAST_SHIFT = 2; // the fast stage averages about 4 ticks
constexpr uint16_t SETTLE_TICKS = 38; // ~150 ms
constexpr uint16_t KEEPALIVE_TICKS = 500; // ~2 s
constexpr uint16_t MT6701_MODULUS = 16384; // one turn of the 14-bit angle
// Ticks stretch when the main loop is slower than TICK_MS, so the keep-alive is
// also bounded in wall-clock time: hosts read 5 s of silence as a lost sensor.
constexpr uint16_t KEEPALIVE_MAX_MS = 2500;
constexpr uint16_t RAW_STREAM_MS = 5000; // a crashed host cannot leave the stream on

// Two smoothers and a hysteresis gate in Q8 integer maths (see
// reference_filter.py for the full description).
// modulus 0 is linear; otherwise values are angles modulo `modulus`.
class FilterCore {
public:
    FilterCore(uint8_t hysteresis, uint8_t smoothing, uint16_t modulus);

    // Forget the state: the next tick is sent as it is.
    void reset() { primed_ = false; }

    // Feed one tick value (below modulus for circular inputs). Returns true
    // when a value is to be sent (a new value or the keep-alive repeat); it
    // is lastSent().
    bool update(uint16_t x);

    uint16_t lastSent() const { return last_sent_; }
    bool primed() const { return primed_; }

private:
    int32_t fast_; // Q8
    int32_t y_; // Q8, the output
    uint16_t last_sent_;
    uint16_t ticks_; // since the last send
    uint16_t modulus_;
    uint8_t hysteresis_;
    uint8_t smoothing_;
    bool primed_;

    int32_t wrap(int32_t d) const;
    int32_t norm(int32_t v) const;
};

// Turns raw samples into tick values, by time.
class Sampler {
public:
    // median: median of the last 3 raw samples first (ADC wiper spikes).
    // circular: average angles modulo MT6701_MODULUS.
    Sampler(bool median, bool circular);

    // Start over: the next sample is a tick on its own, so a (re)started input
    // reports at once instead of after a block.
    void reset();

    // Add one raw sample taken at now_ms. Returns true and sets tick when a
    // block of at least TICK_MS closed; the sample then starts the next block.
    bool add(uint16_t raw, uint16_t now_ms, uint16_t& tick);

private:
    uint16_t history_[2]; // previous two raw samples, for the median
    uint16_t first_; // first sample of the block; the others are summed relative to it
    int32_t sum_;
    uint16_t block_start_ms_; // low 16 bits of millis(); blocks are a few ms
    uint8_t count_;
    uint8_t flags_;

    uint16_t median(uint16_t raw);
    void startBlock(uint16_t sample, uint16_t now_ms);
    uint16_t closeBlock() const;
};

// Sampler + FilterCore + raw stream for one analog input.
class AnalogChannel {
public:
    AnalogChannel(uint8_t hysteresis, uint8_t smoothing, bool median, bool circular);

    // Re-prime the sampler and the filter. The raw stream is left as it is.
    void reset();

    // Add one raw sample taken at now_ms.
    void addSample(uint16_t raw, unsigned long now_ms);

    // Filtered value to send as InputValue, once.
    bool takeValue(uint16_t& value);

    // Send the current value again (if there is one yet) on the next takeValue.
    void resend()
    {
        if (core_.primed()) flags_ |= VALUE_PENDING;
    }

    // Tick value to send as RawSample, once.
    bool takeRawSample(uint16_t& value);

    // enable turns the stream on or renews it for RAW_STREAM_MS.
    void setRawStream(bool enable, unsigned long now_ms);
    bool rawStreamOn() const { return (flags_ & RAW_ON) != 0; }

private:
    static constexpr uint8_t RAW_ON = 0x01;
    static constexpr uint8_t RAW_PENDING = 0x02;
    static constexpr uint8_t VALUE_PENDING = 0x04;

    Sampler sampler_;
    FilterCore core_;
    // Low 16 bits of millis(): checked on every tick, so it cannot wrap
    // unnoticed while samples arrive (a lost MT6701 has no ticks and no
    // raw samples anyway).
    uint16_t raw_since_ms_;
    uint16_t value_ms_; // low 16 bits of millis() at the last value
    uint16_t raw_value_;
    uint8_t flags_;
};

} // namespace AnalogFilter
