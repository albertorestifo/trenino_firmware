#include "analog_filter.h"

namespace AnalogFilter {

namespace {

constexpr uint8_t FLAG_MEDIAN = 0x01;
constexpr uint8_t FLAG_CIRCULAR = 0x02;
constexpr uint8_t FLAG_STARTED = 0x04;
constexpr uint8_t FLAG_HISTORY = 0x08;
constexpr uint8_t MAX_BLOCK_SAMPLES = 255; // keeps the sum inside int32_t

// Shift the magnitude, keep the sign, so +d and -d move the same distance.
int32_t shr(int32_t d, uint8_t shift)
{
    return d >= 0 ? (d >> shift) : -((-d) >> shift);
}

int32_t abs32(int32_t d)
{
    return d >= 0 ? d : -d;
}

// Floor division for a positive divisor (C++ division truncates toward zero).
int32_t floorDiv(int32_t a, int32_t b)
{
    return a >= 0 ? a / b : -((-a + b - 1) / b);
}

} // namespace

// FilterCore

FilterCore::FilterCore(uint8_t hysteresis, uint8_t smoothing, uint16_t modulus)
    : fast_(0)
    , y_(0)
    , last_sent_(0)
    , ticks_(0)
    , modulus_(modulus)
    , hysteresis_(hysteresis)
    , smoothing_(smoothing)
    , primed_(false)
{
}

// Shortest signed distance in Q8 for circular inputs. Every caller passes a
// difference of two values in [0, mq), so one correction replaces the
// modulo (a 32-bit division is slow on AVR).
int32_t FilterCore::wrap(int32_t d) const
{
    if (modulus_ == 0) return d;
    int32_t mq = (int32_t)modulus_ << 8;
    if (d < 0) d += mq;
    return d >= mq / 2 ? d - mq : d;
}

// Back into [0, mq); v is within half a turn of that range.
int32_t FilterCore::norm(int32_t v) const
{
    if (modulus_ == 0) return v;
    int32_t mq = (int32_t)modulus_ << 8;
    if (v < 0) return v + mq;
    return v >= mq ? v - mq : v;
}

bool FilterCore::update(uint16_t x)
{
    int32_t xq = (int32_t)x << 8;
    if (!primed_) {
        primed_ = true;
        fast_ = xq;
        y_ = xq;
        last_sent_ = x;
        ticks_ = 0;
        return true;
    }

    uint8_t fast_shift = smoothing_ < FAST_SHIFT ? smoothing_ : FAST_SHIFT;
    fast_ = norm(fast_ + shr(wrap(xq - fast_), fast_shift));

    int32_t hq = (int32_t)hysteresis_ << 8;
    int32_t e = wrap(fast_ - y_);
    if (abs32(e) >= hq) {
        y_ = fast_; // real movement: follow at once
    } else {
        y_ = norm(y_ + shr(e, smoothing_)); // at rest: smooth heavily
    }

    if (ticks_ < 65535) ticks_++;
    int32_t dq = abs32(wrap(y_ - ((int32_t)last_sent_ << 8)));
    uint8_t fine = hysteresis_ / 2;
    if (fine < 1) fine = 1;
    if (dq >= hq || (dq >= ((int32_t)fine << 8) && ticks_ >= SETTLE_TICKS)) {
        // y_ is never negative, so the shift rounds half up.
        int32_t v = (y_ + 128) >> 8;
        if (modulus_ != 0 && v >= modulus_) v -= modulus_;
        last_sent_ = (uint16_t)v;
        ticks_ = 0;
        return true;
    }
    if (ticks_ >= KEEPALIVE_TICKS) {
        // Repeats the last sent value, so a resting input never changes.
        ticks_ = 0;
        return true;
    }
    return false;
}

// Sampler

Sampler::Sampler(bool median, bool circular)
    : first_(0)
    , sum_(0)
    , block_start_ms_(0)
    , count_(0)
    , flags_((uint8_t)((median ? FLAG_MEDIAN : 0) | (circular ? FLAG_CIRCULAR : 0)))
{
    history_[0] = 0;
    history_[1] = 0;
}

void Sampler::reset()
{
    flags_ &= (uint8_t)(FLAG_MEDIAN | FLAG_CIRCULAR);
    count_ = 0;
    sum_ = 0;
}

uint16_t Sampler::median(uint16_t raw)
{
    if (!(flags_ & FLAG_HISTORY)) {
        history_[0] = raw;
        history_[1] = raw;
        flags_ |= FLAG_HISTORY;
    }
    uint16_t a = history_[0];
    uint16_t b = history_[1];
    history_[0] = b;
    history_[1] = raw;
    if (a > b) {
        uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > raw) b = raw;
    return a > b ? a : b;
}

void Sampler::startBlock(uint16_t sample, uint16_t now_ms)
{
    first_ = sample;
    sum_ = 0;
    count_ = 1;
    block_start_ms_ = now_ms;
}

// Rounded (half up) mean of the block, added back to its first sample.
uint16_t Sampler::closeBlock() const
{
    int32_t n = count_;
    int32_t v = (int32_t)first_ + floorDiv(2 * sum_ + n, 2 * n);
    if (flags_ & FLAG_CIRCULAR) {
        // The mean is within half a turn of first_.
        if (v < 0) v += MT6701_MODULUS;
        if (v >= MT6701_MODULUS) v -= MT6701_MODULUS;
    }
    return (uint16_t)v;
}

bool Sampler::add(uint16_t raw, uint16_t now_ms, uint16_t& tick)
{
    uint16_t sample = (flags_ & FLAG_MEDIAN) ? median(raw) : raw;

    if (!(flags_ & FLAG_STARTED)) {
        flags_ |= FLAG_STARTED;
        tick = sample;
        count_ = 0; // the next sample starts the first block
        block_start_ms_ = now_ms;
        return true;
    }

    if (count_ > 0 && (uint16_t)(now_ms - block_start_ms_) >= TICK_MS) {
        tick = closeBlock();
        startBlock(sample, now_ms);
        return true;
    }

    if (count_ == 0) {
        startBlock(sample, block_start_ms_);
        return false;
    }
    if (count_ < MAX_BLOCK_SAMPLES) {
        // Relative to the first sample; for angles the short way round, so a
        // block across 16383 -> 0 averages near the wrap, not near 8192.
        int32_t d = (int32_t)sample - (int32_t)first_;
        if (flags_ & FLAG_CIRCULAR) {
            if (d < 0) d += MT6701_MODULUS;
            if (d >= MT6701_MODULUS / 2) d -= MT6701_MODULUS;
        }
        sum_ += d;
        count_++;
    }
    return false;
}

// AnalogChannel

AnalogChannel::AnalogChannel(uint8_t hysteresis, uint8_t smoothing, bool median, bool circular)
    : sampler_(median, circular)
    , core_(hysteresis, smoothing, circular ? MT6701_MODULUS : 0)
    , raw_since_ms_(0)
    , value_ms_(0)
    , raw_value_(0)
    , flags_(0)
{
}

void AnalogChannel::reset()
{
    sampler_.reset();
    core_.reset();
    flags_ &= RAW_ON;
}

void AnalogChannel::addSample(uint16_t raw, unsigned long now_ms)
{
    // Checked on every sample, so it holds however long a tick takes.
    if (core_.primed() && (uint16_t)((uint16_t)now_ms - value_ms_) >= KEEPALIVE_MAX_MS) {
        flags_ |= VALUE_PENDING; // repeats lastSent()
        value_ms_ = (uint16_t)now_ms;
    }

    uint16_t tick;
    if (!sampler_.add(raw, (uint16_t)now_ms, tick)) return;

    if ((flags_ & RAW_ON) && (uint16_t)((uint16_t)now_ms - raw_since_ms_) >= RAW_STREAM_MS) {
        flags_ &= (uint8_t)~RAW_ON;
    }
    if (flags_ & RAW_ON) {
        raw_value_ = tick;
        flags_ |= RAW_PENDING;
    }
    if (core_.update(tick)) {
        flags_ |= VALUE_PENDING;
        value_ms_ = (uint16_t)now_ms;
    }
}

bool AnalogChannel::takeValue(uint16_t& value)
{
    if (!(flags_ & VALUE_PENDING)) return false;
    flags_ &= (uint8_t)~VALUE_PENDING;
    value = core_.lastSent();
    return true;
}

bool AnalogChannel::takeRawSample(uint16_t& value)
{
    if (!(flags_ & RAW_PENDING)) return false;
    flags_ &= (uint8_t)~RAW_PENDING;
    value = raw_value_;
    return true;
}

void AnalogChannel::setRawStream(bool enable, unsigned long now_ms)
{
    raw_since_ms_ = (uint16_t)now_ms;
    flags_ = enable ? (uint8_t)(flags_ | RAW_ON) : (uint8_t)(flags_ & ~(RAW_ON | RAW_PENDING));
}

} // namespace AnalogFilter
