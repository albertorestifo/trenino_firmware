#include "gauge_motion.h"

namespace Gauge {

namespace {

// floor((n << 32) / d) with 32-bit divisions only, one byte of quotient per
// round. Each round shifts a remainder below d left by 8, so d < 2^24.
// AVR has no 64-bit divide or hardware float: this replaces __udivmod64 and
// the float library (about 900 bytes of flash).
uint32_t shl32Div(uint16_t n, uint32_t d)
{
    uint32_t q = 0;
    uint32_t r = n;
    for (uint8_t i = 0; i < 4; i++) {
        r <<= 8;
        q = (q << 8) | (r / d);
        r %= d;
    }
    return q;
}

// floor(sqrt(v)), bit by bit
uint16_t isqrt32(uint32_t v)
{
    uint32_t r = 0;
    uint32_t bit = 1UL << 30;
    while (bit > v) bit >>= 2;
    while (bit != 0) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)r;
}

static_assert(TICK_HZ < (1UL << 24), "shl32Div needs d < 2^24");
static_assert((TICK_HZ * TICK_HZ) % 256 == 0 && (TICK_HZ * TICK_HZ) / 256 < (1UL << 24),
    "a_tick_ divides by TICK_HZ^2 in two steps: /(TICK_HZ^2/256), then /256");

} // namespace

uint32_t speedToTick(uint16_t steps_per_second)
{
    return shl32Div(steps_per_second, TICK_HZ);
}

Motion::Motion()
    : v_max_(0)
    , v_min_(0)
    , v_zero_(0)
    , v_settle_(0)
    , a_tick_(0)
    , v_(0)
    , acc_(0)
    , position_(0)
    , travel_(0)
    , zero_steps_(0)
    , target_(0)
    , ramp_steps_(0)
    , zero_remaining_(0)
    , approaches_left_(0)
    , zero_pending_(false)
    , dir_(-1)
    , phase_(0)
    , cycle_(1)
    , state_(IDLE)
{
}

void Motion::configure(uint16_t travel, uint16_t max_speed, uint16_t acceleration,
    uint16_t zero_speed, uint16_t zero_steps, uint16_t settle_speed, uint8_t cycle_steps)
{
    travel_ = travel;
    zero_steps_ = zero_steps;
    cycle_ = cycle_steps > 0 ? cycle_steps : 1;
    v_max_ = speedToTick(max_speed);
    v_zero_ = speedToTick(zero_speed < max_speed ? zero_speed : max_speed);
    v_settle_ = speedToTick(settle_speed < max_speed ? settle_speed : max_speed);
    if (v_zero_ == 0) v_zero_ = 1;
    if (v_settle_ == 0) v_settle_ = 1;
    // floor((acceleration << 32) / TICK_HZ^2): floor(floor(x / a) / b) is floor(x / ab)
    a_tick_ = shl32Div(acceleration, (TICK_HZ * TICK_HZ) / 256) >> 8;
    if (a_tick_ == 0) a_tick_ = 1;

    // Speed reached after one step from rest under constant acceleration.
    uint16_t start = isqrt32(2UL * acceleration);
    v_min_ = speedToTick(start);
    if (v_min_ == 0) v_min_ = 1;
    if (v_min_ > v_max_) v_min_ = v_max_;

    v_ = 0;
    acc_ = 0;
    position_ = 0;
    target_ = 0;
    ramp_steps_ = 0;
    zero_remaining_ = 0;
    approaches_left_ = 0;
    zero_pending_ = false;
    dir_ = -1;
    phase_ = 0;
    state_ = IDLE;
}

void Motion::zero()
{
    zero_pending_ = true;
}

void Motion::setTarget(uint16_t target)
{
    target_ = target > travel_ ? travel_ : target;
}

GAUGE_IRAM int8_t Motion::tick()
{
    if (zero_pending_) {
        zero_pending_ = false;
        state_ = ZERO_FAST;
        zero_remaining_ = zero_steps_;
        v_ = v_zero_;
        acc_ = 0;
        ramp_steps_ = 0;
        if (dir_ != -1) {
            dir_ = -1;
            return 0; // DIR settles for one tick
        }
    }

    // An if-chain, not a switch: a jump table would live in flash, which the
    // ESP32 interrupt must not read.
    if (state_ == ZERO_FAST) {
        int8_t s = zeroLeg(-1);
        if (s != 0 && zero_remaining_ == 0) {
            state_ = ZERO_BACKOFF;
            zero_remaining_ = (uint16_t)BACKOFF_CYCLES * cycle_;
            approaches_left_ = APPROACHES;
            v_ = v_settle_;
            acc_ = 0;
        }
        return s;
    }
    if (state_ == ZERO_BACKOFF) {
        int8_t s = zeroLeg(1);
        if (s != 0 && zero_remaining_ == 0) {
            // Whole cycles plus the current phase: the last step lands on phase 0.
            state_ = ZERO_SEEK;
            zero_remaining_ = (uint16_t)(BACKOFF_CYCLES + OVERDRIVE_CYCLES) * cycle_ + phase_;
            acc_ = 0;
        }
        return s;
    }
    if (state_ == ZERO_SEEK) {
        int8_t s = zeroLeg(-1);
        if (s != 0 && zero_remaining_ == 0) {
            if (--approaches_left_ > 0) {
                // Back off and approach again. The phase is 0 here, so the
                // next approach also ends on phase 0.
                state_ = ZERO_BACKOFF;
                zero_remaining_ = (uint16_t)BACKOFF_CYCLES * cycle_;
                acc_ = 0;
            } else {
                state_ = ZERO_DWELL;
                zero_remaining_ = DWELL_TICKS;
            }
        }
        return s;
    }
    if (state_ == ZERO_DWELL) {
        if (--zero_remaining_ == 0) {
            position_ = 0;
            v_ = 0;
            acc_ = 0;
            state_ = IDLE;
        }
        return 0;
    }

    int32_t target = target_;

    if (state_ == IDLE) {
        if (target == position_) return 0;
        dir_ = target > position_ ? 1 : -1;
        v_ = v_min_;
        acc_ = 0;
        ramp_steps_ = 0;
        state_ = MOVING;
        return 0; // DIR settles for one tick
    }

    // MOVING: brake once the remaining distance is no longer than the
    // distance it took to reach this speed. A target behind the needle
    // (remaining <= 0) also brakes.
    int32_t remaining = dir_ > 0 ? target - position_ : position_ - target; // no multiply on AVR
    bool braking = remaining <= (int32_t)ramp_steps_;
    bool accelerating = false;
    if (braking) {
        v_ = (v_ - v_min_ > a_tick_) ? v_ - a_tick_ : v_min_;
    } else if (v_ < v_max_) {
        v_ = (v_max_ - v_ > a_tick_) ? v_ + a_tick_ : v_max_;
        accelerating = true;
    }

    uint32_t before = acc_;
    acc_ += v_;
    if (acc_ >= before) return 0; // no carry, no step

    step(dir_);
    if (braking) {
        if (ramp_steps_ > 0) ramp_steps_--;
    } else if (accelerating) {
        ramp_steps_++;
    }

    // Stop once the ramp is spent and the needle is at or past the target.
    // Past it (a closer target arrived too late to brake) the next ticks
    // start a move back.
    if (ramp_steps_ <= 1 && remaining - 1 <= 0) {
        ramp_steps_ = 0;
        v_ = 0;
        acc_ = 0;
        state_ = IDLE;
    }
    return dir_;
}

// One tick of a constant-speed zero leg toward dir, at v_. A turn spends one
// tick without a step so DIR settles. Counts zero_remaining_ down per step.
GAUGE_IRAM int8_t Motion::zeroLeg(int8_t dir)
{
    if (dir_ != dir) {
        dir_ = dir;
        acc_ = 0;
        return 0;
    }
    uint32_t before = acc_;
    acc_ += v_;
    if (acc_ >= before) return 0; // no carry, no step
    step(dir);
    zero_remaining_--;
    return dir;
}

GAUGE_IRAM void Motion::step(int8_t dir)
{
    position_ += dir;
    if (dir > 0) {
        phase_ = phase_ + 1 >= cycle_ ? 0 : phase_ + 1;
    } else {
        phase_ = phase_ == 0 ? cycle_ - 1 : phase_ - 1;
    }
}

} // namespace Gauge
