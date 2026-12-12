#include "../../src/analog_filter.h"
#include "filter_vectors.h"
#include <stdio.h>
#include <unity.h>

using namespace AnalogFilter;

void setUp() { }
void tearDown() { }

// FilterCore must reproduce reference_filter.py exactly: the app chooses the
// filter parameters by replaying captures through its copy of the reference.
void test_filter_core_matches_reference_vectors()
{
    char msg[96];
    for (uint16_t v = 0; v < FILTER_VECTOR_COUNT; v++) {
        const FilterVector& fv = FILTER_VECTORS[v];
        FilterCore core(fv.hysteresis, fv.smoothing, fv.modulus);
        uint16_t emitted = 0;
        for (uint16_t i = 0; i < fv.input_len; i++) {
            if (!core.update(fv.input[i])) continue;
            if (emitted >= fv.output_len) {
                snprintf(msg, sizeof(msg), "%s: extra emission at tick %u", fv.name, i);
                TEST_FAIL_MESSAGE(msg);
            }
            const FilterVectorOut& want = fv.output[emitted++];
            if (want.tick != i || want.value != core.lastSent()) {
                snprintf(msg, sizeof(msg), "%s: tick %u value %u, expected tick %u value %u",
                    fv.name, i, core.lastSent(), want.tick, want.value);
                TEST_FAIL_MESSAGE(msg);
            }
        }
        if (emitted != fv.output_len) {
            snprintf(msg, sizeof(msg), "%s: %u emissions, expected %u", fv.name, emitted, fv.output_len);
            TEST_FAIL_MESSAGE(msg);
        }
    }
}

void test_filter_core_reset_reprimes()
{
    FilterCore core(3, 5, 0);
    TEST_ASSERT_TRUE(core.update(100));
    TEST_ASSERT_FALSE(core.update(101));
    core.reset();
    TEST_ASSERT_TRUE(core.update(900));
    TEST_ASSERT_EQUAL_UINT16(900, core.lastSent());
}

// Values above 1023 (12-bit and 16-bit ADCs) must not overflow.
void test_filter_core_full_uint16_range()
{
    FilterCore core(1, 0, 0);
    TEST_ASSERT_TRUE(core.update(65535));
    TEST_ASSERT_EQUAL_UINT16(65535, core.lastSent());
    TEST_ASSERT_TRUE(core.update(0));
    TEST_ASSERT_EQUAL_UINT16(0, core.lastSent());
    TEST_ASSERT_TRUE(core.update(4095));
    TEST_ASSERT_EQUAL_UINT16(4095, core.lastSent());
}

void test_sampler_first_sample_is_a_tick()
{
    Sampler s(true, false);
    uint16_t tick = 0;
    TEST_ASSERT_TRUE(s.add(700, 1000, tick));
    TEST_ASSERT_EQUAL_UINT16(700, tick);
}

void test_sampler_closes_blocks_after_tick_ms()
{
    Sampler s(false, false);
    uint16_t tick = 0;
    TEST_ASSERT_TRUE(s.add(100, 1000, tick));

    // 1001..1003 fill the block that started at 1000.
    TEST_ASSERT_FALSE(s.add(10, 1001, tick));
    TEST_ASSERT_FALSE(s.add(20, 1002, tick));
    TEST_ASSERT_FALSE(s.add(30, 1003, tick));
    TEST_ASSERT_FALSE(s.add(40, 1003, tick));
    // 4 ms after the start: the block closes; this sample starts the next one.
    TEST_ASSERT_TRUE(s.add(500, 1004, tick));
    TEST_ASSERT_EQUAL_UINT16(25, tick);

    TEST_ASSERT_FALSE(s.add(500, 1007, tick));
    TEST_ASSERT_TRUE(s.add(0, 1008, tick));
    TEST_ASSERT_EQUAL_UINT16(500, tick);
}

void test_sampler_long_gap_closes_one_block()
{
    Sampler s(false, false);
    uint16_t tick = 0;
    s.add(1, 0, tick);
    TEST_ASSERT_FALSE(s.add(7, 1, tick));
    // A stalled loop: one tick from the samples there are, no catching up.
    TEST_ASSERT_TRUE(s.add(9, 50, tick));
    TEST_ASSERT_EQUAL_UINT16(7, tick);
    TEST_ASSERT_FALSE(s.add(9, 51, tick));
}

void test_sampler_rounds_half_up()
{
    Sampler s(false, false);
    uint16_t tick = 0;
    s.add(0, 0, tick);
    s.add(10, 1, tick);
    s.add(11, 2, tick);
    TEST_ASSERT_TRUE(s.add(0, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(11, tick); // 10.5

    Sampler d(false, false);
    d.add(0, 0, tick);
    d.add(11, 1, tick);
    d.add(10, 2, tick);
    TEST_ASSERT_TRUE(d.add(0, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(11, tick); // order does not matter

    Sampler t(false, false);
    t.add(0, 0, tick);
    t.add(12, 1, tick);
    t.add(10, 2, tick);
    t.add(10, 3, tick);
    TEST_ASSERT_TRUE(t.add(0, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(11, tick); // 10.67
}

void test_sampler_median_removes_single_spikes()
{
    Sampler s(true, false);
    uint16_t tick = 0;
    s.add(500, 0, tick);
    s.add(500, 1, tick);
    s.add(1023, 2, tick); // wiper spike
    s.add(500, 2, tick);
    s.add(0, 3, tick); // and the other way
    s.add(500, 3, tick);
    TEST_ASSERT_TRUE(s.add(500, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(500, tick);

    // Without the median the spikes would move the average.
    Sampler n(false, false);
    n.add(500, 0, tick);
    n.add(500, 1, tick);
    n.add(1023, 2, tick);
    n.add(500, 3, tick);
    TEST_ASSERT_TRUE(n.add(500, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(674, tick);
}

void test_sampler_median_follows_a_real_step()
{
    Sampler s(true, false);
    uint16_t tick = 0;
    s.add(100, 0, tick);
    s.add(800, 1, tick); // median(100, 100, 800) = 100
    s.add(800, 2, tick); // median(100, 800, 800) = 800
    s.add(800, 3, tick);
    TEST_ASSERT_TRUE(s.add(800, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(567, tick); // (100 + 800 + 800) / 3
    s.add(800, 5, tick);
    TEST_ASSERT_TRUE(s.add(800, 8, tick));
    TEST_ASSERT_EQUAL_UINT16(800, tick);
}

void test_sampler_circular_average_across_wrap()
{
    Sampler s(false, true);
    uint16_t tick = 0;
    s.add(16383, 0, tick);
    s.add(16383, 1, tick);
    s.add(16383, 1, tick);
    s.add(1, 2, tick);
    s.add(1, 3, tick);
    TEST_ASSERT_TRUE(s.add(0, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(0, tick); // a linear average would give 8192

    // Block 0, 16380, 2: offsets 0, -4, +2 from the first sample, mean -0.67.
    s.add(16380, 5, tick);
    s.add(2, 6, tick);
    TEST_ASSERT_TRUE(s.add(5, 8, tick));
    TEST_ASSERT_EQUAL_UINT16(16383, tick);

    // Mean that rounds onto the wrap point.
    Sampler r(false, true);
    r.add(0, 0, tick);
    r.add(16382, 1, tick);
    r.add(16383, 2, tick);
    TEST_ASSERT_TRUE(r.add(0, 4, tick));
    TEST_ASSERT_EQUAL_UINT16(16383, tick); // 16382.5 rounds up
}

void test_sampler_survives_millis_wrap()
{
    Sampler s(false, false);
    uint16_t tick = 0;
    s.add(1, 65533, tick);
    s.add(10, 65534, tick);
    TEST_ASSERT_FALSE(s.add(20, 0, tick));
    TEST_ASSERT_TRUE(s.add(30, 1, tick));
    TEST_ASSERT_EQUAL_UINT16(15, tick);
}

void test_sampler_many_samples_per_block()
{
    // Fast boards read thousands of samples per block; the count is capped
    // and the sum must not overflow.
    Sampler s(false, false);
    uint16_t tick = 0;
    s.add(0, 0, tick);
    for (uint16_t i = 0; i < 2000; i++) {
        TEST_ASSERT_FALSE(s.add(65535, 1, tick));
    }
    TEST_ASSERT_TRUE(s.add(0, 5, tick));
    TEST_ASSERT_EQUAL_UINT16(65535, tick);
}

void test_sampler_reset_makes_next_sample_a_tick()
{
    Sampler s(true, false);
    uint16_t tick = 0;
    s.add(100, 0, tick);
    s.add(100, 1, tick);
    s.reset();
    TEST_ASSERT_TRUE(s.add(300, 2, tick));
    // The median history starts over too: no stale samples.
    TEST_ASSERT_EQUAL_UINT16(300, tick);
}

// Feeds `value` once per ms for `ms` milliseconds; counts filtered and raw outputs.
struct Feed {
    uint16_t values;
    uint16_t raws;
    uint16_t last_value;
    uint16_t last_raw;
};

static Feed feed(AnalogChannel& ch, unsigned long& now, uint16_t value, unsigned long ms)
{
    Feed f = { 0, 0, 0, 0 };
    for (unsigned long i = 0; i < ms; i++) {
        ch.addSample(value, now++);
        uint16_t v;
        if (ch.takeValue(v)) {
            f.values++;
            f.last_value = v;
        }
        if (ch.takeRawSample(v)) {
            f.raws++;
            f.last_raw = v;
        }
    }
    return f;
}

void test_channel_reports_at_once_then_keepalive_by_ticks()
{
    AnalogChannel ch(3, 5, true, false);
    unsigned long now = 1000;
    Feed f = feed(ch, now, 512, 1);
    TEST_ASSERT_EQUAL_UINT16(1, f.values);
    TEST_ASSERT_EQUAL_UINT16(512, f.last_value);

    // At rest: nothing until KEEPALIVE_TICKS ticks of 4 ms (2 s) passed.
    f = feed(ch, now, 512, 1990);
    TEST_ASSERT_EQUAL_UINT16(0, f.values);
    f = feed(ch, now, 512, 20);
    TEST_ASSERT_EQUAL_UINT16(1, f.values);
    TEST_ASSERT_EQUAL_UINT16(512, f.last_value);
}

// A slow main loop stretches ticks: the keep-alive must still come in time.
void test_channel_keepalive_is_bounded_in_time_on_a_slow_loop()
{
    AnalogChannel ch(3, 5, true, false);
    unsigned long now = 5000;
    ch.addSample(512, now);
    uint16_t v;
    TEST_ASSERT_TRUE(ch.takeValue(v));

    // One sample every 20 ms: 500 ticks would take 10 s.
    uint16_t values = 0;
    unsigned long first_at = 0;
    for (int i = 0; i < 200; i++) {
        now += 20;
        ch.addSample(512, now);
        if (ch.takeValue(v)) {
            TEST_ASSERT_EQUAL_UINT16(512, v);
            if (values++ == 0) first_at = now;
        }
    }
    TEST_ASSERT_EQUAL_UINT32(5000 + KEEPALIVE_MAX_MS, first_at);
    TEST_ASSERT_EQUAL_UINT16(1, values); // 4 s: one keep-alive, the next is due at 5 s
}

void test_channel_raw_stream_off_by_default()
{
    AnalogChannel ch(3, 5, true, false);
    unsigned long now = 0;
    Feed f = feed(ch, now, 300, 100);
    TEST_ASSERT_EQUAL_UINT16(0, f.raws);
    TEST_ASSERT_FALSE(ch.rawStreamOn());
}

void test_channel_raw_stream_sends_every_tick_and_times_out()
{
    AnalogChannel ch(3, 5, true, false);
    unsigned long now = 10000;
    feed(ch, now, 300, 10);
    ch.setRawStream(true, now);

    Feed f = feed(ch, now, 300, 400);
    TEST_ASSERT_EQUAL_UINT16(100, f.raws); // one per 4 ms tick
    TEST_ASSERT_EQUAL_UINT16(300, f.last_raw);

    // Renewed at 400 ms: still on 5 s after the first enable.
    ch.setRawStream(true, now);
    f = feed(ch, now, 300, 4900);
    TEST_ASSERT_TRUE(ch.rawStreamOn());
    TEST_ASSERT_EQUAL_UINT16(1225, f.raws);

    // 5 s after the last enable it turns itself off.
    f = feed(ch, now, 300, 200);
    TEST_ASSERT_FALSE(ch.rawStreamOn());
    TEST_ASSERT_EQUAL_UINT16(25, f.raws);
    f = feed(ch, now, 300, 1000);
    TEST_ASSERT_EQUAL_UINT16(0, f.raws);
}

void test_channel_raw_stream_disable()
{
    AnalogChannel ch(3, 5, false, true);
    unsigned long now = 0;
    ch.setRawStream(true, now);
    feed(ch, now, 5, 20);
    ch.addSample(5, now++);
    ch.addSample(5, now++);
    ch.addSample(5, now++);
    ch.addSample(5, now++); // a tick is pending
    ch.setRawStream(false, now);
    uint16_t v;
    TEST_ASSERT_FALSE(ch.takeRawSample(v));
    Feed f = feed(ch, now, 5, 100);
    TEST_ASSERT_EQUAL_UINT16(0, f.raws);
}

void test_channel_raw_stream_does_not_change_values()
{
    AnalogChannel plain(2, 4, true, false);
    AnalogChannel streamed(2, 4, true, false);
    unsigned long now_a = 0;
    unsigned long now_b = 0;
    streamed.setRawStream(true, 0);

    uint32_t seed = 12345;
    for (uint16_t i = 0; i < 4000; i++) {
        seed = seed * 1103515245u + 12345u;
        uint16_t value = (uint16_t)(400 + (i / 8) + ((seed >> 16) % 5));
        plain.addSample(value, now_a++);
        streamed.addSample(value, now_b++);
        uint16_t a = 0;
        uint16_t b = 0;
        bool has_a = plain.takeValue(a);
        bool has_b = streamed.takeValue(b);
        TEST_ASSERT_EQUAL(has_a, has_b);
        TEST_ASSERT_EQUAL_UINT16(a, b);
        streamed.takeRawSample(b);
    }
}

void test_channel_reset_sends_next_sample_at_once()
{
    AnalogChannel ch(3, 5, false, true);
    unsigned long now = 0;
    feed(ch, now, 1000, 100);
    ch.reset();
    Feed f = feed(ch, now, 1001, 1);
    TEST_ASSERT_EQUAL_UINT16(1, f.values);
    TEST_ASSERT_EQUAL_UINT16(1001, f.last_value);
}

// resend repeats the last value once, and does nothing before the first value
void test_channel_resend_repeats_last_value()
{
    AnalogChannel ch(3, 5, true, false);
    uint16_t v;
    ch.resend();
    TEST_ASSERT_FALSE(ch.takeValue(v));

    unsigned long now = 1000;
    Feed f = feed(ch, now, 700, 10);
    TEST_ASSERT_EQUAL_UINT16(1, f.values);

    ch.resend();
    TEST_ASSERT_TRUE(ch.takeValue(v));
    TEST_ASSERT_EQUAL_UINT16(700, v);
    TEST_ASSERT_FALSE(ch.takeValue(v));
}

int main(int argc, char** argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_filter_core_matches_reference_vectors);
    RUN_TEST(test_filter_core_reset_reprimes);
    RUN_TEST(test_filter_core_full_uint16_range);
    RUN_TEST(test_sampler_first_sample_is_a_tick);
    RUN_TEST(test_sampler_closes_blocks_after_tick_ms);
    RUN_TEST(test_sampler_long_gap_closes_one_block);
    RUN_TEST(test_sampler_rounds_half_up);
    RUN_TEST(test_sampler_median_removes_single_spikes);
    RUN_TEST(test_sampler_median_follows_a_real_step);
    RUN_TEST(test_sampler_circular_average_across_wrap);
    RUN_TEST(test_sampler_survives_millis_wrap);
    RUN_TEST(test_sampler_many_samples_per_block);
    RUN_TEST(test_sampler_reset_makes_next_sample_a_tick);
    RUN_TEST(test_channel_reports_at_once_then_keepalive_by_ticks);
    RUN_TEST(test_channel_keepalive_is_bounded_in_time_on_a_slow_loop);
    RUN_TEST(test_channel_raw_stream_off_by_default);
    RUN_TEST(test_channel_raw_stream_sends_every_tick_and_times_out);
    RUN_TEST(test_channel_raw_stream_disable);
    RUN_TEST(test_channel_raw_stream_does_not_change_values);
    RUN_TEST(test_channel_reset_sends_next_sample_at_once);
    RUN_TEST(test_channel_resend_repeats_last_value);
    return UNITY_END();
}
