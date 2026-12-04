#define UNIT_TEST // analog_sensor.cpp: the probe below replaces the hardware one
// Mock Arduino environment for native testing
#include <stdint.h>

// Arduino pin definitions
#define INPUT 0
#define OUTPUT 1
#define A0 14

// Mock Arduino functions
static uint16_t g_mock_analog_value = 512;
static unsigned long g_now = 0;

void pinMode(uint8_t pin, uint8_t mode)
{
    (void)pin;
    (void)mode;
}
int analogRead(uint8_t pin)
{
    (void)pin;
    return g_mock_analog_value;
}
unsigned long millis() { return g_now; }

// Open-wire probe: what the pin reads after the sample-and-hold is emptied,
// and with the pull-up on. Defaults are a wired pot at 512.
static bool g_probe_supported = true;
static uint16_t g_probe_discharged = 512;
static uint16_t g_probe_pulled = 560;
static uint16_t g_probe_calls = 0;

#include "../../src/module.h"
#include "../../src/analog_sensor.h"

namespace Modules {
bool analogOpenProbe(uint8_t pin, uint16_t& discharged, uint16_t& pulled)
{
    (void)pin;
    g_probe_calls++;
    if (!g_probe_supported) return false;
    discharged = g_probe_discharged;
    pulled = g_probe_pulled;
    return true;
}
} // namespace Modules

// Now include the sensor code (include .cpp directly since we provide mocks above)
#include "../../src/module.h"
#include "../../src/analog_sensor.cpp"
#include <unity.h>

using namespace Modules;

static void wired()
{
    g_probe_discharged = 512;
    g_probe_pulled = 560;
}

static void floating()
{
    g_probe_discharged = 300;
    g_probe_pulled = 1023;
}

void setUp(void)
{
    g_now = 1000;
    g_mock_analog_value = 512;
    g_probe_supported = true;
    wired();
    g_probe_calls = 0;
}
void tearDown(void) { }

// Scans once per ms for `ms` ms at `value`. Returns the number of readings,
// and the last one in `last`.
static uint16_t run(AnalogSensor& sensor, uint16_t value, uint16_t ms, Reading* last = nullptr)
{
    uint16_t count = 0;
    g_mock_analog_value = value;
    for (uint16_t i = 0; i < ms; i++) {
        sensor.scan();
        g_now++;
        Reading r = sensor.getReading();
        if (r.has_value) {
            count++;
            if (last) *last = r;
        }
    }
    return count;
}

void test_analog_sensor_init()
{
    AnalogSensor sensor(A0, 3, 5);

    TEST_ASSERT_EQUAL(ModuleType::Analog, sensor.getType());
    TEST_ASSERT_EQUAL(A0, sensor.getPin());
    TEST_ASSERT_TRUE(sensor.begin());
}

void test_analog_sensor_first_scan_reports_at_once()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();

    Reading r;
    TEST_ASSERT_EQUAL_UINT16(1, run(sensor, 512, 1, &r));
    TEST_ASSERT_EQUAL(ModuleType::Analog, r.type);
    TEST_ASSERT_EQUAL(A0, r.pin);
    TEST_ASSERT_EQUAL_INT16(512, r.value);

    // Taken once
    TEST_ASSERT_FALSE(sensor.getReading().has_value);
}

void test_analog_sensor_at_rest_sends_only_keepalive()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 500, 1);

    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 500, 1900));
    Reading r;
    TEST_ASSERT_EQUAL_UINT16(1, run(sensor, 500, 200, &r));
    TEST_ASSERT_EQUAL_INT16(500, r.value);
}

void test_analog_sensor_jitter_inside_hysteresis_is_silent()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 500, 1);

    // Flicker between two codes, every ms, for a second.
    uint16_t count = 0;
    for (uint16_t i = 0; i < 1000; i++) {
        count += run(sensor, (i & 1) ? 501 : 500, 1);
    }
    TEST_ASSERT_EQUAL_UINT16(0, count);
}

void test_analog_sensor_follows_movement()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 100, 1);

    // A step is reported within a few ticks, and settles on the new value.
    Reading r;
    TEST_ASSERT_TRUE(run(sensor, 800, 20, &r) > 0);
    TEST_ASSERT_TRUE(r.value > 100);
    // At rest the resolution is fine = max(1, hysteresis / 2) counts.
    run(sensor, 800, 300, &r);
    TEST_ASSERT_TRUE(r.value >= 799 && r.value <= 800);
}

void test_analog_sensor_small_change_lands_after_settling()
{
    AnalogSensor sensor(A0, 4, 3); // fine = 2 counts
    sensor.begin();
    run(sensor, 300, 1);

    // 3 counts: below the hysteresis, so it waits until nothing was sent for
    // SETTLE_TICKS (~150 ms).
    Reading r;
    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 303, 100));
    TEST_ASSERT_EQUAL_UINT16(1, run(sensor, 303, 400, &r));
    TEST_ASSERT_TRUE(r.value >= 302 && r.value <= 303);
}

void test_analog_sensor_ignores_single_spikes()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 500, 1);
    run(sensor, 500, 100);

    uint16_t count = 0;
    for (uint16_t i = 0; i < 50; i++) {
        count += run(sensor, 1023, 1);
        count += run(sensor, 500, 9);
    }
    TEST_ASSERT_EQUAL_UINT16(0, count);
}

void test_analog_sensor_reports_above_10_bit()
{
    // 12-bit ADCs (Due, ESP32) go to 4095.
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    Reading r;
    run(sensor, 4095, 1, &r);
    TEST_ASSERT_EQUAL_INT16(4095, r.value);
}

void test_analog_sensor_raw_stream()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 400, 10);

    Reading raw;
    TEST_ASSERT_FALSE(sensor.getRawSample(raw));

    TEST_ASSERT_TRUE(sensor.setRawStream(true));
    uint16_t raws = 0;
    uint16_t values = 0;
    g_mock_analog_value = 401;
    for (uint16_t i = 0; i < 400; i++) {
        sensor.scan();
        g_now++;
        if (sensor.getReading().has_value) values++;
        if (sensor.getRawSample(raw)) {
            raws++;
            TEST_ASSERT_EQUAL(ModuleType::Analog, raw.type);
            TEST_ASSERT_EQUAL(A0, raw.pin);
        }
    }
    TEST_ASSERT_EQUAL_UINT16(100, raws);
    TEST_ASSERT_EQUAL_INT16(401, raw.value);
    TEST_ASSERT_EQUAL_UINT16(0, values); // the filtered output stays quiet

    // Times out 5 s after the enable.
    g_now += 5000;
    sensor.scan();
    TEST_ASSERT_FALSE(sensor.getRawSample(raw));

    sensor.setRawStream(true);
    run(sensor, 401, 8);
    TEST_ASSERT_TRUE(sensor.getRawSample(raw));
    sensor.setRawStream(false);
    run(sensor, 401, 8);
    TEST_ASSERT_FALSE(sensor.getRawSample(raw));
}

// --- Open-wire detection ---

void test_open_wire_detector_needs_three_open_probes()
{
    OpenWireDetector d;
    d.probe(1000, 300, 1023);
    TEST_ASSERT_TRUE(d.suspect());
    TEST_ASSERT_FALSE(d.faulty());
    d.probe(1000, 400, 1020);
    TEST_ASSERT_FALSE(d.faulty());
    d.probe(1000, 700, 1000);
    TEST_ASSERT_TRUE(d.faulty());
}

void test_open_wire_detector_connected_probe_clears_suspicion()
{
    OpenWireDetector d;
    d.probe(1000, 300, 1023);
    d.probe(1000, 300, 1023);
    d.probe(512, 512, 600); // wired: the pull-up moved it 88 counts
    TEST_ASSERT_FALSE(d.suspect());
    d.probe(1000, 300, 1023);
    d.probe(1000, 300, 1023);
    TEST_ASSERT_FALSE(d.faulty()); // the count started over
}

void test_open_wire_detector_wired_pot_extremes_are_not_open()
{
    OpenWireDetector d;
    for (uint8_t i = 0; i < 10; i++) {
        d.probe(0, 0, 0); // at the bottom end
        d.probe(1023, 1023, 1023); // at the top end
        d.probe(512, 512, 627); // mid travel, 10k pot, worst case pull-up (20k vs 2.5k)
        d.probe(512, 512, 794); // mid travel, 100k pot (25k vs 20k)
        d.probe(870, 870, 955); // 100k pot at LOW_BEFORE: does not reach the rail
        d.probe(900, 900, 990); // near the top: rise too small to be open
    }
    TEST_ASSERT_FALSE(d.suspect());
}

void test_open_wire_detector_cable_left_on_the_pin_is_open()
{
    // The cable's capacitance keeps the pin near where it was, so the
    // discharge barely shows; it last read low and the pull-up took it to
    // the rail. From then on the cable stays charged near the rail.
    OpenWireDetector d;
    d.probe(600, 900, 1023);
    TEST_ASSERT_TRUE(d.suspect());
    d.probe(1000, 950, 1023); // rise 73: would look wired without the open probe
    d.probe(1010, 850, 1023); // rise 173: undecided
    TEST_ASSERT_TRUE(d.faulty());
}

void test_open_wire_detector_rail_after_open_probe_stays_suspect()
{
    OpenWireDetector d;
    d.probe(1000, 300, 1023);
    d.probe(1000, 900, 1023);
    TEST_ASSERT_TRUE(d.suspect());
    d.probe(512, 512, 560); // left the rail: wired
    TEST_ASSERT_FALSE(d.suspect());

    // With no open probe pending, near the top is wired or undecided.
    d.probe(1000, 900, 1023);
    d.probe(950, 800, 1000);
    TEST_ASSERT_FALSE(d.suspect());

    // A confirmed fault only clears once the pin leaves the rail.
    for (uint8_t i = 0; i < 3; i++) d.probe(1000, 300, 1023);
    for (uint8_t i = 0; i < 4; i++) d.probe(512, 512, 560);
    d.probe(1023, 1023, 1023); // back at the top: no proof, the wired count starts over
    TEST_ASSERT_TRUE(d.faulty());
    for (uint8_t i = 0; i < 4; i++) d.probe(512, 512, 560);
    TEST_ASSERT_TRUE(d.faulty());
    d.probe(512, 512, 560);
    TEST_ASSERT_FALSE(d.faulty());
}

void test_open_wire_detector_high_impedance_source_is_wired()
{
    OpenWireDetector d;
    d.probe(1000, 300, 1023);
    d.probe(500, 500, 800); // a 300-count rise that does not reach the rail
    TEST_ASSERT_FALSE(d.suspect());
}

void test_open_wire_detector_clears_after_five_connected_probes()
{
    OpenWireDetector d;
    for (uint8_t i = 0; i < 3; i++) d.probe(1000, 300, 1023);
    for (uint8_t i = 0; i < 4; i++) {
        d.probe(512, 512, 560);
        TEST_ASSERT_TRUE(d.faulty());
        TEST_ASSERT_TRUE(d.suspect());
    }
    d.probe(512, 512, 560);
    TEST_ASSERT_FALSE(d.faulty());
    TEST_ASSERT_FALSE(d.suspect());
}

void test_fault_state_reports_changes_once()
{
    FaultState f;
    uint8_t code = 99;
    TEST_ASSERT_FALSE(f.take(code, false));
    TEST_ASSERT_FALSE(f.take(code, true)); // nothing faulty to repeat

    f.set(1);
    f.set(1);
    TEST_ASSERT_TRUE(f.take(code, false));
    TEST_ASSERT_EQUAL_UINT8(1, code);
    TEST_ASSERT_FALSE(f.take(code, false));

    code = 0;
    TEST_ASSERT_TRUE(f.take(code, true)); // repeated while faulty
    TEST_ASSERT_EQUAL_UINT8(1, code);

    f.set(0);
    TEST_ASSERT_TRUE(f.take(code, false));
    TEST_ASSERT_EQUAL_UINT8(0, code);
    TEST_ASSERT_FALSE(f.take(code, true));
}

void test_fault_state_repeat_consumes_pending_change()
{
    FaultState f;
    uint8_t code;
    f.set(2);
    TEST_ASSERT_TRUE(f.take(code, true));
    TEST_ASSERT_FALSE(f.take(code, false)); // already sent by the repeat
}

void test_fault_state_repeat_still_delivers_a_recovery()
{
    FaultState f;
    uint8_t code = 99;
    f.set(1);
    f.take(code, false);
    f.set(0);
    TEST_ASSERT_TRUE(f.take(code, true));
    TEST_ASSERT_EQUAL_UINT8(0, code);
    TEST_ASSERT_FALSE(f.take(code, true));
}

void test_analog_sensor_probes_every_100_ms()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 512, 1); // the first scan probes
    TEST_ASSERT_EQUAL_UINT16(1, g_probe_calls);
    run(sensor, 512, 99); // scans at 1-99 ms after begin()
    TEST_ASSERT_EQUAL_UINT16(1, g_probe_calls);
    run(sensor, 512, 1); // at 100 ms
    TEST_ASSERT_EQUAL_UINT16(2, g_probe_calls);
    run(sensor, 512, 1000);
    TEST_ASSERT_EQUAL_UINT16(12, g_probe_calls);
}

void test_analog_sensor_open_at_power_up_sends_nothing()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    floating();
    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 700, 250)); // open probes at 0, 100 and 200 ms
    uint8_t code;
    TEST_ASSERT_TRUE(sensor.takeFault(code, false));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_OPEN, code);
}

void test_analog_sensor_wired_pot_has_no_fault()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    Reading r;
    run(sensor, 512, 1000);
    TEST_ASSERT_TRUE(run(sensor, 700, 1000, &r) > 0);
    TEST_ASSERT_INT16_WITHIN(4, 700, r.value);
    uint8_t code;
    TEST_ASSERT_FALSE(sensor.takeFault(code, false));
    TEST_ASSERT_FALSE(sensor.takeFault(code, true));
}

void test_analog_sensor_open_wire_is_silenced_then_reported()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 512, 150); // probe at 100 ms: wired
    uint8_t code;

    floating();
    run(sensor, 512, 51); // probe at 200 ms: open, nothing sent from here
    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 900, 100)); // big jumps, silenced; probe at 300 ms
    TEST_ASSERT_FALSE(sensor.takeFault(code, false)); // two open probes so far

    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 100, 100)); // third open probe, at 400 ms
    TEST_ASSERT_TRUE(sensor.takeFault(code, false));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_OPEN, code);
    TEST_ASSERT_FALSE(sensor.takeFault(code, false)); // once

    // Stays silent, keep-alive included, and repeats the fault on request.
    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 100, 5000));
    TEST_ASSERT_TRUE(sensor.takeFault(code, true));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_OPEN, code);
}

void test_analog_sensor_raw_stream_is_silenced_while_suspect()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    floating();
    run(sensor, 512, 100);
    sensor.setRawStream(true);
    Reading raw;
    run(sensor, 600, 20);
    TEST_ASSERT_FALSE(sensor.getRawSample(raw));
}

void test_analog_sensor_recovers_and_sends_at_once()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    floating();
    run(sensor, 512, 301); // open probes at 0, 100, 200 and 300 ms
    uint8_t code;
    TEST_ASSERT_TRUE(sensor.takeFault(code, false));

    wired();
    TEST_ASSERT_EQUAL_UINT16(0, run(sensor, 640, 400)); // wired probes at 400-700 ms: still faulty, silent
    Reading r;
    TEST_ASSERT_EQUAL_UINT16(1, run(sensor, 640, 102, &r)); // the fifth, at 800 ms: cleared; the scan after a probe is dropped, value on the one after
    TEST_ASSERT_EQUAL_INT16(640, r.value);
    TEST_ASSERT_TRUE(sensor.takeFault(code, false));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_NONE, code);
    TEST_ASSERT_FALSE(sensor.takeFault(code, true));
}

void test_analog_sensor_single_open_probe_resumes_without_fault()
{
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 512, 150);
    floating();
    run(sensor, 512, 100); // one open probe, at 200 ms
    wired();
    Reading r;
    TEST_ASSERT_EQUAL_UINT16(1, run(sensor, 512, 100, &r)); // wired at 300 ms: re-primed, sent at once
    TEST_ASSERT_EQUAL_INT16(512, r.value);
    uint8_t code;
    TEST_ASSERT_FALSE(sensor.takeFault(code, false));
}

void test_analog_sensor_without_probe_stops_trying()
{
    g_probe_supported = false;
    AnalogSensor sensor(A0, 3, 5);
    sensor.begin();
    run(sensor, 512, 1000);
    TEST_ASSERT_EQUAL_UINT16(1, g_probe_calls);
    uint8_t code;
    TEST_ASSERT_FALSE(sensor.takeFault(code, false));
}

int main(int argc, char** argv)
{
    UNITY_BEGIN();

    RUN_TEST(test_analog_sensor_init);
    RUN_TEST(test_analog_sensor_first_scan_reports_at_once);
    RUN_TEST(test_analog_sensor_at_rest_sends_only_keepalive);
    RUN_TEST(test_analog_sensor_jitter_inside_hysteresis_is_silent);
    RUN_TEST(test_analog_sensor_follows_movement);
    RUN_TEST(test_analog_sensor_small_change_lands_after_settling);
    RUN_TEST(test_analog_sensor_ignores_single_spikes);
    RUN_TEST(test_analog_sensor_reports_above_10_bit);
    RUN_TEST(test_analog_sensor_raw_stream);
    RUN_TEST(test_open_wire_detector_needs_three_open_probes);
    RUN_TEST(test_open_wire_detector_connected_probe_clears_suspicion);
    RUN_TEST(test_open_wire_detector_wired_pot_extremes_are_not_open);
    RUN_TEST(test_open_wire_detector_rail_after_open_probe_stays_suspect);
    RUN_TEST(test_open_wire_detector_cable_left_on_the_pin_is_open);
    RUN_TEST(test_open_wire_detector_high_impedance_source_is_wired);
    RUN_TEST(test_open_wire_detector_clears_after_five_connected_probes);
    RUN_TEST(test_fault_state_reports_changes_once);
    RUN_TEST(test_fault_state_repeat_consumes_pending_change);
    RUN_TEST(test_fault_state_repeat_still_delivers_a_recovery);
    RUN_TEST(test_analog_sensor_probes_every_100_ms);
    RUN_TEST(test_analog_sensor_open_at_power_up_sends_nothing);
    RUN_TEST(test_analog_sensor_wired_pot_has_no_fault);
    RUN_TEST(test_analog_sensor_open_wire_is_silenced_then_reported);
    RUN_TEST(test_analog_sensor_raw_stream_is_silenced_while_suspect);
    RUN_TEST(test_analog_sensor_recovers_and_sends_at_once);
    RUN_TEST(test_analog_sensor_single_open_probe_resumes_without_fault);
    RUN_TEST(test_analog_sensor_without_probe_stops_trying);

    return UNITY_END();
}
