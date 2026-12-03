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

// Now include the sensor code (include .cpp directly since we provide mocks above)
#include "../../src/module.h"
#include "../../src/analog_sensor.cpp"
#include <unity.h>

using namespace Modules;

void setUp(void)
{
    g_now = 1000;
    g_mock_analog_value = 512;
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

    return UNITY_END();
}
