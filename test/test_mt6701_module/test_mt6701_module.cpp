#define ARDUINO_ARCH_AVR
#define UNIT_TEST
#include "../Wire.h"
#include "../../src/mt6701_module.cpp"
#include <unity.h>

using namespace Modules;

static unsigned long g_now = 0;
unsigned long millis() { return g_now; }

void setUp()
{
    g_now = 1000;
    MockWire::reset();
    mt6701_reset_wire_state();
}

void tearDown() {}

// Queue one angle read: the two register bytes for a 14-bit angle.
static void queueAngle(uint16_t angle)
{
    MockWire::queueRead((uint8_t)(angle >> 6));
    MockWire::queueRead((uint8_t)((angle & 0x3F) << 2));
}

// One scan per ms at `angle`. Returns the number of readings, the last in `last`.
static uint16_t run(MT6701Module& mod, uint16_t angle, uint16_t ms, Reading* last = nullptr)
{
    uint16_t count = 0;
    for (uint16_t i = 0; i < ms; i++) {
        queueAngle(angle);
        mod.scan();
        g_now++;
        Reading r = mod.getReading();
        if (r.has_value) {
            count++;
            if (last) *last = r;
        }
    }
    return count;
}

void test_decode_angle()
{
    TEST_ASSERT_EQUAL_UINT16(0, MT6701Module::decodeAngle(0x00, 0x00));
    TEST_ASSERT_EQUAL_UINT16(16383, MT6701Module::decodeAngle(0xFF, 0xFC));
    // Low two bits of register 0x04 are not angle bits.
    TEST_ASSERT_EQUAL_UINT16(16383, MT6701Module::decodeAngle(0xFF, 0xFF));
    TEST_ASSERT_EQUAL_UINT16(8192, MT6701Module::decodeAngle(0x80, 0x00));
    TEST_ASSERT_EQUAL_UINT16(0x40 | 0x15, MT6701Module::decodeAngle(0x01, 0x15 << 2));
}

void test_begin_reads_angle_register_at_address()
{
    MT6701Module mod(0x46, 240, 3, 5);
    queueAngle(1234);

    TEST_ASSERT_TRUE(mod.begin());
    TEST_ASSERT_TRUE(MockWire::wireBeginCalled());
    TEST_ASSERT_EQUAL_UINT8(1, MockWire::transaction_count);
    TEST_ASSERT_EQUAL_UINT8(0x46, MockWire::transactions[0].address);
    TEST_ASSERT_EQUAL_UINT8(1, MockWire::transactions[0].length);
    TEST_ASSERT_EQUAL_UINT8(0x03, MockWire::transactions[0].data[0]);
    TEST_ASSERT_EQUAL(ModuleType::MT6701, mod.getType());
    TEST_ASSERT_EQUAL_UINT8(240, mod.getPin());
    TEST_ASSERT_EQUAL_UINT8(0x46, mod.getI2CAddress());

    // The first read is sent at once.
    Reading r = mod.getReading();
    TEST_ASSERT_TRUE(r.has_value);
    TEST_ASSERT_EQUAL_INT16(1234, r.value);
}

void test_begin_fails_when_sensor_nacks()
{
    MT6701Module mod(0x06, 240, 3, 5);
    MockWire::scheduleNacks(0x06, 1);

    TEST_ASSERT_FALSE(mod.begin());
    TEST_ASSERT_TRUE(mod.isLost());
    TEST_ASSERT_FALSE(mod.getReading().has_value);
}

void test_begin_fails_on_short_read()
{
    MT6701Module mod(0x06, 240, 3, 5);
    MockWire::queueRead(0x12); // only one byte

    TEST_ASSERT_FALSE(mod.begin());
}

void test_reports_value_under_report_pin()
{
    MT6701Module mod(0x06, 241, 3, 5);
    queueAngle(5000);
    mod.begin();

    Reading r = mod.getReading();
    TEST_ASSERT_TRUE(r.has_value);
    TEST_ASSERT_EQUAL_INT16(5000, r.value);
    TEST_ASSERT_EQUAL_UINT8(241, r.pin);
    TEST_ASSERT_EQUAL(ModuleType::MT6701, r.type);
}

void test_filter_follows_movement_and_keeps_still()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(100);
    mod.begin();
    mod.getReading();

    // +2 counts is inside the hysteresis: the value only lands after settling,
    // then the input stays quiet until the keep-alive (500 ticks, ~2 s).
    Reading r;
    TEST_ASSERT_EQUAL_UINT16(1, run(mod, 102, 1000, &r));
    TEST_ASSERT_TRUE(r.value >= 101 && r.value <= 102);
    TEST_ASSERT_EQUAL_UINT16(1, run(mod, 102, 2010));

    // At rest the resolution is fine = max(1, hysteresis / 2) counts.
    TEST_ASSERT_TRUE(run(mod, 6000, 20, &r) > 0);
    run(mod, 6000, 400, &r);
    TEST_ASSERT_TRUE(r.value >= 5999 && r.value <= 6001);
}

void test_wrap_is_a_small_change()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(16383);
    mod.begin();
    TEST_ASSERT_TRUE(mod.getReading().has_value);

    // Jitter across 16383 -> 0 is noise, not a turn.
    uint16_t count = 0;
    for (uint16_t i = 0; i < 400; i++) {
        count += run(mod, (i & 1) ? 0 : 16383, 1);
    }
    TEST_ASSERT_EQUAL_UINT16(0, count);

    // A real move across the wrap ends up near 20, never around 8192.
    Reading r;
    run(mod, 20, 400, &r);
    TEST_ASSERT_TRUE(r.value >= 19 && r.value <= 21);
}

void test_failed_read_adds_no_sample()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(2000);
    mod.begin();
    mod.getReading();

    MockWire::scheduleNacks(0x06, 1);
    mod.scan();
    g_now += 10;
    TEST_ASSERT_FALSE(mod.isLost());
    TEST_ASSERT_FALSE(mod.getReading().has_value);
}

void test_recovers_after_failed_begin()
{
    MT6701Module mod(0x06, 240, 3, 5);
    MockWire::scheduleNacks(0x06, 1);
    TEST_ASSERT_FALSE(mod.begin());
    TEST_ASSERT_TRUE(mod.isLost());

    // While lost, the bus is only tried every RETRY_MS, however fast the loop runs.
    uint8_t requests_before = MockWire::request_count;
    for (uint8_t i = 0; i < 200; i++) {
        mod.scan();
        TEST_ASSERT_FALSE(mod.getReading().has_value);
    }
    TEST_ASSERT_EQUAL_UINT8(requests_before, MockWire::request_count);

    g_now += MT6701Module::RETRY_MS;
    queueAngle(777);
    mod.scan();
    TEST_ASSERT_FALSE(mod.isLost());
    Reading r = mod.getReading();
    TEST_ASSERT_TRUE(r.has_value);
    TEST_ASSERT_EQUAL_INT16(777, r.value);
}

void test_lost_sensor_goes_quiet()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(2000);
    mod.begin();
    TEST_ASSERT_TRUE(mod.getReading().has_value);
    run(mod, 2000, 100);

    // Two failures are a glitch: still not lost.
    MockWire::scheduleNacks(0x06, MT6701Module::LOST_AFTER - 1);
    for (uint8_t i = 0; i < MT6701Module::LOST_AFTER - 1; i++) mod.scan();
    TEST_ASSERT_FALSE(mod.isLost());

    MockWire::reset();
    MockWire::scheduleNacks(0x06, 1);
    mod.scan();
    TEST_ASSERT_TRUE(mod.isLost());

    // No keep-alive with the stale value, however long it stays lost.
    for (uint16_t i = 0; i < 40; i++) {
        g_now += 250;
        MockWire::scheduleNacks(0x06, 1);
        mod.scan();
        TEST_ASSERT_FALSE(mod.getReading().has_value);
        MockWire::reset();
    }
}

void test_lost_and_back_are_reported_as_faults()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(2000);
    mod.begin();
    uint8_t code = 99;
    TEST_ASSERT_FALSE(mod.takeFault(code, false));

    MockWire::scheduleNacks(0x06, MT6701Module::LOST_AFTER);
    for (uint8_t i = 0; i < MT6701Module::LOST_AFTER; i++) mod.scan();
    TEST_ASSERT_TRUE(mod.takeFault(code, false));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_NO_RESPONSE, code);
    TEST_ASSERT_FALSE(mod.takeFault(code, false));
    TEST_ASSERT_TRUE(mod.takeFault(code, true));

    g_now += MT6701Module::RETRY_MS;
    queueAngle(2000);
    mod.scan();
    TEST_ASSERT_TRUE(mod.takeFault(code, false));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_NONE, code);
    TEST_ASSERT_FALSE(mod.takeFault(code, true));
}

void test_missing_at_begin_is_a_fault()
{
    MT6701Module mod(0x06, 240, 3, 5);
    MockWire::scheduleNacks(0x06, 1);
    mod.begin();
    uint8_t code;
    TEST_ASSERT_TRUE(mod.takeFault(code, false));
    TEST_ASSERT_EQUAL_UINT8(Protocol::INPUT_FAULT_NO_RESPONSE, code);
}

void test_lost_sensor_retries_slowly_and_resends_at_once()
{
    MT6701Module mod(0x06, 240, 64, 6); // heaviest filter
    queueAngle(3000);
    mod.begin();
    TEST_ASSERT_TRUE(mod.getReading().has_value);
    run(mod, 3000, 100);

    MockWire::scheduleNacks(0x06, MT6701Module::LOST_AFTER);
    for (uint8_t i = 0; i < MT6701Module::LOST_AFTER; i++) mod.scan();
    TEST_ASSERT_TRUE(mod.isLost());

    uint8_t requests = MockWire::request_count;
    for (uint8_t i = 0; i < 100; i++) mod.scan();
    TEST_ASSERT_EQUAL_UINT8(requests, MockWire::request_count);

    g_now += MT6701Module::RETRY_MS;
    queueAngle(3001); // inside the hysteresis, but it is sent: the host must see it is back
    mod.scan();
    Reading r = mod.getReading();
    TEST_ASSERT_TRUE(r.has_value);
    TEST_ASSERT_EQUAL_INT16(3001, r.value);
}

// A lost sensor has no fresh angle, so a resend request sends nothing
void test_lost_sensor_does_not_resend_stale_angle()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(2000);
    mod.begin();
    TEST_ASSERT_TRUE(mod.getReading().has_value);

    MockWire::scheduleNacks(0x06, MT6701Module::LOST_AFTER);
    for (uint8_t i = 0; i < MT6701Module::LOST_AFTER; i++) mod.scan();
    TEST_ASSERT_TRUE(mod.isLost());

    mod.resendState();
    TEST_ASSERT_FALSE(mod.getReading().has_value);
}

// Resend repeats the last value of a working sensor
void test_resend_repeats_last_value()
{
    MT6701Module mod(0x06, 240, 3, 5);
    queueAngle(2000);
    mod.begin();
    TEST_ASSERT_TRUE(mod.getReading().has_value);
    TEST_ASSERT_FALSE(mod.getReading().has_value);

    mod.resendState();
    Reading r = mod.getReading();
    TEST_ASSERT_TRUE(r.has_value);
    TEST_ASSERT_EQUAL_INT16(2000, r.value);
}

void test_raw_stream()
{
    MT6701Module mod(0x06, 242, 3, 5);
    queueAngle(16383);
    mod.begin();
    mod.getReading();

    Reading raw;
    run(mod, 16383, 20);
    TEST_ASSERT_FALSE(mod.getRawSample(raw));

    TEST_ASSERT_TRUE(mod.setRawStream(true));
    uint16_t raws = 0;
    for (uint16_t i = 0; i < 400; i++) {
        queueAngle((i & 1) ? 0 : 16383);
        mod.scan();
        g_now++;
        mod.getReading();
        if (mod.getRawSample(raw)) raws++;
    }
    TEST_ASSERT_EQUAL_UINT16(100, raws);
    TEST_ASSERT_EQUAL_UINT8(242, raw.pin);
    TEST_ASSERT_EQUAL(ModuleType::MT6701, raw.type);
    TEST_ASSERT_TRUE(raw.value == 0 || raw.value == 16383); // circular block average

    // A lost sensor has no ticks, so no raw samples either.
    MockWire::scheduleNacks(0x06, MT6701Module::LOST_AFTER);
    for (uint8_t i = 0; i < MT6701Module::LOST_AFTER; i++) {
        mod.scan();
        g_now++;
        mod.getRawSample(raw);
    }
    TEST_ASSERT_TRUE(mod.isLost());
    for (uint8_t i = 0; i < 100; i++) {
        mod.scan();
        g_now++;
        TEST_ASSERT_FALSE(mod.getRawSample(raw));
    }

    mod.setRawStream(false);
    g_now += MT6701Module::RETRY_MS;
    run(mod, 100, 50);
    TEST_ASSERT_FALSE(mod.getRawSample(raw));
}

int main(int argc, char** argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_decode_angle);
    RUN_TEST(test_begin_reads_angle_register_at_address);
    RUN_TEST(test_begin_fails_when_sensor_nacks);
    RUN_TEST(test_begin_fails_on_short_read);
    RUN_TEST(test_reports_value_under_report_pin);
    RUN_TEST(test_filter_follows_movement_and_keeps_still);
    RUN_TEST(test_wrap_is_a_small_change);
    RUN_TEST(test_failed_read_adds_no_sample);
    RUN_TEST(test_recovers_after_failed_begin);
    RUN_TEST(test_lost_sensor_goes_quiet);
    RUN_TEST(test_lost_sensor_retries_slowly_and_resends_at_once);
    RUN_TEST(test_lost_and_back_are_reported_as_faults);
    RUN_TEST(test_missing_at_begin_is_a_fault);
    RUN_TEST(test_lost_sensor_does_not_resend_stale_angle);
    RUN_TEST(test_resend_repeats_last_value);
    RUN_TEST(test_raw_stream);
    return UNITY_END();
}
