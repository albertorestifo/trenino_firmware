#include "../../src/bootloader_touch.h"
#include <unity.h>

using BootloaderTouch::Detector;
using BootloaderTouch::HOLD_MS;

void setUp() { }
void tearDown() { }

void test_ignores_an_open_port()
{
    Detector d;
    for (unsigned long t = 0; t < 1000; t++) {
        TEST_ASSERT_FALSE(d.update(115200, true, t));
        TEST_ASSERT_FALSE(d.update(1200, true, t)); // open at 1200: the touch is the close
        TEST_ASSERT_FALSE(d.update(115200, false, t)); // closed after a normal session
    }
}

void test_fires_after_the_hold()
{
    Detector d;
    TEST_ASSERT_FALSE(d.update(1200, false, 5000));
    TEST_ASSERT_FALSE(d.update(1200, false, 5000 + HOLD_MS - 1));
    TEST_ASSERT_TRUE(d.update(1200, false, 5000 + HOLD_MS));
}

void test_dtr_back_up_cancels()
{
    Detector d;
    TEST_ASSERT_FALSE(d.update(1200, false, 100));
    TEST_ASSERT_FALSE(d.update(1200, true, 105)); // the host was only opening the port
    TEST_ASSERT_FALSE(d.update(1200, false, 108)); // starts over
    TEST_ASSERT_FALSE(d.update(1200, false, 108 + HOLD_MS - 1));
    TEST_ASSERT_TRUE(d.update(1200, false, 108 + HOLD_MS));
}

void test_millis_wrap()
{
    Detector d;
    TEST_ASSERT_FALSE(d.update(1200, false, 0xFFFFFFFEUL));
    TEST_ASSERT_TRUE(d.update(1200, false, HOLD_MS));
}

int main(int argc, char** argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_ignores_an_open_port);
    RUN_TEST(test_fires_after_the_hold);
    RUN_TEST(test_dtr_back_up_cancels);
    RUN_TEST(test_millis_wrap);
    return UNITY_END();
}
