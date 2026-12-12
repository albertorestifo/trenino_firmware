// The message handler's fixed buffers must hold every message it sends and
// every frame the host sends. An encoder returns 0 on a short buffer, so an
// outgrown TX buffer would silently drop that message type.
#include "../../src/message_handler.h"
#include "../../src/protocol.h"
#include <unity.h>

using namespace Protocol;

void setUp() {}
void tearDown() {}

template <typename T>
static size_t encodedSize(const T& msg)
{
    uint8_t buffer[MessageHandler::TX_BUFFER_SIZE];
    return msg.encode(buffer, sizeof(buffer));
}

void test_every_device_message_fits_the_tx_buffer()
{
    TEST_ASSERT_TRUE(encodedSize(IdentityResponse()) > 0);
    IdentityResponse with_board = IdentityResponse();
    with_board.has_board = true;
    TEST_ASSERT_EQUAL(13, encodedSize(with_board));
    IdentityResponse with_serial = IdentityResponse();
    with_serial.has_serial = true;
    TEST_ASSERT_EQUAL(17, encodedSize(with_serial));
    TEST_ASSERT_TRUE(encodedSize(ConfigurationStored()) > 0);
    TEST_ASSERT_TRUE(encodedSize(ConfigurationError()) > 0);
    TEST_ASSERT_TRUE(encodedSize(InputValue()) > 0);
    TEST_ASSERT_TRUE(encodedSize(Heartbeat()) > 0);
    TEST_ASSERT_TRUE(encodedSize(ModuleError()) > 0);
    TEST_ASSERT_TRUE(encodedSize(RawSample()) > 0);
    TEST_ASSERT_TRUE(encodedSize(InputFault()) > 0);
}

// PacketSerial keeps at most RX_BUFFER_SIZE - 1 framed bytes (the 0x00
// delimiter excluded); COBS adds one byte per 254 to the decoded length.
static void assertFrameFits(size_t decoded)
{
    TEST_ASSERT_TRUE(decoded > 0);
    TEST_ASSERT_TRUE(decoded + 1 + decoded / 254 <= MessageHandler::RX_BUFFER_SIZE - 1);
}

void test_largest_host_frames_fit_the_rx_buffer()
{
    uint8_t buffer[128];

    Configure matrix;
    matrix.total_parts = 1;
    matrix.module_type = MODULE_TYPE_MATRIX;
    matrix.matrix.num_row_pins = MAX_MATRIX_PINS / 2;
    matrix.matrix.num_col_pins = MAX_MATRIX_PINS / 2;
    assertFrameFits(matrix.encode(buffer, sizeof(buffer)));

    Configure gauge;
    gauge.total_parts = 1;
    gauge.module_type = MODULE_TYPE_GAUGE;
    assertFrameFits(gauge.encode(buffer, sizeof(buffer)));

    WriteSegments segments;
    segments.num_bytes = MAX_SEGMENT_BYTES;
    assertFrameFits(segments.encode(buffer, sizeof(buffer)));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_every_device_message_fits_the_tx_buffer);
    RUN_TEST(test_largest_host_frames_fit_the_rx_buffer);
    return UNITY_END();
}
