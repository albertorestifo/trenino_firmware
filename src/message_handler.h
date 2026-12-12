#pragma once

#include "device_info.h"
#include "protocol.h"
#include "module.h"
#include <PacketSerial.h>
#include <stdint.h>

namespace MessageHandler {

// Heartbeat interval in milliseconds
constexpr unsigned long HEARTBEAT_INTERVAL_MS = 2000;

// Active input faults are sent again this often (see update()).
constexpr uint16_t FAULT_REPEAT_MS = 2000;

// Receive buffer for one COBS frame. The largest message the host sends is a
// matrix Configure (26 bytes decoded, 28 framed), so 64 leaves headroom while
// sparing 192 bytes of RAM over the library default of 256. PacketSerial also
// decodes into a stack array as long as the frame, so this bounds that too.
constexpr size_t RX_BUFFER_SIZE = 64;
using PacketSerialT = PacketSerial_<COBS, 0, RX_BUFFER_SIZE>;

// Encode buffer for one outgoing message. The largest is IdentityResponse
// with board and serial (17 bytes); every encoder returns 0 rather than
// overrun, so a message that outgrows this is dropped, never truncated.
constexpr size_t TX_BUFFER_SIZE = 20;

// Initialize message handler
void init(PacketSerialT* serial);

// Main packet received callback
void onPacketReceived(const uint8_t* buffer, size_t size);

// Update message handler (call in loop)
void update();

// Message handlers for specific message types
void handleIdentityRequest(uint32_t request_id, uint8_t flags = 0);
void handleConfigure(const Protocol::Configure& cfg);
void handleSetOutput(const Protocol::SetOutput& cmd);
void handleWriteSegments(const Protocol::WriteSegments& cmd);
void handleSetModuleBrightness(const Protocol::SetModuleBrightness& cmd);
void handleSetGaugePosition(const Protocol::SetGaugePosition& cmd);
void handleZeroGauge(const Protocol::ZeroGauge& cmd);
void handleSetRawStream(const Protocol::SetRawStream& cmd);

// Internal helper - sends a message and restarts the heartbeat interval
// Template function to handle any protocol message type
template <typename T>
void sendMessage(const T& message);

// Message senders
void sendIdentityResponse(uint32_t request_id, uint32_t config_id, uint8_t flags = 0);
void sendConfigurationStored(uint32_t config_id);
void sendConfigurationError(uint32_t config_id);
void sendInputValue(const Modules::Reading& reading);
void sendRawSample(const Modules::Reading& sample);
void sendHeartbeat();
void sendModuleError(uint8_t i2c_address, uint8_t error_code);

// InputFault for every input whose fault state changed and, with repeat, for
// every input that is faulty now.
void sendInputFaults(bool repeat);

} // namespace MessageHandler
