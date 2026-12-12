#include "message_handler.h"
#include "config_manager.h"
#include "gauge_module.h"
#include "gauge_scheduler.h"
#include "ht16k33_module.h"
#include "output_manager.h"
#include "sensor_manager.h"

namespace MessageHandler {

// Global packet serial instance
static PacketSerialT* g_packet_serial = nullptr;

// When the last message went out. A heartbeat is due only after
// HEARTBEAT_INTERVAL_MS of silence, so any message counts as one.
static unsigned long g_last_sent_ms = 0;

// Sends any protocol message and restarts the heartbeat interval
template <typename T>
void sendMessage(const T& message)
{
    if (!g_packet_serial) {
        return;
    }

    uint8_t buffer[TX_BUFFER_SIZE];
    size_t encoded_size = message.encode(buffer, sizeof(buffer));

    if (encoded_size > 0) {
        g_packet_serial->send(buffer, encoded_size);
        g_last_sent_ms = millis();
    }
}

void init(PacketSerialT* serial)
{
    g_packet_serial = serial;
    g_last_sent_ms = millis();
}

void onPacketReceived(const uint8_t* buffer, size_t size)
{
    // Decode the protocol message
    Protocol::Message msg;
    if (!msg.decode(buffer, size)) {
        // Invalid message, ignore
        return;
    }

    // Handle different message types
    if (msg.isIdentityRequest()) {
        handleIdentityRequest(msg.identity_request.request_id, msg.identity_request.flags);
    } else if (msg.isConfigure()) {
        handleConfigure(msg.configure);
    } else if (msg.isSetOutput()) {
        handleSetOutput(msg.set_output);
    } else if (msg.isWriteSegments()) {
        handleWriteSegments(msg.write_segments);
    } else if (msg.isSetModuleBrightness()) {
        handleSetModuleBrightness(msg.set_module_brightness);
    } else if (msg.isSetGaugePosition()) {
        handleSetGaugePosition(msg.set_gauge_position);
    } else if (msg.isZeroGauge()) {
        handleZeroGauge(msg.zero_gauge);
    } else if (msg.isSetRawStream()) {
        handleSetRawStream(msg.set_raw_stream);
    }
    // isLoadBLDCProfile() and isDeactivateBLDCProfile() are silently ignored
    // (wire-level messages kept for backwards compatibility with older hosts)
}

void update()
{
    // Keep-alive after HEARTBEAT_INTERVAL_MS without any message
    if (millis() - g_last_sent_ms >= HEARTBEAT_INTERVAL_MS) {
        sendHeartbeat();
    }

    // Check for configuration timeout
    if (ConfigManager::checkTimeout()) {
        sendConfigurationError(ConfigManager::g_config_state.getConfigId());
    }

    // Scan all sensors
    ModuleManager::scan();

    // Check for sensor readings and send them
    Modules::Reading reading;
    while (ModuleManager::getNextReading(reading)) {
        sendInputValue(reading);
    }

    // Raw stream, in parallel with (never instead of) the filtered values
    while (ModuleManager::getNextRawSample(reading)) {
        sendRawSample(reading);
    }

    // Changes at once; every fault still active again every FAULT_REPEAT_MS,
    // so a host that connected (or started listening) later learns of it.
    static uint16_t last_repeat_ms = 0;
    uint16_t now = (uint16_t)millis();
    bool repeat = (uint16_t)(now - last_repeat_ms) >= FAULT_REPEAT_MS;
    if (repeat) last_repeat_ms = now;
    sendInputFaults(repeat);
}

void sendInputFaults(bool repeat)
{
    uint8_t cursor = 0;
    Protocol::InputFault msg;
    while (ModuleManager::getNextFault(cursor, msg.pin, msg.code, repeat)) {
        sendMessage(msg);
    }
}

void handleIdentityRequest(uint32_t request_id, uint8_t flags)
{
    uint32_t config_id = ConfigManager::getCurrentConfigId();
    sendIdentityResponse(request_id, config_id, flags);

    // The values follow the response, so a host that only starts listening
    // for them once identified still gets them.
    if (flags & Protocol::IDENTITY_FLAG_RESEND_STATE) {
        ModuleManager::resendState();
        sendInputFaults(true);
    }

    // Drain any pending module-init errors and report them to the host.
    // This catches errors from the boot-time applyConfiguration() in setup()
    // — at that point the host isn't connected yet, so errors stay in the
    // ModuleManager's queue until the host identifies and we flush them here.
    // The same flush happens after every host-driven Configure (in
    // handleConfigure), which is the other place applyConfiguration runs.
    ModuleManager::InitError errors[ModuleManager::MAX_MODULES];
    uint8_t error_count = ModuleManager::getInitErrors(errors, ModuleManager::MAX_MODULES);
    for (uint8_t i = 0; i < error_count; i++) {
        sendModuleError(errors[i].i2c_address, errors[i].error_code);
    }
}

void handleConfigure(const Protocol::Configure& cfg)
{
    bool complete = false;
    bool error = false;

    ConfigManager::handleConfigure(cfg, complete, error);

    if (complete) {
        // Apply configuration to sensors
        uint8_t num_modules = 0;
        const ConfigManager::ModuleConfig* modules = ConfigManager::getCurrentConfig(num_modules);
        ModuleManager::applyConfiguration(modules, num_modules);

        sendConfigurationStored(cfg.config_id);

        // Drain any per-module init errors and report them to the host
        ModuleManager::InitError errors[ModuleManager::MAX_MODULES];
        uint8_t error_count = ModuleManager::getInitErrors(errors, ModuleManager::MAX_MODULES);
        for (uint8_t i = 0; i < error_count; i++) {
            sendModuleError(errors[i].i2c_address, errors[i].error_code);
        }
    } else if (error) {
        sendConfigurationError(cfg.config_id);
    }
}

void handleSetOutput(const Protocol::SetOutput& cmd)
{
    // A gauge's pins belong to the timer interrupt.
    if (GaugeScheduler::ownsPin(cmd.pin)) return;
    OutputManager::setOutput(cmd.pin, cmd.value);
}

void handleWriteSegments(const Protocol::WriteSegments& cmd)
{
    Modules::IModule* module = ModuleManager::getModuleByI2CAddress(cmd.i2c_address);
    if (module == nullptr) return;
    if (module->getType() != Modules::ModuleType::HT16K33) return;

    Modules::HT16K33Module* ht = static_cast<Modules::HT16K33Module*>(module);
    ht->writeSegments(cmd.data, cmd.num_bytes);
}

void handleSetModuleBrightness(const Protocol::SetModuleBrightness& cmd)
{
    Modules::IModule* module = ModuleManager::getModuleByI2CAddress(cmd.i2c_address);
    if (module == nullptr) return;
    if (module->getType() != Modules::ModuleType::HT16K33) return;

    Modules::HT16K33Module* ht = static_cast<Modules::HT16K33Module*>(module);
    ht->setBrightness(cmd.brightness);
}

static Modules::GaugeModule* findGauge(uint8_t pin)
{
    Modules::IModule* module = ModuleManager::getModuleByPin(pin);
    if (module == nullptr || module->getType() != Modules::ModuleType::Gauge) return nullptr;
    return static_cast<Modules::GaugeModule*>(module);
}

void handleSetGaugePosition(const Protocol::SetGaugePosition& cmd)
{
    Modules::GaugeModule* gauge = findGauge(cmd.pin);
    if (gauge != nullptr) gauge->setTarget(cmd.position);
}

void handleZeroGauge(const Protocol::ZeroGauge& cmd)
{
    Modules::GaugeModule* gauge = findGauge(cmd.pin);
    if (gauge != nullptr) gauge->zero();
}

void handleSetRawStream(const Protocol::SetRawStream& cmd)
{
    ModuleManager::setRawStream(cmd.pin, cmd.enable != 0);
}

void sendIdentityResponse(uint32_t request_id, uint32_t config_id, uint8_t flags)
{
    Protocol::IdentityResponse response;
    response.request_id = request_id;
    response.version_major = DEVICE_VERSION_MAJOR;
    response.version_minor = DEVICE_VERSION_MINOR;
    response.version_patch = DEVICE_VERSION_PATCH;
    response.config_id = config_id;
    response.has_serial = (flags & Protocol::IDENTITY_FLAG_SERIAL) != 0;
    response.has_board = response.has_serial || (flags & Protocol::IDENTITY_FLAG_BOARD) != 0;
    response.board = DEVICE_BOARD_ID;
    // The host's request id is random: it seeds a serial made on first use.
    response.serial = response.has_serial ? ConfigManager::getDeviceSerial(request_id) : 0;

    sendMessage(response);
}

void sendConfigurationStored(uint32_t config_id)
{
    Protocol::ConfigurationStored stored;
    stored.config_id = config_id;

    sendMessage(stored);
}

void sendConfigurationError(uint32_t config_id)
{
    Protocol::ConfigurationError error;
    error.config_id = config_id;

    sendMessage(error);
}

void sendInputValue(const Modules::Reading& reading)
{
    Protocol::InputValue input_value;
    input_value.pin = reading.pin;
    input_value.value = reading.value;

    sendMessage(input_value);
}

void sendRawSample(const Modules::Reading& sample)
{
    Protocol::RawSample msg;
    msg.pin = sample.pin;
    msg.value = sample.value;
    sendMessage(msg);
}

void sendModuleError(uint8_t i2c_address, uint8_t error_code)
{
    Protocol::ModuleError msg;
    msg.i2c_address = i2c_address;
    msg.error_code = error_code;
    sendMessage(msg);
}

void sendHeartbeat()
{
    sendMessage(Protocol::Heartbeat());
}

} // namespace MessageHandler
