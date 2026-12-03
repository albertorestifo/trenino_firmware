#include "config_manager.h"
#include "device_info.h"
#include "gauge_scheduler.h"

// Platform-specific EEPROM instance for Arduino Due
#ifdef EEPROM_USE_DUE_FLASH
DueFlashStorage dueFlashStorage;
#endif

// Platform-agnostic EEPROM access helpers
namespace {

template <typename T>
void eeprom_put(int address, const T& value)
{
#ifdef EEPROM_USE_DUE_FLASH
    const uint8_t* ptr = reinterpret_cast<const uint8_t*>(&value);
    for (size_t i = 0; i < sizeof(T); i++) {
        dueFlashStorage.write(address + i, ptr[i]);
    }
#else
    EEPROM.put(address, value);
#endif
}

template <typename T>
void eeprom_get(int address, T& value)
{
#ifdef EEPROM_USE_DUE_FLASH
    uint8_t* ptr = reinterpret_cast<uint8_t*>(&value);
    for (size_t i = 0; i < sizeof(T); i++) {
        ptr[i] = dueFlashStorage.read(address + i);
    }
#else
    EEPROM.get(address, value);
#endif
}

void eeprom_commit()
{
#ifdef EEPROM_NEEDS_COMMIT
    EEPROM.commit();
#endif
}

void eeprom_put16(int address, uint16_t value)
{
    eeprom_put(address, (uint8_t)(value & 0xFF));
    eeprom_put(address + 1, (uint8_t)(value >> 8));
}

uint16_t eeprom_get16(int address)
{
    uint8_t lo = 0;
    uint8_t hi = 0;
    eeprom_get(address, lo);
    eeprom_get(address + 1, hi);
    return (uint16_t)lo | ((uint16_t)hi << 8);
}

} // anonymous namespace

namespace ConfigManager {

// Global state
ConfigState g_config_state;
uint32_t g_current_config_id = 0;
static ModuleConfig g_current_modules[MAX_MODULES];
static uint8_t g_current_num_modules = 0;

void init()
{
#ifdef EEPROM_NEEDS_BEGIN
    // ESP32 requires explicit EEPROM initialization
    EEPROM.begin(EEPROM_SIZE);
#endif

    // Try to load configuration from EEPROM
    if (loadFromEEPROM()) {
        // Configuration loaded successfully
    } else {
        // No valid configuration in EEPROM
        g_current_config_id = 0;
        g_current_num_modules = 0;
    }
}

bool handleConfigure(const Protocol::Configure& cfg, bool& complete, bool& error)
{
    complete = false;
    error = false;

    // An explicit empty deployment is one complete command, never a multipart
    // fragment or a dummy module. It supersedes any in-flight deployment.
    if (cfg.total_parts == 0 || cfg.module_type == Protocol::MODULE_TYPE_EMPTY) {
        g_config_state.reset();
        if (cfg.total_parts != 0 || cfg.part_number != 0 || cfg.module_type != Protocol::MODULE_TYPE_EMPTY) {
            error = true; return true;
        }
        storeToEEPROM(cfg.config_id, nullptr, 0);
        g_current_config_id = cfg.config_id;
        g_current_num_modules = 0;
        complete = true;
        return true;
    }

    // Check if this is a new configuration or continuation of existing one
    if (!g_config_state.isActive()) {
        // Start new configuration
        if (cfg.total_parts == 0 || cfg.total_parts > MAX_MODULES) {
            error = true;
            return true; // Invalid total_parts
        }
        g_config_state.start(cfg.config_id, cfg.total_parts);
    } else {
        // Check if this is for the same configuration
        if (g_config_state.getConfigId() != cfg.config_id) {
            // Different config_id - discard old configuration and start new one
            g_config_state.reset();
            if (cfg.total_parts == 0 || cfg.total_parts > MAX_MODULES) {
                error = true;
                return true;
            }
            g_config_state.start(cfg.config_id, cfg.total_parts);
        }
    }

    // Add this part to the configuration
    if (!g_config_state.addPart(cfg)) {
        error = true;
        g_config_state.reset();
        return true;
    }

    // Check if configuration is complete
    if (g_config_state.isComplete()) {
        // Parts arrive in any order and may repeat, so count gauges only now.
        if (countGauges(g_config_state.getModules(), g_config_state.getNumModules()) > Protocol::MAX_GAUGES
            || gaugePinsConflict(g_config_state.getModules(), g_config_state.getNumModules())) {
            error = true;
            g_config_state.reset();
            return true;
        }

        // Store to EEPROM
        storeToEEPROM(
            g_config_state.getConfigId(),
            g_config_state.getModules(),
            g_config_state.getNumModules());

        // Update current configuration
        g_current_config_id = g_config_state.getConfigId();
        g_current_num_modules = g_config_state.getNumModules();
        for (uint8_t i = 0; i < g_current_num_modules; i++) {
            g_current_modules[i] = g_config_state.getModules()[i];
        }

        // Reset state
        g_config_state.reset();

        complete = true;
        return true;
    }

    return false; // Configuration in progress
}

bool checkTimeout()
{
    if (g_config_state.isActive() && g_config_state.hasTimedOut()) {
        g_config_state.reset();
        return true;
    }
    return false;
}

void storeToEEPROM(uint32_t config_id, const ModuleConfig* modules, uint8_t num_modules)
{
#if defined(EEPROM_NEEDS_COMMIT) || defined(EEPROM_USE_DUE_FLASH)
    // Flash writes (ESP32 commit, Due IAP) must not race the gauge tick.
    GaugeScheduler::suspend();
#endif
    int addr = 0;

    // Invalidate first and write the magic last, so a write cut short by a reset
    // reads as "no configuration" (the host sends it again) and never as a
    // half-written one. This matters most for the format 5 conversion, which
    // rewrites records in place under a new layout.
    eeprom_put(EEPROM_MAGIC_ADDR, (uint32_t)0);

    // Write EEPROM format version (for compatibility checking)
    eeprom_put(EEPROM_VERSION_ADDR, EEPROM_FORMAT_VERSION);

    // Write config_id
    eeprom_put(EEPROM_CONFIG_ID_ADDR, config_id);

    // Write number of modules
    eeprom_put(EEPROM_NUM_INPUTS_ADDR, num_modules);

    // Write module configurations (variable size based on type)
    addr = EEPROM_INPUTS_ADDR;
    for (uint8_t i = 0; i < num_modules; i++) {
        // Write input type
        eeprom_put(addr, modules[i].module_type);
        addr += sizeof(uint8_t);

        switch (modules[i].module_type) {
        case Protocol::MODULE_TYPE_ANALOG:
            eeprom_put(addr++, modules[i].analog.pin);
            eeprom_put(addr++, modules[i].analog.hysteresis);
            eeprom_put(addr++, modules[i].analog.smoothing);
            break;

        case Protocol::MODULE_TYPE_BUTTON:
            eeprom_put(addr, modules[i].button.pin);
            addr += sizeof(uint8_t);
            eeprom_put(addr, modules[i].button.debounce);
            addr += sizeof(uint8_t);
            break;

        case Protocol::MODULE_TYPE_MATRIX: {
            eeprom_put(addr, modules[i].matrix.num_row_pins);
            addr += sizeof(uint8_t);
            eeprom_put(addr, modules[i].matrix.num_col_pins);
            addr += sizeof(uint8_t);
            uint8_t total_pins = modules[i].matrix.num_row_pins + modules[i].matrix.num_col_pins;
            for (uint8_t p = 0; p < total_pins; p++) {
                eeprom_put(addr, modules[i].matrix.pins[p]);
                addr += sizeof(uint8_t);
            }
            break;
        }

        case Protocol::MODULE_TYPE_HT16K33:
            eeprom_put(addr, modules[i].ht16k33.i2c_address);
            addr += sizeof(uint8_t);
            eeprom_put(addr, modules[i].ht16k33.brightness);
            addr += sizeof(uint8_t);
            eeprom_put(addr, modules[i].ht16k33.num_digits);
            addr += sizeof(uint8_t);
            break;

        case Protocol::MODULE_TYPE_GAUGE: {
            // Field by field: the struct has padding on some compilers.
            const Protocol::GaugeConfig& g = modules[i].gauge;
            eeprom_put(addr++, g.driver);
            for (uint8_t p = 0; p < 4; p++) {
                eeprom_put(addr++, g.pins[p]);
            }
            eeprom_put16(addr, g.travel);
            addr += 2;
            eeprom_put16(addr, g.max_speed);
            addr += 2;
            eeprom_put16(addr, g.acceleration);
            addr += 2;
            eeprom_put(addr++, g.flags);
            break;
        }

        case Protocol::MODULE_TYPE_MT6701:
            eeprom_put(addr++, modules[i].mt6701.i2c_address);
            eeprom_put(addr++, modules[i].mt6701.pin);
            eeprom_put(addr++, modules[i].mt6701.hysteresis);
            eeprom_put(addr++, modules[i].mt6701.smoothing);
            break;
        }
    }

    // Valid from here on
    eeprom_put(EEPROM_MAGIC_ADDR, EEPROM_MAGIC);

    // Commit changes for platforms that require it
    eeprom_commit();
#if defined(EEPROM_NEEDS_COMMIT) || defined(EEPROM_USE_DUE_FLASH)
    GaugeScheduler::resume();
#endif
}

bool loadFromEEPROM()
{
    // Read and verify magic number
    uint32_t magic;
    eeprom_get(EEPROM_MAGIC_ADDR, magic);
    if (magic != EEPROM_MAGIC) {
        return false; // No valid configuration
    }

    // Read and verify EEPROM format version
    uint8_t stored_version;
    eeprom_get(EEPROM_VERSION_ADDR, stored_version);
    // Format 5 differs only in the analog and MT6701 records (a sensitivity
    // byte instead of hysteresis and smoothing), so it is converted below
    // rather than lost on the firmware update.
    bool convert = stored_version == EEPROM_FORMAT_VERSION_SENSITIVITY;
    if (stored_version != EEPROM_FORMAT_VERSION && !convert) {
        // Version mismatch - clear EEPROM to invalidate old config
        // This prevents loading incompatible configurations after firmware updates
        uint32_t zero = 0;
        eeprom_put(EEPROM_MAGIC_ADDR, zero);
        eeprom_commit();
        return false;
    }

    // Read config_id
    eeprom_get(EEPROM_CONFIG_ID_ADDR, g_current_config_id);

    // Read number of inputs
    eeprom_get(EEPROM_NUM_INPUTS_ADDR, g_current_num_modules);

    // Validate number of inputs
    if (g_current_num_modules > MAX_MODULES) {
        return false;
    }

    // Read input configurations (variable size based on type)
    int addr = EEPROM_INPUTS_ADDR;
    for (uint8_t i = 0; i < g_current_num_modules; i++) {
        eeprom_get(addr, g_current_modules[i].module_type);
        addr += sizeof(uint8_t);

        switch (g_current_modules[i].module_type) {
        case Protocol::MODULE_TYPE_ANALOG: {
            ModuleConfig& m = g_current_modules[i];
            eeprom_get(addr++, m.analog.pin);
            if (convert) {
                addr++; // sensitivity
                m.analog.hysteresis = Protocol::FILTER_DEFAULT_HYSTERESIS;
                m.analog.smoothing = Protocol::FILTER_DEFAULT_SMOOTHING;
            } else {
                eeprom_get(addr++, m.analog.hysteresis);
                eeprom_get(addr++, m.analog.smoothing);
            }
            if (!Protocol::isValidFilterConfig(m.analog.hysteresis, m.analog.smoothing)) {
                return false;
            }
            break;
        }

        case Protocol::MODULE_TYPE_BUTTON:
            eeprom_get(addr, g_current_modules[i].button.pin);
            addr += sizeof(uint8_t);
            eeprom_get(addr, g_current_modules[i].button.debounce);
            addr += sizeof(uint8_t);
            break;

        case Protocol::MODULE_TYPE_MATRIX: {
            eeprom_get(addr, g_current_modules[i].matrix.num_row_pins);
            addr += sizeof(uint8_t);
            eeprom_get(addr, g_current_modules[i].matrix.num_col_pins);
            addr += sizeof(uint8_t);
            uint16_t total_pins = (uint16_t)g_current_modules[i].matrix.num_row_pins + g_current_modules[i].matrix.num_col_pins;
            if (total_pins > MAX_MATRIX_PINS) {
                return false; // Invalid matrix config
            }
            for (uint8_t p = 0; p < total_pins; p++) {
                eeprom_get(addr, g_current_modules[i].matrix.pins[p]);
                addr += sizeof(uint8_t);
            }
            break;
        }

        case Protocol::MODULE_TYPE_HT16K33:
            eeprom_get(addr, g_current_modules[i].ht16k33.i2c_address);
            addr += sizeof(uint8_t);
            eeprom_get(addr, g_current_modules[i].ht16k33.brightness);
            addr += sizeof(uint8_t);
            eeprom_get(addr, g_current_modules[i].ht16k33.num_digits);
            addr += sizeof(uint8_t);
            break;

        case Protocol::MODULE_TYPE_GAUGE: {
            Protocol::GaugeConfig& g = g_current_modules[i].gauge;
            eeprom_get(addr++, g.driver);
            for (uint8_t p = 0; p < 4; p++) {
                eeprom_get(addr++, g.pins[p]);
            }
            g.travel = eeprom_get16(addr);
            addr += 2;
            g.max_speed = eeprom_get16(addr);
            addr += 2;
            g.acceleration = eeprom_get16(addr);
            addr += 2;
            eeprom_get(addr++, g.flags);
            if (!isUsableGauge(g)) {
                return false; // Corrupt or unsupported gauge record
            }
            break;
        }

        case Protocol::MODULE_TYPE_MT6701: {
            ModuleConfig& m = g_current_modules[i];
            eeprom_get(addr++, m.mt6701.i2c_address);
            eeprom_get(addr++, m.mt6701.pin);
            if (convert) {
                addr++; // sensitivity
                m.mt6701.hysteresis = Protocol::FILTER_DEFAULT_HYSTERESIS;
                m.mt6701.smoothing = Protocol::FILTER_DEFAULT_SMOOTHING;
            } else {
                eeprom_get(addr++, m.mt6701.hysteresis);
                eeprom_get(addr++, m.mt6701.smoothing);
            }
            if (!Protocol::isValidMT6701Config(m.mt6701.i2c_address, m.mt6701.hysteresis, m.mt6701.smoothing)) {
                return false;
            }
            break;
        }

        default:
            return false; // Unknown input type
        }
    }

    if (countGauges(g_current_modules, g_current_num_modules) > Protocol::MAX_GAUGES
        || gaugePinsConflict(g_current_modules, g_current_num_modules)) {
        return false;
    }

    if (convert) {
        // Same config_id, so the host sees the controller as configured.
        storeToEEPROM(g_current_config_id, g_current_modules, g_current_num_modules);
    }

    return true;
}

uint32_t getCurrentConfigId()
{
    return g_current_config_id;
}

const ModuleConfig* getCurrentConfig(uint8_t& num_modules)
{
    num_modules = g_current_num_modules;
    return g_current_modules;
}

} // namespace ConfigManager
