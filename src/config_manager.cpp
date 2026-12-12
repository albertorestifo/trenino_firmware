#include "config_manager.h"
#include "device_info.h"
#include "gauge_scheduler.h"

// Platform-specific EEPROM instance for Arduino Due
#ifdef EEPROM_USE_DUE_FLASH
DueFlashStorage dueFlashStorage;
#endif

// Platform-agnostic EEPROM access helpers
namespace {

#if !defined(EEPROM_USE_DUE_FLASH) && !defined(EEPROM_NEEDS_COMMIT)
// AVR: byte loops shared by every eeprom_put/eeprom_get instantiation, instead
// of EEPROM.put/get inlined at each call site. Same per-byte update (a byte is
// written only when it differs) and read as EEPROM.put/get.
__attribute__((noinline)) void eeprom_update_bytes(int address, const uint8_t* src, uint8_t n)
{
    for (; n > 0; n--) {
        EEPROM.update(address++, *src++);
    }
}

__attribute__((noinline)) void eeprom_read_bytes(int address, uint8_t* dst, uint8_t n)
{
    for (; n > 0; n--) {
        *dst++ = EEPROM.read(address++);
    }
}
#endif

template <typename T>
void eeprom_put(int address, const T& value)
{
#ifdef EEPROM_USE_DUE_FLASH
    const uint8_t* ptr = reinterpret_cast<const uint8_t*>(&value);
    for (size_t i = 0; i < sizeof(T); i++) {
        dueFlashStorage.write(address + i, ptr[i]);
    }
#elif defined(EEPROM_NEEDS_COMMIT)
    EEPROM.put(address, value);
#else
    eeprom_update_bytes(address, reinterpret_cast<const uint8_t*>(&value), sizeof(T));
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
#elif defined(EEPROM_NEEDS_COMMIT)
    EEPROM.get(address, value);
#else
    eeprom_read_bytes(address, reinterpret_cast<uint8_t*>(&value), sizeof(T));
#endif
}

bool eeprom_commit()
{
#ifdef EEPROM_NEEDS_COMMIT
    return EEPROM.commit();
#else
    return true;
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
static uint8_t g_current_num_modules = 0;
// True once a Configure has started writing the shared array and none has
// completed since: the current modules there may be partly overwritten.
static bool g_staging_dirty = false;

// The current configuration lives in the staging area (see getCurrentConfig)
static inline ModuleConfig* currentModules()
{
    return g_config_state.getModules();
}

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
        g_staging_dirty = true;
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
            g_staging_dirty = true;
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
        g_staging_dirty = false;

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

        if (modules[i].module_type == Protocol::MODULE_TYPE_GAUGE) {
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
        } else {
            const ModuleConfig& m = modules[i];
            const uint8_t* p = &m.matrix.num_row_pins; // largest all-byte member
            for (uint8_t n = bytePayloadLen(m.module_type, m.matrix.num_row_pins, m.matrix.num_col_pins); n > 0; n--) {
                eeprom_put(addr++, *p++);
            }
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
        ModuleConfig& m = currentModules()[i];
        eeprom_get(addr++, m.module_type);

        uint8_t* p = &m.matrix.num_row_pins; // largest all-byte member
        uint8_t n = 0;
        switch (m.module_type) {
        case Protocol::MODULE_TYPE_GAUGE: {
            Protocol::GaugeConfig& g = m.gauge;
            eeprom_get(addr++, g.driver);
            for (uint8_t k = 0; k < 4; k++) {
                eeprom_get(addr++, g.pins[k]);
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
            continue;
        }

        case Protocol::MODULE_TYPE_MATRIX:
            eeprom_get(addr++, m.matrix.num_row_pins);
            eeprom_get(addr++, m.matrix.num_col_pins);
            if ((uint16_t)m.matrix.num_row_pins + m.matrix.num_col_pins > MAX_MATRIX_PINS) {
                return false; // Invalid matrix config
            }
            p = m.matrix.pins;
            n = m.matrix.num_row_pins + m.matrix.num_col_pins;
            break;

        case Protocol::MODULE_TYPE_ANALOG:
        case Protocol::MODULE_TYPE_MT6701:
            n = bytePayloadLen(m.module_type, 0, 0);
            if (convert) {
                // Format 5: one sensitivity byte where hysteresis and smoothing
                // now are. Read what precedes it, then use the defaults.
                for (n -= 2; n > 0; n--) {
                    eeprom_get(addr++, *p++);
                }
                addr++; // sensitivity
                *p++ = Protocol::FILTER_DEFAULT_HYSTERESIS;
                *p = Protocol::FILTER_DEFAULT_SMOOTHING;
            }
            break;

        case Protocol::MODULE_TYPE_BUTTON:
        case Protocol::MODULE_TYPE_HT16K33:
            n = bytePayloadLen(m.module_type, 0, 0);
            break;

        default:
            return false; // Unknown input type
        }

        for (; n > 0; n--) {
            eeprom_get(addr++, *p++);
        }

        if (m.module_type == Protocol::MODULE_TYPE_ANALOG
            && !Protocol::isValidFilterConfig(m.analog.hysteresis, m.analog.smoothing)) {
            return false;
        }
        if (m.module_type == Protocol::MODULE_TYPE_MT6701
            && !Protocol::isValidMT6701Config(m.mt6701.i2c_address, m.mt6701.hysteresis, m.mt6701.smoothing)) {
            return false;
        }
    }

    if (countGauges(currentModules(), g_current_num_modules) > Protocol::MAX_GAUGES
        || gaugePinsConflict(currentModules(), g_current_num_modules)) {
        return false;
    }

    if (convert) {
        // Same config_id, so the host sees the controller as configured.
        storeToEEPROM(g_current_config_id, currentModules(), g_current_num_modules);
    }

    g_staging_dirty = false;
    return true;
}

uint32_t getCurrentConfigId()
{
    return g_current_config_id;
}

const ModuleConfig* getCurrentConfig(uint8_t& num_modules)
{
    num_modules = g_staging_dirty ? 0 : g_current_num_modules;
    return currentModules();
}

// The largest stored configuration: header + MAX_MODULES records of a type
// byte plus the longest payload (a full matrix; a gauge is 14 bytes).
static_assert(EEPROM_INPUTS_ADDR + MAX_MODULES * (1 + 2 + MAX_MATRIX_PINS) <= EEPROM_SERIAL_ADDR,
    "configuration would overlap the device serial");

static_assert(EEPROM_SERIAL_CHECK_ADDR < 500, "device serial must stay below the reserved bytes 500..504");
#ifdef EEPROM_SIZE
static_assert(EEPROM_SERIAL_CHECK_ADDR < EEPROM_SIZE, "device serial must fit the emulated EEPROM");
#endif

// CRC-8 (poly 0x07) seeded so that bytes left by an earlier sketch, all 0x00
// or all 0xFF, never pass.
static uint8_t serialCheck(uint32_t serial)
{
    uint8_t crc = EEPROM_SERIAL_CHECK_SEED;
    for (uint8_t i = 0; i < 4; i++) {
        crc ^= (uint8_t)(serial >> (8 * i));
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

// A serial whose EEPROM write did not stick (worn cell, ESP32 commit
// failure) stays the same until reboot instead of changing, and being
// written again, on every request.
static uint32_t g_unstored_serial = 0;

uint32_t makeSerial(uint32_t seed, uint32_t now_us)
{
    // murmur3 finalizer over both inputs: every input bit moves every output bit.
    uint32_t h = seed ^ (now_us * 0x9E3779B1u);
    h ^= h >> 16;
    h *= 0x85EBCA6Bu;
    h ^= h >> 13;
    h *= 0xC2B2AE35u;
    h ^= h >> 16;
    if (h == 0 || h == 0xFFFFFFFFu) h = 0x00C0FFEEu ^ seed;
    if (h == 0 || h == 0xFFFFFFFFu) h = 1;
    return h;
}

uint32_t getDeviceSerial(uint32_t seed)
{
    uint32_t serial = 0;
    uint8_t check = 0;
    eeprom_get(EEPROM_SERIAL_ADDR, serial);
    eeprom_get(EEPROM_SERIAL_CHECK_ADDR, check);
    if (serial != 0 && serial != 0xFFFFFFFFu && check == serialCheck(serial)) {
        return serial;
    }
    if (g_unstored_serial != 0) return g_unstored_serial;

    serial = makeSerial(seed, micros());
#if defined(EEPROM_NEEDS_COMMIT) || defined(EEPROM_USE_DUE_FLASH)
    GaugeScheduler::suspend();
#endif
    // Check byte last: a write cut short reads as "no serial" and is made again.
    eeprom_put(EEPROM_SERIAL_ADDR, serial);
    eeprom_put(EEPROM_SERIAL_CHECK_ADDR, serialCheck(serial));
    // On ESP32 the read-back below sees the RAM cache, so only the commit's
    // result tells whether the flash write worked.
    bool committed = eeprom_commit();
#if defined(EEPROM_NEEDS_COMMIT) || defined(EEPROM_USE_DUE_FLASH)
    GaugeScheduler::resume();
#endif
    uint32_t stored = 0;
    eeprom_get(EEPROM_SERIAL_ADDR, stored);
    eeprom_get(EEPROM_SERIAL_CHECK_ADDR, check);
    if (!committed || stored != serial || check != serialCheck(serial)) g_unstored_serial = serial;
    return serial;
}

} // namespace ConfigManager
