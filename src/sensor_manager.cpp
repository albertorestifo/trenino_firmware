#include "sensor_manager.h"
#include "gauge_module.h"
#include "mt6701_module.h"
#include <new>

namespace ModuleManager {

// Array of module pointers
static Modules::IModule* g_modules[MAX_MODULES];
static uint8_t g_module_count = 0;

// Index for round-robin reading retrieval
static uint8_t g_next_reading_index = 0;

// Init-error list, populated by applyConfiguration, drained by getInitErrors
static InitError g_init_errors[MAX_MODULES];
static uint8_t g_init_error_count = 0;

void init()
{
    // Clear all modules
    for (uint8_t i = 0; i < MAX_MODULES; i++) {
        if (g_modules[i] != nullptr) {
            delete g_modules[i];
            g_modules[i] = nullptr;
        }
    }
    g_module_count = 0;
    g_next_reading_index = 0;
}

bool applyConfiguration(const ConfigManager::ModuleConfig* modules, uint8_t module_count)
{
    // Clear existing modules
    for (uint8_t i = 0; i < MAX_MODULES; i++) {
        if (g_modules[i] != nullptr) {
            delete g_modules[i];
            g_modules[i] = nullptr;
        }
    }
    g_module_count = 0;
    g_next_reading_index = 0;
    g_init_error_count = 0;

    // Validate module count
    if (module_count > MAX_MODULES) {
        return false;
    }

    // Create modules based on configuration
    for (uint8_t i = 0; i < module_count; i++) {
        const ConfigManager::ModuleConfig& config = modules[i];

        Modules::IModule* module = nullptr;

        // Create module based on input type
        switch (config.module_type) {
        case Protocol::MODULE_TYPE_ANALOG:
            module = new (std::nothrow) Modules::AnalogSensor(config.analog.pin, config.analog.hysteresis, config.analog.smoothing);
            break;

        case Protocol::MODULE_TYPE_BUTTON:
            module = new (std::nothrow) Modules::ButtonSensor(config.button.pin, config.button.debounce);
            break;

        case Protocol::MODULE_TYPE_MATRIX:
            module = new (std::nothrow) Modules::MatrixSensor(
                config.matrix.num_row_pins,
                config.matrix.num_col_pins,
                config.matrix.pins, // row pins
                config.matrix.pins + config.matrix.num_row_pins); // col pins
            break;

        case Protocol::MODULE_TYPE_HT16K33:
            module = new (std::nothrow) Modules::HT16K33Module(
                config.ht16k33.i2c_address,
                config.ht16k33.brightness,
                config.ht16k33.num_digits);
            break;

        case Protocol::MODULE_TYPE_GAUGE:
            module = new (std::nothrow) Modules::GaugeModule(config.gauge);
            break;

        case Protocol::MODULE_TYPE_MT6701:
            module = new (std::nothrow) Modules::MT6701Module(
                config.mt6701.i2c_address,
                config.mt6701.pin,
                config.mt6701.hysteresis,
                config.mt6701.smoothing);
            break;

        default:
            // Unknown module type - skip
            continue;
        }

        if (module == nullptr) {
            // Out of memory. Plain `new` would run the constructor at address
            // 0 (the compiler assumes it cannot fail) and wreck the registers.
            if (g_init_error_count < MAX_MODULES) {
                InitError err;
                err.type = (Modules::ModuleType)config.module_type;
                err.i2c_address = 0;
                err.pin = 0;
                err.error_code = 0; // init_failed
                g_init_errors[g_init_error_count++] = err;
            }
            continue;
        }

        {
            bool ok = module->begin();

            if (!ok && g_init_error_count < MAX_MODULES) {
                InitError err;
                err.type = module->getType();
                err.i2c_address = module->getI2CAddress();
                err.pin = module->getPin();
                err.error_code = 0; // init_failed
                g_init_errors[g_init_error_count++] = err;
            }

            g_modules[g_module_count++] = module;
        }
    }

    return true;
}

void scan()
{
    // Scan all active modules
    for (uint8_t i = 0; i < g_module_count; i++) {
        if (g_modules[i] != nullptr) {
            g_modules[i]->scan();
        }
    }
}

bool getNextReading(Modules::Reading& reading)
{
    // Check all modules starting from the next index (round-robin)
    for (uint8_t i = 0; i < g_module_count; i++) {
        uint8_t index = (g_next_reading_index + i) % g_module_count;

        if (g_modules[index] != nullptr) {
            Modules::Reading r = g_modules[index]->getReading();
            if (r.has_value) {
                reading = r;
                // Move to next module for next call
                g_next_reading_index = (index + 1) % g_module_count;
                return true;
            }
        }
    }

    return false; // No readings available
}

void resendState()
{
    for (uint8_t i = 0; i < g_module_count; i++) {
        if (g_modules[i] != nullptr) g_modules[i]->resendState();
    }
}

bool getNextRawSample(Modules::Reading& sample)
{
    // At most one per module per scan, so no round-robin is needed.
    for (uint8_t i = 0; i < g_module_count; i++) {
        if (g_modules[i] != nullptr && g_modules[i]->getRawSample(sample)) {
            return true;
        }
    }
    return false;
}

bool getNextFault(uint8_t& cursor, uint8_t& pin, uint8_t& code, bool repeat)
{
    while (cursor < g_module_count) {
        Modules::IModule* module = g_modules[cursor++];
        if (module != nullptr && module->takeFault(code, repeat)) {
            pin = module->getPin();
            return true;
        }
    }
    return false;
}

Modules::IModule* getModuleByPin(uint8_t pin)
{
    for (uint8_t i = 0; i < g_module_count; i++) {
        if (g_modules[i] != nullptr && g_modules[i]->getPin() == pin) {
            return g_modules[i];
        }
    }
    return nullptr;
}

bool setRawStream(uint8_t pin, bool enable)
{
    for (uint8_t i = 0; i < g_module_count; i++) {
        if (g_modules[i] != nullptr && g_modules[i]->getPin() == pin && g_modules[i]->setRawStream(enable)) {
            return true;
        }
    }
    return false;
}

Modules::IModule* getModuleByI2CAddress(uint8_t address)
{
    if (address == 0) {
        return nullptr; // 0 means "no I2C address" — never match
    }
    for (uint8_t i = 0; i < g_module_count; i++) {
        if (g_modules[i] != nullptr && g_modules[i]->getI2CAddress() == address) {
            return g_modules[i];
        }
    }
    return nullptr;
}

uint8_t getInitErrors(InitError* out, uint8_t max_count)
{
    uint8_t copied = (g_init_error_count < max_count) ? g_init_error_count : max_count;
    for (uint8_t i = 0; i < copied; i++) {
        out[i] = g_init_errors[i];
    }
    g_init_error_count = 0;
    return copied;
}

#ifdef UNIT_TEST
void testInjectInitError(const InitError& err)
{
    if (g_init_error_count < MAX_MODULES) {
        g_init_errors[g_init_error_count++] = err;
    }
}
#endif

} // namespace ModuleManager
