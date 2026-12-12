// Define mock EEPROM storage first (before including EEPROM.h)
#include <stdint.h>
#include <string.h>
uint8_t mock_eeprom_storage[1024];

#include "../../src/device_info.h"
#include "../EEPROM.h"

// Define EEPROM instance
EEPROMClass EEPROM;

// Mock Arduino functions
static unsigned long mock_millis_value = 0;
unsigned long millis()
{
    return mock_millis_value;
}

void pinMode(uint8_t pin, uint8_t mode)
{
    // Stub - not used in config_manager tests
}

int analogRead(uint8_t pin)
{
    // Stub - not used in config_manager tests
    return 0;
}

static unsigned long mock_micros_value = 0;
unsigned long micros()
{
    return mock_micros_value;
}

// Include config_manager implementation after mocks are defined
#include "../../src/config_manager.cpp"
#include <unity.h>

void setUp()
{
    // Clear mock EEPROM
    for (int i = 0; i < 1024; i++) {
        mock_eeprom_storage[i] = 0xFF;
    }
}

void tearDown()
{
    // Nothing to clean up
}

// Test that storeToEEPROM writes the device version
void test_store_writes_version()
{
    ConfigManager::ModuleConfig modules[2];
    modules[0].module_type = Protocol::MODULE_TYPE_ANALOG;
    modules[0].analog.pin = 14;
    modules[1].module_type = Protocol::MODULE_TYPE_ANALOG;
    modules[1].analog.pin = 15;
    modules[1].analog.hysteresis = 8;
    modules[1].analog.smoothing = 6;

    uint32_t config_id = 12345;

    ConfigManager::storeToEEPROM(config_id, modules, 2);

    // Verify magic number
    uint32_t magic;
    EEPROM.get(ConfigManager::EEPROM_MAGIC_ADDR, magic);
    TEST_ASSERT_EQUAL_UINT32(ConfigManager::EEPROM_MAGIC, magic);

    // Verify EEPROM format version
    uint8_t version;
    EEPROM.get(ConfigManager::EEPROM_VERSION_ADDR, version);
    TEST_ASSERT_EQUAL_UINT8(EEPROM_FORMAT_VERSION, version);

    // Verify config_id
    uint32_t stored_config_id;
    EEPROM.get(ConfigManager::EEPROM_CONFIG_ID_ADDR, stored_config_id);
    TEST_ASSERT_EQUAL_UINT32(config_id, stored_config_id);

    // Verify number of modules
    uint8_t num_modules;
    EEPROM.get(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);
    TEST_ASSERT_EQUAL_UINT8(2, num_modules);
}

// Test that loadFromEEPROM succeeds with matching version
void test_load_succeeds_with_matching_version()
{
    // Store a valid configuration
    ConfigManager::ModuleConfig modules[1];
    modules[0].module_type = Protocol::MODULE_TYPE_ANALOG;
    modules[0].analog.pin = 14;
    modules[0].analog.hysteresis = 12;
    modules[0].analog.smoothing = 2;

    uint32_t config_id = 54321;
    ConfigManager::storeToEEPROM(config_id, modules, 1);

    // Load it back
    bool result = ConfigManager::loadFromEEPROM();
    TEST_ASSERT_TRUE(result);

    // Verify loaded config_id
    TEST_ASSERT_EQUAL_UINT32(config_id, ConfigManager::getCurrentConfigId());

    // Verify loaded modules
    uint8_t num_modules = 0;
    const ConfigManager::ModuleConfig* loaded = ConfigManager::getCurrentConfig(num_modules);
    TEST_ASSERT_EQUAL_UINT8(1, num_modules);
    TEST_ASSERT_EQUAL_UINT8(Protocol::MODULE_TYPE_ANALOG, loaded[0].module_type);
    TEST_ASSERT_EQUAL_UINT8(14, loaded[0].analog.pin);
    TEST_ASSERT_EQUAL_UINT8(12, loaded[0].analog.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(2, loaded[0].analog.smoothing);

    // Format 6 analog record: [type][pin][hysteresis][smoothing]
    const uint8_t expected[] = { Protocol::MODULE_TYPE_ANALOG, 14, 12, 2 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, &mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR], sizeof(expected));
}

// Test that loadFromEEPROM fails and clears EEPROM with mismatched version
void test_load_fails_with_mismatched_version()
{
    // Manually write EEPROM with wrong version
    EEPROM.put(ConfigManager::EEPROM_MAGIC_ADDR, ConfigManager::EEPROM_MAGIC);
    uint8_t wrong_version = EEPROM_FORMAT_VERSION + 1;
    EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, wrong_version);
    uint32_t config_id = 99999;
    EEPROM.put(ConfigManager::EEPROM_CONFIG_ID_ADDR, config_id);
    uint8_t num_modules = 1;
    EEPROM.put(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);

    // Try to load - should fail
    bool result = ConfigManager::loadFromEEPROM();
    TEST_ASSERT_FALSE(result);

    // Verify magic number was cleared
    uint32_t magic;
    EEPROM.get(ConfigManager::EEPROM_MAGIC_ADDR, magic);
    TEST_ASSERT_EQUAL_UINT32(0, magic);
}

// Test that loadFromEEPROM fails with no magic number
void test_load_fails_with_no_magic()
{
    // EEPROM is already cleared in setUp
    bool result = ConfigManager::loadFromEEPROM();
    TEST_ASSERT_FALSE(result);
}

// Test that loadFromEEPROM fails with invalid number of inputs
void test_load_fails_with_invalid_num_inputs()
{
    // Write valid magic and version but invalid num_inputs
    EEPROM.put(ConfigManager::EEPROM_MAGIC_ADDR, ConfigManager::EEPROM_MAGIC);
    EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, EEPROM_FORMAT_VERSION);
    uint32_t config_id = 12345;
    EEPROM.put(ConfigManager::EEPROM_CONFIG_ID_ADDR, config_id);
    uint8_t num_modules = ConfigManager::MAX_MODULES + 1;
    EEPROM.put(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);

    bool result = ConfigManager::loadFromEEPROM();
    TEST_ASSERT_FALSE(result);

    // Another out-of-range count must also fail.
    num_modules = 255;
    EEPROM.put(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);

    result = ConfigManager::loadFromEEPROM();
    TEST_ASSERT_FALSE(result);
}

void test_load_rejects_wrapped_matrix_pin_count()
{
    EEPROM.put(ConfigManager::EEPROM_MAGIC_ADDR, ConfigManager::EEPROM_MAGIC);
    EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, EEPROM_FORMAT_VERSION);
    uint32_t config_id = 42;
    EEPROM.put(ConfigManager::EEPROM_CONFIG_ID_ADDR, config_id);
    uint8_t num_modules = 1;
    EEPROM.put(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);
    // Matrix with 250 + 10 pins, which wraps to 4 in a uint8_t
    const uint8_t record[] = { Protocol::MODULE_TYPE_MATRIX, 250, 10, 6, 7, 8, 9 };
    for (size_t i = 0; i < sizeof(record); i++) {
        mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + i] = record[i];
    }

    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
}

void test_empty_configuration_retains_identity_after_reboot_and_cancels_partial()
{
    ConfigManager::ModuleConfig mod; mod.module_type = Protocol::MODULE_TYPE_ANALOG; mod.analog.pin = 1;
    ConfigManager::storeToEEPROM(100,&mod,1); ConfigManager::init();
    uint8_t count = 0; ConfigManager::getCurrentConfig(count); TEST_ASSERT_EQUAL(1,count);
    ConfigManager::g_config_state.start(200,2);
    Protocol::Configure cfg; cfg.config_id = 0x12345678; cfg.module_type = 0xff; cfg.total_parts = 0; cfg.part_number = 0;
    bool complete = false, error = false;
    TEST_ASSERT_TRUE(ConfigManager::handleConfigure(cfg,complete,error));
    TEST_ASSERT_TRUE(complete); TEST_ASSERT_FALSE(error);
    TEST_ASSERT_FALSE(ConfigManager::g_config_state.isActive());
    ConfigManager::getCurrentConfig(count); TEST_ASSERT_EQUAL(0,count);
    TEST_ASSERT_EQUAL_HEX32(0x12345678,ConfigManager::getCurrentConfigId());
    ConfigManager::init(); // loads EEPROM, rather than preserving volatile globals
    ConfigManager::getCurrentConfig(count); TEST_ASSERT_EQUAL(0,count);
    TEST_ASSERT_EQUAL_HEX32(0x12345678,ConfigManager::getCurrentConfigId());
}
void test_noncanonical_empty_config_does_not_clear_modules()
{
    ConfigManager::ModuleConfig mod; ConfigManager::storeToEEPROM(100,&mod,1); ConfigManager::init();
    Protocol::Configure cfg; cfg.config_id = 200; cfg.module_type = 0xff; cfg.total_parts = 0; cfg.part_number = 1;
    bool complete = true, error = false;
    ConfigManager::handleConfigure(cfg,complete,error);
    TEST_ASSERT_FALSE(complete); TEST_ASSERT_TRUE(error);
    uint8_t count; ConfigManager::getCurrentConfig(count); TEST_ASSERT_EQUAL(1,count);
    TEST_ASSERT_EQUAL(100,ConfigManager::getCurrentConfigId());
}

static ConfigManager::ModuleConfig gaugeModule(uint8_t step)
{
    ConfigManager::ModuleConfig m;
    m.module_type = Protocol::MODULE_TYPE_GAUGE;
    m.gauge.driver = Protocol::GAUGE_DRIVER_VID6606;
    m.gauge.pins[0] = step;
    m.gauge.pins[1] = step + 1;
    m.gauge.pins[2] = 6;
    m.gauge.pins[3] = Protocol::GAUGE_NO_PIN;
    m.gauge.travel = 3780;
    m.gauge.max_speed = 4000;
    m.gauge.acceleration = 0xABCD;
    m.gauge.flags = Protocol::GAUGE_FLAG_REVERSE;
    return m;
}

static Protocol::Configure gaugePart(uint32_t id, uint8_t total, uint8_t part, uint8_t step)
{
    Protocol::Configure cfg;
    cfg.config_id = id;
    cfg.total_parts = total;
    cfg.part_number = part;
    cfg.module_type = Protocol::MODULE_TYPE_GAUGE;
    cfg.gauge = gaugeModule(step).gauge;
    return cfg;
}

void test_gauge_record_eeprom_roundtrip_is_field_by_field()
{
    ConfigManager::ModuleConfig modules[2];
    modules[0] = gaugeModule(8);
    modules[1].module_type = Protocol::MODULE_TYPE_BUTTON;
    modules[1].button.pin = 9;
    modules[1].button.debounce = 3;
    ConfigManager::storeToEEPROM(77, modules, 2);

    // 1 type byte + 12 payload bytes, little endian, then the next record.
    const uint8_t expected[] = { Protocol::MODULE_TYPE_GAUGE, 0, 8, 9, 6, 0xff,
        0xC4, 0x0E, 0xA0, 0x0F, 0xCD, 0xAB, 1, Protocol::MODULE_TYPE_BUTTON, 9, 3 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, &mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR], sizeof(expected));

    TEST_ASSERT_TRUE(ConfigManager::loadFromEEPROM());
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* loaded = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL(2, count);
    TEST_ASSERT_EQUAL_UINT8(Protocol::MODULE_TYPE_GAUGE, loaded[0].module_type);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(modules[0].gauge.pins, loaded[0].gauge.pins, 4);
    TEST_ASSERT_EQUAL_UINT16(3780, loaded[0].gauge.travel);
    TEST_ASSERT_EQUAL_UINT16(4000, loaded[0].gauge.max_speed);
    TEST_ASSERT_EQUAL_UINT16(0xABCD, loaded[0].gauge.acceleration);
    TEST_ASSERT_EQUAL_UINT8(Protocol::GAUGE_FLAG_REVERSE, loaded[0].gauge.flags);
    TEST_ASSERT_EQUAL_UINT8(9, loaded[1].button.pin);
}

void test_mt6701_record_eeprom_roundtrip()
{
    ConfigManager::ModuleConfig modules[2];
    modules[0].module_type = Protocol::MODULE_TYPE_MT6701;
    modules[0].mt6701.i2c_address = 0x46;
    modules[0].mt6701.pin = 241;
    modules[0].mt6701.hysteresis = 24;
    modules[0].mt6701.smoothing = 6;
    modules[1].module_type = Protocol::MODULE_TYPE_BUTTON;
    modules[1].button.pin = 9;
    modules[1].button.debounce = 3;
    ConfigManager::storeToEEPROM(78, modules, 2);

    const uint8_t expected[] = { Protocol::MODULE_TYPE_MT6701, 0x46, 241, 24, 6, Protocol::MODULE_TYPE_BUTTON, 9, 3 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, &mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR], sizeof(expected));

    TEST_ASSERT_TRUE(ConfigManager::loadFromEEPROM());
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* loaded = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL(2, count);
    TEST_ASSERT_EQUAL_UINT8(0x46, loaded[0].mt6701.i2c_address);
    TEST_ASSERT_EQUAL_UINT8(241, loaded[0].mt6701.pin);
    TEST_ASSERT_EQUAL_UINT8(24, loaded[0].mt6701.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(6, loaded[0].mt6701.smoothing);
    TEST_ASSERT_EQUAL_UINT8(9, loaded[1].button.pin);

    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 1] = 0x00; // bad address
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());

    ConfigManager::storeToEEPROM(78, modules, 2);
    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 4] = 7; // smoothing out of range
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
}

void test_load_rejects_bad_analog_filter_params()
{
    ConfigManager::ModuleConfig m;
    m.analog.pin = 14;
    ConfigManager::storeToEEPROM(5, &m, 1);
    TEST_ASSERT_TRUE(ConfigManager::loadFromEEPROM());
    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 2] = 0; // hysteresis 0
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
}

// Writes a format 5 image: analog [pin][sensitivity], MT6701 [addr][pin][sensitivity].
static void writeFormat5Image(uint32_t config_id)
{
    EEPROM.put(ConfigManager::EEPROM_MAGIC_ADDR, ConfigManager::EEPROM_MAGIC);
    uint8_t version = 5;
    EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, version);
    EEPROM.put(ConfigManager::EEPROM_CONFIG_ID_ADDR, config_id);
    uint8_t num_modules = 4;
    EEPROM.put(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);
    const uint8_t records[] = {
        Protocol::MODULE_TYPE_ANALOG, 14, 9,
        Protocol::MODULE_TYPE_MT6701, 0x46, 241, 10,
        Protocol::MODULE_TYPE_BUTTON, 7, 3,
        Protocol::MODULE_TYPE_ANALOG, 15, 0,
    };
    for (size_t i = 0; i < sizeof(records); i++) {
        mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + i] = records[i];
    }
}

void test_format5_image_is_converted_in_place()
{
    writeFormat5Image(0xCAFE0005);

    ConfigManager::init();
    TEST_ASSERT_EQUAL_HEX32(0xCAFE0005, ConfigManager::getCurrentConfigId());
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* loaded = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL_UINT8(4, count);
    TEST_ASSERT_EQUAL_UINT8(Protocol::MODULE_TYPE_ANALOG, loaded[0].module_type);
    TEST_ASSERT_EQUAL_UINT8(14, loaded[0].analog.pin);
    TEST_ASSERT_EQUAL_UINT8(3, loaded[0].analog.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(5, loaded[0].analog.smoothing);
    TEST_ASSERT_EQUAL_UINT8(0x46, loaded[1].mt6701.i2c_address);
    TEST_ASSERT_EQUAL_UINT8(241, loaded[1].mt6701.pin);
    TEST_ASSERT_EQUAL_UINT8(3, loaded[1].mt6701.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(5, loaded[1].mt6701.smoothing);
    TEST_ASSERT_EQUAL_UINT8(7, loaded[2].button.pin);
    TEST_ASSERT_EQUAL_UINT8(3, loaded[2].button.debounce);
    TEST_ASSERT_EQUAL_UINT8(15, loaded[3].analog.pin);

    // Rewritten as format 6 with the same config_id.
    uint8_t version = 0;
    EEPROM.get(ConfigManager::EEPROM_VERSION_ADDR, version);
    TEST_ASSERT_EQUAL_UINT8(6, version);
    TEST_ASSERT_EQUAL_UINT8(EEPROM_FORMAT_VERSION, version);
    uint32_t magic = 0;
    EEPROM.get(ConfigManager::EEPROM_MAGIC_ADDR, magic);
    TEST_ASSERT_EQUAL_HEX32(ConfigManager::EEPROM_MAGIC, magic);
    uint32_t stored_id = 0;
    EEPROM.get(ConfigManager::EEPROM_CONFIG_ID_ADDR, stored_id);
    TEST_ASSERT_EQUAL_HEX32(0xCAFE0005, stored_id);
    const uint8_t expected[] = {
        Protocol::MODULE_TYPE_ANALOG, 14, 3, 5,
        Protocol::MODULE_TYPE_MT6701, 0x46, 241, 3, 5,
        Protocol::MODULE_TYPE_BUTTON, 7, 3,
        Protocol::MODULE_TYPE_ANALOG, 15, 3, 5,
    };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, &mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR], sizeof(expected));

    // The next boot reads it as format 6.
    ConfigManager::init();
    TEST_ASSERT_EQUAL_HEX32(0xCAFE0005, ConfigManager::getCurrentConfigId());
    ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL_UINT8(4, count);
}

// A reset at any point of the conversion must leave either the old image (which
// converts on the next boot), the finished one, or none: never a wrong
// configuration under the same config_id. Two analog inputs on pins 0 and 1
// with sensitivity 5 are the bad case: half converted, their bytes read as a
// valid analog input followed by a button.
void test_interrupted_format5_conversion_never_loads_a_wrong_config()
{
    bool finished = false;
    for (long budget = 0; budget < 200 && !finished; budget++) {
        setUp();
        EEPROM.put(ConfigManager::EEPROM_MAGIC_ADDR, ConfigManager::EEPROM_MAGIC);
        uint8_t version = 5;
        EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, version);
        uint32_t config_id = 0xCAFE0005;
        EEPROM.put(ConfigManager::EEPROM_CONFIG_ID_ADDR, config_id);
        uint8_t num_modules = 2;
        EEPROM.put(ConfigManager::EEPROM_NUM_INPUTS_ADDR, num_modules);
        const uint8_t records[] = {
            Protocol::MODULE_TYPE_ANALOG, 0, 5,
            Protocol::MODULE_TYPE_ANALOG, 1, 5,
        };
        for (size_t i = 0; i < sizeof(records); i++) {
            mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + i] = records[i];
        }

        mock_eeprom_write_budget() = budget;
        ConfigManager::init(); // the reset happens somewhere in here
        finished = mock_eeprom_write_budget() > 0;
        mock_eeprom_write_budget() = -1;

        ConfigManager::init(); // next boot
        uint8_t count = 0;
        const ConfigManager::ModuleConfig* loaded = ConfigManager::getCurrentConfig(count);
        if (ConfigManager::getCurrentConfigId() == 0xCAFE0005) {
            TEST_ASSERT_EQUAL_UINT8(2, count);
            for (uint8_t i = 0; i < 2; i++) {
                TEST_ASSERT_EQUAL_UINT8(Protocol::MODULE_TYPE_ANALOG, loaded[i].module_type);
                TEST_ASSERT_EQUAL_UINT8(i, loaded[i].analog.pin);
                TEST_ASSERT_EQUAL_UINT8(3, loaded[i].analog.hysteresis);
                TEST_ASSERT_EQUAL_UINT8(5, loaded[i].analog.smoothing);
            }
        } else {
            TEST_ASSERT_EQUAL_UINT8(0, count);
        }
    }
    TEST_ASSERT_TRUE(finished);
}

void test_corrupt_format5_image_is_not_converted()
{
    writeFormat5Image(77);
    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 4] = 0x00; // bad MT6701 address
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
    uint8_t version = 0;
    EEPROM.get(ConfigManager::EEPROM_VERSION_ADDR, version);
    TEST_ASSERT_EQUAL_UINT8(5, version);
}

void test_format4_image_is_invalidated()
{
    writeFormat5Image(77);
    uint8_t version = 4;
    EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, version);
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
    uint32_t magic = 1;
    EEPROM.get(ConfigManager::EEPROM_MAGIC_ADDR, magic);
    TEST_ASSERT_EQUAL_UINT32(0, magic);
}

static bool configureOne(const Protocol::Configure& cfg)
{
    ConfigManager::g_config_state.reset();
    bool complete = false;
    bool error = false;
    ConfigManager::handleConfigure(cfg, complete, error);
    return complete && !error;
}

// One part of every module type, sent out of order with a repeat, must store
// the exact byte layout of EEPROM format 6 and load back unchanged.
static Protocol::Configure part(uint8_t n, uint8_t type)
{
    Protocol::Configure cfg;
    cfg.config_id = 0x0A0B0C0D;
    cfg.total_parts = 6;
    cfg.part_number = n;
    cfg.module_type = type;
    return cfg;
}

void test_every_module_type_stores_exact_layout_and_loads_back()
{
    Protocol::Configure parts[6];
    parts[0] = part(0, Protocol::MODULE_TYPE_ANALOG);
    parts[0].analog.pin = 14; parts[0].analog.hysteresis = 9; parts[0].analog.smoothing = 4;
    parts[1] = part(1, Protocol::MODULE_TYPE_BUTTON);
    parts[1].button.pin = 2; parts[1].button.debounce = 7;
    parts[2] = part(2, Protocol::MODULE_TYPE_MATRIX);
    parts[2].matrix.num_row_pins = 2; parts[2].matrix.num_col_pins = 3;
    for (uint8_t i = 0; i < 5; i++) parts[2].matrix.pins[i] = 20 + i;
    parts[2].matrix.pins[5] = 99; // beyond the pin count: never stored
    parts[3] = part(3, Protocol::MODULE_TYPE_HT16K33);
    parts[3].ht16k33.i2c_address = 0x70; parts[3].ht16k33.brightness = 8; parts[3].ht16k33.num_digits = 4;
    parts[4] = gaugePart(0x0A0B0C0D, 6, 4, 3);
    parts[5] = part(5, Protocol::MODULE_TYPE_MT6701);
    parts[5].mt6701.i2c_address = 0x06; parts[5].mt6701.pin = 40; parts[5].mt6701.hysteresis = 2; parts[5].mt6701.smoothing = 1;

    ConfigManager::g_config_state.reset();
    const uint8_t order[] = { 5, 2, 0, 2, 4, 1, 3 };
    bool complete = false;
    bool error = false;
    for (uint8_t i = 0; i < sizeof(order); i++) {
        TEST_ASSERT_FALSE(complete);
        ConfigManager::handleConfigure(parts[order[i]], complete, error);
        TEST_ASSERT_FALSE(error);
    }
    TEST_ASSERT_TRUE(complete);

    const uint8_t expected[] = {
        Protocol::MODULE_TYPE_ANALOG, 14, 9, 4,
        Protocol::MODULE_TYPE_BUTTON, 2, 7,
        Protocol::MODULE_TYPE_MATRIX, 2, 3, 20, 21, 22, 23, 24,
        Protocol::MODULE_TYPE_HT16K33, 0x70, 8, 4,
        Protocol::MODULE_TYPE_GAUGE, 0, 3, 4, 6, 0xFF, 0xC4, 0x0E, 0xA0, 0x0F, 0xCD, 0xAB, 1,
        Protocol::MODULE_TYPE_MT6701, 0x06, 40, 2, 1,
        0xFF, // untouched
    };
    TEST_ASSERT_EQUAL_UINT8(6, mock_eeprom_storage[ConfigManager::EEPROM_NUM_INPUTS_ADDR]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, &mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR], sizeof(expected));

    // Reboot: the stored image must load back to the same configuration
    ConfigManager::init();
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* m = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL_UINT8(6, count);
    TEST_ASSERT_EQUAL_HEX32(0x0A0B0C0D, ConfigManager::getCurrentConfigId());
    TEST_ASSERT_EQUAL_UINT8(14, m[0].analog.pin);
    TEST_ASSERT_EQUAL_UINT8(9, m[0].analog.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(4, m[0].analog.smoothing);
    TEST_ASSERT_EQUAL_UINT8(2, m[1].button.pin);
    TEST_ASSERT_EQUAL_UINT8(7, m[1].button.debounce);
    TEST_ASSERT_EQUAL_UINT8(2, m[2].matrix.num_row_pins);
    TEST_ASSERT_EQUAL_UINT8(3, m[2].matrix.num_col_pins);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(parts[2].matrix.pins, m[2].matrix.pins, 5);
    TEST_ASSERT_EQUAL_UINT8(0x70, m[3].ht16k33.i2c_address);
    TEST_ASSERT_EQUAL_UINT8(8, m[3].ht16k33.brightness);
    TEST_ASSERT_EQUAL_UINT8(4, m[3].ht16k33.num_digits);
    TEST_ASSERT_EQUAL_UINT8(Protocol::MODULE_TYPE_GAUGE, m[4].module_type);
    TEST_ASSERT_EQUAL_UINT16(3780, m[4].gauge.travel);
    TEST_ASSERT_EQUAL_UINT16(0xABCD, m[4].gauge.acceleration);
    TEST_ASSERT_EQUAL_UINT8(0x06, m[5].mt6701.i2c_address);
    TEST_ASSERT_EQUAL_UINT8(40, m[5].mt6701.pin);
    TEST_ASSERT_EQUAL_UINT8(2, m[5].mt6701.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(1, m[5].mt6701.smoothing);
}

// A part rejected mid-way leaves the stored configuration intact
void test_rejected_configure_keeps_stored_configuration()
{
    ConfigManager::g_config_state.reset();
    Protocol::Configure ok = part(0, Protocol::MODULE_TYPE_BUTTON);
    ok.total_parts = 1; ok.config_id = 11; ok.button.pin = 5; ok.button.debounce = 3;
    TEST_ASSERT_TRUE(configureOne(ok));
    uint8_t before[64];
    memcpy(before, mock_eeprom_storage, sizeof(before));

    Protocol::Configure first = part(0, Protocol::MODULE_TYPE_ANALOG);
    first.config_id = 12; first.total_parts = 2; first.analog.pin = 1;
    Protocol::Configure bad = part(1, Protocol::MODULE_TYPE_ANALOG);
    bad.config_id = 12; bad.total_parts = 2; bad.analog.hysteresis = 0;
    bool complete = false, error = false;
    ConfigManager::handleConfigure(first, complete, error);
    TEST_ASSERT_FALSE(error);
    ConfigManager::handleConfigure(bad, complete, error);
    TEST_ASSERT_TRUE(error);
    TEST_ASSERT_FALSE(complete);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(before, mock_eeprom_storage, sizeof(before));
    TEST_ASSERT_EQUAL_UINT32(11, ConfigManager::getCurrentConfigId());
    // The aborted Configure wrote into the shared array: no stale mix is exposed
    uint8_t count_after_abort = 99;
    ConfigManager::getCurrentConfig(count_after_abort);
    TEST_ASSERT_EQUAL_UINT8(0, count_after_abort);

    ConfigManager::init(); // reboot restores it in RAM too
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* m = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL_UINT8(1, count);
    TEST_ASSERT_EQUAL_UINT8(Protocol::MODULE_TYPE_BUTTON, m[0].module_type);
    TEST_ASSERT_EQUAL_UINT8(5, m[0].button.pin);
}

void test_configure_validates_analog_filter_params()
{
    Protocol::Configure cfg;
    cfg.config_id = 600; cfg.total_parts = 1; cfg.part_number = 0;
    cfg.module_type = Protocol::MODULE_TYPE_ANALOG;
    cfg.analog.pin = 14;

    cfg.analog.hysteresis = 0; cfg.analog.smoothing = 5;
    TEST_ASSERT_FALSE(configureOne(cfg));
    cfg.analog.hysteresis = 65;
    TEST_ASSERT_FALSE(configureOne(cfg));
    cfg.analog.hysteresis = 3; cfg.analog.smoothing = 7;
    TEST_ASSERT_FALSE(configureOne(cfg));

    cfg.analog.hysteresis = 64; cfg.analog.smoothing = 6;
    TEST_ASSERT_TRUE(configureOne(cfg));
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* cur = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL_UINT8(64, cur[0].analog.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(6, cur[0].analog.smoothing);

    cfg.analog.hysteresis = 1; cfg.analog.smoothing = 0;
    TEST_ASSERT_TRUE(configureOne(cfg));
}

void test_legacy_analog_configure_stores_defaults()
{
    const uint8_t wire[] = { Protocol::MESSAGE_TYPE_CONFIGURE, 0x58, 0x02, 0, 0, 1, 0, Protocol::MODULE_TYPE_ANALOG, 14, 10 };
    Protocol::Configure cfg;
    TEST_ASSERT_TRUE(cfg.decode(wire, sizeof(wire)));
    TEST_ASSERT_TRUE(configureOne(cfg));
    TEST_ASSERT_TRUE(ConfigManager::loadFromEEPROM());
    uint8_t count = 0;
    const ConfigManager::ModuleConfig* cur = ConfigManager::getCurrentConfig(count);
    TEST_ASSERT_EQUAL_UINT8(1, count);
    TEST_ASSERT_EQUAL_UINT8(14, cur[0].analog.pin);
    TEST_ASSERT_EQUAL_UINT8(3, cur[0].analog.hysteresis);
    TEST_ASSERT_EQUAL_UINT8(5, cur[0].analog.smoothing);
}

void test_configure_rejects_invalid_mt6701_part()
{
    ConfigManager::g_config_state.reset();
    Protocol::Configure cfg;
    cfg.config_id = 301; cfg.total_parts = 1; cfg.part_number = 0;
    cfg.module_type = Protocol::MODULE_TYPE_MT6701;
    cfg.mt6701.i2c_address = 0x06; cfg.mt6701.pin = 240; cfg.mt6701.hysteresis = 65; cfg.mt6701.smoothing = 5;
    bool complete = false;
    bool error = false;
    ConfigManager::handleConfigure(cfg, complete, error);
    TEST_ASSERT_TRUE(error);

    ConfigManager::g_config_state.reset();
    cfg.config_id = 302; cfg.mt6701.hysteresis = 3; cfg.mt6701.smoothing = 7;
    ConfigManager::handleConfigure(cfg, complete, error);
    TEST_ASSERT_TRUE(error);

    ConfigManager::g_config_state.reset();
    cfg.config_id = 303; cfg.mt6701.smoothing = 5;
    ConfigManager::handleConfigure(cfg, complete, error);
    TEST_ASSERT_FALSE(error);
    TEST_ASSERT_TRUE(complete);
}

void test_load_rejects_corrupt_gauge_record()
{
    ConfigManager::ModuleConfig m = gaugeModule(8);
    ConfigManager::storeToEEPROM(77, &m, 1);
    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 1] = 9; // driver 9
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());

    ConfigManager::storeToEEPROM(77, &m, 1);
    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 6] = 0; // travel 0
    mock_eeprom_storage[ConfigManager::EEPROM_INPUTS_ADDR + 7] = 0;
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
}

void test_load_rejects_more_than_max_gauges()
{
    ConfigManager::ModuleConfig m[5];
    for (uint8_t i = 0; i < 5; i++) m[i] = gaugeModule(20 + 2 * i);
    ConfigManager::storeToEEPROM(77, m, 5);
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());
    ConfigManager::storeToEEPROM(77, m, 4);
    TEST_ASSERT_TRUE(ConfigManager::loadFromEEPROM());
}

void test_configure_rejects_invalid_gauge_part()
{
    ConfigManager::g_config_state.reset();
    Protocol::Configure cfg = gaugePart(300, 1, 0, 8);
    cfg.gauge.max_speed = Protocol::GAUGE_MAX_SPEED_VID6606 + 1;
    bool complete = false;
    bool error = false;
    ConfigManager::handleConfigure(cfg, complete, error);
    TEST_ASSERT_TRUE(error);
    TEST_ASSERT_FALSE(complete);
}

void test_configure_rejects_fifth_gauge_at_completion_in_any_order()
{
    ConfigManager::g_config_state.reset();
    const uint8_t order[] = { 4, 0, 2, 2, 1, 3 }; // out of order, one repeat
    bool complete = false;
    bool error = false;
    for (uint8_t i = 0; i < sizeof(order); i++) {
        complete = error = false;
        ConfigManager::handleConfigure(gaugePart(400, 5, order[i], 20 + 2 * order[i]), complete, error);
        if (i < sizeof(order) - 1) TEST_ASSERT_FALSE(error);
    }
    TEST_ASSERT_TRUE(error);
    TEST_ASSERT_FALSE(complete);
    TEST_ASSERT_FALSE(ConfigManager::g_config_state.isActive());

    // Four gauges plus another module is fine.
    ConfigManager::g_config_state.reset();
    for (uint8_t p = 0; p < 4; p++) {
        complete = error = false;
        ConfigManager::handleConfigure(gaugePart(401, 5, p, 20 + 2 * p), complete, error);
    }
    Protocol::Configure button;
    button.config_id = 401; button.total_parts = 5; button.part_number = 4;
    button.module_type = Protocol::MODULE_TYPE_BUTTON; button.button.pin = 2; button.button.debounce = 1;
    complete = error = false;
    ConfigManager::handleConfigure(button, complete, error);
    TEST_ASSERT_FALSE(error);
    TEST_ASSERT_TRUE(complete);
}

void test_configure_rejects_gauges_sharing_pins()
{
    bool complete = false;
    bool error = false;
    // Same STEP pin on two gauges.
    ConfigManager::g_config_state.reset();
    ConfigManager::handleConfigure(gaugePart(500, 2, 0, 8), complete, error);
    ConfigManager::handleConfigure(gaugePart(500, 2, 1, 8), complete, error);
    TEST_ASSERT_TRUE(error);
    TEST_ASSERT_FALSE(complete);

    // One gauge's DIR is another's STEP.
    ConfigManager::g_config_state.reset();
    complete = error = false;
    ConfigManager::handleConfigure(gaugePart(501, 2, 0, 8), complete, error);
    ConfigManager::handleConfigure(gaugePart(501, 2, 1, 9), complete, error);
    TEST_ASSERT_TRUE(error);

    // A shared RESET_N pin (6 in gaugePart) is fine.
    ConfigManager::g_config_state.reset();
    complete = error = false;
    ConfigManager::handleConfigure(gaugePart(502, 2, 0, 8), complete, error);
    ConfigManager::handleConfigure(gaugePart(502, 2, 1, 20), complete, error);
    TEST_ASSERT_FALSE(error);
    TEST_ASSERT_TRUE(complete);

    // A RESET_N pin that is another gauge's STEP is not.
    ConfigManager::g_config_state.reset();
    complete = error = false;
    ConfigManager::handleConfigure(gaugePart(503, 2, 0, 8), complete, error);
    ConfigManager::handleConfigure(gaugePart(503, 2, 1, 6), complete, error);
    TEST_ASSERT_TRUE(error);
}

void test_shield_registration_bytes_are_left_alone()
{
    // EEPROM 500..504 held the 3.1.0 shield registration; they are reserved.
    const uint8_t old_record[] = { 0x53, 0x54, 1, 0x60, 0x9F };
    for (uint8_t i = 0; i < 5; i++) mock_eeprom_storage[500 + i] = old_record[i];
    ConfigManager::ModuleConfig m = gaugeModule(8);
    ConfigManager::storeToEEPROM(1, &m, 1);
    TEST_ASSERT_TRUE(ConfigManager::loadFromEEPROM());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(old_record, &mock_eeprom_storage[500], 5);
}

// A fresh device makes its serial once and keeps it
void test_device_serial_is_made_once_and_kept()
{
    mock_micros_value = 123456;
    uint32_t serial = ConfigManager::getDeviceSerial(0xDEADBEEF);
    TEST_ASSERT_NOT_EQUAL(0, serial);
    TEST_ASSERT_NOT_EQUAL(0xFFFFFFFFu, serial);

    mock_micros_value = 999;
    TEST_ASSERT_EQUAL_UINT32(serial, ConfigManager::getDeviceSerial(42));

    uint32_t stored;
    EEPROM.get(ConfigManager::EEPROM_SERIAL_ADDR, stored);
    TEST_ASSERT_EQUAL_UINT32(serial, stored);
}

// Storing and invalidating configurations never touches the serial
void test_device_serial_survives_configuration_changes()
{
    uint32_t serial = ConfigManager::getDeviceSerial(7);

    ConfigManager::ModuleConfig modules[ConfigManager::MAX_MODULES];
    for (uint8_t i = 0; i < ConfigManager::MAX_MODULES; i++) {
        modules[i].module_type = Protocol::MODULE_TYPE_MATRIX;
        modules[i].matrix.num_row_pins = Protocol::MAX_MATRIX_PINS / 2;
        modules[i].matrix.num_col_pins = Protocol::MAX_MATRIX_PINS / 2;
        for (uint8_t p = 0; p < Protocol::MAX_MATRIX_PINS; p++) modules[i].matrix.pins[p] = p + 2;
    }
    ConfigManager::storeToEEPROM(99, modules, ConfigManager::MAX_MODULES);
    ConfigManager::storeToEEPROM(100, nullptr, 0);

    // A format mismatch invalidates the configuration only
    EEPROM.put(ConfigManager::EEPROM_VERSION_ADDR, (uint8_t)1);
    TEST_ASSERT_FALSE(ConfigManager::loadFromEEPROM());

    TEST_ASSERT_EQUAL_UINT32(serial, ConfigManager::getDeviceSerial(8));
}

// A torn write (check byte wrong) makes a new serial
void test_device_serial_with_bad_check_is_made_again()
{
    uint32_t first = ConfigManager::getDeviceSerial(1);
    uint8_t check;
    EEPROM.get(ConfigManager::EEPROM_SERIAL_CHECK_ADDR, check);
    EEPROM.put(ConfigManager::EEPROM_SERIAL_CHECK_ADDR, (uint8_t)(check ^ 0x01));

    mock_micros_value = 5555;
    uint32_t second = ConfigManager::getDeviceSerial(2);
    TEST_ASSERT_NOT_EQUAL(first, second);
    TEST_ASSERT_EQUAL_UINT32(second, ConfigManager::getDeviceSerial(3));
}

// A stored serial is never written again
void test_device_serial_is_not_rewritten()
{
    uint32_t serial = ConfigManager::getDeviceSerial(11);
    mock_eeprom_write_budget() = 0; // any write would now be lost
    mock_micros_value = 777;
    TEST_ASSERT_EQUAL_UINT32(serial, ConfigManager::getDeviceSerial(12));
    mock_eeprom_write_budget() = -1;
}

// If the serial can't be stored, the same one is kept for this power cycle.
// Run last: the RAM fallback stays set for the rest of the process.
void test_unstorable_serial_is_kept_in_ram()
{
    mock_eeprom_write_budget() = 0;
    mock_micros_value = 31337;
    uint32_t serial = ConfigManager::getDeviceSerial(5);
    TEST_ASSERT_NOT_EQUAL(0, serial);
    mock_micros_value = 4242;
    TEST_ASSERT_EQUAL_UINT32(serial, ConfigManager::getDeviceSerial(6));
    mock_eeprom_write_budget() = -1;
}

// Different seeds or times give different serials; never 0 or all ones
void test_make_serial_mixes_inputs()
{
    TEST_ASSERT_NOT_EQUAL(ConfigManager::makeSerial(1, 0), ConfigManager::makeSerial(2, 0));
    TEST_ASSERT_NOT_EQUAL(ConfigManager::makeSerial(1, 0), ConfigManager::makeSerial(1, 4));
    for (uint32_t i = 0; i < 2000; i++) {
        uint32_t s = ConfigManager::makeSerial(i * 2654435761u, i);
        TEST_ASSERT_NOT_EQUAL(0, s);
        TEST_ASSERT_NOT_EQUAL(0xFFFFFFFFu, s);
    }
}

int main()
{
    UNITY_BEGIN();

    RUN_TEST(test_store_writes_version);
    RUN_TEST(test_load_succeeds_with_matching_version);
    RUN_TEST(test_load_fails_with_mismatched_version);
    RUN_TEST(test_load_fails_with_no_magic);
    RUN_TEST(test_load_fails_with_invalid_num_inputs);
    RUN_TEST(test_load_rejects_wrapped_matrix_pin_count);
    RUN_TEST(test_empty_configuration_retains_identity_after_reboot_and_cancels_partial);
    RUN_TEST(test_noncanonical_empty_config_does_not_clear_modules);
    RUN_TEST(test_gauge_record_eeprom_roundtrip_is_field_by_field);
    RUN_TEST(test_load_rejects_corrupt_gauge_record);
    RUN_TEST(test_load_rejects_more_than_max_gauges);
    RUN_TEST(test_configure_rejects_invalid_gauge_part);
    RUN_TEST(test_configure_rejects_fifth_gauge_at_completion_in_any_order);
    RUN_TEST(test_configure_rejects_gauges_sharing_pins);
    RUN_TEST(test_shield_registration_bytes_are_left_alone);
    RUN_TEST(test_mt6701_record_eeprom_roundtrip);
    RUN_TEST(test_configure_rejects_invalid_mt6701_part);
    RUN_TEST(test_load_rejects_bad_analog_filter_params);
    RUN_TEST(test_format5_image_is_converted_in_place);
    RUN_TEST(test_interrupted_format5_conversion_never_loads_a_wrong_config);
    RUN_TEST(test_corrupt_format5_image_is_not_converted);
    RUN_TEST(test_format4_image_is_invalidated);
    RUN_TEST(test_configure_validates_analog_filter_params);
    RUN_TEST(test_legacy_analog_configure_stores_defaults);
    RUN_TEST(test_every_module_type_stores_exact_layout_and_loads_back);
    RUN_TEST(test_rejected_configure_keeps_stored_configuration);

    RUN_TEST(test_device_serial_is_made_once_and_kept);
    RUN_TEST(test_device_serial_survives_configuration_changes);
    RUN_TEST(test_device_serial_with_bad_check_is_made_again);
    RUN_TEST(test_make_serial_mixes_inputs);
    RUN_TEST(test_device_serial_is_not_rewritten);
    RUN_TEST(test_unstorable_serial_is_kept_in_ram);
    return UNITY_END();
}
