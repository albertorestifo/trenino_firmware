// Mock EEPROM.h for native testing
#pragma once

#include <stdint.h>
#include <string.h>

// Mock EEPROM storage
extern uint8_t mock_eeprom_storage[1024];

// Power-loss simulation: when not negative, the number of byte changes still
// allowed; further writes are dropped. -1 (the default) is unlimited.
inline long& mock_eeprom_write_budget()
{
    static long budget = -1;
    return budget;
}

inline void mock_eeprom_store(int idx, uint8_t val)
{
    if (mock_eeprom_storage[idx] == val) return;
    long& budget = mock_eeprom_write_budget();
    if (budget == 0) return;
    if (budget > 0) budget--;
    mock_eeprom_storage[idx] = val;
}

class EEPROMClass {
public:
    template <typename T>
    T& get(int idx, T& t) {
        uint8_t* ptr = (uint8_t*)&t;
        for (size_t i = 0; i < sizeof(T); i++) {
            *ptr++ = mock_eeprom_storage[idx++];
        }
        return t;
    }

    template <typename T>
    const T& put(int idx, const T& t) {
        const uint8_t* ptr = (const uint8_t*)&t;
        for (size_t i = 0; i < sizeof(T); i++) {
            mock_eeprom_store(idx++, *ptr++);
        }
        return t;
    }

    uint8_t read(int idx) {
        return mock_eeprom_storage[idx];
    }

    void write(int idx, uint8_t val) {
        mock_eeprom_store(idx, val);
    }

    void update(int idx, uint8_t val) {
        mock_eeprom_store(idx, val);
    }

    uint16_t length() {
        return 1024;
    }
};

extern EEPROMClass EEPROM;

