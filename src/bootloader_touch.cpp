#include "bootloader_touch.h"

#if defined(ARDUINO_ARCH_AVR) && !defined(UNIT_TEST)
#include <Arduino.h> // defines USBCON on native-USB chips
#endif

#if defined(ARDUINO_ARCH_AVR) && defined(USBCON) && !defined(UNIT_TEST)
#include <avr/interrupt.h>
#include <stdlib.h>
#include <avr/wdt.h>
#define BOOTLOADER_TOUCH_HW 1
#endif

namespace BootloaderTouch {

bool Detector::update(uint32_t baud, bool dtr, unsigned long now_ms)
{
    if (baud != TOUCH_BAUD || dtr) {
        seen_ = false;
        return false;
    }
    if (!seen_) {
        seen_ = true;
        since_ms_ = now_ms;
        return false;
    }
    return now_ms - since_ms_ >= HOLD_MS;
}

#ifdef BOOTLOADER_TOUCH_HW

namespace {
Detector g_detector;
constexpr uint16_t BOOT_KEY = 0x7777; // MAGIC_KEY in USBCore.h
constexpr uint16_t OLD_KEY_POS = 0x0800; // Caterina before the "new LUFA" signature
} // namespace

// avr-libc's heap: the break, and where the heap starts.
extern "C" char* __brkval;
extern "C" char __heap_start;

void reserveKey()
{
    // avr-libc puts a 2-byte size in front of each block and grows the heap
    // upwards from the break, so with nothing freed yet a filler block that
    // ends at 0x07FE makes the next 2-byte block start at exactly 0x0800.
    // The filler is freed again for the modules to use; the key block is
    // kept. Cost: 4 bytes.
    uint16_t brk = (uint16_t)(__brkval ? __brkval : &__heap_start);
    const uint16_t header = 2;
    if (brk + header + 2 > OLD_KEY_POS - header) {
        // No room for a filler (or the heap is already past the key):
        // poll() is the only guard.
        return;
    }
    void* filler = malloc(OLD_KEY_POS - header - brk - header);
    void* key = malloc(2);
    if (filler) free(filler);
    if (key && (uint16_t)key != OLD_KEY_POS) free(key);
}

void poll()
{
    if (!g_detector.update(Serial.baud(), Serial.dtr(), millis())) return;

    // From here on nothing may touch RAM but this: no interrupts, no return.
    cli();
    *(volatile uint16_t*)OLD_KEY_POS = BOOT_KEY;
    // RAMEND-1 holds main()'s return address, which is never used.
    *(volatile uint16_t*)(RAMEND - 1) = BOOT_KEY;
    wdt_enable(WDTO_15MS);
    for (;;) {
    }
}

#else

void reserveKey() { }
void poll() { }

#endif

} // namespace BootloaderTouch
