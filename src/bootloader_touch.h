#pragma once

#include <stdint.h>

// Finishes the "1200-baud touch" that sends a native-USB AVR board (Pro Micro,
// Leonardo, Micro) to its bootloader for an upload.
//
// When the host closes the port after opening it at 1200 baud, the Arduino
// core's USB interrupt writes a key at RAM address 0x0800 and lets the
// watchdog reset the chip 120 ms later; the bootloader stays in upload mode
// only if it finds the key. Older Caterina bootloaders (SparkFun Pro Micro and
// most clones) look only at 0x0800, which is ordinary RAM to the firmware: with
// about six or more inputs configured the modules on the heap cover it, the
// main loop overwrites the key before the reset, and the board restarts into
// the firmware, so an upload needs the reset button.
//
// Two guards, both no-ops on boards without native USB:
// - reserveKey() parks a 2-byte heap block at 0x0800 before anything else is
//   allocated, so no module lives there: the key survives, and the core's
//   write of the key cannot corrupt a live object either.
// - poll() sees the request from the main loop, writes the key at both places
//   bootloaders look (0x0800 and RAMEND-1) with interrupts off so nothing can
//   overwrite it, and resets at once. It covers a firmware whose static data
//   ever grows past 0x0800, where no block can be reserved.
namespace BootloaderTouch {

// The line must stay at 1200 baud with DTR off this long, so a host that
// passes through that state while opening the port does not reset the board
// (the core cancels its own reset when DTR comes back). Well inside the
// core's 120 ms.
constexpr uint8_t HOLD_MS = 10;
constexpr uint32_t TOUCH_BAUD = 1200;

// Hardware-free part, for the native tests.
class Detector {
public:
    Detector()
        : since_ms_(0)
        , seen_(false)
    {
    }

    // Returns true when the bootloader is to be entered now.
    bool update(uint32_t baud, bool dtr, unsigned long now_ms);

private:
    unsigned long since_ms_;
    bool seen_;
};

// Call first in setup(), before any heap allocation.
void reserveKey();

// Call from loop(). Does not return when the touch is seen.
void poll();

} // namespace BootloaderTouch
