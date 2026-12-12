#pragma once
// Sleep / wake handling. There is no power switch: the TX sleeps after
// inactivity (or from the menu / on a critical battery) and wakes on a button.
#include <Arduino.h>

namespace Power {
void        beginEarly();            // very first call in setup(): release pad holds, read wake cause
bool        wokeFromSleep();
bool        usesDeepSleep();         // resolved SLEEP_STRATEGY
const char* wakeButtonsText();       // e.g. "any button" or "UP DOWN LEFT J1 J2"
// Puts peripherals into their lowest-power state and sleeps. Never returns:
// after wake-up the ESP32 reboots (deep sleep always does; light sleep restarts).
[[noreturn]] void sleepNow();
}
