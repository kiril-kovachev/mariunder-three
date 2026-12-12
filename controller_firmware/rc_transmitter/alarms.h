#pragma once
// Repeating alarms (signal lost, TX / model battery) and the link status LED.
#include <Arduino.h>

namespace Alarms {
void begin();
void tick(uint32_t nowMs);        // control task, ~10 Hz
bool txBattLow();
bool txBattCritical();
bool modelBattLow();
bool shutdownRequested();         // TX battery critical for too long
}
