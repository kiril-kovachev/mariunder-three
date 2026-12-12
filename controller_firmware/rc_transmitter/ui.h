#pragma once
// OLED user interface: status screen, menu system, calibration wizard,
// input test, info pages, toasts and the auto-sleep countdown.
#include <Arduino.h>

namespace UI {
void begin();                                   // display init + splash (setup)
void loop();                                    // Arduino loop(): events, rendering, sleep
bool menuActive();                              // control task: send HOLD packets, not inputs
void toast(const char* msg, uint16_t ms = 1800); // any task
}

// Set by the UI right before sleeping so the control task stops touching pins.
extern volatile bool g_controlPaused;
