#pragma once
// Buttons (debounce, long press, auto-repeat, event queue) and analog inputs
// (oversampling, filtering, calibration, deadband, expo, reverse).
#include <Arduino.h>
#include "config.h"
#include "protocol.h"

enum ButtonEventType : uint8_t { BEV_PRESS, BEV_RELEASE, BEV_LONG, BEV_REPEAT };

struct ButtonEvent {
  uint8_t button;   // ButtonId
  uint8_t type;     // ButtonEventType
};

namespace Inputs {
void     begin();
// --- control task -------------------------------------------------------------
void     scanButtons(uint32_t nowMs);
void     sampleAnalog();
void     computeChannels(uint16_t out[RC_NUM_CHANNELS]);
void     trackActivity(const uint16_t ch[RC_NUM_CHANNELS], uint32_t nowMs, bool driving);
uint8_t  takeButtons();                // for one packet: buttons down now or pressed since the last call
// --- any task -----------------------------------------------------------------
uint8_t  buttonMask();                 // debounced, held-at-boot buttons masked out
bool     anyButtonDown();              // raw debounced state (for sleep entry)
uint16_t raw(uint8_t channel);         // filtered ADC counts 0..4095
bool     popEvent(ButtonEvent& ev, uint32_t waitMs);
void     ignoreUntilReleased();        // swallow presses currently held (leaving the menu)
void     noteActivity();
uint32_t lastActivityMs();
const char* buttonName(uint8_t id);
const char* channelName(uint8_t ch);
}  // namespace Inputs
