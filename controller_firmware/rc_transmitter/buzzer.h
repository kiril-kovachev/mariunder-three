#pragma once
// Non-blocking active-buzzer pattern player with priorities.
#include <Arduino.h>

enum Sound : uint8_t {
  SND_NONE = 0,
  SND_CLICK,          // menu key click
  SND_CONFIRM,        // value saved
  SND_BOOT,           // power on / wake
  SND_CONNECTED,      // link established
  SND_DISCONNECTED,   // link closed
  SND_SIGNAL_LOST,    // link dropped unexpectedly
  SND_TX_BATT_LOW,
  SND_TX_BATT_CRIT,
  SND_MODEL_BATT_LOW,
  SND_BIND_OK,
  SND_ERROR,
  SND_SLEEP_WARN,
  SND_SLEEP,
  SND_COUNT
};

namespace Buzzer {
void begin();
void play(Sound s);        // thread-safe; higher/equal priority preempts
void stop();
void tick(uint32_t nowMs); // control task, every few ms
bool busy();
const char* name(Sound s);
}
