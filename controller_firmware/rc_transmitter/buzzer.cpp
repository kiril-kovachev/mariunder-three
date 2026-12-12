#include "buzzer.h"
#include "config.h"
#include "settings.h"

namespace {

// Patterns: on, off, on, off, ... durations in ms, terminated by 0.
// An active buzzer has one pitch, so sounds are told apart by rhythm.
const uint16_t P_CLICK[]       = {8, 0};
const uint16_t P_CONFIRM[]     = {35, 0};
const uint16_t P_BOOT[]        = {60, 60, 60, 0};
const uint16_t P_CONNECTED[]   = {60, 60, 60, 60, 250, 0};                  // . . -
const uint16_t P_DISCONNECTED[]= {600, 0};                                  // -----
const uint16_t P_SIGNAL_LOST[] = {120, 70, 120, 70, 120, 70, 120, 0};       // . . . .  (urgent)
const uint16_t P_TX_LOW[]      = {300, 150, 300, 0};                        // - -
const uint16_t P_TX_CRIT[]     = {90, 60, 90, 60, 90, 60, 90, 60, 90, 60, 90, 0};
const uint16_t P_MODEL_LOW[]   = {50, 70, 50, 70, 50, 200, 400, 0};         // . . .  -
const uint16_t P_BIND_OK[]     = {40, 40, 40, 40, 40, 40, 40, 150, 300, 0};
const uint16_t P_ERROR[]       = {350, 120, 350, 120, 350, 0};              // - - -
const uint16_t P_SLEEP_WARN[]  = {40, 0};
const uint16_t P_SLEEP[]       = {250, 120, 120, 120, 50, 0};               // descending

struct SoundDef {
  const uint16_t* pattern;
  uint8_t priority;
  bool    isAlarm;   // alarms play in SOUND_ALARMS mode, UI sounds only in SOUND_ALL
  const char* name;
};

const SoundDef kSounds[SND_COUNT] = {
  {nullptr, 0, false, "none"},
  {P_CLICK, 0, false, "click"},
  {P_CONFIRM, 0, false, "confirm"},
  {P_BOOT, 1, false, "boot"},
  {P_CONNECTED, 3, true, "connected"},
  {P_DISCONNECTED, 3, true, "disconnected"},
  {P_SIGNAL_LOST, 5, true, "signal lost"},
  {P_TX_LOW, 4, true, "TX batt low"},
  {P_TX_CRIT, 6, true, "TX batt critical"},
  {P_MODEL_LOW, 4, true, "model batt low"},
  {P_BIND_OK, 3, true, "bind ok"},
  {P_ERROR, 3, true, "error"},
  {P_SLEEP_WARN, 2, true, "sleep warning"},
  {P_SLEEP, 4, true, "sleep"},
};

portMUX_TYPE     s_mux = portMUX_INITIALIZER_UNLOCKED;
const uint16_t*  s_pattern = nullptr;
uint8_t          s_step = 0;
uint8_t          s_priority = 0;
uint32_t         s_stepEnd = 0;
volatile bool    s_restart = false;

inline void out(bool on) { digitalWrite(PIN_BUZZER, on ? BUZZER_ACTIVE_LEVEL : !BUZZER_ACTIVE_LEVEL); }

bool allowed(Sound s) {
  if (s == SND_TX_BATT_CRIT) return true;  // safety alarm is never muted
  switch (g_settings.soundMode) {
    case SOUND_OFF:    return false;
    case SOUND_ALARMS: return kSounds[s].isAlarm;
    default:           return true;
  }
}

}  // namespace

namespace Buzzer {

void begin() {
  pinMode(PIN_BUZZER, OUTPUT);
  out(false);
}

void play(Sound s) {
  if (s == SND_NONE || s >= SND_COUNT || !allowed(s)) return;
  portENTER_CRITICAL(&s_mux);
  if (!s_pattern || kSounds[s].priority >= s_priority) {
    s_pattern  = kSounds[s].pattern;
    s_priority = kSounds[s].priority;
    s_step     = 0;
    s_restart  = true;
  }
  portEXIT_CRITICAL(&s_mux);
}

void stop() {
  portENTER_CRITICAL(&s_mux);
  s_pattern = nullptr;
  s_priority = 0;
  portEXIT_CRITICAL(&s_mux);
  out(false);
}

void tick(uint32_t now) {
  bool level = false;
  bool active = false;
  portENTER_CRITICAL(&s_mux);
  if (s_pattern) {
    if (s_restart) {
      s_restart = false;
      s_stepEnd = now + s_pattern[0];
    } else if ((int32_t)(now - s_stepEnd) >= 0) {
      s_step++;
      if (s_pattern[s_step] == 0) {
        s_pattern = nullptr;
        s_priority = 0;
      } else {
        s_stepEnd = now + s_pattern[s_step];
      }
    }
    if (s_pattern) {
      active = true;
      level = (s_step % 2) == 0;  // even steps are "on"
    }
  }
  portEXIT_CRITICAL(&s_mux);
  out(active && level);
}

bool busy() { return s_pattern != nullptr; }

const char* name(Sound s) { return s < SND_COUNT ? kSounds[s].name : "?"; }

}  // namespace Buzzer
