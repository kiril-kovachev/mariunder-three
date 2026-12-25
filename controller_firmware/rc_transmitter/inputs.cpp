#include "inputs.h"
#include "settings.h"

namespace {

const uint8_t kButtonPins[BTN_COUNT] = {
  PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_LEFT, PIN_BTN_RIGHT,
  PIN_BTN_OK, PIN_BTN_BACK, PIN_BTN_J1, PIN_BTN_J2,
};
const char* const kButtonNames[BTN_COUNT] = {"UP", "DOWN", "LEFT", "RIGHT", "OK", "BACK", "J1", "J2"};

const uint8_t kAxisPins[RC_NUM_CHANNELS] = {PIN_J1_X, PIN_J1_Y, PIN_J2_X, PIN_J2_Y, PIN_POT1, PIN_POT2};
const char* const kChannelNames[RC_NUM_CHANNELS] = {"J1 X", "J1 Y", "J2 X", "J2 Y", "Pot 1", "Pot 2"};

constexpr uint8_t kDebounceSamples = (BUTTON_DEBOUNCE_MS + CONTROL_TICK_MS - 1) / CONTROL_TICK_MS;
constexpr uint8_t kRepeatMask = (1 << BTN_UP) | (1 << BTN_DOWN) | (1 << BTN_LEFT) | (1 << BTN_RIGHT);

QueueHandle_t     s_queue = nullptr;
volatile uint8_t  s_stable = 0;        // debounced state, bit = pressed
volatile uint8_t  s_ignore = 0;        // pressed buttons to swallow until released
volatile uint8_t  s_latched = 0;       // pressed since the last packet, even if already released
portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;
uint8_t           s_count[BTN_COUNT];
uint32_t          s_pressedAt[BTN_COUNT];
uint32_t          s_nextRepeat[BTN_COUNT];
bool              s_longSent[BTN_COUNT];

float             s_filtered[RC_NUM_CHANNELS];
bool              s_filterInit = false;
volatile uint16_t s_raw[RC_NUM_CHANNELS];

uint16_t          s_activityRef[RC_NUM_CHANNELS];
volatile uint32_t s_lastActivity = 0;

void post(uint8_t button, ButtonEventType type) {
  if (!s_queue) return;
  ButtonEvent ev{button, (uint8_t)type};
  xQueueSend(s_queue, &ev, 0);  // drop if UI is behind; never block the control task
}

inline bool readPressed(uint8_t i) { return digitalRead(kButtonPins[i]) == BUTTON_ACTIVE_LEVEL; }

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

namespace Inputs {

void begin() {
  s_queue = xQueueCreate(24, sizeof(ButtonEvent));
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    pinMode(kButtonPins[i], BUTTON_INTERNAL_PULLUP ? INPUT_PULLUP : INPUT);
  }
  delay(2);
  uint8_t initial = 0;
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    if (readPressed(i)) initial |= (1 << i);
  }
  s_stable = initial;
  s_ignore = initial;  // anything held at boot (e.g. the wake-up press) is not a command

  analogReadResolution(12);
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    pinMode(kAxisPins[c], INPUT);
    analogSetPinAttenuation(kAxisPins[c], ADC_11db);  // full 0..3.3 V range
  }
  sampleAnalog();
  uint16_t ch[RC_NUM_CHANNELS];
  computeChannels(ch);
  memcpy(s_activityRef, ch, sizeof(s_activityRef));
  s_lastActivity = millis();
}

void scanButtons(uint32_t now) {
  uint8_t stable = s_stable;
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    const uint8_t bit = (1 << i);
    const bool pressed = readPressed(i);
    const bool current = stable & bit;

    if (pressed != current) {
      if (++s_count[i] >= kDebounceSamples) {
        s_count[i] = 0;
        stable ^= bit;
        s_lastActivity = now;
        if (pressed) {
          s_pressedAt[i]  = now;
          s_nextRepeat[i] = now + BUTTON_REPEAT_DELAY_MS;
          s_longSent[i]   = false;
          if (!(s_ignore & bit)) {
            s_latched |= bit;
            post(i, BEV_PRESS);
          }
        } else {
          if (s_ignore & bit) {
            s_ignore &= ~bit;
          } else {
            post(i, BEV_RELEASE);
          }
        }
      }
    } else {
      s_count[i] = 0;
      if (current && !(s_ignore & bit)) {
        if (!s_longSent[i] && now - s_pressedAt[i] >= BUTTON_LONG_PRESS_MS) {
          s_longSent[i] = true;
          post(i, BEV_LONG);
        }
        if ((kRepeatMask & bit) && (int32_t)(now - s_nextRepeat[i]) >= 0) {
          s_nextRepeat[i] = now + BUTTON_REPEAT_RATE_MS;
          post(i, BEV_REPEAT);
        }
      }
    }
  }
  s_stable = stable;
}

void sampleAnalog() {
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    uint32_t sum = 0;
    for (uint8_t n = 0; n < ADC_OVERSAMPLE; n++) sum += analogRead(kAxisPins[c]);
    const float v = (float)sum / ADC_OVERSAMPLE;
    if (!s_filterInit) {
      s_filtered[c] = v;
    } else {
      s_filtered[c] += ADC_FILTER_ALPHA * (v - s_filtered[c]);
    }
    s_raw[c] = (uint16_t)(s_filtered[c] + 0.5f);
  }
  s_filterInit = true;
}

void computeChannels(uint16_t out[RC_NUM_CHANNELS]) {
  const float deadband = g_settings.deadbandPct / 100.0f;
  const float expo     = g_settings.expoPct / 100.0f;

  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    const AxisCal& cal = g_settings.cal[c];
    const float r = s_filtered[c];
    float x;

    if (c < 4) {  // self-centering stick axis: piecewise linear around the calibrated center
      if (r >= cal.center) {
        x = (r - cal.center) / (float)max(1, (int)cal.max - (int)cal.center);
      } else {
        x = (r - cal.center) / (float)max(1, (int)cal.center - (int)cal.min);
      }
      x = clampf(x, -1.0f, 1.0f);
      const float ax = fabsf(x);
      if (ax <= deadband) {
        x = 0.0f;
      } else if (deadband > 0.0f) {  // rescale so the output still reaches full travel
        x = copysignf((ax - deadband) / (1.0f - deadband), x);
      }
      if (expo > 0.0f) x = (1.0f - expo) * x + expo * x * x * x;
    } else {  // potentiometer: linear min..max
      x = (r - cal.min) / (float)max(1, (int)cal.max - (int)cal.min);
      x = clampf(x, 0.0f, 1.0f) * 2.0f - 1.0f;
    }

    if (g_settings.reverseMask & (1 << c)) x = -x;
    int v = RC_CH_MID + (int)lroundf(x * (RC_CH_MAX - RC_CH_MID));
    out[c] = (uint16_t)constrain(v, RC_CH_MIN, RC_CH_MAX);
  }
}

void trackActivity(const uint16_t ch[RC_NUM_CHANNELS], uint32_t now, bool driving) {
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    const bool moved = abs((int)ch[c] - (int)s_activityRef[c]) > ACTIVITY_STICK_THRESHOLD;
    const bool held = driving && c < 4 && abs((int)ch[c] - RC_CH_MID) > STICK_HELD_THRESHOLD;
    if (moved || held) {
      memcpy(s_activityRef, ch, sizeof(s_activityRef));
      s_lastActivity = now;
      return;
    }
  }
}

uint8_t buttonMask() { return s_stable & ~s_ignore; }
uint8_t takeButtons() {
  const uint8_t mask = (s_stable | s_latched) & ~s_ignore;
  s_latched = 0;
  return mask;
}
bool anyButtonDown() {
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    if (readPressed(i)) return true;
  }
  return false;
}
uint16_t raw(uint8_t channel) { return channel < RC_NUM_CHANNELS ? s_raw[channel] : 0; }

bool popEvent(ButtonEvent& ev, uint32_t waitMs) {
  if (!s_queue) return false;
  return xQueueReceive(s_queue, &ev, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

void ignoreUntilReleased() {
  portENTER_CRITICAL(&s_mux);  // UI task: the control task (same core) must not run halfway through
  s_ignore |= s_stable;
  s_latched = 0;
  portEXIT_CRITICAL(&s_mux);
  if (s_queue) xQueueReset(s_queue);
}

void noteActivity() { s_lastActivity = millis(); }
uint32_t lastActivityMs() { return s_lastActivity; }
const char* buttonName(uint8_t id) { return id < BTN_COUNT ? kButtonNames[id] : "?"; }
const char* channelName(uint8_t ch) { return ch < RC_NUM_CHANNELS ? kChannelNames[ch] : "?"; }

}  // namespace Inputs
