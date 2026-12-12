#include "battery.h"
#include "config.h"

namespace {

// Per-cell resting voltage -> charge, typical Li-ion (18650) curve.
const uint16_t kCurveMv[]  = {3000, 3300, 3450, 3600, 3700, 3750, 3800, 3850, 3900, 4000, 4100, 4200};
const uint8_t  kCurvePct[] = {0,    2,    5,    15,   30,   40,   50,   60,   68,   80,   90,   100};
const uint8_t  kCurveLen   = sizeof(kCurveMv) / sizeof(kCurveMv[0]);

float    s_mv = 0.0f;
bool     s_present = false;
bool     s_low = false;
bool     s_cutoff = false;
uint32_t s_belowSince = 0;

float readMv() {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += analogRead(PIN_BATTERY);
  return (sum / 4.0f) * (BATT_VREF_MV / 1023.0f) * BATT_DIVIDER * BATT_CALIBRATION;
}

}  // namespace

namespace Battery {

void begin() {
  pinMode(PIN_BATTERY, INPUT);
  s_mv = readMv();
}

void update(uint32_t now) {
  const float mv = readMv();
  // Big jumps (battery plugged in or removed) are taken at once; otherwise smooth.
  s_mv = (fabs(mv - s_mv) > 1500.0f) ? mv : s_mv + 0.2f * (mv - s_mv);
  s_present = s_mv >= BATT_PRESENT_MV;
  if (!s_present) {
    s_low = false;
    s_belowSince = 0;
    return;
  }

  const float lowMv = (float)BATT_LOW_MV_PER_CELL * BATT_CELLS;
  const float cutMv = (float)BATT_CUTOFF_MV_PER_CELL * BATT_CELLS;
  if (s_mv < lowMv) s_low = true;
  else if (s_mv > lowMv + 150.0f) s_low = false;  // hysteresis

  if (s_mv < cutMv) {
    if (!s_belowSince) s_belowSince = now ? now : 1;
    if (!s_cutoff && now - s_belowSince >= BATT_CUTOFF_DELAY_MS) {
      s_cutoff = true;  // latched: Li-ion cells must not be drained further
      CAR_LOG("Battery: CUT-OFF - motor disabled until power-off");
    }
  } else {
    s_belowSince = 0;
  }
}

bool present() { return s_present; }
uint16_t millivolts() { return s_present ? (uint16_t)s_mv : 0; }

uint8_t percent() {
  if (!s_present) return 0;
  const uint16_t cell = (uint16_t)(s_mv / BATT_CELLS);
  if (cell <= kCurveMv[0]) return 0;
  for (uint8_t i = 1; i < kCurveLen; i++) {
    if (cell < kCurveMv[i]) {
      return kCurvePct[i - 1] + (uint8_t)((uint32_t)(cell - kCurveMv[i - 1]) * (kCurvePct[i] - kCurvePct[i - 1]) /
                                          (kCurveMv[i] - kCurveMv[i - 1]));
    }
  }
  return 100;
}

bool low() { return s_low || s_cutoff; }
bool cutoff() { return s_cutoff; }

}  // namespace Battery
