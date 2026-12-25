#include "battery.h"
#include "config.h"

namespace {

// Resting-voltage state of charge curve for a typical 18650 Li-ion cell.
struct CurvePoint { uint16_t mv; uint8_t pct; };
const CurvePoint kCurve[] = {
  {3300, 0}, {3450, 5}, {3600, 15}, {3700, 30}, {3750, 40}, {3800, 50},
  {3850, 60}, {3900, 68}, {4000, 80}, {4100, 90}, {4200, 100},
};
const uint8_t kCurveLen = sizeof(kCurve) / sizeof(kCurve[0]);

volatile uint16_t s_mv = 0;
volatile bool     s_present = false;
volatile bool     s_stale = false;
#if PIN_TX_BATT >= 0
float             s_filtered = 0;
#endif

}  // namespace

namespace TxBattery {

void begin() {
#if PIN_TX_BATT >= 0
  pinMode(PIN_TX_BATT, INPUT);
  analogSetPinAttenuation(PIN_TX_BATT, ADC_11db);
  update(millis(), true);
#endif
}

void update(uint32_t now, bool adcAllowed) {
  (void)now;
#if PIN_TX_BATT >= 0
  if (!adcAllowed) {  // ADC2 is owned by the WiFi driver: keep the last reading
    s_stale = true;
    return;
  }
  uint32_t sum = 0;
  const uint8_t samples = 8;
  for (uint8_t i = 0; i < samples; i++) sum += analogReadMilliVolts(PIN_TX_BATT);
  const float mv = (float)sum / samples * TX_BATT_DIVIDER * TX_BATT_CALIBRATION;

  const bool plausible = mv > 2500.0f && mv < 4600.0f;
  if (!plausible) {
    s_present = false;
    s_filtered = 0;
    s_mv = 0;
    return;
  }
  if (s_filtered <= 0 || fabsf(mv - s_filtered) > 400.0f) {
    s_filtered = mv;  // first reading or charger plugged/unplugged: jump
  } else {
    s_filtered += 0.15f * (mv - s_filtered);  // ~6 s time constant at 1 Hz
  }
  s_mv = (uint16_t)s_filtered;
  s_present = true;
  s_stale = false;
#else
  (void)adcAllowed;
#endif
}

bool present() { return s_present; }
bool stale() { return s_stale; }
uint16_t millivolts() { return s_mv; }

uint8_t percentFromMv(uint16_t mv) {
  if (mv <= kCurve[0].mv) return 0;
  if (mv >= kCurve[kCurveLen - 1].mv) return 100;
  for (uint8_t i = 1; i < kCurveLen; i++) {
    if (mv < kCurve[i].mv) {
      const CurvePoint& a = kCurve[i - 1];
      const CurvePoint& b = kCurve[i];
      return a.pct + (uint8_t)((uint32_t)(mv - a.mv) * (b.pct - a.pct) / (b.mv - a.mv));
    }
  }
  return 100;
}

uint8_t percent() { return s_present ? percentFromMv(s_mv) : 0; }

}  // namespace TxBattery
