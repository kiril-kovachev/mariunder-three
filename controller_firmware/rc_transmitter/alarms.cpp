#include "alarms.h"
#include "config.h"
#include "battery.h"
#include "buzzer.h"
#include "link_manager.h"

namespace {

uint32_t      s_lastLostBeep = 0;
uint32_t      s_lastTxBeep = 0;
uint32_t      s_lastModelBeep = 0;
uint32_t      s_critSince = 0;
volatile bool s_txLow = false;
volatile bool s_txCrit = false;
volatile bool s_modelLow = false;
volatile bool s_shutdown = false;

void setLed(bool on) { digitalWrite(PIN_LED_LINK, on ? LED_LINK_ACTIVE_LEVEL : !LED_LINK_ACTIVE_LEVEL); }

void updateLed(LinkState st, uint32_t now) {
  const uint32_t t = now % 1000;
  switch (st) {
    case LS_CONNECTED:   setLed(true); break;
    case LS_SIGNAL_LOST: setLed((now / 125) % 2); break;                       // fast blink
    case LS_SEARCHING:   setLed(t < 80); break;                                // short flash every second
    case LS_BINDING:     setLed(t < 80 || (t >= 200 && t < 280)); break;       // double flash
    case LS_ERROR:       setLed((now / 500) % 2); break;                       // slow blink
    default:             setLed(false); break;
  }
}

}  // namespace

namespace Alarms {

void begin() {
  pinMode(PIN_LED_LINK, OUTPUT);
  setLed(false);
}

void tick(uint32_t now) {
  LinkStatus st;
  LinkManager::getStatus(st);
  updateLed(st.state, now);

  // --- Signal lost: the transition beeps once (link event), then repeat ---
  if (st.state == LS_SIGNAL_LOST) {
    if (now - s_lastLostBeep >= SIGNAL_LOST_REPEAT_MS) {
      Buzzer::play(SND_SIGNAL_LOST);
      s_lastLostBeep = now;
    }
  } else {
    s_lastLostBeep = now;
  }

  // --- Transmitter battery ---------------------------------------------------
  if (TxBattery::present()) {
    const uint16_t mv = TxBattery::millivolts();
    if (mv < TX_BATT_CRITICAL_MV) {
      if (!s_critSince) s_critSince = now ? now : 1;
      s_txCrit = true;
      s_txLow = true;
      if (now - s_lastTxBeep >= 5000) {
        Buzzer::play(SND_TX_BATT_CRIT);
        s_lastTxBeep = now;
      }
      if (now - s_critSince >= TX_BATT_CRITICAL_GRACE_MS) s_shutdown = true;
    } else {
      s_critSince = 0;
      s_txCrit = false;
      if (mv < g_settings.txBattLowMv) {
        if (!s_txLow || now - s_lastTxBeep >= 60000) {
          Buzzer::play(SND_TX_BATT_LOW);
          s_lastTxBeep = now;
        }
        s_txLow = true;
      } else if (mv > g_settings.txBattLowMv + 50) {  // hysteresis
        s_txLow = false;
      }
    }
  } else {
    s_txLow = false;
    s_txCrit = false;
    s_critSince = 0;
  }

  // --- Model battery (telemetry) ------------------------------------------------
  const bool fresh = st.tlm.valid && msSince(now, st.tlm.rxMs) < TELEMETRY_STALE_MS;
  const bool hasPct = (st.tlm.flags & TLM_FLAG_HAS_BATT) && st.tlm.battPct <= 100;
  const bool flagLow = st.tlm.flags & TLM_FLAG_BATT_LOW;
  if (!fresh) {
    s_modelLow = false;
  } else if (flagLow || (hasPct && st.tlm.battPct < g_settings.modelBattLowPct)) {
    if (!s_modelLow || now - s_lastModelBeep >= 30000) {
      Buzzer::play(SND_MODEL_BATT_LOW);
      s_lastModelBeep = now;
    }
    s_modelLow = true;
  } else if (!hasPct || st.tlm.battPct >= g_settings.modelBattLowPct + 5) {
    s_modelLow = false;
  }
}

bool txBattLow() { return s_txLow; }
bool txBattCritical() { return s_txCrit; }
bool modelBattLow() { return s_modelLow; }
bool shutdownRequested() { return s_shutdown; }

}  // namespace Alarms
