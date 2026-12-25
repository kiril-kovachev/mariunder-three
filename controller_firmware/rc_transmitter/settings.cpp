#include "settings.h"
#include <Preferences.h>

Settings g_settings;

static const uint16_t SETTINGS_MAGIC   = 0x5254;  // "RT"
static const uint16_t SETTINGS_VERSION = 1;
static const char*    NVS_NAMESPACE    = "rctx";
static const char*    NVS_KEY          = "cfg";

static SemaphoreHandle_t s_lock = nullptr;
static volatile bool     s_saveRequested = false;

static uint16_t settingsCrc(const Settings& s) {
  return rcCrc16(reinterpret_cast<const uint8_t*>(&s), offsetof(Settings, crc));
}

void settingsDefaults(Settings& s) {
  memset(&s, 0, sizeof(s));
  s.magic   = SETTINGS_MAGIC;
  s.version = SETTINGS_VERSION;

  s.linkType   = DEFAULT_LINK_TYPE;
  s.rateIdx    = DEFAULT_PACKET_RATE_IDX;
  s.nrfChannel = NRF_DEFAULT_CHANNEL;
  s.nrfRate    = NRF_DEFAULT_RATE;
  s.nrfPower   = NRF_DEFAULT_PA;
  s.wifiChannel = WIFI_DEFAULT_CHANNEL;

  s.deadbandPct = 3;
  s.expoPct     = 0;
  s.reverseMask = 0;
  for (uint8_t i = 0; i < RC_NUM_CHANNELS; i++) {
    s.cal[i].min    = ADC_DEFAULT_MIN;
    s.cal[i].center = ADC_DEFAULT_CENTER;
    s.cal[i].max    = ADC_DEFAULT_MAX;
  }

  s.soundMode       = SOUND_ALL;
  s.modelBattLowPct = MODEL_BATT_LOW_PCT_DEFAULT;
  s.txBattLowMv     = TX_BATT_LOW_MV_DEFAULT;

  s.sleepIdx = 4;  // 10 min
  for (uint8_t i = 0; i < kSleepCount; i++) {
    if (kSleepMinutes[i] == SLEEP_DEFAULT_TIMEOUT_MIN) s.sleepIdx = i;
  }
  s.contrast = 8;
}

// Clamp every field into a valid range so corrupt or old data can never
// produce an out-of-range radio configuration.
static void sanitize(Settings& s) {
  if (s.linkType >= LINK_TYPE_COUNT) s.linkType = DEFAULT_LINK_TYPE;
  if (s.rateIdx >= kPacketRateCount) s.rateIdx = DEFAULT_PACKET_RATE_IDX;
  if (s.nrfChannel > NRF_CHANNEL_MAX) s.nrfChannel = NRF_DEFAULT_CHANNEL;
  if (s.nrfRate > RC_NRF_RATE_2M) s.nrfRate = NRF_DEFAULT_RATE;
  if (s.nrfPower > 3) s.nrfPower = NRF_DEFAULT_PA;
  if (s.wifiChannel < 1 || s.wifiChannel > 13) s.wifiChannel = WIFI_DEFAULT_CHANNEL;
  s.bleAddr[sizeof(s.bleAddr) - 1]   = 0;
  s.wifiPass[sizeof(s.wifiPass) - 1] = 0;
  if (s.deadbandPct > 15) s.deadbandPct = 3;
  if (s.expoPct > 80) s.expoPct = 0;
  if (s.reverseMask >= (1 << RC_NUM_CHANNELS)) s.reverseMask = 0;
  for (uint8_t i = 0; i < RC_NUM_CHANNELS; i++) {
    AxisCal& c = s.cal[i];
    if (!(c.min < c.center && c.center < c.max && c.max <= 4095)) {
      c.min = ADC_DEFAULT_MIN;
      c.center = ADC_DEFAULT_CENTER;
      c.max = ADC_DEFAULT_MAX;
    }
  }
  if (s.soundMode > SOUND_ALL) s.soundMode = SOUND_ALL;
  if (s.modelBattLowPct > 60) s.modelBattLowPct = MODEL_BATT_LOW_PCT_DEFAULT;
  if (s.txBattLowMv < 3200 || s.txBattLowMv > 3900) s.txBattLowMv = TX_BATT_LOW_MV_DEFAULT;
  if (s.sleepIdx >= kSleepCount) s.sleepIdx = 4;
  if (s.contrast < 1 || s.contrast > 10) s.contrast = 8;
}

void settingsInit() {
  if (!s_lock) s_lock = xSemaphoreCreateMutex();

  Settings loaded;
  bool ok = false;
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, true)) {  // read-only; fails on first boot (namespace missing)
    size_t n = prefs.getBytes(NVS_KEY, &loaded, sizeof(loaded));
    prefs.end();
    ok = (n == sizeof(loaded)) && loaded.magic == SETTINGS_MAGIC &&
         loaded.version == SETTINGS_VERSION && loaded.crc == settingsCrc(loaded);
  }

  if (ok) {
    g_settings = loaded;
    sanitize(g_settings);
    RC_LOG("Settings loaded (link=%u)", g_settings.linkType);
  } else {
    settingsDefaults(g_settings);
    RC_LOG("Settings: defaults created");
    settingsSave();
  }
}

void settingsSave() {
  if (!s_lock) s_lock = xSemaphoreCreateMutex();
  xSemaphoreTake(s_lock, portMAX_DELAY);
  s_saveRequested = false;  // first: a change made from here on asks for its own save
  Settings copy = g_settings;
  copy.crc = settingsCrc(copy);
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false)) {
    size_t n = prefs.putBytes(NVS_KEY, &copy, sizeof(copy));
    prefs.end();
    if (n != sizeof(copy)) RC_LOG("Settings: NVS write failed");
  } else {
    RC_LOG("Settings: NVS open failed");
  }
  xSemaphoreGive(s_lock);
}

void settingsRequestSave() { s_saveRequested = true; }

void settingsServiceSave() {
  if (s_saveRequested) settingsSave();
}

void settingsFactoryReset() {
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false)) {
    prefs.clear();
    prefs.end();
  }
  settingsDefaults(g_settings);
  settingsSave();
}

uint16_t settingsPacketRateHz() {
  const uint16_t hz = kPacketRates[g_settings.rateIdx < kPacketRateCount ? g_settings.rateIdx : 1];
  const bool slowRadio = g_settings.linkType == LINK_NRF24 && g_settings.nrfRate == RC_NRF_RATE_250K;
  return slowRadio && hz > NRF_250K_MAX_HZ ? NRF_250K_MAX_HZ : hz;
}

uint32_t settingsSleepTimeoutMs() {
  uint8_t idx = g_settings.sleepIdx < kSleepCount ? g_settings.sleepIdx : 4;
  return (uint32_t)kSleepMinutes[idx] * 60000UL;
}

bool settingsHasBleTarget() { return g_settings.bleAddr[0] != 0; }
