#pragma once
// Persistent user settings (NVS). Edited through the on-screen menu.
#include <Arduino.h>
#include "config.h"
#include "protocol.h"

enum LinkType : uint8_t { LINK_NRF24 = 0, LINK_BLE = 1, LINK_WIFI = 2, LINK_TYPE_COUNT };
enum SoundMode : uint8_t { SOUND_OFF = 0, SOUND_ALARMS = 1, SOUND_ALL = 2 };

struct AxisCal {
  uint16_t min;
  uint16_t center;
  uint16_t max;
};

struct Settings {
  uint16_t magic;
  uint16_t version;

  // Link
  uint8_t  linkType;          // LinkType
  uint8_t  rateIdx;           // packet rate index into kPacketRates
  // nRF24
  uint8_t  nrfChannel;
  uint8_t  nrfRate;           // RC_NRF_RATE_*
  uint8_t  nrfPower;          // 0..3 (MIN..MAX)
  uint8_t  nrfBound;          // a receiver acknowledged a bind at least once
  // Bluetooth target (also used to provision WiFi)
  char     bleAddr[18];       // "aa:bb:cc:dd:ee:ff" or empty
  uint8_t  bleAddrType;
  // WiFi soft-AP
  uint8_t  wifiChannel;
  char     wifiPass[24];      // generated on first use
  uint8_t  wifiProvisioned;   // target accepted the current credentials

  // Controls
  uint8_t  deadbandPct;       // sticks only
  uint8_t  expoPct;           // sticks only
  uint8_t  reverseMask;       // bit n = channel n reversed
  AxisCal  cal[RC_NUM_CHANNELS];

  // Alerts
  uint8_t  soundMode;         // SoundMode
  uint8_t  modelBattLowPct;
  uint16_t txBattLowMv;

  // Power / display
  uint8_t  sleepIdx;          // index into kSleepMinutes
  uint8_t  contrast;          // 1..10

  uint16_t crc;               // must stay last
};

extern Settings g_settings;

static const uint16_t kPacketRates[]  = {25, 50, 100};
static const uint8_t  kPacketRateCount = 3;
static const uint8_t  kSleepMinutes[] = {0, 1, 2, 5, 10, 15, 30, 60};
static const uint8_t  kSleepCount      = 8;

void     settingsInit();                // load from NVS or create defaults
void     settingsSave();                // write now (call from UI/link task only)
void     settingsRequestSave();         // safe from any task / callback; saved by the UI loop
void     settingsServiceSave();         // UI loop: perform a requested save
void     settingsFactoryReset();
void     settingsDefaults(Settings& s);
uint16_t settingsPacketRateHz();        // the chosen rate, capped for 250 kbps nRF24
uint32_t settingsSleepTimeoutMs();      // 0 = never
bool     settingsHasBleTarget();
