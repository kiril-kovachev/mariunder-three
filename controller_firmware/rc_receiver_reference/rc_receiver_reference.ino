// =============================================================================
//  RC TARGET - REFERENCE RECEIVER  (ESP32)
// -----------------------------------------------------------------------------
//  Minimal but complete counterpart of controller_firmware/rc_transmitter. Use it as the
//  starting point for a car / boat / drone flight-controller bridge.
//
//  * Listens on all three links at once: nRF24 (optional module), BLE GATT
//    server, WiFi station + UDP. Whichever link delivers valid control
//    packets drives the outputs.
//  * Failsafe: no valid packet for RX_FAILSAFE_MS, or the TX is in its menu
//    (CTRL_FLAG_HOLD) -> outputs go to their failsafe values.
//  * Telemetry (battery, link quality) goes back on the active link.
//  * nRF24 bind: hold the BIND button (BOOT/GPIO0) while powering up, or
//    power up with no stored binding. Then start "Bind receiver" on the TX.
//  * WiFi: the TX writes its soft-AP credentials to the encrypted
//    WIFI_CFG characteristic; they are stored and the target joins the AP.
//
//  Board: "ESP32 Dev Module", core 3.x. Libraries: RF24, NimBLE-Arduino 2.x.
// =============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <RF24.h>
#include <NimBLEDevice.h>
#include "esp_mac.h"
#include "protocol.h"

// ----------------------------- Configuration ---------------------------------
#define RX_NAME            "RC-Target"
#define RX_USE_NRF24       1        // 0 if no nRF24 module is fitted
#define PIN_NRF_CE         4
#define PIN_NRF_CSN        5
#define PIN_NRF_SCK        18
#define PIN_NRF_MISO       19
#define PIN_NRF_MOSI       23
#define NRF_PA_LEVEL       RF24_PA_HIGH

#define PIN_BIND_BUTTON    0        // BOOT button on DevKit boards (active low)
#define PIN_STATUS_LED     2        // on-board LED

#define PIN_BATT_SENSE     34       // ADC1 pin, -1 = none
#define BATT_DIVIDER       4.0f     // e.g. 30k/10k for a 2S pack (8.4 V -> 2.1 V)
#define BATT_CELLS         2
#define BATT_LOW_PCT       15

#define RX_FAILSAFE_MS     300      // no packet for this long -> failsafe
#define TELEMETRY_MS       100      // 10 Hz telemetry on BLE / WiFi

// Servo / ESC outputs: pin, source channel (0..5), failsafe pulse in us
struct OutputMap { int8_t pin; uint8_t channel; uint16_t failsafeUs; };
static const OutputMap kOutputs[] = {
  {25, 2, 1500},   // steering  <- CH3 (J2 X)
  {26, 1, 1500},   // throttle  <- CH2 (J1 Y), neutral on failsafe
};
static const uint8_t kOutputCount = sizeof(kOutputs) / sizeof(kOutputs[0]);
#define SERVO_HZ       50
#define SERVO_RES_BITS 14

// ----------------------------- State -----------------------------------------
enum Source : uint8_t { SRC_NONE, SRC_NRF, SRC_BLE, SRC_WIFI };
static const char* const kSourceNames[] = {"none", "nRF24", "BLE", "WiFi"};

static portMUX_TYPE   s_mux = portMUX_INITIALIZER_UNLOCKED;
static ControlPacket  s_last;            // last valid control packet
static volatile uint32_t s_lastMs = 0;
static volatile Source   s_source = SRC_NONE;
static volatile uint8_t  s_lastSeq = 0;
static uint16_t          s_rxCount = 0, s_missCount = 0;   // guarded by s_mux
static uint8_t           s_lq = 255;

static Preferences s_prefs;
static uint32_t    s_rxId = 0;
static TelemetryPacket s_tlm;

// nRF24
#if RX_USE_NRF24
static RF24     s_radio(PIN_NRF_CE, PIN_NRF_CSN);
static bool     s_nrfOk = false;
static bool     s_binding = false;
static uint8_t  s_nrfAddr[5];
static uint8_t  s_nrfChannel = 76;
static uint8_t  s_nrfRate = RC_NRF_RATE_1M;
#endif

// BLE
static NimBLECharacteristic* s_tlmChar = nullptr;
static volatile bool s_bleConnected = false;
static volatile bool s_newWifiCfg = false;
static WifiConfigPacket s_pendingCfg;

// WiFi
static WiFiUDP   s_udp;
static bool      s_udpUp = false;
static bool      s_wifiCfgValid = false;
static WifiConfigPacket s_wifiCfg;
static IPAddress s_txIp;

// ----------------------------- Helpers -----------------------------------------
static void onControl(const ControlPacket& p, Source src) {
  portENTER_CRITICAL(&s_mux);
  const uint8_t gap = (uint8_t)(p.seq - s_lastSeq - 1);
  if (s_source == src && gap < 50) s_missCount += gap;  // count packets lost in between
  s_rxCount++;
  s_lastSeq = p.seq;
  s_last = p;
  s_lastMs = millis();
  s_source = src;
  portEXIT_CRITICAL(&s_mux);
}

static uint16_t readBatteryMv() {
#if PIN_BATT_SENSE >= 0
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_BATT_SENSE);
  return (uint16_t)(sum / 8 * BATT_DIVIDER);
#else
  return 0;
#endif
}

static void buildTelemetry() {
  const uint16_t mv = readBatteryMv();
  memset(&s_tlm, 0, sizeof(s_tlm));
  s_tlm.magic = RC_MAGIC;
  s_tlm.type = PKT_TELEMETRY;
  s_tlm.ackSeq = s_lastSeq;
  s_tlm.battPct = 255;
  if (mv > 1000) {
    const float perCell = mv / 1000.0f / BATT_CELLS;
    const int pct = constrain((int)((perCell - 3.3f) / (4.2f - 3.3f) * 100.0f), 0, 100);
    s_tlm.battMv = mv;
    s_tlm.battPct = (uint8_t)pct;
    s_tlm.flags |= TLM_FLAG_HAS_BATT | (pct < BATT_LOW_PCT ? TLM_FLAG_BATT_LOW : 0);
  }
  if (millis() - s_lastMs > RX_FAILSAFE_MS) s_tlm.flags |= TLM_FLAG_FAILSAFE;
  s_tlm.rxLq = s_lq;
  if (s_source == SRC_WIFI && WiFi.status() == WL_CONNECTED) s_tlm.rssi = (int8_t)WiFi.RSSI();
  rcSeal(s_tlm);
}

// ----------------------------- Outputs -------------------------------------------
static void writeServo(int8_t pin, uint16_t us) {
  const uint32_t period = 1000000UL / SERVO_HZ;
  ledcWrite(pin, (uint32_t)us * ((1UL << SERVO_RES_BITS) - 1) / period);
}

static void applyOutputs() {
  ControlPacket p;
  uint32_t last;
  portENTER_CRITICAL(&s_mux);
  p = s_last;
  last = s_lastMs;
  portEXIT_CRITICAL(&s_mux);

  const bool failsafe = (millis() - last > RX_FAILSAFE_MS) || (p.flags & CTRL_FLAG_HOLD) || last == 0;
  for (uint8_t i = 0; i < kOutputCount; i++) {
    const uint16_t us = failsafe ? kOutputs[i].failsafeUs : p.ch[kOutputs[i].channel];
    writeServo(kOutputs[i].pin, constrain(us, RC_CH_MIN, RC_CH_MAX));
  }
  // p.buttons: bit0 UP ... bit7 J2 click -> map to lights, horn, gear, etc.
}

// ----------------------------- nRF24 -----------------------------------------------
#if RX_USE_NRF24
static rf24_datarate_e toRf24Rate(uint8_t r) {
  return r == RC_NRF_RATE_250K ? RF24_250KBPS : (r == RC_NRF_RATE_2M ? RF24_2MBPS : RF24_1MBPS);
}

static void nrfListen(const uint8_t* addr, uint8_t channel, uint8_t rate) {
  s_radio.stopListening();
  s_radio.setChannel(channel);
  s_radio.setDataRate(toRf24Rate(rate));
  s_radio.openReadingPipe(1, addr);
  s_radio.flush_rx();
  s_radio.flush_tx();
  if (s_binding) {
    HelloPacket ack;
    memset(&ack, 0, sizeof(ack));
    ack.magic = RC_MAGIC;
    ack.type = PKT_BIND_ACK;
    ack.version = RC_PROTO_VERSION;
    ack.rxId = s_rxId;
    rcSeal(ack);
    s_radio.writeAckPayload(1, &ack, sizeof(ack));
  } else {
    buildTelemetry();
    s_radio.writeAckPayload(1, &s_tlm, sizeof(s_tlm));
  }
  s_radio.startListening();
}

static void nrfBegin(bool forceBind) {
  SPI.begin(PIN_NRF_SCK, PIN_NRF_MISO, PIN_NRF_MOSI, PIN_NRF_CSN);
  s_nrfOk = s_radio.begin(&SPI) && s_radio.isChipConnected();
  if (!s_nrfOk) {
    Serial.println("nRF24: not found, nRF link disabled");
    return;
  }
  s_radio.setAddressWidth(5);
  s_radio.setCRCLength(RF24_CRC_16);
  s_radio.setAutoAck(true);
  s_radio.enableDynamicPayloads();
  s_radio.enableAckPayload();
  s_radio.setPALevel(NRF_PA_LEVEL, true);

  const bool bound = s_prefs.getBytes("nrfAddr", s_nrfAddr, 5) == 5;
  s_nrfChannel = s_prefs.getUChar("nrfCh", 76);
  s_nrfRate = s_prefs.getUChar("nrfRate", RC_NRF_RATE_1M);
  s_binding = forceBind || !bound;
  if (s_binding) {
    Serial.println("nRF24: BIND MODE - start 'Bind receiver' on the TX");
    nrfListen(RC_NRF_BIND_ADDRESS, RC_NRF_BIND_CHANNEL, RC_NRF_BIND_RATE);
  } else {
    Serial.printf("nRF24: bound, ch %u\n", s_nrfChannel);
    nrfListen(s_nrfAddr, s_nrfChannel, s_nrfRate);
  }
}

static void nrfPoll() {
  if (!s_nrfOk) return;
  uint8_t guard = 0;
  while (s_radio.available() && guard++ < 4) {
    const uint8_t len = s_radio.getDynamicPayloadSize();
    if (len == 0 || len > 32) {
      s_radio.flush_rx();
      break;
    }
    uint8_t buf[32];
    s_radio.read(buf, len);

    ControlPacket ctrl;
    BindPacket bind;
    if (!s_binding && rcParse(buf, len, PKT_CONTROL, ctrl)) {
      onControl(ctrl, SRC_NRF);
      buildTelemetry();
      if (!s_radio.writeAckPayload(1, &s_tlm, sizeof(s_tlm))) {  // keep exactly one fresh ack queued
        s_radio.flush_tx();
        s_radio.writeAckPayload(1, &s_tlm, sizeof(s_tlm));
      }
    } else if (rcParse(buf, len, PKT_BIND, bind) && bind.version == RC_PROTO_VERSION && bind.rfChannel <= 125 &&
               bind.dataRate <= RC_NRF_RATE_2M) {
      if (bind.dataRate == RC_NRF_RATE_250K && !s_radio.isPVariant()) {
        Serial.println("nRF24: 250 kbps requested, but this module is not an nRF24L01+ - ignored");
        continue;
      }
      // Bind (in bind mode) or retune request from the bound TX (normal mode)
      memcpy(s_nrfAddr, bind.address, 5);
      s_nrfChannel = bind.rfChannel;
      s_nrfRate = bind.dataRate;
      s_prefs.putBytes("nrfAddr", s_nrfAddr, 5);
      s_prefs.putUChar("nrfCh", s_nrfChannel);
      s_prefs.putUChar("nrfRate", s_nrfRate);
      Serial.printf("nRF24: %s TX %08lX, ch %u\n", s_binding ? "bound to" : "retuned by",
                    (unsigned long)bind.txId, s_nrfChannel);
      delay(5);  // let the auto-ack leave before reconfiguring
      s_binding = false;
      nrfListen(s_nrfAddr, s_nrfChannel, s_nrfRate);
      break;
    }
  }
}
#endif

// ----------------------------- BLE -------------------------------------------------
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& info) override {
    s_bleConnected = true;
    server->updateConnParams(info.getConnHandle(), 6, 12, 0, 50);  // 7.5-15 ms, 500 ms timeout
    NimBLEDevice::startAdvertising();  // stay discoverable for provisioning
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    s_bleConnected = false;
    NimBLEDevice::startAdvertising();
  }
};

class ControlCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo&) override {
    const NimBLEAttValue v = chr->getValue();
    ControlPacket p;
    if (rcParse(v.data(), v.size(), PKT_CONTROL, p)) onControl(p, SRC_BLE);
  }
};

class WifiCfgCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo&) override {
    const NimBLEAttValue v = chr->getValue();
    WifiConfigPacket cfg;
    if (rcParse(v.data(), v.size(), PKT_WIFI_CFG, cfg) && cfg.version == RC_PROTO_VERSION) {
      cfg.ssid[sizeof(cfg.ssid) - 1] = 0;
      cfg.pass[sizeof(cfg.pass) - 1] = 0;
      s_pendingCfg = cfg;
      s_newWifiCfg = true;  // applied in loop()
    }
  }
};

static ServerCallbacks  s_serverCb;
static ControlCallbacks s_controlCb;
static WifiCfgCallbacks s_wifiCfgCb;

static void bleBegin() {
  NimBLEDevice::init(RX_NAME);
  NimBLEDevice::setPower(9);
  NimBLEDevice::setMTU(185);
  NimBLEDevice::setSecurityAuth(false, false, true);  // Just Works + LE Secure Connections
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(&s_serverCb);
  NimBLEService* svc = server->createService(RC_BLE_SERVICE_UUID);
  NimBLECharacteristic* ctrl = svc->createCharacteristic(RC_BLE_CONTROL_UUID, NIMBLE_PROPERTY::WRITE_NR);
  ctrl->setCallbacks(&s_controlCb);
  s_tlmChar = svc->createCharacteristic(RC_BLE_TLM_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* cfg = svc->createCharacteristic(RC_BLE_WIFI_CFG_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_ENC);
  cfg->setCallbacks(&s_wifiCfgCb);
  server->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData advData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(NimBLEUUID(RC_BLE_SERVICE_UUID));
  NimBLEAdvertisementData scanData;
  scanData.setName(RX_NAME);
  adv->setAdvertisementData(advData);
  adv->setScanResponseData(scanData);
  adv->start();
  Serial.printf("BLE: advertising as %s (%s)\n", RX_NAME, NimBLEDevice::getAddress().toString().c_str());
}

// ----------------------------- WiFi ------------------------------------------------
static void wifiConnect() {
  if (!s_wifiCfgValid) return;
  s_udp.stop();
  s_udpUp = false;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(s_wifiCfg.ssid, s_wifiCfg.pass);
  s_txIp = IPAddress(s_wifiCfg.apIp[0], s_wifiCfg.apIp[1], s_wifiCfg.apIp[2], s_wifiCfg.apIp[3]);
  Serial.printf("WiFi: joining %s\n", s_wifiCfg.ssid);
}

static void wifiPoll(uint32_t now) {
  static uint32_t lastHello = 0;
  if (!s_wifiCfgValid || WiFi.status() != WL_CONNECTED) {
    if (s_udpUp) {
      s_udp.stop();
      s_udpUp = false;
    }
    return;
  }
  if (!s_udpUp) {
    s_udpUp = s_udp.begin(s_wifiCfg.udpPort);
    Serial.printf("WiFi: joined, IP %s\n", WiFi.localIP().toString().c_str());
  }
  for (uint8_t i = 0; i < 4; i++) {
    const int size = s_udp.parsePacket();
    if (size <= 0) break;
    uint8_t buf[64];
    const int len = s_udp.read(buf, sizeof(buf));
    ControlPacket p;
    if (len > 0 && rcParse(buf, (size_t)len, PKT_CONTROL, p)) onControl(p, SRC_WIFI);
  }
  // Announce ourselves until the TX streams control packets to us
  if (!(s_source == SRC_WIFI && now - s_lastMs < 1000) && now - lastHello > 500) {
    lastHello = now;
    HelloPacket h;
    memset(&h, 0, sizeof(h));
    h.magic = RC_MAGIC;
    h.type = PKT_HELLO;
    h.version = RC_PROTO_VERSION;
    h.rxId = s_rxId;
    rcSeal(h);
    s_udp.beginPacket(s_txIp, s_wifiCfg.udpPort);
    s_udp.write(reinterpret_cast<const uint8_t*>(&h), sizeof(h));
    s_udp.endPacket();
  }
}

// ----------------------------- Main ------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BIND_BUTTON, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);
  for (uint8_t i = 0; i < kOutputCount; i++) {
    ledcAttach(kOutputs[i].pin, SERVO_HZ, SERVO_RES_BITS);
    writeServo(kOutputs[i].pin, kOutputs[i].failsafeUs);
  }
#if PIN_BATT_SENSE >= 0
  analogSetPinAttenuation(PIN_BATT_SENSE, ADC_11db);
#endif
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  s_rxId = ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) | ((uint32_t)mac[4] << 8) | mac[5];

  s_prefs.begin("rcrx", false);
  const bool bindHeld = digitalRead(PIN_BIND_BUTTON) == LOW;
#if RX_USE_NRF24
  nrfBegin(bindHeld);
#else
  (void)bindHeld;
#endif
  bleBegin();

  if (s_prefs.getBytes("wifi", &s_wifiCfg, sizeof(s_wifiCfg)) == sizeof(s_wifiCfg) && rcValid(s_wifiCfg, PKT_WIFI_CFG)) {
    s_wifiCfgValid = true;
    wifiConnect();
  }
  Serial.printf("%s ready, id %08lX\n", RX_NAME, (unsigned long)s_rxId);
}

void loop() {
  const uint32_t now = millis();
  static uint32_t lastTlm = 0, lastLq = 0, lastPrint = 0;

  if (s_newWifiCfg) {
    s_newWifiCfg = false;
    s_wifiCfg = s_pendingCfg;
    s_wifiCfgValid = true;
    s_prefs.putBytes("wifi", &s_wifiCfg, sizeof(s_wifiCfg));
    Serial.println("WiFi: new credentials received over BLE");
    wifiConnect();
  }

#if RX_USE_NRF24
  nrfPoll();
#endif
  wifiPoll(now);
  applyOutputs();

  if (now - lastTlm >= TELEMETRY_MS) {
    lastTlm = now;
    buildTelemetry();
    if (s_bleConnected && s_tlmChar) {
      s_tlmChar->setValue(reinterpret_cast<const uint8_t*>(&s_tlm), sizeof(s_tlm));
      s_tlmChar->notify();
    }
    if (s_udpUp && s_source == SRC_WIFI) {
      s_udp.beginPacket(s_txIp, s_wifiCfg.udpPort);
      s_udp.write(reinterpret_cast<const uint8_t*>(&s_tlm), sizeof(s_tlm));
      s_udp.endPacket();
    }
  }

  if (now - lastLq >= 1000) {  // receiver-side link quality over the last second
    lastLq = now;
    portENTER_CRITICAL(&s_mux);
    const uint16_t rx = s_rxCount, miss = s_missCount;
    s_rxCount = 0;
    s_missCount = 0;
    portEXIT_CRITICAL(&s_mux);
    s_lq = (rx + miss) ? (uint8_t)(rx * 100U / (rx + miss)) : 0;
  }

  const bool live = s_lastMs && now - s_lastMs < RX_FAILSAFE_MS;
#if RX_USE_NRF24
  digitalWrite(PIN_STATUS_LED, s_binding ? (now / 100) % 2 : (live ? HIGH : (now / 500) % 2));
#else
  digitalWrite(PIN_STATUS_LED, live ? HIGH : (now / 500) % 2);
#endif

  if (now - lastPrint >= 500) {
    lastPrint = now;
    ControlPacket p;
    portENTER_CRITICAL(&s_mux);
    p = s_last;
    portEXIT_CRITICAL(&s_mux);
    Serial.printf("[%s] %s LQ %u%% ch %u %u %u %u %u %u btn %02X%s\n", kSourceNames[s_source],
                  live ? "LIVE" : "FAILSAFE", s_lq, p.ch[0], p.ch[1], p.ch[2], p.ch[3], p.ch[4], p.ch[5],
                  p.buttons, (p.flags & CTRL_FLAG_HOLD) ? " HOLD" : "");
  }
  delay(1);
}
