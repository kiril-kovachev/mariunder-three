#include "link_wifi.h"
#include "esp_wifi.h"
#include "ble_common.h"
#include "device_id.h"

WifiLink::WifiLink() : RcLink(LINK_WIFI) { deviceApSsid(m_ssid, sizeof(m_ssid), WIFI_AP_SSID_PREFIX); }

void WifiLink::apInfo(char* ssid, size_t ssidLen, char* pass, size_t passLen) {
  deviceApSsid(ssid, ssidLen, WIFI_AP_SSID_PREFIX);
  strlcpy(pass, g_settings.wifiPass[0] ? g_settings.wifiPass : "(not created yet)", passLen);
}

bool WifiLink::begin() {
  m_eventId = WiFi.onEvent(
      [this](arduino_event_id_t, arduino_event_info_t) { m_staLeft = true; },
      ARDUINO_EVENT_WIFI_AP_STADISCONNECTED);
  resetLiveness();
  setDetail("%s", m_ssid);
  // First time with these credentials: teach them to the target first.
  m_phase = g_settings.wifiProvisioned ? PH_START_AP : PH_PROVISION;
  m_provAttempts = 0;
  setState(LS_SEARCHING);
  return true;
}

void WifiLink::end() {
  stopAp(true);
  if (m_eventId) {
    WiFi.removeEvent(m_eventId);
    m_eventId = 0;
  }
  BleCommon::deinit();
  setState(LS_IDLE);
}

// Called only while a radio (BT or WiFi) is running: esp_random() is then a
// true hardware RNG.
void WifiLink::ensurePassword() {
  if (strlen(g_settings.wifiPass) >= 8) return;
  static const char kAlphabet[] = "abcdefghjkmnpqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  const uint8_t len = WIFI_PASSWORD_LEN < sizeof(g_settings.wifiPass) ? WIFI_PASSWORD_LEN : sizeof(g_settings.wifiPass) - 1;
  for (uint8_t i = 0; i < len; i++) g_settings.wifiPass[i] = kAlphabet[esp_random() % (sizeof(kAlphabet) - 1)];
  g_settings.wifiPass[len] = 0;
  g_settings.wifiProvisioned = 0;
  settingsRequestSave();
  RC_LOG("WiFi: new AP password generated");
}

void WifiLink::startAp() {
  m_wifiOn = true;  // ADC2 is WiFi's from here on: let the control task see it before WiFi starts
  vTaskDelay(pdMS_TO_TICKS(4 * CONTROL_TICK_MS));
  WiFi.persistent(false);  // never write credentials to the WiFi NVS area
  WiFi.mode(WIFI_AP);
  ensurePassword();
  const bool ok = WiFi.softAP(m_ssid, g_settings.wifiPass, g_settings.wifiChannel, 0 /*visible*/, 1 /*one client*/);
  const IPAddress ip(WIFI_AP_IP);
  const IPAddress mask(WIFI_AP_NETMASK);
  WiFi.softAPConfig(ip, ip, mask);
  WiFi.setSleep(false);  // no modem power-save: lowest latency

  xSemaphoreTake(g_linkMutex, portMAX_DELAY);
  m_udp.begin(RC_UDP_PORT);
  m_udpReady = true;
  xSemaphoreGive(g_linkMutex);

  setDetail("%s", m_ssid);
  RC_LOG("WiFi: AP %s ch%u %s", m_ssid, g_settings.wifiChannel, ok ? "up" : "FAILED");
  if (!ok) emit(LEV_ERROR, "WiFi AP failed");
}

void WifiLink::stopAp(bool mutexHeld) {
  if (!mutexHeld) xSemaphoreTake(g_linkMutex, portMAX_DELAY);
  m_udpReady = false;
  m_udp.stop();
  if (!mutexHeld) xSemaphoreGive(g_linkMutex);
  m_targetKnown = false;
  if (m_wifiOn) {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    m_wifiOn = false;
  }
}

bool WifiLink::provision(char* err, size_t errLen) {
  if (!BleCommon::init()) {
    snprintf(err, errLen, "BLE init failed");
    return false;
  }
  ensurePassword();

  WifiConfigPacket cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = RC_MAGIC;
  cfg.type = PKT_WIFI_CFG;
  cfg.version = RC_PROTO_VERSION;
  cfg.channel = g_settings.wifiChannel;
  cfg.udpPort = RC_UDP_PORT;
  const IPAddress ip(WIFI_AP_IP);
  for (uint8_t i = 0; i < 4; i++) cfg.apIp[i] = ip[i];
  strlcpy(cfg.ssid, m_ssid, sizeof(cfg.ssid));
  strlcpy(cfg.pass, g_settings.wifiPass, sizeof(cfg.pass));
  rcSeal(cfg);

  const bool ok = BleCommon::provisionWifi(cfg, err, errLen);
  BleCommon::deinit();
  return ok;
}

void WifiLink::learnPeer() {
  m_targetIp = m_udp.remoteIP();
  m_targetPort = m_udp.remotePort();
  if (!m_targetKnown) RC_LOG("WiFi: target at %s:%u", m_targetIp.toString().c_str(), m_targetPort);
  m_targetKnown = true;
}

void WifiLink::sendControl(const ControlPacket& pkt, uint32_t now) {
  if (!m_udpReady) return;

  for (uint8_t i = 0; i < 4; i++) {  // drain a few datagrams per slot
    const int size = m_udp.parsePacket();
    if (size <= 0) break;
    uint8_t buf[64];
    const int len = m_udp.read(buf, sizeof(buf));
    if (len <= 0) continue;
    TelemetryPacket tlm;
    HelloPacket hello;
    if (rcParse(buf, (size_t)len, PKT_TELEMETRY, tlm)) {
      learnPeer();
      handleTelemetry(tlm, now);
      setLq(tlm.rxLq);
      markResponse(now);
    } else if (rcParse(buf, (size_t)len, PKT_HELLO, hello)) {
      learnPeer();
      markResponse(now);
    }
  }

  if (m_targetKnown) {
    m_udp.beginPacket(m_targetIp, m_targetPort);
    m_udp.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    m_udp.endPacket();  // may fail if lwIP is out of buffers: the next packet supersedes it
  }
}

void WifiLink::service(uint32_t now) {
  if (m_restartRequest.exchange(false)) {  // channel changed: restart the AP, target re-scans
    stopAp(false);
    m_phase = PH_START_AP;
  }
  if (m_provisionRequest.exchange(false)) {
    stopAp(false);
    m_provAttempts = 0;
    m_roundFails = 0;
    m_autoProvision = true;
    m_phase = PH_PROVISION;
  }
  // Handled between two attempts. The target may know the login already, so start the AP anyway.
  if (m_provisionCancel.exchange(false) && m_phase == PH_PROVISION) {
    m_provAttempts = 0;
    m_autoProvision = false;
    resetLiveness();
    setState(LS_SEARCHING);
    m_phase = PH_START_AP;
    emit(LEV_BIND_FAIL, "Provision cancelled");
  }
  if (m_staLeft.exchange(false)) {
    m_targetKnown = false;
    peerGone(true);
    if (m_phase == PH_RUNNING) {
      m_phase = PH_WAIT_TARGET;
      m_phaseStart = now;
      setHint("Waiting for target");
    }
  }

  switch (m_phase) {
    case PH_PROVISION: {
      setState(LS_BINDING);
      setHint("BLE provisioning");
      char err[24];
      if (provision(err, sizeof(err))) {
        g_settings.wifiProvisioned = 1;
        settingsRequestSave();
        m_roundFails = 0;
        emit(LEV_BIND_OK, "Target provisioned");
      } else if (++m_provAttempts < WIFI_PROVISION_ATTEMPTS) {
        setHint("%s", err);
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
      } else {
        // Alarm only on the first failed round; afterwards retry quietly
        // (the target may simply be switched off).
        emit(m_roundFails == 0 ? LEV_BIND_FAIL : LEV_INFO, err);
        if (m_roundFails < 255) m_roundFails++;
      }
      m_provAttempts = 0;
      resetLiveness();
      setState(LS_SEARCHING);
      m_phase = PH_START_AP;
      break;
    }
    case PH_START_AP:
      startAp();
      m_phase = PH_WAIT_TARGET;
      m_phaseStart = millis();
      setHint("Waiting for target");
      break;
    case PH_WAIT_TARGET:
      if (m_targetKnown) {
        m_phase = PH_RUNNING;
        setHint("%s", "");
      } else if (m_autoProvision && now - m_phaseStart > (m_roundFails ? 3UL * WIFI_JOIN_TIMEOUT_MS : (uint32_t)WIFI_JOIN_TIMEOUT_MS)) {
        RC_LOG("WiFi: target did not join, re-provisioning over BLE");
        stopAp(false);
        m_phase = PH_PROVISION;
      }
      break;
    case PH_RUNNING:
      if (now - m_lastRssi >= 1000) {
        m_lastRssi = now;
        wifi_sta_list_t list;
        if (esp_wifi_ap_get_sta_list(&list) == ESP_OK && list.num > 0) setRssi(list.sta[0].rssi);
      }
      break;
  }
}
