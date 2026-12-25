#include "link_ble.h"
#include <NimBLEDevice.h>
#include "ble_common.h"

namespace {

BleLink* volatile s_active = nullptr;

// HCI disconnect reasons as reported by NimBLE (BLE_HS_ERR_HCI_BASE + code)
constexpr int kReasonRemoteTerminated = 0x213;  // peer closed the link on purpose
constexpr int kReasonLocalTerminated  = 0x216;  // we closed it

class ClientCallbacks : public NimBLEClientCallbacks {
 public:
  void onDisconnect(NimBLEClient* client, int reason) override {
    (void)client;
    BleLink* link = s_active;
    if (link) link->onDisconnected(reason);
  }
};
ClientCallbacks s_callbacks;

void notifyCallback(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) {
  (void)chr;
  (void)isNotify;
  BleLink* link = s_active;
  if (link) link->onTelemetry(data, len);
}

}  // namespace

BleLink::BleLink() : RcLink(LINK_BLE) { m_attrLock = xSemaphoreCreateMutex(); }

BleLink::~BleLink() { vSemaphoreDelete(m_attrLock); }

bool BleLink::begin() {
  s_active = this;
  if (!BleCommon::init()) {
    setState(LS_ERROR);
    setHint("BLE init failed");
    emit(LEV_ERROR, "BLE init failed");
    return false;
  }
  m_client = NimBLEDevice::createClient();
  m_client->setClientCallbacks(&s_callbacks, false);
  m_client->setConnectionParams(BLE_CONN_INTERVAL_MIN, BLE_CONN_INTERVAL_MAX, 0, BLE_SUPERVISION_TIMEOUT);
  m_client->setConnectTimeout(BLE_CONNECT_TIMEOUT_MS);
  resetLiveness();
  setState(LS_SEARCHING);
  updateDetail();
  return true;
}

void BleLink::end() {
  m_ready = false;
  xSemaphoreTake(m_attrLock, portMAX_DELAY);
  m_ctrl = nullptr;
  xSemaphoreGive(m_attrLock);
  s_active = nullptr;
  if (m_client && m_client->isConnected()) m_client->disconnect();
  BleCommon::deinit();  // deletes m_client
  m_client = nullptr;
  setState(LS_IDLE);
}

void BleLink::updateDetail() {
  if (settingsHasBleTarget()) {
    const size_t n = strlen(g_settings.bleAddr);
    setDetail("%s", n > 8 ? g_settings.bleAddr + n - 8 : g_settings.bleAddr);  // "dd:ee:ff"
  } else {
    setDetail("unpaired");
  }
}

void BleLink::onDisconnected(int reason) {
  m_ready = false;
  m_disconnectReason = reason;
  m_disconnected = true;
}

void BleLink::onTelemetry(const uint8_t* data, size_t len) {
  TelemetryPacket t;
  if (!rcParse(data, len, PKT_TELEMETRY, t)) return;
  const uint32_t now = millis();
  handleTelemetry(t, now);
  setLq(t.rxLq);
  markResponse(now);
}

bool BleLink::connectTo(const NimBLEAddress& addr) {
  xSemaphoreTake(m_attrLock, portMAX_DELAY);
  m_ready = false;
  m_ctrl = nullptr;  // attributes are rebuilt by connect()
  xSemaphoreGive(m_attrLock);

  m_disconnected = false;  // before connecting: a drop from here on must not be forgotten
  if (!m_client->connect(addr, true)) return false;

  NimBLERemoteService* svc = m_client->getService(RC_BLE_SERVICE_UUID);
  NimBLERemoteCharacteristic* ctrl = svc ? svc->getCharacteristic(RC_BLE_CONTROL_UUID) : nullptr;
  NimBLERemoteCharacteristic* tlm = svc ? svc->getCharacteristic(RC_BLE_TLM_UUID) : nullptr;
  if (!ctrl || !ctrl->canWriteNoResponse()) {
    RC_LOG("BLE: target has no RC control characteristic");
    m_client->disconnect();
    return false;
  }
  if (tlm && tlm->canNotify()) {
    tlm->subscribe(true, notifyCallback, false);
  } else {
    RC_LOG("BLE: target has no telemetry - link state will read as lost");
  }

  resetLiveness();
  xSemaphoreTake(m_attrLock, portMAX_DELAY);
  m_ctrl = ctrl;
  m_ready = true;
  xSemaphoreGive(m_attrLock);
  if (!m_client->isConnected()) {  // dropped while subscribing
    m_ready = false;
    return false;
  }
  setHint("%s", "");
  RC_LOG("BLE: connected to %s", addr.toString().c_str());
  return true;
}

void BleLink::sendControl(const ControlPacket& pkt, uint32_t now) {
  (void)now;
  if (!m_ready) return;
  if (xSemaphoreTake(m_attrLock, 0) != pdTRUE) return;
  if (m_ready && m_ctrl) m_ctrl->writeValue(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt), false);
  xSemaphoreGive(m_attrLock);
}

void BleLink::service(uint32_t now) {
  if (!m_client) return;

  if (m_disconnected.exchange(false)) {
    const int reason = m_disconnectReason;
    RC_LOG("BLE: disconnected, reason 0x%X", reason);
    peerGone(reason == kReasonRemoteTerminated || reason == kReasonLocalTerminated);
    m_retryAt = now + 300;
  }

  if (m_pairCancel.exchange(false) && m_pairing) {
    m_pairing = false;
    setState(LS_SEARCHING);
    emit(LEV_BIND_FAIL, "Pairing cancelled");
  }

  if (m_pairRequest.exchange(false)) {
    m_ready = false;
    if (m_client->isConnected()) m_client->disconnect();
    m_pairing = true;
    m_pairStart = now;
    setState(LS_BINDING);
    setHint("Scanning targets");
  }

  if (m_pairing) {
    if (now - m_pairStart > BLE_PAIR_TIMEOUT_MS) {
      m_pairing = false;
      setState(LS_SEARCHING);
      updateDetail();
      emit(LEV_BIND_FAIL, "No BLE target found");
      return;
    }
    NimBLEAddress addr;
    int rssi = 0;
    if (BleCommon::scanStrongest(BLE_SCAN_TIME_MS, BLE_PAIR_MIN_RSSI, addr, &rssi)) {
      setHint("Connecting %d dBm", rssi);
      if (connectTo(addr)) {
        BleCommon::storeBoundAddress(addr);
        m_pairing = false;
        setState(LS_SEARCHING);  // -> CONNECTED as soon as telemetry arrives
        updateDetail();
        emit(LEV_BIND_OK, "Target paired");
      }
    }
    return;
  }

  if (!m_ready) {
    NimBLEAddress addr;
    if (!BleCommon::boundAddress(addr)) {
      setHint("Not paired: see menu");
      vTaskDelay(pdMS_TO_TICKS(100));
      return;
    }
    if ((int32_t)(now - m_retryAt) < 0) return;
    setHint("Connecting...");
    if (!connectTo(addr)) {
      setHint("Target not found");
      m_retryAt = millis() + 500;
    }
    return;
  }

  if (now - m_lastRssi >= 1000) {
    m_lastRssi = now;
    const int rssi = m_client->getRssi();
    if (rssi != 0) setRssi(rssi);
  }
}
