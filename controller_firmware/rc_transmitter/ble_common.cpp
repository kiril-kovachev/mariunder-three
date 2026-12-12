#include "ble_common.h"
#include "config.h"
#include "settings.h"

namespace {
bool s_init = false;
}

namespace BleCommon {

bool init() {
  if (s_init) return true;
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEDevice::setPower(BLE_TX_POWER_DBM);
  NimBLEDevice::setMTU(BLE_MTU);
  // LE Secure Connections, "Just Works", no bonding: every connection gets a
  // fresh encryption key, so there are no stale bonds after a reflash.
  NimBLEDevice::setSecurityAuth(false, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  s_init = true;
  RC_LOG("BLE: stack up");
  return true;
}

void deinit() {
  if (!s_init) return;
  NimBLEDevice::deinit(true);  // also deletes clients
  s_init = false;
  RC_LOG("BLE: stack down");
}

bool initialized() { return s_init; }

bool scanStrongest(uint32_t durationMs, int minRssi, NimBLEAddress& out, int* rssiOut) {
  if (!init()) return false;
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(100);
  NimBLEScanResults results = scan->getResults(durationMs, false);

  const NimBLEUUID service(RC_BLE_SERVICE_UUID);
  bool found = false;
  int best = -127;
  for (int i = 0; i < (int)results.getCount(); i++) {
    const NimBLEAdvertisedDevice* dev = results.getDevice(i);
    if (!dev || !dev->isAdvertisingService(service)) continue;
    const int rssi = dev->getRSSI();
    if (rssi < minRssi) continue;
    if (!found || rssi > best) {
      best = rssi;
      out = dev->getAddress();
      found = true;
    }
  }
  scan->clearResults();
  if (found) {
    if (rssiOut) *rssiOut = best;
    RC_LOG("BLE: target %s rssi %d", out.toString().c_str(), best);
  }
  return found;
}

bool boundAddress(NimBLEAddress& out) {
  if (!settingsHasBleTarget()) return false;
  out = NimBLEAddress(std::string(g_settings.bleAddr), g_settings.bleAddrType);
  return true;
}

void storeBoundAddress(const NimBLEAddress& a) {
  const std::string s = a.toString();
  strlcpy(g_settings.bleAddr, s.c_str(), sizeof(g_settings.bleAddr));
  g_settings.bleAddrType = a.getType();
  settingsRequestSave();
}

bool provisionWifi(const WifiConfigPacket& cfg, char* err, size_t errLen) {
  if (!init()) {
    snprintf(err, errLen, "BLE init failed");
    return false;
  }
  NimBLEAddress addr;
  if (!boundAddress(addr)) {
    int rssi = 0;
    if (!scanStrongest(BLE_SCAN_TIME_MS, BLE_PAIR_MIN_RSSI, addr, &rssi)) {
      snprintf(err, errLen, "No BLE target found");
      return false;
    }
    storeBoundAddress(addr);
  }

  NimBLEClient* client = NimBLEDevice::createClient();
  if (!client) {
    snprintf(err, errLen, "BLE client alloc");
    return false;
  }
  client->setConnectTimeout(BLE_CONNECT_TIMEOUT_MS);

  bool ok = false;
  if (!client->connect(addr, true)) {
    snprintf(err, errLen, "Target unreachable");
  } else {
    client->secureConnection();  // credentials characteristic requires encryption
    NimBLERemoteService* svc = client->getService(RC_BLE_SERVICE_UUID);
    NimBLERemoteCharacteristic* chr = svc ? svc->getCharacteristic(RC_BLE_WIFI_CFG_UUID) : nullptr;
    if (!chr) {
      snprintf(err, errLen, "No WiFi config svc");
    } else if (!chr->writeValue(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg), true)) {
      snprintf(err, errLen, "Target rejected cfg");
    } else {
      ok = true;
    }
    client->disconnect();
  }
  NimBLEDevice::deleteClient(client);
  RC_LOG("BLE: WiFi provisioning %s", ok ? "OK" : err);
  return ok;
}

}  // namespace BleCommon
