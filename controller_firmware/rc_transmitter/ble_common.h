#pragma once
// NimBLE helpers shared by the Bluetooth link and WiFi provisioning.
#include <Arduino.h>
#include <NimBLEDevice.h>
#include "protocol.h"

namespace BleCommon {
bool init();     // idempotent
void deinit();   // releases the BLE stack (needed before WiFi soft-AP for clean coexistence)
bool initialized();

// Scan for targets advertising RC_BLE_SERVICE_UUID, return the strongest one
// whose RSSI is >= minRssi. Blocks for durationMs.
bool scanStrongest(uint32_t durationMs, int minRssi, NimBLEAddress& out, int* rssiOut);

bool boundAddress(NimBLEAddress& out);           // paired target from settings
void storeBoundAddress(const NimBLEAddress& a);  // persist (save is deferred)

// Connect to the paired (or nearest) target, encrypt the link, write the
// soft-AP credentials and disconnect. Blocking, a few seconds.
bool provisionWifi(const WifiConfigPacket& cfg, char* err, size_t errLen);
}  // namespace BleCommon
