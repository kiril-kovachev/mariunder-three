#pragma once
// Stable per-unit identifiers derived from the factory MAC address.
#include <Arduino.h>
#include "esp_mac.h"
#include "protocol.h"

static inline void deviceMac(uint8_t mac[6]) { esp_efuse_mac_get_default(mac); }

static inline uint32_t deviceId() {
  uint8_t m[6];
  deviceMac(m);
  return ((uint32_t)m[2] << 24) | ((uint32_t)m[3] << 16) | ((uint32_t)m[4] << 8) | m[5];
}

// 5-byte nRF24 pipe address unique to this transmitter. Bytes that look like the
// radio preamble (0x00 / 0x55 / 0xAA / 0xFF) are avoided.
static inline void deviceNrfAddress(uint8_t out[5]) {
  static const uint8_t salt[5] = {0x3A, 0xC9, 0x5E, 0x71, 0x0D};
  uint8_t m[6];
  deviceMac(m);
  for (uint8_t i = 0; i < 5; i++) {
    uint8_t b = m[5 - i] ^ salt[i];
    if (b == 0x00 || b == 0x55 || b == 0xAA || b == 0xFF) b ^= 0x5A;
    out[i] = b;
  }
  if (memcmp(out, RC_NRF_BIND_ADDRESS, 5) == 0) out[0] ^= 0x0F;
}

static inline void deviceApSsid(char* out, size_t len, const char* prefix) {
  uint8_t m[6];
  deviceMac(m);
  snprintf(out, len, "%s%02X%02X", prefix, m[4], m[5]);
}
