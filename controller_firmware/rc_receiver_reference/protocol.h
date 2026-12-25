#pragma once
// =============================================================================
//  RC LINK PROTOCOL v1  -  shared by the transmitter and the RC target.
//  Keep this file byte-identical in controller_firmware/rc_transmitter,
//  controller_firmware/rc_receiver_reference and car_firmware/rc_car.
//
//  All multi-byte fields are little-endian. Every packet starts with
//  RC_MAGIC + type and ends with a CRC-16/CCITT-FALSE over all preceding bytes,
//  so the same packets can travel over nRF24, BLE GATT and UDP unchanged.
// =============================================================================
#include <stdint.h>
#include <stddef.h>

#define RC_PROTO_VERSION 1
#define RC_MAGIC         0xC5

enum RcPacketType : uint8_t {
  PKT_CONTROL   = 0x01,  // TX -> target : channels + buttons            (all links)
  PKT_BIND      = 0x02,  // TX -> target : nRF24 address/channel/rate    (nRF24)
  PKT_WIFI_CFG  = 0x10,  // TX -> target : soft-AP credentials           (BLE write)
  PKT_TELEMETRY = 0x81,  // target -> TX : battery, link quality         (all links)
  PKT_BIND_ACK  = 0x82,  // target -> TX : answer to PKT_BIND in bind mode (nRF24 ack payload)
  PKT_HELLO     = 0x83,  // target -> TX : "I am here" after joining the AP (UDP)
};

#define RC_NUM_CHANNELS 6     // CH1 J1-X, CH2 J1-Y, CH3 J2-X, CH4 J2-Y, CH5 POT1, CH6 POT2
#define RC_NUM_BUTTONS  8     // bit0 UP, 1 DOWN, 2 LEFT, 3 RIGHT, 4 OK, 5 BACK, 6 J1 click, 7 J2 click
#define RC_CH_MIN 1000        // channel values are servo-style microseconds
#define RC_CH_MID 1500
#define RC_CH_MAX 2000

// ControlPacket.flags
#define CTRL_FLAG_HOLD        0x01  // TX is in its menu: target must apply its failsafe / neutral outputs
#define CTRL_FLAG_TX_BATT_LOW 0x02  // transmitter battery is low (informational)

// TelemetryPacket.flags
#define TLM_FLAG_BATT_LOW     0x01  // target considers its battery low
#define TLM_FLAG_FAILSAFE     0x02  // target is currently in failsafe
#define TLM_FLAG_HAS_BATT     0x04  // battMv / battPct fields are valid
#define TLM_FLAG_NOT_ARMED    0x08  // target waits for the throttle to return to neutral
#define TLM_FLAG_BATT_CUTOFF  0x10  // motor is off to protect the battery
#define TLM_FLAG_OBSTACLE_OFF 0x20  // the driver has switched the obstacle stop off
#define TLM_FLAG_SONAR_FAULT  0x40  // obstacle sensor does not answer: no obstacle stop
#define TLM_FLAG_GYRO_FAULT   0x80  // gyro missing or not calibrated: no steering assist

// nRF24 data rate codes used in BindPacket.dataRate
#define RC_NRF_RATE_250K 0
#define RC_NRF_RATE_1M   1
#define RC_NRF_RATE_2M   2

#pragma pack(push, 1)

struct ControlPacket {            // 20 bytes: fits a single BLE ATT write with the default MTU
  uint8_t  magic;
  uint8_t  type;                  // PKT_CONTROL
  uint8_t  seq;                   // increments every packet
  uint8_t  flags;                 // CTRL_FLAG_*
  uint16_t ch[RC_NUM_CHANNELS];   // RC_CH_MIN..RC_CH_MAX
  uint8_t  buttons;               // bitmask, 1 = pressed
  uint8_t  reserved;
  uint16_t crc;
};

struct TelemetryPacket {          // 12 bytes
  uint8_t  magic;
  uint8_t  type;                  // PKT_TELEMETRY
  uint8_t  ackSeq;                // seq of the last control packet the target received
  uint8_t  flags;                 // TLM_FLAG_*
  uint16_t battMv;                // model battery voltage in mV
  uint8_t  battPct;               // 0..100, 255 = unknown
  uint8_t  rxLq;                  // receiver-side link quality 0..100 %, 255 = unknown
  int8_t   rssi;                  // receiver-side RSSI in dBm, 0 = unknown
  uint8_t  reserved;
  uint16_t crc;
};

struct BindPacket {               // 16 bytes
  uint8_t  magic;
  uint8_t  type;                  // PKT_BIND
  uint8_t  version;               // RC_PROTO_VERSION
  uint8_t  address[5];            // nRF24 pipe address to use from now on
  uint8_t  rfChannel;             // 0..125
  uint8_t  dataRate;              // RC_NRF_RATE_*
  uint32_t txId;                  // unique transmitter id (from the ESP32 MAC)
  uint16_t crc;
};

struct HelloPacket {              // 10 bytes - used for PKT_BIND_ACK and PKT_HELLO
  uint8_t  magic;
  uint8_t  type;
  uint8_t  version;
  uint8_t  reserved;
  uint32_t rxId;                  // unique target id
  uint16_t crc;
};

struct WifiConfigPacket {         // 110 bytes, written with response (long write) over BLE
  uint8_t  magic;
  uint8_t  type;                  // PKT_WIFI_CFG
  uint8_t  version;
  uint8_t  channel;               // soft-AP channel (hint, STA scans anyway)
  uint16_t udpPort;               // TX listens and target replies on this port
  uint8_t  apIp[4];               // TX address, e.g. 192.168.4.1
  char     ssid[33];              // zero-terminated
  char     pass[65];              // zero-terminated, WPA2
  uint16_t crc;
};

#pragma pack(pop)

static_assert(sizeof(ControlPacket) == 20, "ControlPacket must stay 20 bytes");
static_assert(sizeof(TelemetryPacket) == 12, "TelemetryPacket size changed");
static_assert(sizeof(BindPacket) == 16, "BindPacket size changed");
static_assert(sizeof(HelloPacket) == 10, "HelloPacket size changed");
static_assert(sizeof(WifiConfigPacket) == 110, "WifiConfigPacket size changed");

// ---- Transport constants --------------------------------------------------------
// BLE GATT service exposed by the target (peripheral)
#define RC_BLE_SERVICE_UUID  "6e2a0001-8d6c-4b5e-9c3a-52435458a001"
#define RC_BLE_CONTROL_UUID  "6e2a0002-8d6c-4b5e-9c3a-52435458a001" // WRITE_NR   : ControlPacket
#define RC_BLE_TLM_UUID      "6e2a0003-8d6c-4b5e-9c3a-52435458a001" // NOTIFY     : TelemetryPacket
#define RC_BLE_WIFI_CFG_UUID "6e2a0004-8d6c-4b5e-9c3a-52435458a001" // WRITE (encrypted) : WifiConfigPacket

// UDP port used in WiFi mode (TX = 192.168.4.1:RC_UDP_PORT)
#define RC_UDP_PORT 4210

// nRF24 bind rendezvous: fixed address/channel/rate, minimum power.
// 1 Mbps works on every nRF24L01 variant (250 kbps needs an nRF24L01+).
static const uint8_t RC_NRF_BIND_ADDRESS[5] = {0xB3, 0x5C, 0x9E, 0x27, 0xD4};
#define RC_NRF_BIND_CHANNEL 40
#define RC_NRF_BIND_RATE    RC_NRF_RATE_1M

// ---- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) --------------------------
static inline uint16_t rcCrc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  while (len--) {
    crc ^= (uint16_t)(*data++) << 8;
    for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

template <typename T>
static inline void rcSeal(T& pkt) {
  pkt.crc = rcCrc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(T) - sizeof(uint16_t));
}

template <typename T>
static inline bool rcValid(const T& pkt, uint8_t expectedType) {
  return pkt.magic == RC_MAGIC && pkt.type == expectedType &&
         pkt.crc == rcCrc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(T) - sizeof(uint16_t));
}

// Parse a raw buffer into a packet struct if the size and CRC match.
template <typename T>
static inline bool rcParse(const uint8_t* buf, size_t len, uint8_t expectedType, T& out) {
  if (len != sizeof(T)) return false;
  for (size_t i = 0; i < sizeof(T); i++) reinterpret_cast<uint8_t*>(&out)[i] = buf[i];
  return rcValid(out, expectedType);
}
