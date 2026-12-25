#pragma once
// Bluetooth LE link: TX = GATT client (central), target = GATT server.
// Control packets: write-without-response at the packet rate.
// Telemetry: notifications from the target.
#include <atomic>
#include "link.h"

class NimBLEClient;
class NimBLERemoteCharacteristic;
class NimBLEAddress;

class BleLink : public RcLink {
 public:
  BleLink();
  ~BleLink() override;
  bool begin() override;
  void end() override;
  void sendControl(const ControlPacket& pkt, uint32_t now) override;
  void service(uint32_t now) override;
  void startBind() override { m_pairRequest = true; }
  void cancelBind() override { m_pairCancel = true; }

  // NimBLE callbacks (host task)
  void onDisconnected(int reason);
  void onTelemetry(const uint8_t* data, size_t len);

 private:
  bool connectTo(const NimBLEAddress& addr);
  void updateDetail();

  NimBLEClient*               m_client = nullptr;
  NimBLERemoteCharacteristic* m_ctrl = nullptr;
  SemaphoreHandle_t           m_attrLock = nullptr;
  std::atomic<bool>           m_ready{false};
  std::atomic<bool>           m_disconnected{false};
  std::atomic<int>            m_disconnectReason{0};
  std::atomic<bool>           m_pairRequest{false};
  std::atomic<bool>           m_pairCancel{false};
  bool                        m_pairing = false;
  uint32_t                    m_pairStart = 0;
  uint32_t                    m_retryAt = 0;
  uint32_t                    m_lastRssi = 0;
};
