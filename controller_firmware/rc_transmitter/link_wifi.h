#pragma once
// WiFi link: the TX runs a WPA2 soft access point; the RC target joins it and
// exchanges packets over UDP. The target learns the AP credentials over BLE
// (provisioning) before the AP starts - softAP + BLE connection coexistence is
// flagged unstable by Espressif, so the two radios are never active together.
#include <atomic>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "link.h"

class WifiLink : public RcLink {
 public:
  WifiLink();
  bool begin() override;
  void end() override;
  void sendControl(const ControlPacket& pkt, uint32_t now) override;
  void service(uint32_t now) override;
  void startBind() override { m_provisionRequest = true; }
  void cancelBind() override { m_provisionCancel = true; }
  void applySettings() override { m_restartRequest = true; }
  bool usesAdc2() const override { return m_wifiOn; }

  static void apInfo(char* ssid, size_t ssidLen, char* pass, size_t passLen);

 private:
  enum Phase : uint8_t { PH_PROVISION, PH_START_AP, PH_WAIT_TARGET, PH_RUNNING };

  void ensurePassword();
  void startAp();
  void stopAp(bool mutexHeld);
  bool provision(char* err, size_t errLen);
  void learnPeer();

  WiFiUDP                m_udp;
  IPAddress              m_targetIp;
  uint16_t               m_targetPort = 0;
  char                   m_ssid[33];
  Phase                  m_phase = PH_START_AP;
  uint32_t               m_phaseStart = 0;
  uint32_t               m_lastRssi = 0;
  uint8_t                m_provAttempts = 0;
  uint8_t                m_roundFails = 0;   // consecutive failed provisioning rounds
  bool                   m_autoProvision = true;  // off after a cancel, until asked again
  network_event_handle_t m_eventId = 0;
  volatile bool          m_wifiOn = false;
  std::atomic<bool>      m_udpReady{false};
  std::atomic<bool>      m_targetKnown{false};
  std::atomic<bool>      m_staLeft{false};
  std::atomic<bool>      m_provisionRequest{false};
  std::atomic<bool>      m_provisionCancel{false};
  std::atomic<bool>      m_restartRequest{false};
};
