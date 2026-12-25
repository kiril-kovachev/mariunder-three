#pragma once
// nRF24L01(+) link: TX in PTX mode, auto-ack with ack payloads carrying telemetry.
// All SPI access happens in the control task (sendControl), so bind and channel
// changes are non-blocking state machines advanced once per packet slot.
#include <atomic>
#include "link.h"

class RF24;

class NrfLink : public RcLink {
 public:
  NrfLink();
  ~NrfLink() override;
  bool begin() override;
  void end() override;
  void sendControl(const ControlPacket& pkt, uint32_t now) override;
  void startBind() override { m_requests.fetch_or(REQ_BIND); }
  void cancelBind() override { m_requests.fetch_or(REQ_CANCEL); }
  void applySettings() override { m_requests.fetch_or(REQ_APPLY); }

 private:
  enum Mode : uint8_t { M_NORMAL, M_BIND, M_RF_UPDATE, M_VERIFY };
  static const uint8_t REQ_BIND = 0x01, REQ_CANCEL = 0x02, REQ_APPLY = 0x04;

  bool initRadio();
  bool settingsIntact();                 // module answers and has not been reset
  bool radioError(const char* msg);      // always returns false
  void restartRadio(uint32_t now);
  void configure(uint8_t channel, uint8_t rate, const uint8_t* address, uint8_t pa);
  void drainAckPayloads(uint32_t now);
  void makeBind(BindPacket& b, uint8_t channel, uint8_t rate);
  void beginBindMode(uint32_t now);
  void tuneToBind();
  void bindStep(uint32_t now);
  void finishBind(bool ok, const char* msg);
  void applyPending();
  void rfUpdateStep(uint32_t now);
  void beginVerify(uint8_t channel, uint8_t rate, bool bind, uint32_t now);
  void verifyStep(const ControlPacket& pkt, uint32_t now);
  void updateDetail();
  bool fixUnsupportedRate();             // 250 kbps on a non-"+" module -> 1 Mbps

  RF24*            m_radio = nullptr;
  bool             m_ok = false;
  bool             m_pVariant = true;   // nRF24L01+ (supports 250 kbps)
  uint8_t          m_addr[5];
  uint8_t          m_curChannel = 0, m_curRate = 0, m_curPa = 0;
  uint8_t          m_pendingChannel = 0, m_pendingRate = 0;
  uint8_t          m_oldChannel = 0, m_oldRate = 0;   // to go back to if the receiver stays silent
  Mode             m_mode = M_NORMAL;
  uint32_t         m_modeStart = 0;
  uint32_t         m_verifyStart = 0;
  bool             m_verifyBind = false;
  bool             m_unproven = false;  // restarted, no transmission has completed since
  uint16_t         m_rfTries = 0;
  uint32_t         m_lastChipCheck = 0;
  uint32_t         m_lastInitTry = 0;
  std::atomic<uint8_t> m_requests{0};
};
