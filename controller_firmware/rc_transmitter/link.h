#pragma once
// Common interface + connection state machine for all link types.
//
// Threading contract:
//   begin()/end()/applySettings()  link task, global link mutex held
//   sendControl()/evaluate()       control task, global link mutex held
//   service()                      link task, mutex NOT held (may block, e.g. BLE connect);
//                                  an implementation takes the mutex itself around
//                                  anything that touches hardware used by sendControl().
#include <Arduino.h>
#include "config.h"
#include "protocol.h"
#include "settings.h"

enum LinkState : uint8_t {
  LS_IDLE = 0,       // not started
  LS_SEARCHING,      // running, no answer from a target yet
  LS_CONNECTED,      // target answers
  LS_SIGNAL_LOST,    // target stopped answering (still trying)
  LS_BINDING,        // bind / pair / provisioning in progress
  LS_ERROR,          // hardware problem (e.g. nRF24 not found)
};

enum LinkEvent : uint8_t {
  LEV_CONNECTED, LEV_SIGNAL_LOST, LEV_DISCONNECTED,
  LEV_BIND_OK, LEV_BIND_FAIL, LEV_ERROR, LEV_INFO,
};

struct Telemetry {
  bool     valid;
  uint32_t rxMs;      // millis() when received
  uint16_t battMv;
  uint8_t  battPct;   // 255 = unknown
  uint8_t  flags;     // TLM_FLAG_*
  uint8_t  rxLq;      // 255 = unknown
  int8_t   rssi;      // 0 = unknown
};

struct LinkStatus {
  uint8_t   type;        // LinkType
  LinkState state;
  uint8_t   lq;          // link quality %, 255 = unknown
  int16_t   rssi;        // dBm measured by the TX, 0 = unknown
  Telemetry tlm;
  char      detail[22];  // e.g. "CH76 1M HIGH", "RCTX-1A2B"
  char      hint[22];    // e.g. "Not paired", "Provisioning"
};

typedef void (*LinkEventHandler)(LinkEvent ev, const char* msg);

extern SemaphoreHandle_t g_linkMutex;  // created by LinkManager

class RcLink {
 public:
  explicit RcLink(LinkType type);
  virtual ~RcLink() {}

  virtual bool begin() = 0;
  virtual void end() = 0;
  virtual void sendControl(const ControlPacket& pkt, uint32_t now) = 0;
  virtual void service(uint32_t now) { (void)now; }
  virtual void startBind() {}         // nRF24 bind / BLE pair / WiFi provision
  virtual void cancelBind() {}
  virtual void applySettings() {}     // radio parameters changed in the menu
  virtual bool usesAdc2() const { return false; }  // true while WiFi is on

  void evaluate(uint32_t now);        // state transitions + events (control task)
  void getStatus(LinkStatus& out);
  void setEventHandler(LinkEventHandler h) { m_handler = h; }

 protected:
  void setState(LinkState s);
  LinkState state();
  void setDetail(const char* fmt, ...);
  void setHint(const char* fmt, ...);
  void setLq(uint8_t lq);
  void setRssi(int16_t rssi);
  void recordTx(bool acked);                 // sliding-window LQ for acknowledged links
  void markResponse(uint32_t now);           // target proved it is alive
  void handleTelemetry(const TelemetryPacket& p, uint32_t now);
  void peerGone(bool graceful);              // explicit disconnect (BLE/WiFi)
  void resetLiveness();
  void emit(LinkEvent ev, const char* msg = nullptr);

  portMUX_TYPE      m_mux;
  LinkStatus        m_status;
  volatile uint32_t m_lastResponse = 0;
  uint32_t          m_lostSince = 0;
  uint64_t          m_window = 0;
  uint8_t           m_windowFill = 0;
  LinkEventHandler  m_handler = nullptr;
};

const char* linkTypeName(uint8_t type);
const char* linkStateName(LinkState s);
