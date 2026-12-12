#pragma once
// Owns the active link, runs the link task and exposes a cached status.
#include "link.h"

namespace LinkManager {

enum Request : uint8_t {
  REQ_SWITCH = 0,     // (re)start the link selected in g_settings.linkType
  REQ_BIND,           // nRF24 bind / BLE pair / WiFi provision
  REQ_CANCEL_BIND,
  REQ_APPLY,          // radio parameters changed
  REQ_SHUTDOWN,       // stop everything (sleep)
};

void begin(LinkEventHandler handler);
void request(Request r);
void controlTick(const ControlPacket* pkt, uint32_t now);  // control task; pkt == nullptr: no packet this tick
void getStatus(LinkStatus& out);                          // any task (cached copy)
bool adc2Available();
bool shutdown(uint32_t timeoutMs);                        // blocking, for sleep entry

}  // namespace LinkManager
