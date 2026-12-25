#include "link.h"
#include <stdarg.h>

RcLink::RcLink(LinkType type) {
  m_mux = portMUX_INITIALIZER_UNLOCKED;
  memset(&m_status, 0, sizeof(m_status));
  m_status.type = type;
  m_status.state = LS_IDLE;
  m_status.lq = 255;
  m_status.tlm.battPct = 255;
  m_status.tlm.rxLq = 255;
}

void RcLink::getStatus(LinkStatus& out) {
  portENTER_CRITICAL(&m_mux);
  out = m_status;
  portEXIT_CRITICAL(&m_mux);
}

void RcLink::setState(LinkState s) {
  portENTER_CRITICAL(&m_mux);
  m_status.state = s;
  portEXIT_CRITICAL(&m_mux);
}

LinkState RcLink::state() {
  portENTER_CRITICAL(&m_mux);
  LinkState s = m_status.state;
  portEXIT_CRITICAL(&m_mux);
  return s;
}

void RcLink::setDetail(const char* fmt, ...) {
  char buf[sizeof(m_status.detail)];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  portENTER_CRITICAL(&m_mux);
  memcpy(m_status.detail, buf, sizeof(buf));
  portEXIT_CRITICAL(&m_mux);
}

void RcLink::setHint(const char* fmt, ...) {
  char buf[sizeof(m_status.hint)];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  portENTER_CRITICAL(&m_mux);
  memcpy(m_status.hint, buf, sizeof(buf));
  portEXIT_CRITICAL(&m_mux);
}

void RcLink::setLq(uint8_t lq) {
  portENTER_CRITICAL(&m_mux);
  m_status.lq = lq;
  portEXIT_CRITICAL(&m_mux);
}

void RcLink::setRssi(int16_t rssi) {
  portENTER_CRITICAL(&m_mux);
  m_status.rssi = rssi;
  portEXIT_CRITICAL(&m_mux);
}

void RcLink::recordTx(bool acked) {
  m_window = (m_window << 1) | (acked ? 1ULL : 0ULL);
  if (m_windowFill < 64) m_windowFill++;
  const uint64_t mask = (m_windowFill >= 64) ? ~0ULL : ((1ULL << m_windowFill) - 1);
  const uint8_t good = (uint8_t)__builtin_popcountll(m_window & mask);
  setLq((uint8_t)((good * 100U) / m_windowFill));
}

void RcLink::markResponse(uint32_t now) { m_lastResponse = now ? now : 1; }

void RcLink::handleTelemetry(const TelemetryPacket& p, uint32_t now) {
  portENTER_CRITICAL(&m_mux);
  m_status.tlm.valid   = true;
  m_status.tlm.rxMs    = now;
  m_status.tlm.battMv  = p.battMv;
  m_status.tlm.battPct = p.battPct;
  m_status.tlm.flags   = p.flags;
  m_status.tlm.rxLq    = p.rxLq;
  m_status.tlm.rssi    = p.rssi;
  portEXIT_CRITICAL(&m_mux);
}

void RcLink::resetLiveness() {
  m_lastResponse = 0;
  m_window = 0;
  m_windowFill = 0;
  setLq(255);
}

void RcLink::peerGone(bool graceful) {
  const LinkState s = state();
  m_lastResponse = 0;
  if (s == LS_CONNECTED || s == LS_SIGNAL_LOST) {
    if (graceful) {
      setState(LS_SEARCHING);
      emit(LEV_DISCONNECTED, "Target disconnected");
    } else if (s == LS_CONNECTED) {
      m_lostSince = millis();
      setState(LS_SIGNAL_LOST);
      emit(LEV_SIGNAL_LOST, "SIGNAL LOST");
    }
  }
}

void RcLink::emit(LinkEvent ev, const char* msg) {
  if (m_handler) m_handler(ev, msg);
}

void RcLink::evaluate(uint32_t now) {
  const LinkState s = state();
  if (s == LS_IDLE || s == LS_BINDING || s == LS_ERROR) return;

  const uint32_t last = m_lastResponse;
  const bool alive = last != 0 && msSince(now, last) < LINK_LOST_TIMEOUT_MS;

  switch (s) {
    case LS_SEARCHING:
      if (alive) {
        setState(LS_CONNECTED);
        emit(LEV_CONNECTED, "Connected");
      }
      break;
    case LS_CONNECTED:
      if (!alive) {
        m_lostSince = now;
        setState(LS_SIGNAL_LOST);
        emit(LEV_SIGNAL_LOST, "SIGNAL LOST");
      }
      break;
    case LS_SIGNAL_LOST:
      if (alive) {
        setState(LS_CONNECTED);
        emit(LEV_CONNECTED, "Link restored");
      } else if (msSince(now, m_lostSince) > LINK_DISCONNECT_TIMEOUT_MS) {
        setState(LS_SEARCHING);
        emit(LEV_DISCONNECTED, "Disconnected");
      }
      break;
    default:
      break;
  }
}

const char* linkTypeName(uint8_t type) {
  switch (type) {
    case LINK_NRF24: return "nRF24";
    case LINK_BLE:   return "BLE";
    case LINK_WIFI:  return "WiFi";
    default:         return "?";
  }
}

const char* linkStateName(LinkState s) {
  switch (s) {
    case LS_IDLE:        return "IDLE";
    case LS_SEARCHING:   return "SEARCHING";
    case LS_CONNECTED:   return "CONNECTED";
    case LS_SIGNAL_LOST: return "SIGNAL LOST";
    case LS_BINDING:     return "BINDING";
    case LS_ERROR:       return "ERROR";
    default:             return "?";
  }
}
