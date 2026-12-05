#include "link_nrf24.h"
#include <SPI.h>
#include <RF24.h>
#include "device_id.h"

namespace {

rf24_pa_dbm_e paLevel(uint8_t p) {
  switch (p) {
    case 0:  return RF24_PA_MIN;
    case 1:  return RF24_PA_LOW;
    case 2:  return RF24_PA_HIGH;
    default: return RF24_PA_MAX;
  }
}

rf24_datarate_e dataRate(uint8_t r) {
  switch (r) {
    case RC_NRF_RATE_250K: return RF24_250KBPS;
    case RC_NRF_RATE_2M:   return RF24_2MBPS;
    default:               return RF24_1MBPS;
  }
}

// Auto-retransmit delay (ARD) in 250 us steps. With ack payloads the nRF24
// datasheet requires >= 500 us at 1/2 Mbps and >= 1500 us at 250 kbps for
// payloads up to 32 bytes; a little margin is added at 1 Mbps.
uint8_t retryDelay(uint8_t r) {
  switch (r) {
    case RC_NRF_RATE_250K: return 5;  // 1500 us
    case RC_NRF_RATE_2M:   return 1;  //  500 us
    default:               return 2;  //  750 us
  }
}

const char* rateName(uint8_t r) {
  switch (r) {
    case RC_NRF_RATE_250K: return "250K";
    case RC_NRF_RATE_2M:   return "2M";
    default:               return "1M";
  }
}

const char* paName(uint8_t p) {
  static const char* const names[] = {"Min", "Low", "Hi", "Max"};
  return names[p & 3];
}

}  // namespace

NrfLink::NrfLink() : RcLink(LINK_NRF24) { deviceNrfAddress(m_addr); }

bool NrfLink::begin() {
  SPI.begin(PIN_NRF_SCK, PIN_NRF_MISO, PIN_NRF_MOSI, PIN_NRF_CSN);
  if (!m_radio) m_radio = new RF24(PIN_NRF_CE, PIN_NRF_CSN, NRF_SPI_HZ);
  m_lastInitTry = millis();
  m_ok = initRadio();
  return m_ok;
}

bool NrfLink::initRadio() {
  if (!m_radio->begin(&SPI) || !m_radio->isChipConnected()) {
    setState(LS_ERROR);
    setDetail("no module");
    setHint("Check nRF24 wiring");
    emit(LEV_ERROR, "nRF24 not found");
    RC_LOG("nRF24: module not responding");
    return false;
  }
  m_radio->setAddressWidth(5);
  m_radio->setCRCLength(RF24_CRC_16);
  m_radio->setAutoAck(true);
  m_radio->enableDynamicPayloads();
  m_radio->enableAckPayload();
  m_pVariant = m_radio->isPVariant();
  fixUnsupportedRate();

  m_curChannel = g_settings.nrfChannel;
  m_curRate    = g_settings.nrfRate;
  m_curPa      = g_settings.nrfPower;
  configure(m_curChannel, m_curRate, m_addr, m_curPa);

  m_mode = M_NORMAL;
  m_requests.store(0);
  resetLiveness();
  setState(LS_SEARCHING);
  updateDetail();
  RC_LOG("nRF24: ready ch=%u rate=%s pa=%s addr=%02X%02X%02X%02X%02X %s",
         m_curChannel, rateName(m_curRate), paName(m_curPa),
         m_addr[0], m_addr[1], m_addr[2], m_addr[3], m_addr[4],
         m_pVariant ? "(nRF24L01+)" : "(nRF24L01, no 250 kbps)");
  return true;
}

// The original nRF24L01 (without "+") has no 250 kbps mode: use 1 Mbps instead.
bool NrfLink::fixUnsupportedRate() {
  if (m_pVariant || g_settings.nrfRate != RC_NRF_RATE_250K) return false;
  g_settings.nrfRate = RC_NRF_RATE_1M;
  settingsRequestSave();
  emit(LEV_INFO, "250k needs nRF24L01+");
  return true;
}

void NrfLink::end() {
  if (m_radio && m_ok) {
    m_radio->flush_tx();
    m_radio->powerDown();  // ~900 nA
  }
  m_ok = false;
  setState(LS_IDLE);
}

void NrfLink::configure(uint8_t channel, uint8_t rate, const uint8_t* address, uint8_t pa) {
  m_radio->stopListening();
  m_radio->setChannel(channel);
  m_radio->setDataRate(dataRate(rate));
  m_radio->setPALevel(paLevel(pa), true);
  m_radio->setRetries(retryDelay(rate), NRF_RETRIES);
  m_radio->openWritingPipe(address);  // also sets pipe 0 RX address for the auto-ack
  m_radio->flush_tx();
  m_radio->flush_rx();
}

void NrfLink::updateDetail() {
  setDetail("CH%u %s %s", m_curChannel, rateName(m_curRate), paName(m_curPa));
  setHint("%s", g_settings.nrfBound ? "" : "New RX? Bind in menu");
}

void NrfLink::makeBind(BindPacket& b, uint8_t channel, uint8_t rate) {
  memset(&b, 0, sizeof(b));
  b.magic = RC_MAGIC;
  b.type = PKT_BIND;
  b.version = RC_PROTO_VERSION;
  memcpy(b.address, m_addr, 5);
  b.rfChannel = channel;
  b.dataRate = rate;
  b.txId = deviceId();
  rcSeal(b);
}

void NrfLink::drainAckPayloads(uint32_t now, bool* gotBindAck) {
  uint8_t guard = 0;
  while (m_radio->available() && guard++ < 3) {
    const uint8_t len = m_radio->getDynamicPayloadSize();
    if (len == 0 || len > 32) {  // corrupt length: RF24 already flushed RX
      m_radio->flush_rx();
      break;
    }
    uint8_t buf[32];
    m_radio->read(buf, len);
    TelemetryPacket tlm;
    HelloPacket hello;
    if (rcParse(buf, len, PKT_TELEMETRY, tlm)) {
      handleTelemetry(tlm, now);
    } else if (gotBindAck && rcParse(buf, len, PKT_BIND_ACK, hello)) {
      *gotBindAck = true;
    }
  }
}

void NrfLink::sendControl(const ControlPacket& pkt, uint32_t now) {
  if (!m_ok) {
    if (now - m_lastInitTry > 3000) {  // hot-plug / brown-out recovery
      m_lastInitTry = now;
      m_ok = initRadio();
    }
    return;
  }

  const uint8_t req = m_requests.exchange(0);
  if ((req & REQ_CANCEL) && m_mode == M_BIND) finishBind(false, "Bind cancelled");
  if (req & REQ_BIND) beginBindMode(now);
  if (req & REQ_APPLY) applyPending();

  if (now - m_lastChipCheck > NRF_CHIP_CHECK_MS) {
    m_lastChipCheck = now;
    if (!m_radio->isChipConnected()) {
      m_ok = false;
      m_lastInitTry = now;
      setState(LS_ERROR);
      setHint("nRF24 lost");
      emit(LEV_ERROR, "nRF24 not responding");
      return;
    }
  }

  switch (m_mode) {
    case M_BIND:
      bindStep(now);
      break;
    case M_RF_UPDATE:
      rfUpdateStep(now);
      break;
    default: {
      const bool acked = m_radio->write(&pkt, sizeof(pkt));
      recordTx(acked);
      if (acked) {
        markResponse(now);
        drainAckPayloads(now, nullptr);
      }
      break;
    }
  }
}

// ---- Bind ----------------------------------------------------------------------
// The TX repeatedly sends its address/channel/rate on the fixed bind rendezvous
// (RC_NRF_BIND_ADDRESS, RC_NRF_BIND_CHANNEL, RC_NRF_BIND_RATE) at minimum power, so only
// a receiver that is close and in bind mode picks it up. The receiver stores
// the parameters and answers with a PKT_BIND_ACK ack payload.
void NrfLink::beginBindMode(uint32_t now) {
  m_mode = M_BIND;
  m_modeStart = now;
  setState(LS_BINDING);
  setHint("Put RX in bind mode");
  configure(RC_NRF_BIND_CHANNEL, RC_NRF_BIND_RATE, RC_NRF_BIND_ADDRESS, 0);
  RC_LOG("nRF24: bind started");
}

void NrfLink::bindStep(uint32_t now) {
  if (now - m_modeStart > NRF_BIND_TIMEOUT_MS) {
    finishBind(false, "Bind: no receiver");
    return;
  }
  BindPacket b;
  makeBind(b, g_settings.nrfChannel, g_settings.nrfRate);
  if (m_radio->write(&b, sizeof(b))) {
    bool gotAck = false;
    drainAckPayloads(now, &gotAck);
    if (gotAck) finishBind(true, "Receiver bound");
  }
}

void NrfLink::finishBind(bool ok, const char* msg) {
  m_curChannel = g_settings.nrfChannel;
  m_curRate = g_settings.nrfRate;
  configure(m_curChannel, m_curRate, m_addr, m_curPa);
  m_mode = M_NORMAL;
  resetLiveness();
  setState(LS_SEARCHING);
  if (ok) {
    g_settings.nrfBound = 1;
    settingsRequestSave();
  }
  updateDetail();
  RC_LOG("nRF24: %s", msg);
  emit(ok ? LEV_BIND_OK : LEV_BIND_FAIL, msg);
}

// ---- Channel / rate / power change from the menu ---------------------------
// Power changes are local. Channel or data-rate changes are first pushed to the
// bound receiver (a PKT_BIND on the current settings), then both sides switch.
void NrfLink::applyPending() {
  if (g_settings.nrfPower != m_curPa) {
    m_curPa = g_settings.nrfPower;
    m_radio->setPALevel(paLevel(m_curPa), true);
  }
  fixUnsupportedRate();
  if (m_mode == M_BIND) return;  // bind will pick up the new values
  if (g_settings.nrfChannel != m_curChannel || g_settings.nrfRate != m_curRate) {
    if (state() == LS_CONNECTED) {
      m_pendingChannel = g_settings.nrfChannel;
      m_pendingRate = g_settings.nrfRate;
      m_rfTries = 0;
      m_mode = M_RF_UPDATE;
    } else {
      m_curChannel = g_settings.nrfChannel;
      m_curRate = g_settings.nrfRate;
      configure(m_curChannel, m_curRate, m_addr, m_curPa);
      emit(LEV_INFO, "RX offline: rebind it");
    }
  }
  updateDetail();
}

void NrfLink::rfUpdateStep(uint32_t now) {
  BindPacket b;
  makeBind(b, m_pendingChannel, m_pendingRate);
  const bool acked = m_radio->write(&b, sizeof(b));
  if (acked) drainAckPayloads(now, nullptr);
  if (acked || ++m_rfTries >= NRF_RF_UPDATE_TRIES) {
    m_curChannel = m_pendingChannel;
    m_curRate = m_pendingRate;
    configure(m_curChannel, m_curRate, m_addr, m_curPa);
    m_mode = M_NORMAL;
    updateDetail();
    emit(acked ? LEV_INFO : LEV_BIND_FAIL, acked ? "Receiver retuned" : "RX not retuned: rebind");
  }
}
