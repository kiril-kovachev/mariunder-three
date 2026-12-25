#include "radio.h"
#include "config.h"
#include <SPI.h>
#include <RF24.h>
#include <EEPROM.h>

namespace {

// ---- Binding stored in EEPROM --------------------------------------------------
struct Binding {
  uint8_t  magic;
  uint8_t  version;
  uint8_t  address[5];
  uint8_t  channel;
  uint8_t  rate;
  uint32_t rxId;
  uint16_t crc;
};
const uint8_t kBindingMagic = 0xB7;
const int     kBindingAddr  = 0;

RF24            s_radio(PIN_NRF_CE, PIN_NRF_CSN);
Radio::State    s_state = Radio::RADIO_ERROR;
Binding         s_binding;
bool            s_bound = false;
uint32_t        s_rxId = 0;

ControlPacket   s_ctrl;
bool            s_haveCtrl = false;
uint32_t        s_ctrlMs = 0;
TelemetryPacket s_tlm;

uint8_t         s_lastSeq = 0;
uint16_t        s_rxCount = 0;
uint16_t        s_missCount = 0;
uint8_t         s_lq = 255;
uint32_t        s_lqMs = 0;
uint32_t        s_lastInitTry = 0;
uint32_t        s_lastChipCheck = 0;
bool            s_wantBind = false;
bool            s_pVariant = true;   // nRF24L01+ (supports 250 kbps)

uint16_t bindingCrc(const Binding& b) {
  return rcCrc16(reinterpret_cast<const uint8_t*>(&b), sizeof(Binding) - sizeof(uint16_t));
}

rf24_datarate_e toRf24Rate(uint8_t r) {
  if (r == RC_NRF_RATE_250K) return RF24_250KBPS;
  if (r == RC_NRF_RATE_2M) return RF24_2MBPS;
  return RF24_1MBPS;
}

rf24_pa_dbm_e toPaLevel(uint8_t p) {
  switch (p) {
    case 0:  return RF24_PA_MIN;
    case 1:  return RF24_PA_LOW;
    case 2:  return RF24_PA_HIGH;
    default: return RF24_PA_MAX;
  }
}

// The ATmega328P has no unique ID, so a random one is made once and kept.
void loadBinding() {
  EEPROM.get(kBindingAddr, s_binding);
  const bool valid = s_binding.magic == kBindingMagic && s_binding.crc == bindingCrc(s_binding);
  s_rxId = valid ? s_binding.rxId : 0;
  if (s_rxId == 0 || s_rxId == 0xFFFFFFFFUL) {
    randomSeed(analogRead(A7) ^ (micros() << 8) ^ analogRead(A6));
    s_rxId = ((uint32_t)random(0x10000) << 16) | (uint32_t)random(0x10000);
  }
  s_bound = valid && s_binding.version == RC_PROTO_VERSION && s_binding.channel <= 125 &&
            s_binding.rate <= RC_NRF_RATE_2M;
}

void saveBinding(const BindPacket& b) {
  s_binding.magic = kBindingMagic;
  s_binding.version = RC_PROTO_VERSION;
  memcpy(s_binding.address, b.address, 5);
  s_binding.channel = b.rfChannel;
  s_binding.rate = b.dataRate;
  s_binding.rxId = s_rxId;
  s_binding.crc = bindingCrc(s_binding);
  EEPROM.put(kBindingAddr, s_binding);  // only rewrites bytes that changed
  s_bound = true;
}

void queueTelemetry() {
  if (!s_radio.writeAckPayload(1, &s_tlm, sizeof(s_tlm))) {  // keep exactly one fresh ack queued
    s_radio.flush_tx();
    s_radio.writeAckPayload(1, &s_tlm, sizeof(s_tlm));
  }
}

void queueBindAck() {
  HelloPacket ack;
  memset(&ack, 0, sizeof(ack));
  ack.magic = RC_MAGIC;
  ack.type = PKT_BIND_ACK;
  ack.version = RC_PROTO_VERSION;
  ack.rxId = s_rxId;
  rcSeal(ack);
  s_radio.writeAckPayload(1, &ack, sizeof(ack));
}

void listen(const uint8_t* address, uint8_t channel, uint8_t rate, bool bindMode) {
  s_radio.stopListening();
  s_radio.setChannel(channel);
  s_radio.setDataRate(toRf24Rate(rate));
  s_radio.openReadingPipe(1, address);
  s_radio.flush_rx();
  s_radio.flush_tx();
  if (bindMode) queueBindAck(); else queueTelemetry();
  s_radio.startListening();
}

void enterBind() {
  s_state = Radio::RADIO_BIND;
  listen(RC_NRF_BIND_ADDRESS, RC_NRF_BIND_CHANNEL, RC_NRF_BIND_RATE, true);
  CAR_LOG("Radio: BIND MODE - choose 'Bind receiver' on the transmitter");
}

void enterRun() {
  s_state = Radio::RADIO_RUN;
  listen(s_binding.address, s_binding.channel, s_binding.rate, false);
#if DEBUG_SERIAL
  Serial.print(F("Radio: bound, channel "));
  Serial.println(s_binding.channel);
#endif
}

bool initRadio() {
  if (!s_radio.begin() || !s_radio.isChipConnected()) return false;
  s_pVariant = s_radio.isPVariant();
  if (!s_pVariant) CAR_LOG("Radio: nRF24L01 (no '+'): 250 kbps not available, use 1 or 2 Mbps");
  s_radio.setAddressWidth(5);
  s_radio.setCRCLength(RF24_CRC_16);
  s_radio.setAutoAck(true);
  s_radio.enableDynamicPayloads();
  s_radio.enableAckPayload();
  s_radio.setPALevel(toPaLevel(NRF_PA_LEVEL), true);
  return true;
}

void startRadio() {
  if (!initRadio()) {
    s_state = Radio::RADIO_ERROR;
    CAR_LOG("Radio: nRF24 not responding - check wiring and 3.3V supply");
    return;
  }
  if (s_wantBind || !s_bound) {
    s_wantBind = false;
    enterBind();
  } else {
    enterRun();
  }
}

void handlePacket(const uint8_t* buf, uint8_t len, uint32_t now) {
  ControlPacket ctrl;
  BindPacket bind;
  if (s_state == Radio::RADIO_RUN && rcParse(buf, len, PKT_CONTROL, ctrl)) {
    const uint8_t gap = (uint8_t)(ctrl.seq - s_lastSeq - 1);
    if (s_haveCtrl && gap < 50) s_missCount += gap;  // packets lost in between
    s_rxCount++;
    s_lastSeq = ctrl.seq;
    s_ctrl = ctrl;
    s_ctrlMs = now;
    s_haveCtrl = true;
    s_tlm.ackSeq = ctrl.seq;
    rcSeal(s_tlm);
    queueTelemetry();
    return;
  }
  // PKT_BIND: a new binding (bind mode) or a channel/rate change from the
  // bound transmitter (run mode). Either way: store it and retune.
  if (rcParse(buf, len, PKT_BIND, bind) && bind.version == RC_PROTO_VERSION &&
      bind.rfChannel <= 125 && bind.dataRate <= RC_NRF_RATE_2M) {
    if (bind.dataRate == RC_NRF_RATE_250K && !s_pVariant) {
      CAR_LOG("Radio: TX asked for 250 kbps - this module can't, ignored (set 1M on the TX)");
      return;
    }
    const bool wasBinding = s_state == Radio::RADIO_BIND;
    saveBinding(bind);
#if DEBUG_SERIAL
    Serial.print(wasBinding ? F("Radio: bound to TX ") : F("Radio: retuned by TX "));
    Serial.println(bind.txId, HEX);
#endif
    s_haveCtrl = false;
    enterRun();
  }
}

}  // namespace

namespace Radio {

void begin(bool forceBind) {
  memset(&s_tlm, 0, sizeof(s_tlm));
  s_tlm.magic = RC_MAGIC;
  s_tlm.type = PKT_TELEMETRY;
  s_tlm.battPct = 255;
  s_tlm.rxLq = 255;
  rcSeal(s_tlm);
  loadBinding();
  s_wantBind = forceBind;
  s_lastInitTry = millis();
  startRadio();
}

void poll(uint32_t now) {
  if (s_state == RADIO_ERROR) {
    if (now - s_lastInitTry >= 2000) {
      s_lastInitTry = now;
      startRadio();
    }
    return;
  }

  // Module unplugged, or reset by a supply dip: then it is in power-down with
  // default registers, and the CRC length has fallen back from 16 to 8 bit.
  if (now - s_lastChipCheck >= 1000) {
    s_lastChipCheck = now;
    if (!s_radio.isChipConnected() || s_radio.getCRCLength() != RF24_CRC_16) {
      CAR_LOG("Radio: module lost, setting it up again");
      s_wantBind = s_state == RADIO_BIND;
      s_lastInitTry = now;
      startRadio();
      return;
    }
  }

  if (now - s_lqMs >= 1000) {
    s_lqMs = now;
    const uint16_t total = s_rxCount + s_missCount;
    s_lq = total ? (uint8_t)((uint32_t)s_rxCount * 100U / total) : 0;
    s_rxCount = 0;
    s_missCount = 0;
  }

  uint8_t guard = 0;
  while (s_radio.available() && guard++ < 4) {
    const uint8_t len = s_radio.getDynamicPayloadSize();  // 0 = corrupt (RF24 already flushed RX)
    if (len == 0 || len > 32) {
      s_radio.flush_rx();
      break;
    }
    uint8_t buf[32];
    s_radio.read(buf, len);
    handlePacket(buf, len, now);
  }
}

State state() { return s_state; }
bool hasBinding() { return s_bound; }

void startBind() {
  if (s_state == RADIO_ERROR) {
    s_wantBind = true;
    return;
  }
  s_haveCtrl = false;
  enterBind();
}

void cancelBind() {
  if (s_state == RADIO_BIND && s_bound) enterRun();
}

bool latest(ControlPacket& out, uint32_t& ageMs) {
  if (!s_haveCtrl) return false;
  out = s_ctrl;
  ageMs = millis() - s_ctrlMs;
  return true;
}

void setTelemetry(const TelemetryPacket& t) {
  const uint8_t seq = s_tlm.ackSeq;
  s_tlm = t;
  s_tlm.ackSeq = seq;
  rcSeal(s_tlm);
}

uint8_t linkQuality() { return s_lq; }
uint8_t lastSeq() { return s_lastSeq; }
uint8_t channel() { return s_bound ? s_binding.channel : 0; }

}  // namespace Radio
