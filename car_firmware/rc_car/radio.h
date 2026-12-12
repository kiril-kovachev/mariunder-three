#pragma once
// nRF24L01 / nRF24L01+ receiver for the Mariunder 3 transmitter (protocol v1).
// The car is the PRX: it listens on pipe 1 and answers every control packet
// with an auto-ack whose payload carries the latest telemetry.
#include <Arduino.h>
#include "protocol.h"

namespace Radio {

enum State : uint8_t {
  RADIO_ERROR = 0,  // module not answering on SPI (retried every 2 s)
  RADIO_BIND,       // listening on the bind rendezvous
  RADIO_RUN,        // bound: listening on the transmitter's address
};

void    begin(bool forceBind);
void    poll(uint32_t now);                        // call as often as possible
State   state();
bool    hasBinding();
void    startBind();
void    cancelBind();                              // back to the stored binding, if any
bool    latest(ControlPacket& out, uint32_t& ageMs); // false until the first packet arrives
void    setTelemetry(const TelemetryPacket& t);    // sent with the next acknowledgements
uint8_t linkQuality();                             // % of packets received last second, 255 = n/a
uint8_t lastSeq();
uint8_t channel();

}  // namespace Radio
