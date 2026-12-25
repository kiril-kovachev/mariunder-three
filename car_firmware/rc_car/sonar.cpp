#include "sonar.h"
#include "config.h"

namespace {

const int16_t kClear = 999;  // "no echo" sorts above any real distance

volatile uint32_t s_riseUs = 0;
volatile uint32_t s_pulseUs = 0;
volatile bool     s_done = false;
volatile bool     s_edge = false;  // ECHO moved: the sensor is alive, even if it hears nothing

bool     s_waiting = false;
uint32_t s_pingMs = 0;
int16_t  s_hist[3] = {kClear, kClear, kClear};
uint8_t  s_histIdx = 0;
uint8_t  s_silentPings = 0;

void echoIsr() {
  s_edge = true;
  if (digitalRead(PIN_SONAR_ECHO)) {
    s_riseUs = micros();
  } else {
    s_pulseUs = micros() - s_riseUs;
    s_done = true;
  }
}

void push(int16_t cm) {
  s_hist[s_histIdx] = cm;
  s_histIdx = (s_histIdx + 1) % 3;
}

}  // namespace

namespace Sonar {

void begin() {
  pinMode(PIN_SONAR_TRIG, OUTPUT);
  digitalWrite(PIN_SONAR_TRIG, LOW);
  pinMode(PIN_SONAR_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_SONAR_ECHO), echoIsr, CHANGE);
}

void update(uint32_t now) {
  if (s_waiting) {
    bool done;
    uint32_t pulse;
    noInterrupts();
    done = s_done;
    pulse = s_pulseUs;
    s_done = false;
    interrupts();

    if (done) {
      s_waiting = false;
      const uint32_t cm = pulse / 58;  // speed of sound, round trip
      push((cm >= 2 && cm <= 400) ? (int16_t)cm : kClear);
    } else if (now - s_pingMs >= SONAR_ECHO_WAIT_MS) {
      s_waiting = false;  // no end of the echo pulse in time: treat as clear
      push(kClear);
    }
  }

  if (!s_waiting && now - s_pingMs >= SONAR_PERIOD_MS) {
    s_pingMs = now;
    if (s_edge) s_silentPings = 0;
    else if (s_silentPings < 255) s_silentPings++;
    s_edge = false;
    noInterrupts();
    s_done = false;
    interrupts();
    digitalWrite(PIN_SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_SONAR_TRIG, LOW);
    s_waiting = true;
  }
}

int16_t distanceCm() {
  int16_t a = s_hist[0], b = s_hist[1], c = s_hist[2];
  // median of three rejects single spikes and single missed echoes
  const int16_t m = max(min(a, b), min(max(a, b), c));
  return m >= kClear ? -1 : m;
}

bool fault() { return s_silentPings >= SONAR_FAULT_PINGS; }

}  // namespace Sonar
