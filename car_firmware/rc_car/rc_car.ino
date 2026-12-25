// =============================================================================
//  RC CAR FIRMWARE  (Arduino Nano, ATmega328P 5V/16MHz)
// -----------------------------------------------------------------------------
//  Receiver for the Mariunder 3 transmitter (nRF24 link, protocol v1).
//  Hardware: docs/rc-car-schematic.md   Settings: config.h
//
//  * Drive:     24V motor at 12V via HW-039 (BTS7960), ramped, speed limit on Pot 1
//  * Steering:  MG995 servo + MPU-6050 heading hold (gain on Pot 2)
//  * Safety:    failsafe after 300 ms without packets or while the TX menu is
//               open: brakes to a stop; throttle must be neutral before
//               driving off; HC-SR04 limits the speed near obstacles so the
//               car can still stop; latched battery cut-off; watchdog;
//               pull-downs keep the bridge off at reset
//  * Telemetry: battery voltage / %, low-battery and failsafe flags, link
//               quality - shown on the transmitter as "Model battery"
//  * Binding:   hold the bind button while switching on (or 3 s while
//               running), then "Bind receiver" on the transmitter
//
//  Board: "Arduino Nano", Processor "ATmega328P" (or "Old Bootloader").
//  Libraries: RF24 (TMRh20), Servo, Wire, EEPROM.
// =============================================================================
#include <avr/wdt.h>
#include "config.h"
#include "protocol.h"
#include "radio.h"
#include "motor.h"
#include "steering.h"
#include "sonar.h"
#include "battery.h"

namespace {

uint32_t s_lastControl = 0;
uint32_t s_lastBattery = 0;
uint32_t s_lastTelemetry = 0;
uint32_t s_lastDebug = 0;

bool    s_armed = false;       // throttle was neutral since the last long loss / menu
bool    s_failsafe = true;
bool    s_obstacleBlocking = false;
int16_t s_distance = -1;
uint8_t s_prevButtons = 0;
bool    s_assistOn = ASSIST_DEFAULT_ON;
bool    s_obstacleOn = OBSTACLE_DEFAULT_ON;
bool    s_lightsOn = false;
float   s_throttleCmd = 0.0f;
float   s_steerCmd = 0.0f;

// Bind button
uint32_t s_buttonDownMs = 0;
bool     s_buttonHandled = false;

// Channel value (1000..2000 us) -> -1..+1 with a centre deadband.
float stick(uint16_t us, float deadband) {
  float x = ((int16_t)us - RC_CH_MID) / (float)(RC_CH_MAX - RC_CH_MID);
  x = constrain(x, -1.0f, 1.0f);
  if (fabs(x) <= deadband) return 0.0f;
  return (x > 0 ? x - deadband : x + deadband) / (1.0f - deadband);
}

// Pot channel (1000..2000 us) -> 0..1
float pot(uint16_t us) { return constrain(((int16_t)us - RC_CH_MIN) / (float)(RC_CH_MAX - RC_CH_MIN), 0.0f, 1.0f); }

void handleButtons(uint8_t buttons) {
  const uint8_t pressed = buttons & ~s_prevButtons;  // rising edges only
  s_prevButtons = buttons;
  if (pressed & (1 << BTN_ASSIST)) s_assistOn = !s_assistOn;
  if (pressed & (1 << BTN_OBSTACLE)) s_obstacleOn = !s_obstacleOn;
  if (pressed & (1 << BTN_LIGHTS)) s_lightsOn = !s_lightsOn;
  digitalWrite(PIN_LIGHTS, s_lightsOn ? HIGH : LOW);
}

// Brake as long as the car can still be rolling, then switch the bridge off.
void stopMotor() {
  if (Motor::speed() != 0.0f) Motor::brake();
  else Motor::coast();
}

void enterFailsafe(bool requireRearm) {
  s_failsafe = true;
  if (requireRearm) s_armed = false;
  s_throttleCmd = 0.0f;
  s_steerCmd = 0.0f;
  s_obstacleBlocking = false;
  stopMotor();
  Steering::center();
}

void controlStep(uint32_t now, float dt) {
  Motor::track(dt);
  Steering::sense(now, Motor::output() == 0.0f && Motor::speed() == 0.0f);

  ControlPacket c;
  uint32_t age = 0;
  const bool have = Radio::latest(c, age);
  const bool linkOk = have && Radio::state() == Radio::RADIO_RUN && age < FAILSAFE_MS;

  if (!linkOk) {
    enterFailsafe(!have || age >= REARM_AFTER_MS);
    return;
  }
  if (c.flags & CTRL_FLAG_HOLD) {  // transmitter menu open
    enterFailsafe(true);
    return;
  }
  s_failsafe = false;
  handleButtons(c.buttons);

  float throttle = stick(c.ch[CH_THROTTLE], THROTTLE_DEADBAND);
  float steer = stick(c.ch[CH_STEERING], STEERING_DEADBAND);
  if (THROTTLE_REVERSE) throttle = -throttle;
  const float limit = SPEED_LIMIT_MIN + (1.0f - SPEED_LIMIT_MIN) * pot(c.ch[CH_SPEED_LIMIT]);
  const float assistGain = pot(c.ch[CH_ASSIST_GAIN]);

  // Never drive off because a stick was held when the link (re)appeared.
  if (!s_armed) {
    if (throttle == 0.0f) s_armed = true;
    throttle = 0.0f;
  }

  throttle *= limit;
  if (throttle < 0.0f) throttle *= REVERSE_LIMIT;

  // Obstacle stop: allow only the speed from which the car can still stop in
  // time, and brake fully while it is faster than that. Reverse always works.
  s_distance = Sonar::distanceCm();
  if (s_distance >= 0) s_distance = max(s_distance - SONAR_SETBACK_CM, 0);   // from the front of the car
  s_obstacleBlocking = false;
  if (s_obstacleOn && throttle >= 0.0f && s_distance >= 0) {
    const float allowed = constrain((s_distance - OBSTACLE_STOP_CM) / (float)OBSTACLE_BRAKING_CM, 0.0f, 1.0f);
    if (throttle > allowed) throttle = allowed;
    s_obstacleBlocking = Motor::speed() > allowed + 0.05f;
  }

  s_throttleCmd = throttle;
  s_steerCmd = steer;

  if (Battery::cutoff()) {
    stopMotor();
  } else if (s_obstacleBlocking) {
    Motor::brake();  // now, without the ramp
  } else {
    Motor::drive(throttle, dt);
  }
  Steering::update(steer, Motor::speed(), assistGain, s_assistOn, dt);
}

void updateTelemetry() {
  TelemetryPacket t;
  memset(&t, 0, sizeof(t));
  t.magic = RC_MAGIC;
  t.type = PKT_TELEMETRY;
  t.battPct = 255;
  if (Battery::present()) {
    t.flags |= TLM_FLAG_HAS_BATT;
    t.battMv = Battery::millivolts();
    t.battPct = Battery::percent();
    if (Battery::low()) t.flags |= TLM_FLAG_BATT_LOW;
  }
  if (s_failsafe) t.flags |= TLM_FLAG_FAILSAFE;
  if (!s_armed) t.flags |= TLM_FLAG_NOT_ARMED;
  if (Battery::cutoff()) t.flags |= TLM_FLAG_BATT_CUTOFF;
  if (!s_obstacleOn) t.flags |= TLM_FLAG_OBSTACLE_OFF;
  else if (Sonar::fault()) t.flags |= TLM_FLAG_SONAR_FAULT;
  if (s_assistOn && Steering::fault()) t.flags |= TLM_FLAG_GYRO_FAULT;
  t.rxLq = Radio::linkQuality();
  t.rssi = 0;  // the nRF24 has no RSSI
  Radio::setTelemetry(t);
}

// Hold the bind button for BIND_HOLD_MS while running: bind mode.
// A short press while in bind mode: back to the stored binding.
void handleBindButton(uint32_t now) {
  const bool down = digitalRead(PIN_BIND_BUTTON) == LOW;
  if (!down) {
    if (s_buttonDownMs && !s_buttonHandled && Radio::state() == Radio::RADIO_BIND &&
        now - s_buttonDownMs > 50) {
      Radio::cancelBind();
    }
    s_buttonDownMs = 0;
    s_buttonHandled = false;
    return;
  }
  if (!s_buttonDownMs) s_buttonDownMs = now ? now : 1;
  if (!s_buttonHandled && now - s_buttonDownMs >= BIND_HOLD_MS) {
    s_buttonHandled = true;
    enterFailsafe(true);
    Radio::startBind();
  }
}

// Status LED, highest priority first.
void updateLed(uint32_t now) {
  bool on;
  const uint16_t t = now % 1000;
  if (Radio::state() == Radio::RADIO_ERROR)      on = (now % 2000) < 100;                     // short flash / 2 s
  else if (Radio::state() == Radio::RADIO_BIND)  on = (now / 100) % 2;                        // 5 Hz
  else if (Battery::cutoff())                    on = (now / 50) % 2;                         // 10 Hz flicker
  else if (Battery::low())                       on = t < 100 || (t >= 200 && t < 300);       // double blink
  else if (s_failsafe)                           on = t < 500;                                // 1 Hz
  else if (!s_armed)                             on = t >= 100;                               // short gap: throttle not neutral yet
  else                                           on = true;                                   // driving
  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

#if DEBUG_SERIAL
void printStatus() {
  static const char* const kStates[] = {"ERROR", "BIND", "RUN"};
  Serial.print(kStates[Radio::state()]);
  Serial.print(s_failsafe ? F(" FAILSAFE") : F(" live"));
  Serial.print(F(" lq="));    Serial.print(Radio::linkQuality());
  Serial.print(F(" thr="));   Serial.print(s_throttleCmd, 2);
  Serial.print(F(" out="));   Serial.print(Motor::output(), 2);
  Serial.print(F(" str="));   Serial.print(s_steerCmd, 2);
  Serial.print(F(" yaw="));   Serial.print(Steering::yawRate(), 1);
  Serial.print(F(" corr="));  Serial.print(Steering::correction(), 2);
  Serial.print(F(" dist="));  Serial.print(s_distance);
  Serial.print(F(" batt="));  Serial.print(Battery::millivolts());
  Serial.print(F("mV "));     Serial.print(Battery::percent());
  Serial.print(F("% assist=")); Serial.print(s_assistOn);
  Serial.print(F(" obst="));  Serial.println(s_obstacleOn);
}
#endif

}  // namespace

void setup() {
  MCUSR = 0;          // clear the reset cause so a watchdog reset can't loop
  wdt_disable();
  Motor::begin();     // bridge off before anything else

  pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_LIGHTS, OUTPUT);
  digitalWrite(PIN_LIGHTS, LOW);
  pinMode(PIN_BIND_BUTTON, INPUT_PULLUP);

#if DEBUG_SERIAL
  Serial.begin(SERIAL_BAUD);
  Serial.println(F(FW_NAME " v" FW_VERSION));
#endif

  delay(20);
  const bool bindHeld = digitalRead(PIN_BIND_BUTTON) == LOW;
  digitalWrite(PIN_STATUS_LED, HIGH);
  Steering::begin();  // centres the servo, starts the gyro (calibrated once the car stands still for 1 s)
  Sonar::begin();
  Battery::begin();
  Radio::begin(bindHeld);
  if (bindHeld) s_buttonHandled = true;  // the boot press is not a "cancel" press
  s_buttonDownMs = bindHeld ? millis() : 0;

  s_lastControl = millis();
#if USE_WATCHDOG
  wdt_enable(WDTO_500MS);
#endif
}

void loop() {
#if USE_WATCHDOG
  wdt_reset();
#endif
  const uint32_t now = millis();

  Radio::poll(now);
  Sonar::update(now);
  handleBindButton(now);

  if (now - s_lastBattery >= 100) {
    s_lastBattery = now;
    Battery::update(now, fabs(Motor::speed()) > BATT_LOAD_SPEED);
  }
  if (now - s_lastControl >= CONTROL_PERIOD_MS) {
    const float dt = (now - s_lastControl) / 1000.0f;
    s_lastControl = now;
    controlStep(now, dt);
  }
  if (now - s_lastTelemetry >= TELEMETRY_PERIOD_MS) {
    s_lastTelemetry = now;
    updateTelemetry();
  }
  updateLed(now);

#if DEBUG_SERIAL
  if (now - s_lastDebug >= 500) {
    s_lastDebug = now;
    printStatus();
  }
#endif
}
