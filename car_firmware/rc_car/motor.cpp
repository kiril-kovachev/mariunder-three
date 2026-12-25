#include "motor.h"
#include "config.h"

namespace {

float s_out = 0.0f;
float s_speed = 0.0f;

void writeBridge(float v) {
  int duty = (int)(fabs(v) * 255.0f + 0.5f);
  if (duty > 255) duty = 255;
  if (duty > 0 && duty < MOTOR_MIN_DUTY) duty = MOTOR_MIN_DUTY;
  // Always release the opposite side first: RPWM and LPWM must never be high together.
  if (v > 0.0f) {
    analogWrite(PIN_MOTOR_LPWM, 0);
    analogWrite(PIN_MOTOR_RPWM, duty);
  } else if (v < 0.0f) {
    analogWrite(PIN_MOTOR_RPWM, 0);
    analogWrite(PIN_MOTOR_LPWM, duty);
  } else {
    analogWrite(PIN_MOTOR_RPWM, 0);
    analogWrite(PIN_MOTOR_LPWM, 0);
  }
}

}  // namespace

namespace Motor {

void begin() {
  digitalWrite(PIN_MOTOR_EN, LOW);
  digitalWrite(PIN_MOTOR_RPWM, LOW);
  digitalWrite(PIN_MOTOR_LPWM, LOW);
  pinMode(PIN_MOTOR_EN, OUTPUT);
  pinMode(PIN_MOTOR_RPWM, OUTPUT);
  pinMode(PIN_MOTOR_LPWM, OUTPUT);
  s_out = 0.0f;
}

void drive(float target, float dt) {
  target = constrain(target, -1.0f, 1.0f);
  const float step = MOTOR_RAMP_PER_S * dt;  // also makes reversals pass through zero
  if (target > s_out + step) {
    s_out += step;
  } else if (target < s_out - step) {
    s_out -= step;
  } else {
    s_out = target;
  }
  digitalWrite(PIN_MOTOR_EN, HIGH);
  writeBridge(s_out);
}

void brake() {
  s_out = 0.0f;
  writeBridge(0.0f);
  digitalWrite(PIN_MOTOR_EN, HIGH);
}

void coast() {
  s_out = 0.0f;
  writeBridge(0.0f);
  digitalWrite(PIN_MOTOR_EN, LOW);
}

float output() { return s_out; }

// There is no speed sensor. The estimate jumps up with the output (the car is
// never faster than that) and falls no quicker than the car can brake.
void track(float dt) {
  const bool faster = s_speed >= 0.0f ? s_out > s_speed : s_out < s_speed;
  const float step = dt / MOTOR_BRAKING_S;
  if (faster) {
    s_speed = s_out;
  } else {
    s_speed += constrain(s_out - s_speed, -step, step);
  }
}

float speed() { return s_speed; }

}  // namespace Motor
