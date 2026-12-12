#pragma once
// HW-039 (BTS7960) H-bridge driving the 12V brushed motor.
//   forward: RPWM = duty, LPWM = 0      reverse: RPWM = 0, LPWM = duty
//   brake:   both 0, EN high (low-side switches short the motor)
//   coast:   EN low (bridge off, motor free-wheels) - used for failsafe
#include <Arduino.h>

namespace Motor {
void  begin();                        // bridge disabled
void  drive(float target, float dt);  // target -1..+1, ramped by MOTOR_RAMP_PER_S
void  brake();                        // immediate stop, bridge active
void  coast();                        // immediate stop, bridge off
float output();                       // current (ramped) output -1..+1
}
