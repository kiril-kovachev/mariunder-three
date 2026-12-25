#pragma once
// HW-039 (BTS7960) H-bridge driving the brushed motor (a 24V type, run at 12V).
//   forward: RPWM = duty, LPWM = 0      reverse: RPWM = 0, LPWM = duty
//   brake:   both 0, EN high (low-side switches short the motor)
//   coast:   EN low (bridge off, motor free-wheels) - once the car stands in failsafe
#include <Arduino.h>

namespace Motor {
void  begin();                        // bridge disabled
void  drive(float target, float dt);  // target -1..+1, ramped by MOTOR_RAMP_PER_S
void  brake();                        // immediate stop, bridge active
void  coast();                        // immediate stop, bridge off
float output();                       // current (ramped) output -1..+1
void  track(float dt);                // every control step: updates speed()
float speed();                        // estimated speed -1..+1; 0 = the car has had time to stop
}
