#pragma once
// MG995 steering servo + MPU-6050 heading-hold assist.
// With the steering stick centred and the car moving, the gyro holds the
// heading the car had when the stick was released: a PD loop on the
// integrated yaw angle trims the servo. Steering by the driver always wins.
#include <Arduino.h>

namespace Steering {
void  begin();                                     // servo centred, gyro init + bias calibration
bool  gyroOk();
void  update(float stick, float motorOut, float gain, bool assistOn, float dt);
void  center();                                    // failsafe: wheels straight, hold reset
float yawRate();                                   // deg/s (after GYRO_DIRECTION)
float correction();                                // last assist correction (-1..+1)
}
