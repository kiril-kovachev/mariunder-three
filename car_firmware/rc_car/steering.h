#pragma once
// MG995 steering servo + MPU-6050 heading-hold assist.
// With the steering stick centred and the car moving, the gyro holds the
// heading the car had when the stick was released: a PD loop on the
// integrated yaw angle trims the servo. Steering by the driver always wins.
#include <Arduino.h>

namespace Steering {
void  begin();                                     // servo centred, gyro started
void  sense(uint32_t now, bool standing);          // every control step: reads the gyro; calibrates it while standing
bool  fault();                                     // no gyro, or it could not be calibrated yet: no assist
void  update(float stick, float speed, float gain, bool assistOn, float dt);
void  center();                                    // failsafe: wheels straight, hold reset
float yawRate();                                   // deg/s (after GYRO_DIRECTION)
float correction();                                // last assist correction (-1..+1)
}
