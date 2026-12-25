#pragma once
// HC-SR04 front distance sensor. Pings every SONAR_PERIOD_MS and times the
// echo with an interrupt, so the control loop never waits for it.
#include <Arduino.h>

namespace Sonar {
void    begin();
void    update(uint32_t now);
int16_t distanceCm();   // median of the last 3 readings; -1 = nothing in range ("clear")
bool    fault();        // the sensor does not answer at all: distanceCm() means nothing
}
