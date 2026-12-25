#pragma once
// Parkside X12V (3S Li-ion) monitor: voltage, charge estimate, low warning
// and a latched low-voltage cut-off that protects the cells.
#include <Arduino.h>

namespace Battery {
void     begin();
void     update(uint32_t now, bool motorLoaded);  // every ~100 ms
bool     present();             // false when running from USB only
uint16_t millivolts();
uint8_t  percent();             // 0..100, from the resting voltage
bool     low();
bool     cutoff();              // motor must stay off until power-off
}
