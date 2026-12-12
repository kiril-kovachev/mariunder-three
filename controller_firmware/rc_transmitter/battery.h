#pragma once
// Transmitter battery monitor (single Li-ion cell through a resistor divider).
#include <Arduino.h>

namespace TxBattery {
void     begin();
void     update(uint32_t nowMs, bool adcAllowed);  // control task, ~1 Hz
bool     present();       // sense circuit fitted and reading plausible
bool     stale();         // value is held (ADC2 blocked by WiFi)
uint16_t millivolts();
uint8_t  percent();       // 0..100
uint8_t  percentFromMv(uint16_t mv);
}
