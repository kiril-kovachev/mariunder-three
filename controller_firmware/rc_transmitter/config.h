#pragma once
// =============================================================================
//  RC TRANSMITTER - CONFIGURATION
// -----------------------------------------------------------------------------
//  Every pin and every tunable parameter of the transmitter lives in this file.
//  Default pin values follow docs/rc-controller-schematic.md (ESP32-DevKitC,
//  ESP32-WROOM-32). Change a value here and rebuild - nothing else needs edits.
// =============================================================================
#include <Arduino.h>

#define FW_NAME    "RC-TX"
#define FW_VERSION "1.0.0"

// -----------------------------------------------------------------------------
//  Serial debug log
// -----------------------------------------------------------------------------
#define DEBUG_SERIAL 1          // 1 = log to USB serial, 0 = silent
#define SERIAL_BAUD  115200

// -----------------------------------------------------------------------------
//  Analog inputs. All six are on ADC1: ADC2 cannot be read while WiFi runs.
// -----------------------------------------------------------------------------
#define PIN_J1_X 36             // Joystick 1 VRX  (ADC1_CH0, input-only)
#define PIN_J1_Y 39             // Joystick 1 VRY  (ADC1_CH3, input-only)
#define PIN_J2_X 34             // Joystick 2 VRX  (ADC1_CH6, input-only)
#define PIN_J2_Y 35             // Joystick 2 VRY  (ADC1_CH7, input-only)
#define PIN_POT1 32             // Potentiometer 1 wiper (ADC1_CH4)
#define PIN_POT2 33             // Potentiometer 2 wiper (ADC1_CH5)

#define ADC_OVERSAMPLE      2   // ADC reads averaged per channel per control tick
#define ADC_FILTER_ALPHA    0.45f // IIR smoothing factor (1.0 = no filtering)
#define ADC_DEFAULT_MIN     150 // Uncalibrated defaults (12-bit raw counts)
#define ADC_DEFAULT_CENTER  1900
#define ADC_DEFAULT_MAX     3950

// -----------------------------------------------------------------------------
//  Buttons (active LOW, 10k external pull-ups per the schematic)
//  The order of this enum is also the bit order of `buttons` in the radio
//  packet (bit0 = UP ... bit7 = J2 click).
// -----------------------------------------------------------------------------
enum ButtonId : uint8_t {
  BTN_UP = 0, BTN_DOWN, BTN_LEFT, BTN_RIGHT, BTN_OK, BTN_BACK, BTN_J1, BTN_J2,
  BTN_COUNT
};

#define PIN_BTN_UP    13        // Button 1  - D-pad up
#define PIN_BTN_DOWN  14        // Button 2  - D-pad down
#define PIN_BTN_LEFT  15        // Button 3  - D-pad left   (strapping pin, see README)
#define PIN_BTN_RIGHT 16        // Button 4  - D-pad right
#define PIN_BTN_OK    17        // Button 5  - confirm / enter
#define PIN_BTN_BACK  18        // Button 6  - cancel / back
#define PIN_BTN_J1    25        // Joystick 1 click
#define PIN_BTN_J2    26        // Joystick 2 click

#define BUTTON_ACTIVE_LEVEL     LOW
#define BUTTON_INTERNAL_PULLUP  1   // also enable the ~45k internal pull-up (harmless with external 10k)
#define BUTTON_DEBOUNCE_MS      20
#define BUTTON_LONG_PRESS_MS    800
#define BUTTON_REPEAT_DELAY_MS  400 // D-pad auto-repeat in menus
#define BUTTON_REPEAT_RATE_MS   110

// Menu entry: hold MENU_BUTTON for BUTTON_LONG_PRESS_MS while driving/flying.
// Must be BTN_OK or BTN_BACK. A short press is still transmitted to the model.
#define MENU_BUTTON BTN_OK

// -----------------------------------------------------------------------------
//  OLED display (0.96" 128x64, I2C)
// -----------------------------------------------------------------------------
#define PIN_OLED_SDA 21
#define PIN_OLED_SCL 22
#define OLED_TYPE_SSD1306 1
#define OLED_TYPE_SH1106  2
#define OLED_TYPE         OLED_TYPE_SSD1306 // 0.96" modules are SSD1306, 1.3" usually SH1106
#define OLED_I2C_ADDRESS  0x3C              // 0x3D is probed automatically as fallback
#define OLED_I2C_CLOCK_HZ 400000
#define OLED_ROTATE_180   0
#define UI_FRAME_MS       80                // status screen refresh (~12 fps)

// -----------------------------------------------------------------------------
//  nRF24L01 / nRF24L01+ module on SPI (a PA/LNA module also works)
// -----------------------------------------------------------------------------
#define PIN_NRF_MOSI 23
#define PIN_NRF_MISO 19
#define PIN_NRF_SCK  5
#define PIN_NRF_CSN  27
#define PIN_NRF_CE   4
#define NRF_SPI_HZ   8000000              // 8 MHz is reliable on flying wires (max 10 MHz)

#define NRF_DEFAULT_CHANNEL  76           // 2476 MHz, above WiFi channel 11
#define NRF_CHANNEL_MAX      83           // 2483 MHz = top of the 2.4 GHz ISM band (legal limit)
#define NRF_DEFAULT_RATE     1            // 0 = 250 kbps (range, nRF24L01+ only), 1 = 1 Mbps, 2 = 2 Mbps
#define NRF_DEFAULT_PA       3            // 0 = MIN, 1 = LOW, 2 = HIGH, 3 = MAX (0 dBm, ~11 mA on a standard module)
#define NRF_RETRIES          3            // auto-retransmits per packet (keep low: stale RC data is useless)
#define NRF_BIND_TIMEOUT_MS  15000
#define NRF_RF_UPDATE_TRIES  40           // attempts to push a channel/rate change to the bound receiver
#define NRF_CHIP_CHECK_MS    1000         // periodic "is the module still there and set up" check
#define NRF_RETRY_MS         3000         // try a missing module again this often
#define NRF_RF_VERIFY_MS     400          // the receiver must answer on new settings within this time (< LINK_LOST_TIMEOUT_MS)
#define NRF_250K_MAX_HZ      50           // a lost 250 kbps packet takes ~10 ms with its retries: 100 Hz would starve the UI

// -----------------------------------------------------------------------------
//  Status LED and buzzer
// -----------------------------------------------------------------------------
#define PIN_LED_LINK          0           // "connection established" LED (GPIO0 via 150R)
#define LED_LINK_ACTIVE_LEVEL HIGH
#define PIN_BUZZER            12          // NPN driver base via 1k (10k pull-down keeps boot safe)
#define BUZZER_ACTIVE_LEVEL   HIGH

// -----------------------------------------------------------------------------
//  Transmitter battery sense (optional add-on, not in the original schematic).
//  Off (-1) by default: without the divider the pin floats, and a reading that
//  looks like an empty cell would power the transmitter down while driving.
//  To use it, set PIN_TX_BATT to 2 and wire:
//  BAT+ --220k-- GPIO2 --100k-- GND, plus 100nF from GPIO2 to GND.
//  GPIO2 is ADC2, so it cannot be read while WiFi mode is active (last value is
//  held). Readings outside 2.5-4.6 V are treated as "not fitted".
// -----------------------------------------------------------------------------
#define PIN_TX_BATT              -1
#define TX_BATT_DIVIDER          3.2f     // (R_top + R_bottom) / R_bottom = (220k + 100k) / 100k
#define TX_BATT_CALIBRATION      1.00f    // fine trim: real voltage / displayed voltage
#define TX_BATT_LOW_MV_DEFAULT   3450     // warning threshold (editable in the menu)
#define TX_BATT_CRITICAL_MV      3300     // below this the TX warns and powers down
#define TX_BATT_CRITICAL_GRACE_MS 20000   // time from "critical" to forced sleep

// -----------------------------------------------------------------------------
//  Model (receiver) battery alarm - value comes from telemetry
// -----------------------------------------------------------------------------
#define MODEL_BATT_LOW_PCT_DEFAULT 20

// -----------------------------------------------------------------------------
//  Link behaviour (common to all link types)
// -----------------------------------------------------------------------------
#define DEFAULT_LINK_TYPE          0      // 0 = nRF24, 1 = Bluetooth LE, 2 = WiFi
#define DEFAULT_PACKET_RATE_IDX    1      // index into {25, 50, 100} Hz
#define SEARCH_PACKET_HZ           25     // packet rate while no target answers yet
#define LINK_LOST_TIMEOUT_MS       500    // no answer from target for this long -> SIGNAL LOST
#define LINK_DISCONNECT_TIMEOUT_MS 8000   // signal lost for this long -> DISCONNECTED
#define TELEMETRY_STALE_MS         3000   // model battery shown as "--" after this
#define SIGNAL_LOST_REPEAT_MS      2500   // repeat the signal-lost alarm while lost

// -----------------------------------------------------------------------------
//  Bluetooth LE (TX is the central, the RC target is the peripheral)
// -----------------------------------------------------------------------------
#define BLE_DEVICE_NAME          "RC-TX"
#define BLE_TX_POWER_DBM         9         // ESP32 max
#define BLE_MTU                  185
#define BLE_SCAN_TIME_MS         3000
#define BLE_CONNECT_TIMEOUT_MS   2500
#define BLE_PAIR_MIN_RSSI        -85       // ignore targets weaker than this when pairing
#define BLE_PAIR_TIMEOUT_MS      20000
#define BLE_CONN_INTERVAL_MIN    6         // x1.25 ms = 7.5 ms
#define BLE_CONN_INTERVAL_MAX    12        // x1.25 ms = 15 ms
#define BLE_SUPERVISION_TIMEOUT  50        // x10 ms   = 500 ms

// -----------------------------------------------------------------------------
//  WiFi (TX is a soft access point, the target joins it, control over UDP)
// -----------------------------------------------------------------------------
#define WIFI_AP_SSID_PREFIX      "RCTX-"   // + 4 hex digits of the MAC
#define WIFI_DEFAULT_CHANNEL     6
#define WIFI_AP_IP               192, 168, 4, 1
#define WIFI_AP_NETMASK          255, 255, 255, 0
#define WIFI_PASSWORD_LEN        12        // generated once, stored in NVS
#define WIFI_JOIN_TIMEOUT_MS     15000     // wait for target before (re)provisioning over BLE
#define WIFI_PROVISION_ATTEMPTS  3

// -----------------------------------------------------------------------------
//  Power management / sleep
//  The ESP32 can only wake from DEEP sleep on RTC-capable pins
//  (0,2,4,12-15,25-27,32-39). With the schematic wiring, buttons on GPIO16/17/18
//  cannot wake a deep-sleeping chip.
//    SLEEP_STRATEGY_AUTO  : deep sleep if every button can wake it, otherwise
//                           light sleep (all buttons wake, ~1 mA more). Default.
//    SLEEP_STRATEGY_DEEP  : always deep sleep; only RTC-capable buttons wake.
//    SLEEP_STRATEGY_LIGHT : always light sleep.
//  After waking, the transmitter always reboots cleanly.
// -----------------------------------------------------------------------------
#define SLEEP_STRATEGY_AUTO  0
#define SLEEP_STRATEGY_DEEP  1
#define SLEEP_STRATEGY_LIGHT 2
#define SLEEP_STRATEGY       SLEEP_STRATEGY_AUTO

#define SLEEP_DEFAULT_TIMEOUT_MIN 10       // must be one of {0,1,2,5,10,15,30,60}; 0 = never
#define SLEEP_WARNING_S           30       // countdown + beeps before auto-sleep
#define ACTIVITY_STICK_THRESHOLD  40       // channel change (us) that counts as "in use"
#define STICK_HELD_THRESHOLD      100      // while connected, a stick held this far off centre (us) does too
#define ULP_POLL_PERIOD_US        20000    // deep sleep button poll period

// -----------------------------------------------------------------------------
//  Tasks
// -----------------------------------------------------------------------------
#define CONTROL_TICK_MS     5               // input scan / packet scheduler tick (200 Hz)
#define CONTROL_TASK_PRIO   5
#define CONTROL_TASK_CORE   1
#define CONTROL_TASK_STACK  6144
#define LINK_TASK_PRIO      3
#define LINK_TASK_CORE      0
#define LINK_TASK_STACK     8192

// -----------------------------------------------------------------------------
//  Time since `since`. Another task may have stamped `since` just after this one
//  read `now`; that counts as 0 ms, not as 49 days.
// -----------------------------------------------------------------------------
static inline uint32_t msSince(uint32_t now, uint32_t since) {
  const uint32_t d = now - since;
  return d > UINT32_MAX - 1000 ? 0 : d;
}

// -----------------------------------------------------------------------------
//  Logging helper
// -----------------------------------------------------------------------------
#if DEBUG_SERIAL
#define RC_LOG(fmt, ...) Serial.printf("[%7lu] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)
#else
#define RC_LOG(fmt, ...) do {} while (0)
#endif
