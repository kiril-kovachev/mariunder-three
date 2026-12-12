#include "power.h"
#include "config.h"
#include "inputs.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp32/ulp.h"
#include "ulp_common.h"
#include "soc/rtc_io_reg.h"
#include "soc/rtc_cntl_reg.h"

namespace {

const uint8_t kButtonPins[BTN_COUNT] = {
  PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_LEFT, PIN_BTN_RIGHT,
  PIN_BTN_OK, PIN_BTN_BACK, PIN_BTN_J1, PIN_BTN_J2,
};

// ESP32 GPIO -> RTC_GPIO index (-1 = not an RTC pad, cannot wake from deep sleep)
constexpr int rtcIndex(int gpio) {
  return gpio == 36 ? 0 : gpio == 37 ? 1 : gpio == 38 ? 2 : gpio == 39 ? 3 :
         gpio == 34 ? 4 : gpio == 35 ? 5 : gpio == 25 ? 6 : gpio == 26 ? 7 :
         gpio == 33 ? 8 : gpio == 32 ? 9 : gpio == 4 ? 10 : gpio == 0 ? 11 :
         gpio == 2 ? 12 : gpio == 15 ? 13 : gpio == 13 ? 14 : gpio == 12 ? 15 :
         gpio == 14 ? 16 : gpio == 27 ? 17 : -1;
}
constexpr uint32_t rtcBit(int gpio) { return rtcIndex(gpio) >= 0 ? (1UL << rtcIndex(gpio)) : 0UL; }

constexpr uint32_t kWakeRtcMask =
    rtcBit(PIN_BTN_UP) | rtcBit(PIN_BTN_DOWN) | rtcBit(PIN_BTN_LEFT) | rtcBit(PIN_BTN_RIGHT) |
    rtcBit(PIN_BTN_OK) | rtcBit(PIN_BTN_BACK) | rtcBit(PIN_BTN_J1) | rtcBit(PIN_BTN_J2);

constexpr bool kAllButtonsRtc =
    rtcIndex(PIN_BTN_UP) >= 0 && rtcIndex(PIN_BTN_DOWN) >= 0 && rtcIndex(PIN_BTN_LEFT) >= 0 &&
    rtcIndex(PIN_BTN_RIGHT) >= 0 && rtcIndex(PIN_BTN_OK) >= 0 && rtcIndex(PIN_BTN_BACK) >= 0 &&
    rtcIndex(PIN_BTN_J1) >= 0 && rtcIndex(PIN_BTN_J2) >= 0;

constexpr int lowBit(uint32_t v) { return v ? __builtin_ctz(v) : 0; }
constexpr int highBit(uint32_t v) { return v ? 31 - __builtin_clz(v) : 0; }
constexpr int kWakeLo = lowBit(kWakeRtcMask);
constexpr int kWakeHi = highBit(kWakeRtcMask);
// The ULP reads at most 16 register bits in one instruction.
constexpr bool kUlpUsable = kWakeRtcMask != 0 && (kWakeHi - kWakeLo) < 16;
constexpr int  kReadHi = kUlpUsable ? kWakeHi : kWakeLo;
constexpr uint16_t kFieldMask = (uint16_t)((kWakeRtcMask >> kWakeLo) & 0xFFFF);

constexpr bool kUseDeep =
#if SLEEP_STRATEGY == SLEEP_STRATEGY_DEEP
    true;
#elif SLEEP_STRATEGY == SLEEP_STRATEGY_LIGHT
    false;
#else
    kAllButtonsRtc && kUlpUsable;
#endif

constexpr uint32_t kSleepMagic = 0x51EE7A11;
RTC_NOINIT_ATTR uint32_t s_sleepMagic;  // survives the software restart after light sleep
bool s_woke = false;
char s_wakeText[48];

// ULP program (runs every ULP_POLL_PERIOD_US while the main CPU sleeps):
//   R0 = RTC_GPIO_IN[lo..hi] & mask
//   if (R0 >= mask) halt          -> all buttons released (pulled high)
//   else wake main CPU           -> at least one button pressed (low)
bool armUlpWake() {
  if (!kUlpUsable) return false;
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    const gpio_num_t pin = (gpio_num_t)kButtonPins[i];
    if (rtcIndex(kButtonPins[i]) < 0) continue;
    rtc_gpio_init(pin);
    rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pulldown_dis(pin);
    if (BUTTON_INTERNAL_PULLUP) rtc_gpio_pullup_en(pin); else rtc_gpio_pullup_dis(pin);
  }

  const ulp_insn_t program[] = {
    I_RD_REG(RTC_GPIO_IN_REG, RTC_GPIO_IN_NEXT_S + kWakeLo, RTC_GPIO_IN_NEXT_S + kReadHi),
    I_ANDI(R0, R0, kFieldMask),
    M_BGE(1, kFieldMask),
    I_WAKE(),
    M_LABEL(1),
    I_HALT(),
  };
  size_t size = sizeof(program) / sizeof(ulp_insn_t);
  if (ulp_process_macros_and_load(0, program, &size) != ESP_OK) return false;
  if (ulp_set_wakeup_period(0, ULP_POLL_PERIOD_US) != ESP_OK) return false;
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);  // RTC IO must stay readable
  if (esp_sleep_enable_ulp_wakeup() != ESP_OK) return false;
  return ulp_run(0) == ESP_OK;
}

// Fallback if the ULP cannot be used: ext0 wakes on a single RTC button.
bool armExt0Wake() {
  const uint8_t preferred[] = {BTN_OK, BTN_BACK, BTN_UP, BTN_DOWN, BTN_LEFT, BTN_RIGHT, BTN_J1, BTN_J2};
  for (uint8_t id : preferred) {
    const int pin = kButtonPins[id];
    if (rtcIndex(pin) < 0) continue;
    rtc_gpio_init((gpio_num_t)pin);
    rtc_gpio_set_direction((gpio_num_t)pin, RTC_GPIO_MODE_INPUT_ONLY);
    if (BUTTON_INTERNAL_PULLUP) rtc_gpio_pullup_en((gpio_num_t)pin);
    return esp_sleep_enable_ext0_wakeup((gpio_num_t)pin, BUTTON_ACTIVE_LEVEL) == ESP_OK;
  }
  return false;
}

void holdRadioQuiet() {
  // Keep the nRF24 deselected while the ESP32 pads float: CSN high, CE low.
  pinMode(PIN_NRF_CSN, OUTPUT);
  pinMode(PIN_NRF_CE, OUTPUT);
  digitalWrite(PIN_NRF_CSN, HIGH);
  digitalWrite(PIN_NRF_CE, LOW);
  gpio_hold_en((gpio_num_t)PIN_NRF_CSN);
  gpio_hold_en((gpio_num_t)PIN_NRF_CE);
  gpio_deep_sleep_hold_en();
}

}  // namespace

namespace Power {

void beginEarly() {
  const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  const bool lightWake = (s_sleepMagic == kSleepMagic) && esp_reset_reason() == ESP_RST_SW;
  s_woke = lightWake || cause == ESP_SLEEP_WAKEUP_ULP || cause == ESP_SLEEP_WAKEUP_EXT0 ||
           cause == ESP_SLEEP_WAKEUP_EXT1 || cause == ESP_SLEEP_WAKEUP_GPIO;
  s_sleepMagic = 0;

  ulp_timer_stop();  // stop the wake poller
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_NRF_CSN);
  gpio_hold_dis((gpio_num_t)PIN_NRF_CE);
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    if (rtcIndex(kButtonPins[i]) >= 0) rtc_gpio_deinit((gpio_num_t)kButtonPins[i]);  // back to digital GPIO
  }

  // Wake-button description for the UI
  if (!kUseDeep || kAllButtonsRtc) {
    strlcpy(s_wakeText, "any button", sizeof(s_wakeText));
  } else {
    s_wakeText[0] = 0;
    for (uint8_t i = 0; i < BTN_COUNT; i++) {
      if (rtcIndex(kButtonPins[i]) < 0) continue;
      if (!kUlpUsable && s_wakeText[0]) break;  // ext0: a single button
      if (s_wakeText[0]) strlcat(s_wakeText, " ", sizeof(s_wakeText));
      strlcat(s_wakeText, Inputs::buttonName(i), sizeof(s_wakeText));
    }
  }
}

bool wokeFromSleep() { return s_woke; }
bool usesDeepSleep() { return kUseDeep; }
const char* wakeButtonsText() { return s_wakeText; }

void sleepNow() {
  digitalWrite(PIN_BUZZER, !BUZZER_ACTIVE_LEVEL);
  digitalWrite(PIN_LED_LINK, !LED_LINK_ACTIVE_LEVEL);
  holdRadioQuiet();
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  Serial.flush();

  if (kUseDeep) {
    if (!armUlpWake()) {
      RC_LOG("Sleep: ULP unavailable, ext0 fallback");
      armExt0Wake();
    }
    RC_LOG("Sleep: deep sleep");
    Serial.flush();
    esp_deep_sleep_start();
  }

  // Light sleep: any GPIO can wake the chip. RAM is kept but we restart for a
  // clean state, exactly like a deep-sleep wake.
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    gpio_wakeup_enable((gpio_num_t)kButtonPins[i],
                       BUTTON_ACTIVE_LEVEL == LOW ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
  }
  esp_sleep_enable_gpio_wakeup();
  RC_LOG("Sleep: light sleep");
  Serial.flush();
  s_sleepMagic = kSleepMagic;
  esp_light_sleep_start();
  esp_restart();
  for (;;) {}
}

}  // namespace Power
