// =============================================================================
//  RC TRANSMITTER FIRMWARE  (ESP32-DevKitC / ESP32-WROOM-32)
// -----------------------------------------------------------------------------
//  Links    : nRF24L01 (default) | Bluetooth LE | WiFi soft-AP + UDP
//             (WiFi targets are provisioned over BLE)
//  Inputs   : 2 joysticks (4 axes) + 2 pots + 8 buttons -> 6 channels + 8 buttons
//  UI       : 128x64 OLED, menu driven by UP/DOWN/LEFT/RIGHT + OK/BACK
//  Power    : auto-sleep after inactivity, wake on button press
//
//  Board    : "ESP32 Dev Module", arduino-esp32 core 3.x
//  Partition: "Minimal SPIFFS (1.9MB APP with OTA)" or "Huge APP (3MB No OTA)"
//  Libraries: RF24 (TMRh20, >= 1.4.8), NimBLE-Arduino (h2zero, 2.x), U8g2
//
//  All pins and tunables: config.h.  Radio protocol: protocol.h.
//
//  Task layout
//    control (core 1, prio 5) : 200 Hz - buttons, ADC, packet scheduler, link I/O,
//                               buzzer, status LED, alarms
//    link    (core 0, prio 3) : link lifecycle, BLE scan/connect, WiFi AP, provisioning
//    loopTask(core 1, prio 1) : UI - display, menu, settings, auto-sleep
// =============================================================================
#include "config.h"
#include "protocol.h"
#include "settings.h"
#include "inputs.h"
#include "buzzer.h"
#include "battery.h"
#include "alarms.h"
#include "power.h"
#include "link_manager.h"
#include "ui.h"

static void onLinkEvent(LinkEvent ev, const char* msg) {
  switch (ev) {
    case LEV_CONNECTED:    Buzzer::play(SND_CONNECTED); break;
    case LEV_SIGNAL_LOST:  Buzzer::play(SND_SIGNAL_LOST); break;
    case LEV_DISCONNECTED: Buzzer::play(SND_DISCONNECTED); break;
    case LEV_BIND_OK:      Buzzer::play(SND_BIND_OK); settingsRequestSave(); break;
    case LEV_BIND_FAIL:
    case LEV_ERROR:        Buzzer::play(SND_ERROR); break;
    case LEV_INFO:         break;
  }
  if (msg && msg[0]) {
    UI::toast(msg);
    RC_LOG("Link event: %s", msg);
  }
}

static void controlTask(void*) {
  ControlPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = RC_MAGIC;
  pkt.type = PKT_CONTROL;

  uint16_t ch[RC_NUM_CHANNELS];
  uint32_t nextPacket = millis();
  uint32_t lastSlow = 0;
  uint32_t lastBatt = 0;
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONTROL_TICK_MS));
    if (g_controlPaused) continue;
    const uint32_t now = millis();

    Inputs::scanButtons(now);
    Inputs::sampleAnalog();
    Buzzer::tick(now);

    const ControlPacket* toSend = nullptr;
    if ((int32_t)(now - nextPacket) >= 0) {
      LinkStatus link;
      LinkManager::getStatus(link);
      uint16_t hz = settingsPacketRateHz();
      if (link.state == LS_SEARCHING && hz > SEARCH_PACKET_HZ) hz = SEARCH_PACKET_HZ;
      const uint32_t period = 1000UL / hz;
      nextPacket += period;
      if ((int32_t)(now - nextPacket) > (int32_t)period) nextPacket = now + period;  // resync after a stall

      const bool hold = UI::menuActive();
      Inputs::computeChannels(ch);
      Inputs::trackActivity(ch, now, link.state == LS_CONNECTED && !hold);
      const uint8_t buttons = Inputs::takeButtons();

      pkt.seq++;
      pkt.flags = (hold ? CTRL_FLAG_HOLD : 0) | (Alarms::txBattLow() ? CTRL_FLAG_TX_BATT_LOW : 0);
      for (uint8_t i = 0; i < RC_NUM_CHANNELS; i++) pkt.ch[i] = hold ? RC_CH_MID : ch[i];
      pkt.buttons = hold ? 0 : buttons;
      rcSeal(pkt);
      toSend = &pkt;
    }
    LinkManager::controlTick(toSend, now);

    if (now - lastBatt >= 1000) {
      lastBatt = now;
      TxBattery::update(now, LinkManager::adc2Available());
    }
    if (now - lastSlow >= 100) {
      lastSlow = now;
      Alarms::tick(now);
    }
  }
}

void setup() {
  Power::beginEarly();  // release deep-sleep pad holds before touching any pin

  // Keep the nRF24 deselected from the first instant, whatever link is used.
  pinMode(PIN_NRF_CSN, OUTPUT);
  digitalWrite(PIN_NRF_CSN, HIGH);
  pinMode(PIN_NRF_CE, OUTPUT);
  digitalWrite(PIN_NRF_CE, LOW);

  Buzzer::begin();
  Alarms::begin();

#if DEBUG_SERIAL
  Serial.begin(SERIAL_BAUD);
  delay(20);
#endif
  RC_LOG("%s v%s boot (%s)", FW_NAME, FW_VERSION, Power::wokeFromSleep() ? "wake from sleep" : "power on");

  settingsInit();
  Inputs::begin();
  TxBattery::begin();
  UI::begin();

  LinkManager::begin(onLinkEvent);
  xTaskCreatePinnedToCore(controlTask, "control", CONTROL_TASK_STACK, nullptr, CONTROL_TASK_PRIO, nullptr,
                          CONTROL_TASK_CORE);

  Buzzer::play(SND_BOOT);
  RC_LOG("Ready: link=%s rate=%uHz sleep=%s", linkTypeName(g_settings.linkType), settingsPacketRateHz(),
         Power::usesDeepSleep() ? "deep" : "light");
}

void loop() { UI::loop(); }
