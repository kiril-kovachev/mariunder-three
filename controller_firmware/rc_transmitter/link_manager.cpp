#include "link_manager.h"
#include "link_nrf24.h"
#include "link_ble.h"
#include "link_wifi.h"

SemaphoreHandle_t g_linkMutex = nullptr;

namespace {

RcLink*           s_link = nullptr;          // owned by the link task
QueueHandle_t     s_queue = nullptr;
SemaphoreHandle_t s_shutdownDone = nullptr;
LinkEventHandler  s_handler = nullptr;
portMUX_TYPE      s_cacheMux = portMUX_INITIALIZER_UNLOCKED;
LinkStatus        s_cache;
volatile bool     s_adc2Busy = false;
volatile bool     s_stopped = false;

RcLink* createLink(uint8_t type) {
  switch (type) {
    case LINK_BLE:  return new BleLink();
    case LINK_WIFI: return new WifiLink();
    default:        return new NrfLink();
  }
}

void setCacheIdle(uint8_t type) {
  portENTER_CRITICAL(&s_cacheMux);
  memset(&s_cache, 0, sizeof(s_cache));
  s_cache.type = type;
  s_cache.state = LS_IDLE;
  s_cache.lq = 255;
  s_cache.tlm.battPct = 255;
  s_cache.tlm.rxLq = 255;
  portEXIT_CRITICAL(&s_cacheMux);
}

void stopLinkLocked() {
  if (!s_link) return;
  LinkStatus st;
  s_link->getStatus(st);
  s_link->end();
  delete s_link;
  s_link = nullptr;
  s_adc2Busy = false;
  if ((st.state == LS_CONNECTED || st.state == LS_SIGNAL_LOST) && s_handler) {
    s_handler(LEV_DISCONNECTED, "Disconnected");
  }
}

void startLink() {
  xSemaphoreTake(g_linkMutex, portMAX_DELAY);
  stopLinkLocked();
  const uint8_t type = g_settings.linkType;
  setCacheIdle(type);
  RcLink* link = createLink(type);
  link->setEventHandler(s_handler);
  link->begin();
  s_link = link;
  xSemaphoreGive(g_linkMutex);
  RC_LOG("Link: %s started", linkTypeName(type));
}

void linkTask(void*) {
  startLink();
  for (;;) {
    LinkManager::Request r;
    if (xQueueReceive(s_queue, &r, pdMS_TO_TICKS(20)) == pdTRUE) {
      switch (r) {
        case LinkManager::REQ_SWITCH:
          if (!s_stopped) startLink();
          break;
        case LinkManager::REQ_BIND:
          if (s_link) s_link->startBind();
          break;
        case LinkManager::REQ_CANCEL_BIND:
          if (s_link) s_link->cancelBind();
          break;
        case LinkManager::REQ_APPLY:
          if (s_link) {
            xSemaphoreTake(g_linkMutex, portMAX_DELAY);
            s_link->applySettings();
            xSemaphoreGive(g_linkMutex);
          }
          break;
        case LinkManager::REQ_SHUTDOWN:
          xSemaphoreTake(g_linkMutex, portMAX_DELAY);
          stopLinkLocked();
          s_stopped = true;
          xSemaphoreGive(g_linkMutex);
          setCacheIdle(g_settings.linkType);
          xSemaphoreGive(s_shutdownDone);
          break;
      }
    }
    if (s_link && !s_stopped) s_link->service(millis());
  }
}

}  // namespace

namespace LinkManager {

void begin(LinkEventHandler handler) {
  s_handler = handler;
  g_linkMutex = xSemaphoreCreateMutex();
  s_queue = xQueueCreate(8, sizeof(Request));
  s_shutdownDone = xSemaphoreCreateBinary();
  setCacheIdle(g_settings.linkType);
  xTaskCreatePinnedToCore(linkTask, "link", LINK_TASK_STACK, nullptr, LINK_TASK_PRIO, nullptr, LINK_TASK_CORE);
}

void request(Request r) {
  if (s_queue) xQueueSend(s_queue, &r, pdMS_TO_TICKS(50));
}

void controlTick(const ControlPacket* pkt, uint32_t now) {
  if (!g_linkMutex || xSemaphoreTake(g_linkMutex, 0) != pdTRUE) return;  // link busy: skip this slot
  if (s_link) {
    if (pkt) s_link->sendControl(*pkt, now);
    s_link->evaluate(now);
    LinkStatus st;
    s_link->getStatus(st);
    portENTER_CRITICAL(&s_cacheMux);
    s_cache = st;
    portEXIT_CRITICAL(&s_cacheMux);
    s_adc2Busy = s_link->usesAdc2();
  }
  xSemaphoreGive(g_linkMutex);
}

void getStatus(LinkStatus& out) {
  portENTER_CRITICAL(&s_cacheMux);
  out = s_cache;
  portEXIT_CRITICAL(&s_cacheMux);
}

bool adc2Available() { return !s_adc2Busy; }

bool shutdown(uint32_t timeoutMs) {
  if (!s_queue) return true;
  request(REQ_SHUTDOWN);
  return xSemaphoreTake(s_shutdownDone, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

}  // namespace LinkManager
