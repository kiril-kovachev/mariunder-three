#include "ui.h"
#include <U8g2lib.h>
#include <Wire.h>
#include "config.h"
#include "settings.h"
#include "inputs.h"
#include "buzzer.h"
#include "battery.h"
#include "alarms.h"
#include "power.h"
#include "device_id.h"
#include "link_manager.h"
#include "link_wifi.h"

volatile bool g_controlPaused = false;

namespace {

// =============================================================================
//  Display
// =============================================================================
#if OLED_TYPE == OLED_TYPE_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C s_lcd(OLED_ROTATE_180 ? U8G2_R2 : U8G2_R0, U8X8_PIN_NONE, PIN_OLED_SCL, PIN_OLED_SDA);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C s_lcd(OLED_ROTATE_180 ? U8G2_R2 : U8G2_R0, U8X8_PIN_NONE, PIN_OLED_SCL, PIN_OLED_SDA);
#endif

#define FONT_SMALL u8g2_font_6x10_tf
#define FONT_TINY  u8g2_font_5x7_tr
#define FONT_BIG   u8g2_font_helvB10_tr

bool s_displayOk = false;

enum Screen : uint8_t { SCR_STATUS, SCR_MENU, SCR_CONFIRM, SCR_CALIB, SCR_INPUT_TEST, SCR_INFO, SCR_AP_INFO };
volatile Screen s_screen = SCR_STATUS;

// Toasts (written from any task)
portMUX_TYPE s_toastMux = portMUX_INITIALIZER_UNLOCKED;
char         s_toast[24];
uint32_t     s_toastUntil = 0;

bool     s_dirty = true;
uint32_t s_lastRender = 0;
bool     s_sleepRequested = false;
uint32_t s_lastWarnBeep = 0;
int32_t  s_sleepCountdown = -1;

void centerStr(int y, const char* s) {
  const int w = s_lcd.getStrWidth(s);
  s_lcd.drawStr((128 - w) / 2, y, s);
}

// Word-wrap `text` into lines of at most `cols` characters.
void drawWrapped(const char* text, int x, int y, int lineH, int cols, int maxLines) {
  char line[32];
  const char* p = text;
  for (int l = 0; l < maxLines && *p; l++) {
    int len = strlen(p);
    int take = len <= cols ? len : cols;
    if (len > cols) {
      int sp = take;
      while (sp > 0 && p[sp] != ' ') sp--;
      if (sp > 0) take = sp;
    }
    memcpy(line, p, take);
    line[take] = 0;
    s_lcd.drawStr(x, y + l * lineH, line);
    p += take;
    while (*p == ' ') p++;
  }
}

void drawBatteryIcon(int x, int y, uint8_t pct, bool present) {
  s_lcd.drawFrame(x, y, 14, 8);
  s_lcd.drawBox(x + 14, y + 2, 2, 4);
  if (present) {
    const int w = (pct * 12 + 50) / 100;
    if (w > 0) s_lcd.drawBox(x + 1, y + 1, w, 6);
  } else {
    s_lcd.drawLine(x + 3, y + 1, x + 10, y + 6);
  }
}

// =============================================================================
//  Menu model
// =============================================================================
enum ItemKind : uint8_t { MI_SUB, MI_ENUM, MI_INT, MI_TOGGLE, MI_ACTION, MI_SCREEN };
typedef int32_t (*Getter)();
typedef void (*Setter)(int32_t);
typedef void (*ActionFn)();
typedef bool (*VisibleFn)();

struct Menu;
struct MenuItem {
  const char*        label;
  ItemKind           kind;
  const Menu*        sub;
  Getter             get;
  Setter             set;
  int16_t            minV, maxV, step;
  const char* const* names;
  const char*        unit;
  ActionFn           action;
  const char*        confirm;
  VisibleFn          visible;
  uint8_t            screen;
  bool               live;   // apply while editing (preview), revert on cancel
};

struct Menu {
  const char*     title;
  const MenuItem* items;
  uint8_t         count;
};

MenuItem mSub(const char* l, const Menu* m, VisibleFn v = nullptr) {
  MenuItem i{}; i.label = l; i.kind = MI_SUB; i.sub = m; i.visible = v; return i;
}
MenuItem mEnum(const char* l, Getter g, Setter s, const char* const* names, int16_t count, VisibleFn v = nullptr) {
  MenuItem i{}; i.label = l; i.kind = MI_ENUM; i.get = g; i.set = s; i.minV = 0; i.maxV = count - 1; i.step = 1;
  i.names = names; i.visible = v; return i;
}
MenuItem mInt(const char* l, Getter g, Setter s, int16_t lo, int16_t hi, int16_t step, const char* unit,
              VisibleFn v = nullptr, bool live = false) {
  MenuItem i{}; i.label = l; i.kind = MI_INT; i.get = g; i.set = s; i.minV = lo; i.maxV = hi; i.step = step;
  i.unit = unit; i.visible = v; i.live = live; return i;
}
MenuItem mToggle(const char* l, Getter g, Setter s) {
  MenuItem i{}; i.label = l; i.kind = MI_TOGGLE; i.get = g; i.set = s; return i;
}
MenuItem mAction(const char* l, ActionFn a, const char* confirm = nullptr, VisibleFn v = nullptr) {
  MenuItem i{}; i.label = l; i.kind = MI_ACTION; i.action = a; i.confirm = confirm; i.visible = v; return i;
}
MenuItem mScreen(const char* l, uint8_t screen, VisibleFn v = nullptr) {
  MenuItem i{}; i.label = l; i.kind = MI_SCREEN; i.screen = screen; i.visible = v; return i;
}

const char* const kLinkNames[]    = {"nRF24", "Bluetooth", "WiFi"};
const char* const kRateNames[]    = {"250k", "1M", "2M"};
const char* const kPaNames[]      = {"Min", "Low", "High", "Max"};
const char* const kPktRateNames[] = {"25 Hz", "50 Hz", "100 Hz"};
const char* const kSoundNames[]   = {"Off", "Alarms", "All"};
const char* const kSleepNames[]   = {"Never", "1 min", "2 min", "5 min", "10 min", "15 min", "30 min", "60 min"};

bool visNrf() { return g_settings.linkType == LINK_NRF24; }
bool visBle() { return g_settings.linkType == LINK_BLE; }
bool visWifi() { return g_settings.linkType == LINK_WIFI; }
bool visBleOrWifi() { return g_settings.linkType != LINK_NRF24; }

void exitMenu();
void openScreen(uint8_t scr);

void actBind() {
  LinkManager::request(LinkManager::REQ_BIND);
  exitMenu();
}
void actForget() {
  g_settings.bleAddr[0] = 0;
  g_settings.wifiProvisioned = 0;
  settingsSave();
  LinkManager::request(LinkManager::REQ_SWITCH);
  UI::toast("Target forgotten");
}
void actNewPassword() {
  g_settings.wifiPass[0] = 0;
  g_settings.wifiProvisioned = 0;
  settingsSave();
  LinkManager::request(LinkManager::REQ_SWITCH);
  UI::toast("Password reset");
}
void actTestBuzzer() { Buzzer::play(SND_CONNECTED); }
void actSleep() { s_sleepRequested = true; }
void actRestart() { settingsSave(); delay(100); esp_restart(); }
void actFactoryReset() {
  settingsFactoryReset();
  UI::toast("Reset - rebooting");
  delay(800);
  esp_restart();
}
void actExit() { exitMenu(); }

template <int N> int32_t getRev() { return (g_settings.reverseMask >> N) & 1; }
template <int N> void setRev(int32_t v) {
  if (v) g_settings.reverseMask |= (1 << N); else g_settings.reverseMask &= ~(1 << N);
}

// ---- Connection -------------------------------------------------------------
const MenuItem kConnItems[] = {
  mEnum("Link type", [] { return (int32_t)g_settings.linkType; },
        [](int32_t v) { if (v != g_settings.linkType) { g_settings.linkType = v; LinkManager::request(LinkManager::REQ_SWITCH); } },
        kLinkNames, 3),
  mInt("RF channel", [] { return (int32_t)g_settings.nrfChannel; },
       [](int32_t v) { g_settings.nrfChannel = v; LinkManager::request(LinkManager::REQ_APPLY); },
       0, NRF_CHANNEL_MAX, 1, "", visNrf),
  mEnum("Data rate", [] { return (int32_t)g_settings.nrfRate; },
        [](int32_t v) { g_settings.nrfRate = v; LinkManager::request(LinkManager::REQ_APPLY); },
        kRateNames, 3, visNrf),
  mEnum("TX power", [] { return (int32_t)g_settings.nrfPower; },
        [](int32_t v) { g_settings.nrfPower = v; LinkManager::request(LinkManager::REQ_APPLY); },
        kPaNames, 4, visNrf),
  mAction("Bind receiver", actBind, "Put the receiver in bind mode within 1 m, then press OK.", visNrf),
  mAction("Pair target", actBind, "Pair with the nearest BLE target? Keep it close.", visBle),
  mAction("Provision target", actBind, "Send WiFi login to the target over BLE?", visWifi),
  mAction("Forget target", actForget, "Forget the paired target?", visBleOrWifi),
  mInt("WiFi channel", [] { return (int32_t)g_settings.wifiChannel; },
       [](int32_t v) { g_settings.wifiChannel = v; LinkManager::request(LinkManager::REQ_APPLY); },
       1, 13, 1, "", visWifi),
  mScreen("Access point info", SCR_AP_INFO, visWifi),
  mAction("New AP password", actNewPassword, "New password: target must be provisioned again.", visWifi),
};
const Menu kMenuConn = {"CONNECTION", kConnItems, sizeof(kConnItems) / sizeof(kConnItems[0])};

// ---- Controls -----------------------------------------------------------------
const MenuItem kReverseItems[] = {
  mToggle("J1 X  (CH1)", getRev<0>, setRev<0>),
  mToggle("J1 Y  (CH2)", getRev<1>, setRev<1>),
  mToggle("J2 X  (CH3)", getRev<2>, setRev<2>),
  mToggle("J2 Y  (CH4)", getRev<3>, setRev<3>),
  mToggle("Pot 1 (CH5)", getRev<4>, setRev<4>),
  mToggle("Pot 2 (CH6)", getRev<5>, setRev<5>),
};
const Menu kMenuReverse = {"REVERSE", kReverseItems, sizeof(kReverseItems) / sizeof(kReverseItems[0])};

const MenuItem kControlItems[] = {
  mScreen("Calibrate sticks", SCR_CALIB),
  mSub("Reverse channels", &kMenuReverse),
  mInt("Deadband", [] { return (int32_t)g_settings.deadbandPct; }, [](int32_t v) { g_settings.deadbandPct = v; },
       0, 15, 1, "%"),
  mInt("Expo", [] { return (int32_t)g_settings.expoPct; }, [](int32_t v) { g_settings.expoPct = v; },
       0, 80, 5, "%"),
  mEnum("Packet rate", [] { return (int32_t)g_settings.rateIdx; },
        [](int32_t v) {
          g_settings.rateIdx = v;
          if (settingsPacketRateHz() < kPacketRates[v]) UI::toast("250k: max 50 Hz");
        },
        kPktRateNames, 3),
  mScreen("Input test", SCR_INPUT_TEST),
};
const Menu kMenuControls = {"CONTROLS", kControlItems, sizeof(kControlItems) / sizeof(kControlItems[0])};

// ---- Alerts -------------------------------------------------------------------
const MenuItem kAlertItems[] = {
  mEnum("Sounds", [] { return (int32_t)g_settings.soundMode; }, [](int32_t v) { g_settings.soundMode = v; },
        kSoundNames, 3),
  mInt("TX batt low", [] { return (int32_t)g_settings.txBattLowMv; }, [](int32_t v) { g_settings.txBattLowMv = v; },
       3300, 3800, 50, "mV"),
  mInt("Model batt low", [] { return (int32_t)g_settings.modelBattLowPct; },
       [](int32_t v) { g_settings.modelBattLowPct = v; }, 5, 50, 5, "%"),
  mAction("Test buzzer", actTestBuzzer),
};
const Menu kMenuAlerts = {"ALERTS", kAlertItems, sizeof(kAlertItems) / sizeof(kAlertItems[0])};

// ---- Power & display --------------------------------------------------------------
const MenuItem kPowerItems[] = {
  mEnum("Auto sleep", [] { return (int32_t)g_settings.sleepIdx; }, [](int32_t v) { g_settings.sleepIdx = v; },
        kSleepNames, kSleepCount),
  mInt("Contrast", [] { return (int32_t)g_settings.contrast; },
       [](int32_t v) { g_settings.contrast = v; s_lcd.setContrast(v * 25); }, 1, 10, 1, "", nullptr, true),
  mAction("Sleep now", actSleep),
};
const Menu kMenuPower = {"POWER & DISPLAY", kPowerItems, sizeof(kPowerItems) / sizeof(kPowerItems[0])};

// ---- System -------------------------------------------------------------------
const MenuItem kSystemItems[] = {
  mScreen("Info", SCR_INFO),
  mAction("Restart", actRestart, "Restart the transmitter?"),
  mAction("Factory reset", actFactoryReset, "Erase ALL settings, calibration and pairing?"),
};
const Menu kMenuSystem = {"SYSTEM", kSystemItems, sizeof(kSystemItems) / sizeof(kSystemItems[0])};

// ---- Root ---------------------------------------------------------------------
const MenuItem kRootItems[] = {
  mSub("Connection", &kMenuConn),
  mSub("Controls", &kMenuControls),
  mSub("Alerts", &kMenuAlerts),
  mSub("Power & display", &kMenuPower),
  mSub("System", &kMenuSystem),
  mAction("Exit menu", actExit),
};
const Menu kMenuRoot = {"MENU", kRootItems, sizeof(kRootItems) / sizeof(kRootItems[0])};

// =============================================================================
//  Menu engine
// =============================================================================
struct MenuLevel {
  const Menu* menu;
  int8_t      sel;  // index into the visible list
  int8_t      top;
};
const uint8_t kRows = 5;
MenuLevel       s_stack[4];
int8_t          s_depth = 0;
bool            s_editing = false;
int32_t         s_editVal = 0;
int32_t         s_editOrig = 0;
const MenuItem* s_confirmItem = nullptr;

uint8_t visibleItems(const Menu* m, uint8_t* idx) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < m->count; i++) {
    if (!m->items[i].visible || m->items[i].visible()) idx[n++] = i;
  }
  return n;
}

const MenuItem* selectedItem() {
  MenuLevel& L = s_stack[s_depth];
  uint8_t idx[16];
  const uint8_t n = visibleItems(L.menu, idx);
  if (n == 0) return nullptr;
  if (L.sel >= n) L.sel = n - 1;
  return &L.menu->items[idx[L.sel]];
}

void enterMenu() {
  s_depth = 0;
  s_stack[0] = {&kMenuRoot, 0, 0};
  s_editing = false;
  s_screen = SCR_MENU;
  Buzzer::play(SND_CONFIRM);
}

void exitMenu() {
  s_editing = false;
  Inputs::ignoreUntilReleased();  // the press that closes the menu is neither for the model nor a new long press
  s_screen = SCR_STATUS;
  settingsServiceSave();
}

void valueText(const MenuItem& it, int32_t v, char* buf, size_t n) {
  switch (it.kind) {
    case MI_ENUM:   snprintf(buf, n, "%s", (v >= it.minV && v <= it.maxV) ? it.names[v] : "?"); break;
    case MI_INT:    snprintf(buf, n, "%ld%s", (long)v, it.unit ? it.unit : ""); break;
    case MI_TOGGLE: snprintf(buf, n, "%s", v ? "ON" : "off"); break;
    case MI_SUB:
    case MI_SCREEN: snprintf(buf, n, ">"); break;
    default:        buf[0] = 0; break;
  }
}

void menuMove(int dir) {
  MenuLevel& L = s_stack[s_depth];
  uint8_t idx[16];
  const int n = visibleItems(L.menu, idx);
  if (n == 0) return;
  L.sel = (L.sel + dir + n) % n;
  if (L.sel < L.top) L.top = L.sel;
  if (L.sel >= L.top + kRows) L.top = L.sel - kRows + 1;
  Buzzer::play(SND_CLICK);
}

void menuBack() {
  Buzzer::play(SND_CLICK);
  if (s_depth == 0) {
    exitMenu();
  } else {
    s_depth--;
  }
}

void menuActivate() {
  const MenuItem* it = selectedItem();
  if (!it) return;
  Buzzer::play(SND_CLICK);
  switch (it->kind) {
    case MI_SUB:
      if (s_depth < (int8_t)(sizeof(s_stack) / sizeof(s_stack[0])) - 1) {
        s_depth++;
        s_stack[s_depth] = {it->sub, 0, 0};
      }
      break;
    case MI_ENUM:
    case MI_INT:
      s_editing = true;
      s_editVal = s_editOrig = it->get();
      break;
    case MI_TOGGLE:
      it->set(it->get() ? 0 : 1);
      settingsSave();
      break;
    case MI_ACTION:
      if (it->confirm) {
        s_confirmItem = it;
        s_screen = SCR_CONFIRM;
      } else {
        it->action();
      }
      break;
    case MI_SCREEN:
      openScreen(it->screen);
      break;
  }
}

void editEvent(const ButtonEvent& e) {
  const MenuItem* it = selectedItem();
  if (!it) { s_editing = false; return; }
  int dir = 0;
  if (e.button == BTN_UP || e.button == BTN_RIGHT) dir = +1;
  if (e.button == BTN_DOWN || e.button == BTN_LEFT) dir = -1;
  if (dir) {
    int32_t v = s_editVal + dir * it->step;
    if (it->kind == MI_ENUM) {
      if (v > it->maxV) v = it->minV;
      if (v < it->minV) v = it->maxV;
    } else {
      v = constrain(v, (int32_t)it->minV, (int32_t)it->maxV);
    }
    s_editVal = v;
    if (it->live) it->set(v);
    Buzzer::play(SND_CLICK);
  } else if (e.type == BEV_PRESS && e.button == BTN_OK) {
    s_editing = false;
    if (s_editVal != s_editOrig || it->live) {
      it->set(s_editVal);
      settingsSave();
    }
    Buzzer::play(SND_CONFIRM);
  } else if (e.type == BEV_PRESS && e.button == BTN_BACK) {
    if (it->live) it->set(s_editOrig);
    s_editing = false;
    Buzzer::play(SND_CLICK);
  }
}

void menuEvent(const ButtonEvent& e) {
  if (e.type == BEV_LONG && e.button == BTN_BACK) {  // hold BACK anywhere: leave the menu
    if (s_editing) {
      const MenuItem* it = selectedItem();
      if (it && it->live) it->set(s_editOrig);
    }
    exitMenu();
    return;
  }
  if (e.type != BEV_PRESS && e.type != BEV_REPEAT) return;
  if (s_editing) {
    editEvent(e);
    return;
  }
  switch (e.button) {
    case BTN_UP:    menuMove(-1); break;
    case BTN_DOWN:  menuMove(+1); break;
    case BTN_OK:
    case BTN_RIGHT: if (e.type == BEV_PRESS) menuActivate(); break;
    case BTN_BACK:
    case BTN_LEFT:  if (e.type == BEV_PRESS) menuBack(); break;
    default: break;
  }
}

void drawMenu() {
  MenuLevel& L = s_stack[s_depth];
  uint8_t idx[16];
  const uint8_t n = visibleItems(L.menu, idx);
  if (L.sel >= n) L.sel = n ? n - 1 : 0;
  if (L.top > L.sel) L.top = L.sel;
  if (L.sel >= L.top + kRows) L.top = L.sel - kRows + 1;

  s_lcd.setFont(FONT_SMALL);
  s_lcd.drawBox(0, 0, 128, 11);
  s_lcd.setDrawColor(0);
  s_lcd.drawStr(2, 9, L.menu->title);
  s_lcd.setDrawColor(1);

  for (uint8_t r = 0; r < kRows && L.top + r < n; r++) {
    const uint8_t vi = L.top + r;
    const MenuItem& it = L.menu->items[idx[vi]];
    const int y = 12 + r * 10;
    const bool sel = vi == L.sel;
    const bool editingThis = sel && s_editing;

    char val[16];
    valueText(it, editingThis ? s_editVal : ((it.get && it.kind != MI_SUB) ? it.get() : 0), val, sizeof(val));
    const int vw = s_lcd.getStrWidth(val);

    if (sel && !editingThis) {
      s_lcd.drawBox(0, y, 124, 10);
      s_lcd.setDrawColor(0);
    }
    s_lcd.drawStr(2, y + 8, it.label);
    if (editingThis) {
      s_lcd.drawBox(120 - vw - 4, y, vw + 6, 10);
      s_lcd.setDrawColor(0);
      s_lcd.drawStr(120 - vw - 1, y + 8, val);
      s_lcd.setDrawColor(1);
    } else {
      s_lcd.drawStr(122 - vw, y + 8, val);
    }
    s_lcd.setDrawColor(1);
  }

  if (n > kRows) {  // scrollbar
    const int h = 50 * kRows / n;
    const int y = 12 + (50 - h) * L.top / (n - kRows);
    s_lcd.drawVLine(126, 12, 50);
    s_lcd.drawBox(125, y, 3, h);
  }
}

void drawConfirm() {
  s_lcd.setFont(FONT_SMALL);
  s_lcd.drawBox(0, 0, 128, 11);
  s_lcd.setDrawColor(0);
  s_lcd.drawStr(2, 9, s_confirmItem ? s_confirmItem->label : "Confirm");
  s_lcd.setDrawColor(1);
  if (s_confirmItem && s_confirmItem->confirm) drawWrapped(s_confirmItem->confirm, 0, 23, 10, 21, 3);
  s_lcd.drawHLine(0, 52, 128);
  s_lcd.drawStr(0, 62, "OK = yes");
  s_lcd.drawStr(74, 62, "BACK = no");
}

void confirmEvent(const ButtonEvent& e) {
  if (e.type != BEV_PRESS) return;
  if (e.button == BTN_OK) {
    const MenuItem* it = s_confirmItem;
    s_confirmItem = nullptr;
    s_screen = SCR_MENU;
    Buzzer::play(SND_CONFIRM);
    if (it && it->action) it->action();
  } else if (e.button == BTN_BACK || e.button == BTN_LEFT) {
    s_confirmItem = nullptr;
    s_screen = SCR_MENU;
    Buzzer::play(SND_CLICK);
  }
}

// =============================================================================
//  Calibration wizard
// =============================================================================
uint8_t  s_calStep = 0;
AxisCal  s_cal[RC_NUM_CHANNELS];

void calibStart() {
  s_calStep = 0;
  s_screen = SCR_CALIB;
}

void calibTrack() {
  if (s_calStep != 1) return;
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    const uint16_t r = Inputs::raw(c);
    if (r < s_cal[c].min) s_cal[c].min = r;
    if (r > s_cal[c].max) s_cal[c].max = r;
  }
}

void calibEvent(const ButtonEvent& e) {
  if (e.type != BEV_PRESS) return;
  if (e.button == BTN_BACK) {
    s_screen = SCR_MENU;
    UI::toast("Calibration aborted");
    return;
  }
  if (e.button != BTN_OK) return;

  if (s_calStep == 0) {
    for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
      const uint16_t r = Inputs::raw(c);
      s_cal[c].min = s_cal[c].max = s_cal[c].center = r;
    }
    s_calStep = 1;
    Buzzer::play(SND_CONFIRM);
    return;
  }

  // Validate ranges, then save with a small margin so full travel is reachable.
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    const AxisCal& k = s_cal[c];
    const bool ok = (c < 4) ? (k.center - k.min > 300 && k.max - k.center > 300) : (k.max - k.min > 1000);
    if (!ok) {
      char msg[24];
      snprintf(msg, sizeof(msg), "%s: move further", Inputs::channelName(c));
      UI::toast(msg, 2200);
      Buzzer::play(SND_ERROR);
      return;
    }
  }
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    AxisCal k = s_cal[c];
    const uint16_t lowMargin = (k.center - k.min) / 50 + 8;
    const uint16_t highMargin = (k.max - k.center) / 50 + 8;
    k.min += lowMargin;
    k.max -= highMargin;
    if (c >= 4) k.center = (k.min + k.max) / 2;
    g_settings.cal[c] = k;
  }
  settingsSave();
  s_screen = SCR_MENU;
  UI::toast("Calibration saved");
  Buzzer::play(SND_BIND_OK);
}

void drawCalib() {
  if (s_calStep == 0) {
    s_lcd.setFont(FONT_SMALL);
    s_lcd.drawBox(0, 0, 128, 11);
    s_lcd.setDrawColor(0);
    s_lcd.drawStr(2, 9, "CALIBRATE 1/2");
    s_lcd.setDrawColor(1);
    drawWrapped("Release both sticks so they are centred, then press OK.", 0, 23, 10, 21, 3);
    s_lcd.setFont(FONT_TINY);
    char buf[32];
    snprintf(buf, sizeof(buf), "%4u %4u  %4u %4u", Inputs::raw(0), Inputs::raw(1), Inputs::raw(2), Inputs::raw(3));
    s_lcd.drawStr(0, 62, buf);
  } else {  // eight lines of 8 px: no room for the title bar
    s_lcd.setFont(FONT_TINY);
    s_lcd.drawStr(0, 7, "2/2 Move all to both ends");
    for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
      char buf[32];
      snprintf(buf, sizeof(buf), "%-5s %4u %4u %4u", Inputs::channelName(c), s_cal[c].min, Inputs::raw(c), s_cal[c].max);
      s_lcd.drawStr(0, 15 + c * 8, buf);
    }
    s_lcd.drawStr(0, 63, "OK = save   BACK = cancel");
  }
}

// =============================================================================
//  Input test / info pages
// =============================================================================
void drawInputTest() {
  s_lcd.setFont(FONT_TINY);
  s_lcd.drawStr(0, 7, "INPUT TEST hold BACK=exit");
  uint16_t ch[RC_NUM_CHANNELS];
  Inputs::computeChannels(ch);
  for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%-5s raw %4u -> %4u", Inputs::channelName(c), Inputs::raw(c), ch[c]);
    s_lcd.drawStr(0, 15 + c * 8, buf);
  }
  const uint8_t mask = Inputs::buttonMask();
  const char labels[] = "UDLROB12";
  for (uint8_t b = 0; b < BTN_COUNT; b++) {
    const int x = b * 16;
    const char s[2] = {labels[b], 0};
    if (mask & (1 << b)) {
      s_lcd.drawBox(x, 56, 13, 8);
      s_lcd.setDrawColor(0);
    }
    s_lcd.drawStr(x + 4, 63, s);
    s_lcd.setDrawColor(1);
  }
}

void drawInfo() {
  s_lcd.setFont(FONT_TINY);
  char buf[40];
  uint8_t addr[5];
  deviceNrfAddress(addr);
  LinkStatus ls;
  LinkManager::getStatus(ls);
  int y = 7;
  snprintf(buf, sizeof(buf), "%s v%s", FW_NAME, FW_VERSION);                 s_lcd.drawStr(0, y, buf); y += 8;
  snprintf(buf, sizeof(buf), "TX id    %08lX", (unsigned long)deviceId());   s_lcd.drawStr(0, y, buf); y += 8;
  snprintf(buf, sizeof(buf), "nRF addr %02X%02X%02X%02X%02X", addr[0], addr[1], addr[2], addr[3], addr[4]);
  s_lcd.drawStr(0, y, buf); y += 8;
  snprintf(buf, sizeof(buf), "Link %s %s", linkTypeName(ls.type), linkStateName(ls.state)); s_lcd.drawStr(0, y, buf); y += 8;
  if (TxBattery::present()) {
    snprintf(buf, sizeof(buf), "TX batt %u.%02uV %u%%%s", TxBattery::millivolts() / 1000,
             (TxBattery::millivolts() % 1000) / 10, TxBattery::percent(), TxBattery::stale() ? " (held)" : "");
  } else {
    snprintf(buf, sizeof(buf), "TX batt: sense not fitted");
  }
  s_lcd.drawStr(0, y, buf); y += 8;
  snprintf(buf, sizeof(buf), "Sleep mode %s", Power::usesDeepSleep() ? "deep" : "light"); s_lcd.drawStr(0, y, buf); y += 8;
  snprintf(buf, sizeof(buf), "Wake: %s", Power::wakeButtonsText());      s_lcd.drawStr(0, y, buf); y += 8;
  const uint32_t up = millis() / 1000;
  snprintf(buf, sizeof(buf), "Heap %uk  Up %lu:%02lu:%02lu", (unsigned)(ESP.getFreeHeap() / 1024),
           (unsigned long)(up / 3600), (unsigned long)((up / 60) % 60), (unsigned long)(up % 60));
  s_lcd.drawStr(0, y, buf);
}

void drawApInfo() {
  char ssid[33], pass[32], buf[40];
  WifiLink::apInfo(ssid, sizeof(ssid), pass, sizeof(pass));
  LinkStatus ls;
  LinkManager::getStatus(ls);
  const IPAddress ip(WIFI_AP_IP);
  s_lcd.setFont(FONT_TINY);
  s_lcd.drawStr(0, 7, "WIFI ACCESS POINT");
  snprintf(buf, sizeof(buf), "SSID %s", ssid);                          s_lcd.drawStr(0, 17, buf);
  snprintf(buf, sizeof(buf), "Pass %s", pass);                          s_lcd.drawStr(0, 26, buf);
  snprintf(buf, sizeof(buf), "IP   %s:%u", ip.toString().c_str(), RC_UDP_PORT); s_lcd.drawStr(0, 35, buf);
  snprintf(buf, sizeof(buf), "Chan %u   %s", g_settings.wifiChannel, g_settings.wifiProvisioned ? "provisioned" : "not provisioned");
  s_lcd.drawStr(0, 44, buf);
  snprintf(buf, sizeof(buf), "Target: %s", linkStateName(ls.state));   s_lcd.drawStr(0, 53, buf);
  s_lcd.drawStr(0, 63, "BACK = exit");
}

void openScreen(uint8_t scr) {
  if (scr == SCR_CALIB) {
    calibStart();
  } else {
    s_screen = (Screen)scr;
  }
}

// =============================================================================
//  Status screen
// =============================================================================
const char* stateLabel(const LinkStatus& ls) {
  switch (ls.state) {
    case LS_CONNECTED:   return "CONNECTED";
    case LS_SIGNAL_LOST: return "SIGNAL LOST";
    case LS_SEARCHING:   return "SEARCHING";
    case LS_BINDING:     return ls.type == LINK_NRF24 ? "BINDING" : (ls.type == LINK_BLE ? "PAIRING" : "PROVISIONING");
    case LS_ERROR:       return "RADIO ERROR";
    default:             return "IDLE";
  }
}

// What the model reports about itself, one line at a time: `turn` counts up and
// every notice gets its share. Returns nullptr when it is the link quality's turn.
const char* modelNotice(uint8_t flags, uint32_t turn) {
  struct Notice { uint8_t flag; const char* text; };
  static const Notice kNotices[] = {
    {TLM_FLAG_FAILSAFE,     "MODEL IN FAILSAFE"},
    {TLM_FLAG_BATT_CUTOFF,  "BATTERY CUT-OFF"},
    {TLM_FLAG_NOT_ARMED,    "CENTRE THE THROTTLE"},
    {TLM_FLAG_SONAR_FAULT,  "NO OBSTACLE SENSOR"},
    {TLM_FLAG_OBSTACLE_OFF, "OBSTACLE STOP OFF"},
    {TLM_FLAG_GYRO_FAULT,   "NO STEERING ASSIST"},
  };
  if (flags & TLM_FLAG_FAILSAFE) flags &= ~TLM_FLAG_NOT_ARMED;  // part of the failsafe
  const char* active[sizeof(kNotices) / sizeof(kNotices[0])];
  uint8_t n = 0;
  for (const Notice& k : kNotices) {
    if (flags & k.flag) active[n++] = k.text;
  }
  const uint8_t i = turn % (n + 1);
  return i < n ? active[i] : nullptr;
}

void drawStatus() {
  LinkStatus ls;
  LinkManager::getStatus(ls);
  const uint32_t now = millis();
  const bool blink = (now / 400) % 2;
  char buf[40];

  // --- Header: link type + detail | TX battery -----------------------------------
  s_lcd.setFont(FONT_TINY);
  snprintf(buf, sizeof(buf), "%s %s", ls.type == LINK_NRF24 ? "nRF" : linkTypeName(ls.type), ls.detail);
  buf[17] = 0;  // 17 x 5 px: stays clear of the battery gauge
  s_lcd.drawStr(0, 8, buf);

  const bool txPresent = TxBattery::present();
  const bool txLow = Alarms::txBattLow();
  if (!(txLow && blink)) drawBatteryIcon(111, 1, TxBattery::percent(), txPresent);
  if (txPresent) {
    snprintf(buf, sizeof(buf), "%u%%", TxBattery::percent());
    s_lcd.setFont(FONT_TINY);
    s_lcd.drawStr(108 - s_lcd.getStrWidth(buf), 8, buf);
  }
  s_lcd.drawHLine(0, 11, 128);

  // --- Link state ------------------------------------------------------------------
  s_lcd.setFont(FONT_BIG);
  const char* label = stateLabel(ls);
  if (ls.state == LS_SIGNAL_LOST && blink) {
    s_lcd.drawBox(0, 14, 128, 15);
    s_lcd.setDrawColor(0);
    centerStr(26, label);
    s_lcd.setDrawColor(1);
  } else {
    centerStr(26, label);
  }

  // --- Link quality or hint ------------------------------------------------------------
  // The model's flags have to last half a second: right after connecting, or
  // after the menu closes, some are still set for a moment. They clear at once.
  const bool fresh = ls.tlm.valid && (now - ls.tlm.rxMs) < TELEMETRY_STALE_MS;
  const uint8_t flags = ls.state == LS_CONNECTED && fresh ? ls.tlm.flags : 0;
  static uint8_t lastFlags = 0, shownFlags = 0;
  static uint32_t flagsSince = 0;
  if (flags != lastFlags) {
    lastFlags = flags;
    flagsSince = now;
  }
  if (now - flagsSince > 500) shownFlags = flags;
  else shownFlags &= flags;
  const char* notice = modelNotice(shownFlags, now / 1200);

  s_lcd.setFont(FONT_SMALL);
  if (notice) {
    centerStr(39, notice);
  } else if (ls.state == LS_CONNECTED || ls.state == LS_SIGNAL_LOST) {
    char lq[8] = "--";
    if (ls.lq <= 100) snprintf(lq, sizeof(lq), "%u%%", ls.lq);
    if (ls.rssi != 0) {
      snprintf(buf, sizeof(buf), "LQ %s  RSSI %d", lq, ls.rssi);
    } else if (ls.tlm.rssi != 0) {
      snprintf(buf, sizeof(buf), "LQ %s  RX %ddBm", lq, ls.tlm.rssi);
    } else {
      snprintf(buf, sizeof(buf), "Link quality %s", lq);
    }
    centerStr(39, buf);
  } else if (ls.hint[0]) {
    centerStr(39, ls.hint);
  }

  // --- Model battery -------------------------------------------------------------------
  if (fresh && (ls.tlm.flags & TLM_FLAG_HAS_BATT)) {
    if (ls.tlm.battPct <= 100) {
      snprintf(buf, sizeof(buf), "Model %u.%02uV %u%%", ls.tlm.battMv / 1000, (ls.tlm.battMv % 1000) / 10, ls.tlm.battPct);
    } else {
      snprintf(buf, sizeof(buf), "Model %u.%02uV", ls.tlm.battMv / 1000, (ls.tlm.battMv % 1000) / 10);
    }
  } else {
    snprintf(buf, sizeof(buf), "Model batt --");
  }
  if (Alarms::modelBattLow() && blink) {
    s_lcd.drawBox(0, 42, 128, 10);
    s_lcd.setDrawColor(0);
    centerStr(50, buf);
    s_lcd.setDrawColor(1);
  } else {
    centerStr(50, buf);
  }

  // --- Footer: warnings or live channels/buttons -------------------------------------
  if (s_sleepCountdown >= 0) {
    snprintf(buf, sizeof(buf), "Sleep in %lds", (long)s_sleepCountdown);
    s_lcd.drawBox(0, 54, 128, 10);
    s_lcd.setDrawColor(0);
    centerStr(62, buf);
    s_lcd.setDrawColor(1);
  } else if (Alarms::txBattCritical()) {
    s_lcd.drawBox(0, 54, 128, 10);
    s_lcd.setDrawColor(0);
    centerStr(62, "TX BATTERY CRITICAL");
    s_lcd.setDrawColor(1);
  } else {
    uint16_t ch[RC_NUM_CHANNELS];
    Inputs::computeChannels(ch);
    for (uint8_t c = 0; c < RC_NUM_CHANNELS; c++) {
      const int x = c * 16;
      s_lcd.drawFrame(x, 56, 14, 7);
      s_lcd.drawVLine(x + 7, 55, 9);
      const int off = ((int)ch[c] - RC_CH_MID) * 6 / (RC_CH_MAX - RC_CH_MID);
      if (off > 0) s_lcd.drawBox(x + 7, 57, off, 5);
      if (off < 0) s_lcd.drawBox(x + 7 + off, 57, -off, 5);
    }
    const uint8_t mask = Inputs::buttonMask();
    for (uint8_t b = 0; b < BTN_COUNT; b++) {
      const int x = 97 + b * 4;
      if (mask & (1 << b)) s_lcd.drawBox(x, 57, 3, 5); else s_lcd.drawFrame(x, 59, 3, 3);
    }
  }
}

void drawToast() {
  char msg[sizeof(s_toast)];
  bool show;
  portENTER_CRITICAL(&s_toastMux);
  show = s_toast[0] && (int32_t)(millis() - s_toastUntil) < 0;
  memcpy(msg, s_toast, sizeof(msg));
  portEXIT_CRITICAL(&s_toastMux);
  if (!show) return;
  s_lcd.setFont(FONT_SMALL);
  const int w = s_lcd.getStrWidth(msg) + 8;  // 20 characters just fit
  const int x = (128 - w) / 2;
  s_lcd.setDrawColor(0);
  s_lcd.drawBox(x - 2, 22, w + 4, 18);
  s_lcd.setDrawColor(1);
  s_lcd.drawRFrame(x, 24, w, 14, 3);
  s_lcd.drawStr(x + 4, 34, msg);
}

// The status screen has its own countdown in the footer; everywhere else it
// takes over the title line.
void drawSleepCountdown() {
  if (s_sleepCountdown < 0 || s_screen == SCR_STATUS) return;
  const bool titleBar = s_screen == SCR_MENU || s_screen == SCR_CONFIRM || (s_screen == SCR_CALIB && s_calStep == 0);
  char buf[24];
  snprintf(buf, sizeof(buf), "Sleep in %lds", (long)s_sleepCountdown);
  s_lcd.setFont(titleBar ? FONT_SMALL : FONT_TINY);
  s_lcd.setDrawColor(1);
  s_lcd.drawBox(0, 0, 128, titleBar ? 11 : 8);
  s_lcd.setDrawColor(0);
  centerStr(titleBar ? 9 : 7, buf);
  s_lcd.setDrawColor(1);
}

void render() {
  s_lastRender = millis();
  s_dirty = false;
  if (!s_displayOk) return;
  s_lcd.clearBuffer();
  switch (s_screen) {
    case SCR_MENU:       drawMenu(); break;
    case SCR_CONFIRM:    drawConfirm(); break;
    case SCR_CALIB:      drawCalib(); break;
    case SCR_INPUT_TEST: drawInputTest(); break;
    case SCR_INFO:       drawInfo(); break;
    case SCR_AP_INFO:    drawApInfo(); break;
    default:             drawStatus(); break;
  }
  drawSleepCountdown();
  drawToast();
  s_lcd.sendBuffer();
}

void showMessage(const char* l1, const char* l2, const char* l3 = nullptr) {
  if (!s_displayOk) return;
  s_lcd.clearBuffer();
  s_lcd.setFont(FONT_BIG);
  centerStr(22, l1);
  s_lcd.setFont(FONT_SMALL);
  if (l2) centerStr(40, l2);
  if (l3) centerStr(54, l3);
  s_lcd.sendBuffer();
}

void handleEvent(const ButtonEvent& e) {
  s_dirty = true;
  switch (s_screen) {
    case SCR_STATUS: {
      if (e.type == BEV_LONG && e.button == MENU_BUTTON) {
        enterMenu();
      } else if (e.type == BEV_PRESS && e.button == BTN_BACK) {
        LinkStatus ls;
        LinkManager::getStatus(ls);
        if (ls.state == LS_BINDING) {
          UI::toast("Cancelling...");  // Bluetooth finishes its current step first
          LinkManager::request(LinkManager::REQ_CANCEL_BIND);
        }
      }
      break;  // every other button is for the model
    }
    case SCR_MENU:    menuEvent(e); break;
    case SCR_CONFIRM: confirmEvent(e); break;
    case SCR_CALIB:   calibEvent(e); break;
    case SCR_INPUT_TEST:  // every button is under test, so only holding BACK leaves
      if (e.type == BEV_LONG && e.button == BTN_BACK) {
        s_screen = SCR_MENU;
        Buzzer::play(SND_CLICK);
      }
      break;
    default:  // info pages: BACK / LEFT / OK return to the menu
      if (e.type == BEV_PRESS && (e.button == BTN_BACK || e.button == BTN_LEFT || e.button == BTN_OK)) {
        s_screen = SCR_MENU;
        Buzzer::play(SND_CLICK);
      }
      break;
  }
}

void goToSleep(const char* reason) {
  RC_LOG("Sleep: %s", reason);
  s_screen = SCR_STATUS;
  char wake[40];
  snprintf(wake, sizeof(wake), "Wake: %s", Power::wakeButtonsText());
  showMessage("Sleeping", reason, wake);
  Buzzer::play(SND_SLEEP);
  LinkManager::shutdown(8000);

  const uint32_t t0 = millis();
  while (Inputs::anyButtonDown() && millis() - t0 < 10000) {  // a held button would wake us at once
    showMessage("Sleeping", "Release buttons", wake);
    delay(50);
  }
  while (Buzzer::busy() && millis() - t0 < 12000) delay(10);
  delay(600);  // let the user read the wake hint

  settingsSave();
  g_controlPaused = true;
  delay(3 * CONTROL_TICK_MS);
  if (s_displayOk) s_lcd.setPowerSave(1);
  Power::sleepNow();
}

void checkSleep() {
  const uint32_t now = millis();
  if (s_sleepRequested) {
    s_sleepRequested = false;
    goToSleep("from menu");
  }
  if (Alarms::shutdownRequested()) goToSleep("TX battery empty");

  const uint32_t timeout = settingsSleepTimeoutMs();
  const uint32_t idle = msSince(now, Inputs::lastActivityMs());
  if (timeout == 0) {
    s_sleepCountdown = -1;
    return;
  }
  if (idle >= timeout) goToSleep("inactivity");
  const uint32_t warnMs = (uint32_t)SLEEP_WARNING_S * 1000UL;
  if (idle + warnMs >= timeout) {
    const int32_t left = (int32_t)((timeout - idle + 999) / 1000);
    if (left != s_sleepCountdown) s_dirty = true;
    s_sleepCountdown = left;
    if (now - s_lastWarnBeep >= 5000) {
      Buzzer::play(SND_SLEEP_WARN);
      s_lastWarnBeep = now;
    }
  } else {
    s_sleepCountdown = -1;
  }
}

bool probeDisplay(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

}  // namespace

namespace UI {

void begin() {
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL, OLED_I2C_CLOCK_HZ);
  uint8_t addr = OLED_I2C_ADDRESS;
  s_displayOk = probeDisplay(addr);
  if (!s_displayOk) {
    addr = (OLED_I2C_ADDRESS == 0x3C) ? 0x3D : 0x3C;
    s_displayOk = probeDisplay(addr);
  }
  if (!s_displayOk) {
    RC_LOG("UI: no OLED found on I2C - running headless");
    return;
  }
  s_lcd.setI2CAddress(addr << 1);
  s_lcd.setBusClock(OLED_I2C_CLOCK_HZ);
  s_lcd.begin();
  s_lcd.setContrast(g_settings.contrast * 25);
  showMessage(FW_NAME, Power::wokeFromSleep() ? "Woke up" : "v" FW_VERSION, linkTypeName(g_settings.linkType));
  RC_LOG("UI: OLED at 0x%02X", addr);
}

void loop() {
  settingsServiceSave();

  ButtonEvent ev;
  uint32_t wait = (s_screen == SCR_STATUS) ? 20 : 10;
  while (Inputs::popEvent(ev, wait)) {
    handleEvent(ev);
    wait = 0;
  }
  if (s_screen == SCR_CALIB) calibTrack();

  checkSleep();

  const uint32_t frame = (s_screen == SCR_MENU || s_screen == SCR_CONFIRM) ? 250 : UI_FRAME_MS;
  if (s_dirty || millis() - s_lastRender >= frame) render();
}

bool menuActive() { return s_screen != SCR_STATUS; }

void toast(const char* msg, uint16_t ms) {
  portENTER_CRITICAL(&s_toastMux);
  strlcpy(s_toast, msg ? msg : "", sizeof(s_toast));
  s_toastUntil = millis() + ms;
  portEXIT_CRITICAL(&s_toastMux);
  s_dirty = true;
}

}  // namespace UI
