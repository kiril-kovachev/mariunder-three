# RC Transmitter Firmware (ESP32)

Firmware for the hand-held transmitter described in
[docs/rc-controller-schematic.md](../docs/rc-controller-schematic.md), plus a reference
receiver for the RC target.

| Folder | What it is |
|---|---|
| [rc_transmitter/](rc_transmitter/) | The transmitter firmware (Arduino sketch, multi-file). |
| [rc_receiver_reference/](rc_receiver_reference/) | A minimal RC target (ESP32) that speaks the same protocol over nRF24, BLE and WiFi. Use it to test the transmitter, or as the base for a car or drone. |

## Features

- **Three link types**, selectable in the menu:
  - **nRF24L01** (default): 25/50/100 Hz, auto-ack, telemetry in ack payloads, bind procedure, channel/rate/power settings.
  - **Bluetooth LE**: the TX is the GATT client. Control packets are sent as write-without-response, and telemetry comes back as notifications.
  - **WiFi**: the TX runs a WPA2 soft access point, and control and telemetry travel over UDP. The target gets the AP credentials over **BLE provisioning**.
- **6 proportional channels** (2 joysticks + 2 pots) and **8 buttons** (D-pad, OK, BACK, 2 stick clicks) are sent in every packet when the menu is closed.
- **Menu with 6 buttons** for every setting, stored in NVS.
- **Status screen** showing the link type, state (connected / searching / signal lost / binding / error), link quality and RSSI, TX battery, model battery, live channel bars and buttons.
- **Buzzer alerts** with a different rhythm for each event: connected, disconnected, signal lost, TX battery low or critical, model battery low, bind OK, error, and sleep.
- **Failsafe-friendly**: while the menu is open the TX keeps the link up but sends `HOLD` packets, so the target applies its failsafe outputs.
- **Auto-sleep** after 10 min of inactivity (configurable), from the menu, or when the TX battery is critical. Any button wakes it (see [Sleep and wake](#sleep-and-wake)).
- **Stick calibration** wizard, per-channel reverse, deadband and expo.

## Building

1. **Arduino IDE 2.x** (or arduino-cli) with **esp32 by Espressif, core 3.x** (tested with 3.3.7).
2. Libraries (Library Manager):
   - **RF24** by TMRh20 (tested with 1.5.0)
   - **NimBLE-Arduino** by h2zero, **2.x** (tested with 2.4.0)
   - **U8g2** by olikraus (tested with 2.35.30)
3. Board: **ESP32 Dev Module**. Partition scheme: **Minimal SPIFFS (1.9MB APP with OTA)** or **Huge APP**.
   The firmware is about 1.26 MB, which is too tight for the default 1.2 MB app partition.
4. Open `rc_transmitter/rc_transmitter.ino` and upload.

```
arduino-cli compile --fqbn "esp32:esp32:esp32:PartitionScheme=min_spiffs" controller_firmware/rc_transmitter
```

Every pin and tunable is in [rc_transmitter/config.h](rc_transmitter/config.h).

## Pin map (defaults, from the schematic)

| Function | GPIO | Notes |
|---|---|---|
| Joystick 1 X / Y | 36 / 39 | ADC1 |
| Joystick 2 X / Y | 34 / 35 | ADC1 |
| Pot 1 / Pot 2 | 32 / 33 | ADC1 |
| Button UP / DOWN / LEFT / RIGHT | 13 / 14 / 15 / 16 | Schematic buttons 1–4, active LOW |
| Button OK / BACK | 17 / 18 | Schematic buttons 5–6 |
| Joystick 1 / 2 click | 25 / 26 | |
| OLED SDA / SCL | 21 / 22 | SSD1306 128×64 at 0x3C (0x3D is probed as a fallback) |
| nRF24 MOSI / MISO / SCK / CSN / CE | 23 / 19 / 5 / 27 / 4 | |
| Connection LED | 0 | |
| Buzzer (NPN driver) | 12 | |
| TX battery sense (**optional add-on**) | 2 | Off by default, see the hardware notes |

If your buttons sit differently on the PCB, change the `PIN_BTN_*` defines in `config.h`.

## Hardware notes (please read)

1. **Button 3 / GPIO15: no pull-down.** Earlier versions of the schematic had a 10 k pull-down, R9;
   remove it if you fitted it. With R8 (pull-up) and R9 both there, the released button sits at
   about 1.65 V. That is inside the ESP32's undefined input zone (it needs more than 2.5 V to read
   HIGH), so the button can read as pressed at random.
   GPIO15 is safe to pull HIGH at boot; HIGH only enables the ROM boot log.
2. **TX battery status needs a voltage divider.** The schematic has no battery measurement, and
   every ADC1 pin is already used. Add `BAT+ ─ 220 k ─ GPIO2 ─ 100 k ─ GND` plus 100 nF from GPIO2
   to GND, then set `PIN_TX_BATT` to 2 in `config.h`. Leave it at -1 without the divider: the open
   pin could read as an empty battery and put the TX to sleep. These values keep GPIO2 LOW during
   reset, so flashing still works. GPIO2 is on ADC2, which the WiFi driver blocks, so in **WiFi
   mode** the last reading is held (shown as "held" on the Info page). Without the divider the TX
   shows a crossed-out battery and never raises battery alarms.
   A cleaner alternative is an I2C fuel gauge (for example MAX17048) on the OLED bus.
3. **Sleep current is set by the hardware.** The always-on power LED (about 9 mA), the DevKit's
   LDO, the joystick and pot dividers, and the battery module's boost converter keep drawing power
   while the ESP32 sleeps. For long standby, drive the power LED from a GPIO or remove it, and use
   a supply module with a low-quiescent regulator.
4. **GPIO0 drives the connection LED.** Don't press the DevKit's BOOT button while the firmware
   is running: it would short the driven-HIGH pin to GND.
5. **Power the nRF24 from the DevKit's 3V3 pin, not the battery shield's 3V pins.** The shield's
   3V output sags as the cell discharges. Give the module its own short wire pair with 10 µF +
   100 nF right at its pins. A standard module draws only ~11 mA transmitting; if you swap in a
   PA/LNA module (~130 mA), use 47 µF. See §1 and §6 of the schematic doc.
6. **Original nRF24L01 vs nRF24L01+:** both work. Binding uses 1 Mbps, which every variant
   supports. The 250 kbps data rate needs a "+" module: on an original nRF24L01 the transmitter
   switches back to 1 Mbps automatically and shows "250k needs nRF24L01+".

## Using the transmitter

### Run mode
Every stick, pot and button is sent to the model at the packet rate (50 Hz by default).
**Hold OK for 0.8 s to open the menu** (set by `MENU_BUTTON` and `BUTTON_LONG_PRESS_MS`). A short
OK press still goes to the model as a normal button.

### Menu navigation
| Button | In a list | While editing a value |
|---|---|---|
| UP / DOWN | Move the selection (auto-repeat) | +/- one step |
| RIGHT / OK | Open a submenu, start editing, or run an action | RIGHT = +, OK = save |
| LEFT / BACK | Back one level (from the top level: leave the menu) | LEFT = -, BACK = cancel |
| Hold BACK | Leave the menu from anywhere (*Input test*: back to the menu) | |

While the menu is open, the TX sends `HOLD` packets: neutral channels, no buttons, and the
`CTRL_FLAG_HOLD` flag set. The model goes to failsafe, but the link and telemetry stay up.

### Menu tree
```
MENU
├─ Connection
│   ├─ Link type ............ nRF24 / Bluetooth / WiFi
│   ├─ RF channel ........... 0-83                     (nRF24)
│   ├─ Data rate ............ 250k (nRF24L01+ only) / 1M / 2M   (nRF24)
│   ├─ TX power ............. Min / Low / High / Max   (nRF24)
│   ├─ Bind receiver ........                          (nRF24)
│   ├─ Pair target ..........                          (Bluetooth)
│   ├─ Provision target .....                          (WiFi)
│   ├─ Forget target ........                          (Bluetooth / WiFi)
│   ├─ WiFi channel ......... 1-13                     (WiFi)
│   ├─ Access point info .... SSID, password, IP       (WiFi)
│   └─ New AP password ......                          (WiFi)
├─ Controls
│   ├─ Calibrate sticks ..... 2-step wizard
│   ├─ Reverse channels ..... CH1-CH6 on/off
│   ├─ Deadband ............. 0-15 %   (sticks)
│   ├─ Expo ................. 0-80 %   (sticks)
│   ├─ Packet rate .......... 25 / 50 / 100 Hz   (at most 50 Hz at 250k)
│   └─ Input test ........... raw ADC, output us, buttons (hold BACK to leave)
├─ Alerts
│   ├─ Sounds ............... Off / Alarms / All  (TX-critical always sounds)
│   ├─ TX batt low .......... 3300-3800 mV
│   ├─ Model batt low ....... 5-50 %
│   └─ Test buzzer
├─ Power & display
│   ├─ Auto sleep ........... Never / 1 / 2 / 5 / 10 / 15 / 30 / 60 min
│   ├─ Contrast ............. 1-10 (live preview)
│   └─ Sleep now
├─ System
│   ├─ Info ................. version, IDs, battery, sleep mode, heap, uptime
│   ├─ Restart
│   └─ Factory reset
└─ Exit menu
```

**First thing after flashing:** run *Controls → Calibrate sticks*. Then use *Input test* and
*Reverse channels* to set each stick's direction.

### Status screen
```
nRF CH76 1M Hi      87% [####]   <- link type + details | TX battery
─────────────────────────────────
          CONNECTED              <- or SEARCHING / SIGNAL LOST (flashing) / BINDING / RADIO ERROR
     LQ 98%  RSSI -55            <- link quality (or a hint such as "Not paired"), alternating with
                                    MODEL IN FAILSAFE if the model answers but hears no valid packets
     Model 7.42V 64%             <- model battery from telemetry (flashes when low)
[-|-][-|-][-|-][-|-][-|-][-|-] ▪▪▪▪▪▪▪▪   <- live channels and buttons, or a sleep countdown
```

### Sounds (active buzzer, so each sound is a distinct rhythm)
| Event | Pattern |
|---|---|
| Connected / link restored | short, short, long |
| Disconnected | one long beep |
| Signal lost | 4 fast beeps, repeated every 2.5 s while lost |
| TX battery low | 2 long beeps, repeated every 60 s |
| TX battery critical | 6 rapid beeps every 5 s, then auto power-off after 20 s (never muted) |
| Model battery low | 3 short + 1 long, repeated every 30 s |
| Bind / pair / provision OK | 4 quick + long |
| Error | 3 long beeps |
| Sleep warning (last 30 s) | short tick every 5 s |
| Going to sleep | descending pattern |

### Connection LED
On = connected · fast blink = signal lost · short flash every second = searching ·
double flash = binding · slow blink = radio error.

## Setting up each link type

### nRF24 (default)
1. Put the receiver in bind mode (reference receiver: hold BOOT while powering it on, or power it on with no stored binding).
2. On the TX, choose *Connection → Bind receiver* and press OK. Keep the two within about 1 m: binding uses minimum power on purpose.
3. The TX sends its unique address (derived from its MAC) and the current channel and rate. When the receiver answers on that address, the TX plays the bind-OK sound.

Changing the **channel or data rate** while connected is pushed to the receiver automatically. If the
receiver doesn't answer on the new setting (for example 250k on a module without the "+"), the TX
goes back to the old one and shows "No answer: undone".
If the receiver is off at the time, bind it again. Channels are limited to 0–83 (2400–2483 MHz),
the legal 2.4 GHz ISM band. Channels 70–83 sit above most WiFi traffic.

### Bluetooth LE
1. Power on the target (it advertises the RC service).
2. Choose *Connection → Link type → Bluetooth*, then *Pair target*. The TX scans, picks the strongest target above −85 dBm, connects and stores its address.
3. After that the TX reconnects to that target automatically. Use *Forget target* to pair a different one.

### WiFi (soft-AP, provisioned over BLE)
1. Choose *Link type → WiFi*. On first use the TX generates a random 12-character WPA2 password (`RCTX-xxxx` SSID).
2. The TX connects to the target over **BLE** (the paired one, or else the nearest), encrypts the link (LE Secure Connections) and writes the SSID, password, channel, IP and port. It then switches BLE off.
3. The TX starts the access point. The target joins and sends `HELLO` packets over UDP. The TX learns the target's IP and starts streaming.
4. If the target hasn't joined within 15 s, the TX provisions it again over BLE. *Provision target* forces this, and BACK
   on the status screen stops it. *New AP password* rotates the credentials.

BLE and the soft-AP are never active together, because Espressif rates softAP plus a BLE
connection as unstable.

## Sleep and wake

The auto-sleep timer restarts when you press a button or move a stick or pot. While connected, a stick
held off centre also keeps the TX awake.

The TX sleeps after the auto-sleep timeout (with a 30 s countdown and beeps), from
*Power → Sleep now*, or when the TX battery has been critical for 20 s. Before sleeping it shuts
the radios down, powers the nRF24 down (CSN held high), and blanks the OLED.

On the ESP32, only RTC GPIOs (0, 2, 4, 12–15, 25–27, 32–39) can wake the chip from **deep**
sleep, and ext1 can't wake on "any of several pins LOW". The firmware therefore uses the
**ULP coprocessor**: it polls the RTC button pins every 20 ms and wakes the CPU.
With the schematic wiring, buttons on GPIO16/17/18 (RIGHT, OK, BACK) **cannot** wake a
deep-sleeping ESP32. `SLEEP_STRATEGY` in `config.h` decides what happens:

| Setting | Behaviour |
|---|---|
| `SLEEP_STRATEGY_AUTO` (default) | Deep sleep if every button is on an RTC pin. Otherwise **light sleep**: all 8 buttons wake it, at about 1 mA more. |
| `SLEEP_STRATEGY_DEEP` | Always deep sleep. Only UP, DOWN, LEFT and the stick clicks wake it. |
| `SLEEP_STRATEGY_LIGHT` | Always light sleep. |

After any wake the TX reboots cleanly. The press that woke it is ignored, so it is never sent to
the model. *System → Info* shows the active sleep mode and the wake buttons.

## Radio protocol (v1)

Defined in [protocol.h](rc_transmitter/protocol.h); the same file is used by both sketches.
All fields are little-endian. Every packet is `magic 0xC5, type, …, CRC-16/CCITT-FALSE`.

| Packet | Dir | Size | Carried over |
|---|---|---|---|
| `ControlPacket` (0x01): seq, flags, 6 × uint16 channels (1000–2000 µs), 8-bit buttons | TX → target | 20 B | nRF24 payload, BLE write-without-response, UDP |
| `TelemetryPacket` (0x81): battery mV / %, flags, receiver LQ, RSSI | target → TX | 12 B | nRF24 ack payload, BLE notify, UDP |
| `BindPacket` (0x02): nRF24 address, channel, rate, TX id | TX → target | 16 B | nRF24 (bind rendezvous, or retune on the bound address) |
| `HelloPacket` (0x82 bind ack / 0x83 hello): target id | target → TX | 10 B | nRF24 ack payload / UDP |
| `WifiConfigPacket` (0x10): SSID, password, channel, AP IP, UDP port | TX → target | 110 B | BLE write with response, encrypted characteristic |

**Transports**

- **nRF24:** 5-byte address unique to each TX, 16-bit CRC, dynamic payloads, auto-ack with ack
  payloads, 3 retries. The auto-retransmit delay is 1500 µs at 250 kbps, 750 µs at 1 Mbps and
  500 µs at 2 Mbps (datasheet minimums for ack payloads).
  Bind rendezvous: address `B3 5C 9E 27 D4`, channel 40, 1 Mbps (works on every nRF24L01 variant).
- **BLE:** service `6e2a0001-…a001`, with control `…0002` (WRITE_NR), telemetry `…0003`
  (NOTIFY) and WiFi config `…0004` (WRITE, encrypted). Connection interval 7.5–15 ms,
  supervision timeout 500 ms.
- **UDP:** TX at `192.168.4.1:4210`. The target sends `HELLO` every 500 ms until control packets
  arrive, then telemetry at 10 Hz.

**What a target must do (see the reference receiver):**

- Apply its failsafe if no valid control packet arrives for 300 ms, or if `CTRL_FLAG_HOLD` is set.
- Send telemetry. On nRF24, put a fresh ack payload in the queue after every packet. On BLE and
  WiFi, send at 5 Hz or faster. The TX shows *SIGNAL LOST* when it hears nothing for 500 ms, and
  *DISCONNECTED* after 8 s.
- On nRF24, accept a `PKT_BIND` on its bound address as a retune request.

## Before you fly or drive

- Run a **range check** at the TX power you plan to use, and confirm the target goes to failsafe
  when you power the TX off.
- For drones, arm and disarm on a switch channel or button, never on the stick position alone.
  Self-centring sticks rest at mid-throttle.
- Expect the WiFi link to have more latency jitter than nRF24. Prefer nRF24 for fast models.
