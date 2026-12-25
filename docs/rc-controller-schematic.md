# ESP32 RC Controller Schematic Reference

## Overview

Hand-held RC transmitter based on the ESP32-DevKitC (ESP32-WROOM-32, 38-pin). Communicates wirelessly via a standard NRF24L01 2.4GHz transceiver module. Powered by one 18650 cell on an 18650 Battery Shield V3: the shield's 5V boost output feeds the DevKit's VIN pin, and the DevKit's on-board regulator is the **only 3.3V source**. It supplies the radio and every other peripheral (see §1).

## Component List

| Qty | Component | Notes |
|-----|-----------|-------|
| 1 | ESP32-DevKitC (38-pin, WROOM-32) | Main controller |
| 2 | Dual-axis joystick module (X, Y, SW) | Analog X/Y + digital click button |
| 2 | Potentiometer (10kΩ recommended) | Analog input |
| 6 | Push button (momentary, NO) | Active-LOW wiring |
| 1 | 0.96" OLED display (I2C, 4-pin: GND/VCC/SCL/SDA) | 128×64 |
| 1 | NRF24L01 2.4GHz transceiver module (standard, no PA/LNA) | SPI interface; 1.9–3.6V; 11.3mA transmitting at 0dBm, 13.5mA receiving; 5V-tolerant inputs |
| 1 | LED (3mm or 5mm, green recommended) | Power-on indicator (always-on) |
| 1 | LED (3mm or 5mm, **blue**) | Connection indicator (firmware-controlled). Not red or green, see §8 |
| 1 | Active buzzer module (3.3V) | Feedback buzzer |
| 1 | 18650 Battery Shield V3 + one 18650 cell | Only its **5V output** is used (→ DevKit VIN). Its 3V output pins stay **unconnected** (see §1) |
| 1 | TP4056 USB-C board | Only its USB-C socket is used, wired to the shield's charge input (external charging port) |
| 1 | BC547 (or 2N2222) NPN transistor | Buzzer driver |
| 1 | 1N4148 signal diode | Flyback protection for buzzer |
| — | Resistors and capacitors | See BOM section |

---

## ESP32-DevKitC Pin Assignment

> GPIO6–11 are **reserved for internal SPI flash — do not use**.
> GPIO34–39 are **input-only** (no internal pull-up/down, ADC use only).
> GPIO0, GPIO2, GPIO12, GPIO15 are **strapping pins** — see Boot Safety section.

| GPIO | ESP32 Pin Label | Connected To | Direction | Notes |
|------|----------------|--------------|-----------|-------|
| 36 | VP / ADC1_CH0 | Joystick 1 VRX (X-axis) | IN (ADC) | Input-only |
| 39 | VN / ADC1_CH3 | Joystick 1 VRY (Y-axis) | IN (ADC) | Input-only |
| 34 | ADC1_CH6 | Joystick 2 VRX (X-axis) | IN (ADC) | Input-only |
| 35 | ADC1_CH7 | Joystick 2 VRY (Y-axis) | IN (ADC) | Input-only |
| 32 | ADC1_CH4 | Potentiometer 1 wiper | IN (ADC) | |
| 33 | ADC1_CH5 | Potentiometer 2 wiper | IN (ADC) | |
| 25 | GPIO25 | Joystick 1 SW (button) | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 26 | GPIO26 | Joystick 2 SW (button) | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 13 | GPIO13 | Button 1 | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 14 | GPIO14 | Button 2 | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 15 | GPIO15 | Button 3 | IN | 10kΩ pull-up to 3.3V; active-LOW. No pull-down; see Boot Safety |
| 16 | GPIO16 | Button 4 | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 17 | GPIO17 | Button 5 | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 18 | GPIO18 | Button 6 | IN | 10kΩ pull-up to 3.3V; active-LOW |
| 21 | GPIO21 | OLED SDA | IN/OUT (I2C) | 4.7kΩ pull-up to 3.3V (see note) |
| 22 | GPIO22 | OLED SCL | OUT (I2C) | 4.7kΩ pull-up to 3.3V (see note) |
| 23 | GPIO23 | NRF24L01 MOSI | OUT (SPI) | |
| 19 | GPIO19 | NRF24L01 MISO | IN (SPI) | |
| 5  | GPIO5  | NRF24L01 SCK | OUT (SPI) | |
| 27 | GPIO27 | NRF24L01 CSN | OUT | Active-LOW chip select |
| 4  | GPIO4  | NRF24L01 CE | OUT | Chip enable |
| 2  | GPIO2  | Nothing (onboard LED only) | — | Optional: transmitter battery sense, a 220k/100k divider that must also be switched on in the firmware. See the [hardware notes](../controller_firmware/README.md#hardware-notes-please-read) |
| 0  | GPIO0  | Connection LED | OUT | 150Ω series resistor to LED2 anode (use a blue LED); the DevKitC onboard pull-up holds it HIGH at boot, see §8 |
| 12 | GPIO12 | Buzzer transistor base (via 1kΩ) | OUT | 10kΩ pull-down to GND; see Boot Safety |

---

## Wiring Sections

### 1. Power Supply and Rails

```
18650 Battery Shield V3 (1× 18650 cell, 5V boost converter)
│
├── 5V output ──[C2: 100µF to GND]──────────────► ESP32 DevKit VIN pin
│                                                   │
│                                        DevKit on-board LDO (5V → 3.3V)
│                                                   │
│                                        ESP32 DevKit 3V3 pin = the ONLY 3.3V source
│                                                   │
│                    3.3V rail ─┬── C1: 100µF + C8: 100nF to GND, at the 3V3 pin
│                               ├──► NRF24L01 VCC   (own short wire pair; C3 10µF + C4 100nF at the module, see §6)
│                               ├──► OLED VCC       (+ C5 100nF)
│                               ├──► Joystick 1 VCC (+ C6 100nF)
│                               ├──► Joystick 2 VCC (+ C7 100nF)
│                               ├──► Potentiometer 1 & 2 (one end each)
│                               ├──► Button pull-up network (8× 10kΩ to button pins)
│                               ├──► Power LED (via 150Ω to LED anode)
│                               └──► Buzzer (+)
│
└── 3V output pins ──── NOT CONNECTED

GND (common) ───────────────────────────────────► All component GND pins
```

> **Use the DevKit's 3V3 pin, not the shield's "3V 1A" pins.** The shield's 3V output is reportedly
> three small XC6206 regulators (200mA each; the SOT-23 parts U4–U6 next to the "3V 1A Output"
> label) wired in parallel and fed straight from the cell. Below about 3.5V cell voltage they lose
> regulation, and the rail follows the battery down to about 3.1V and gets noisy during radio bursts. The
> joysticks and pots are read against the ESP32's fixed internal ADC reference, so a sagging rail
> would make stick centres and end points drift as the battery drains. The DevKit regulator runs
> from the shield's 5V boost converter, so its 3.3V stays constant for the whole charge.
>
> **Never connect the two 3.3V outputs together.** Two regulators in parallel fight each other.
>
> **Check the DevKit's regulator** (the small chip next to the USB socket). An AMS1117-3.3 (1A) or
> SGM2212 (800mA) is comfortable. A 500mA part (e.g. ME6211) still covers the nRF24 link but is tight
> in WiFi mode. See the [current budget](#33v-rail-current-budget).

### 2. Joystick Modules (×2)

Each dual-axis joystick module has 5 pins: GND, VCC, VRX, VRY, SW.

**Joystick 1:**

| Module Pin | Connects To | Note |
|-----------|-------------|------|
| GND | GND rail | |
| VCC | 3.3V rail | + 100nF ceramic cap to GND at module |
| VRX | GPIO36 (ADC1_CH0) | X-axis analog output |
| VRY | GPIO39 (ADC1_CH3) | Y-axis analog output |
| SW | GPIO25 | 10kΩ pull-up to 3.3V; button shorts to GND when pressed |

**Joystick 2:**

| Module Pin | Connects To | Note |
|-----------|-------------|------|
| GND | GND rail | |
| VCC | 3.3V rail | + 100nF ceramic cap to GND at module |
| VRX | GPIO34 (ADC1_CH6) | X-axis analog output |
| VRY | GPIO35 (ADC1_CH7) | Y-axis analog output |
| SW | GPIO26 | 10kΩ pull-up to 3.3V; button shorts to GND when pressed |

### 3. Potentiometers (×2)

Wire each 10kΩ potentiometer as a voltage divider. Pin 1 is the left one when you look at the shaft
with the three pins pointing down:

| Pot Pin | Connects To | Note |
|---------|-------------|------|
| Pin 1 (left) | GND rail | Dial fully left (anticlockwise) = 0V = channel at 1000µs |
| Pin 2 (wiper) | GPIO32 (Pot 1) / GPIO33 (Pot 2) | Analog output 0–3.3V |
| Pin 3 (right) | 3.3V rail | Dial fully right (clockwise) = 3.3V = channel at 2000µs |

On the RC car, fully left is then the lowest speed limit (Pot 1) and steering assist off (Pot 2).

> **Built from an earlier version of this page?** It had pins 1 and 3 the other way round, so the
> dials work backwards. There's no need to rewire: turn on *Controls → Reverse channels* for Pot 1
> and Pot 2. *Input test* should then show about 1000 for CH5 and CH6 with the dials fully left.

### 4. Push Buttons (×6)

All buttons are **active-LOW**: one terminal to GPIO, other terminal to GND. A 10kΩ pull-up resistor connects the GPIO to 3.3V. When button is pressed, GPIO reads LOW.

| Button | GPIO | Pull-up | To GND via |
|--------|------|---------|------------|
| Button 1 | GPIO13 | 10kΩ to 3.3V | Button terminal |
| Button 2 | GPIO14 | 10kΩ to 3.3V | Button terminal |
| Button 3 | GPIO15 | 10kΩ to 3.3V | Button terminal |
| Button 4 | GPIO16 | 10kΩ to 3.3V | Button terminal |
| Button 5 | GPIO17 | 10kΩ to 3.3V | Button terminal |
| Button 6 | GPIO18 | 10kΩ to 3.3V | Button terminal |

### 5. OLED Display (I2C, 0.96")

4-pin I2C OLED module:

| OLED Pin | Connects To | Note |
|----------|-------------|------|
| GND | GND rail | |
| VCC | 3.3V rail | + 100nF ceramic cap to GND |
| SCL | GPIO22 | 4.7kΩ pull-up to 3.3V (see note below) |
| SDA | GPIO21 | 4.7kΩ pull-up to 3.3V (see note below) |

> **Note on I2C pull-ups:** Many 0.96" OLED modules include onboard 4.7kΩ pull-up resistors on SDA and SCL. If your module has them (check PCB — look for two resistors near the I2C pins labeled SDA/SCL), do **not** add external pull-ups; double pull-ups will make the lines too strong and can cause I2C errors. If your module lacks them, install 4.7kΩ from each line to 3.3V.

### 6. NRF24L01 2.4GHz Transceiver

The module is a standard NRF24L01 (no PA/LNA). It runs from 1.9–3.6V and draws 11.3mA while
transmitting at 0dBm (its maximum power), 13.5mA receiving, and about 1µA powered down. Its inputs
are 5V-tolerant. It has 8 pins (2×4 header):

| NRF24L01 Pin | Connects To | Note |
|-------------|-------------|------|
| GND | DevKit GND pin | Run GND and VCC as their **own short wire pair** from the DevKit, not daisy-chained through other parts |
| VCC | DevKit 3V3 pin (3.3V rail) | **Critical: C3 10µF electrolytic + C4 100nF ceramic in parallel, placed ≤5mm from module pins** |
| CE | GPIO4 | Chip Enable — high = active |
| CSN | GPIO27 | Chip Select Negative — active-LOW |
| SCK | GPIO5 | SPI clock |
| MOSI | GPIO23 | SPI data to NRF |
| MISO | GPIO19 | SPI data from NRF |
| IRQ | (not connected) | Optional; connect to any input GPIO if interrupt-driven RX desired |

> **Power supply decoupling is critical for the NRF24L01.** This module is highly sensitive to VCC noise. Place C3 (10µF) and C4 (100nF) physically as close as possible to the VCC and GND pins of the module. Without proper decoupling, the module will show intermittent failures, dropped packets, and failure to initialize.
>
> **Range:** with standard modules at both ends, expect a few tens of metres; vendors quote up to about 100m in open space. For more range, use 250 kbps (only if both modules are nRF24L01**+**; the firmware falls back to 1 Mbps on a module that can't) or fit a PA/LNA module. A PA/LNA module draws about 130mA in transmit: raise C3 to 47µF, and the DevKit regulator still has the margin for it.

### 7. Power LED (LED1 — Always-On)

```
3.3V rail ──► R1 (150Ω) ──► LED1 anode ──► LED1 cathode ──► GND
```

| Node | Detail |
|------|--------|
| R1 | 150Ω, 1/4W. Limits current to (3.3V − 2.0V) / 150Ω ≈ 8.7mA |
| LED1 | Green 3mm/5mm LED, Vf ≈ 2.0V. Tied directly to 3.3V rail — lit whenever the board is powered |

This LED is hardware-only and requires no firmware. It indicates that the 3.3V rail is live.

### 8. Connection Established LED (LED2 — Firmware-Controlled)

```
GPIO0 ──► R15 (150Ω) ──► LED2 anode ──► LED2 cathode ──► GND
```

| Node | Detail |
|------|--------|
| R15 | 150Ω, 1/4W. With a blue LED: (3.3V − 3.0V) / 150Ω = 2mA, dim but visible. 100Ω gives 3mA, 68Ω gives 4.4mA |
| LED2 | **Blue** 3mm/5mm LED, Vf ≈ 3.0V. Not red or green, see below |
| GPIO0 | Steady HIGH while the model answers. Blink patterns show searching, signal lost, binding and radio errors ([list](../controller_firmware/README.md#connection-led)) |

> **Boot safety (GPIO0):** GPIO0 is the boot-mode strapping pin: HIGH = normal run, LOW = download mode. Until the firmware starts, only the DevKitC's onboard 10kΩ pull-up holds it, and LED2 limits it to roughly the LED's forward voltage. The ESP32 needs about 2.5V to be sure of a HIGH. A blue LED leaves about 2.6V. A red or green one leaves about 1.8V, so the board might start in download mode. The LED glows faintly for a moment at power-on, which is normal. Do **not** add an external pull-down on GPIO0, and don't press the DevKit's BOOT button while the firmware is running: it shorts the driven pin to GND.

### 9. Buzzer (Active, 3.3V)

The GPIO can source/sink max 40mA. An active buzzer may draw more than this at startup. Use a BC547 (or 2N2222) NPN transistor as a low-side switch:

```
GPIO12 ──► R2 (1kΩ) ──► Base (BC547)
                         Collector ──► Buzzer (−)
                         Emitter  ──► GND

3.3V rail ──► Buzzer (+)
                │
               D1 (1N4148, cathode to +, anode to −) ← flyback diode
```

| Component | Value | Purpose |
|-----------|-------|---------|
| R2 | 1kΩ | Base current limiter; Ib = (3.3V − 0.7V) / 1kΩ ≈ 2.6mA → Ic saturated ~26mA |
| R3 | 10kΩ, GPIO12 to GND | Pull-down; holds base LOW during boot (strapping pin safety) |
| D1 | 1N4148 | Flyback protection for inductive buzzer coil |
| Q1 | BC547 or 2N2222 | NPN transistor, TO-92 package |

> GPIO12 (MTDI strapping pin) must be LOW during boot to select 3.3V flash voltage. The 10kΩ pull-down (R3) ensures this. The firmware then drives GPIO12 HIGH to activate the buzzer.

---

## Passive Components Bill of Materials

| Ref | Value | Qty | Placement | Purpose |
|-----|-------|-----|-----------|---------|
| C1 | 100µF electrolytic | 1 | ESP32 DevKit 3V3 pin to GND | Bulk decoupling of the 3.3V rail at its source |
| C2 | 100µF electrolytic | 1 | 5V rail at the DevKit VIN pin | Bulk rail decoupling |
| C3 | 10µF electrolytic (47µF if a PA/LNA module is fitted) | 1 | NRF24L01 VCC to GND | Low-frequency decoupling for transmit bursts; ≤5mm from module |
| C4 | 100nF ceramic | 1 | NRF24L01 VCC to GND | High-freq decoupling, ≤5mm from module |
| C5 | 100nF ceramic | 1 | OLED VCC to GND | Decoupling |
| C6 | 100nF ceramic | 1 | Joystick 1 VCC to GND | Decoupling |
| C7 | 100nF ceramic | 1 | Joystick 2 VCC to GND | Decoupling |
| C8 | 100nF ceramic | 1 | ESP32 DevKit 3V3 pin to GND | High-frequency decoupling at the rail source |
| R1 | 150Ω, 1/4W | 1 | Power LED1 series | Current limiting (power-on LED) |
| R15 | 150Ω, 1/4W (100Ω or 68Ω for a brighter LED) | 1 | Connection LED2 series | Current limiting (connection LED) |
| R2 | 1kΩ | 1 | GPIO12 to BC547 base | Transistor base current limit |
| R3 | 10kΩ | 1 | GPIO12 to GND | Boot-safe pull-down (buzzer) |
| R4 | 10kΩ | 1 | GPIO25 to 3.3V | Joystick 1 SW pull-up |
| R5 | 10kΩ | 1 | GPIO26 to 3.3V | Joystick 2 SW pull-up |
| R6 | 10kΩ | 1 | GPIO13 to 3.3V | Button 1 pull-up |
| R7 | 10kΩ | 1 | GPIO14 to 3.3V | Button 2 pull-up |
| R8 | 10kΩ | 1 | GPIO15 to 3.3V | Button 3 pull-up |
| R10 | 10kΩ | 1 | GPIO16 to 3.3V | Button 4 pull-up |
| R11 | 10kΩ | 1 | GPIO17 to 3.3V | Button 5 pull-up |
| R12 | 10kΩ | 1 | GPIO18 to 3.3V | Button 6 pull-up |
| R13 | 4.7kΩ | 1 | OLED SDA (GPIO21) to 3.3V | I2C pull-up (omit if module has onboard) |
| R14 | 4.7kΩ | 1 | OLED SCL (GPIO22) to 3.3V | I2C pull-up (omit if module has onboard) |
| Q1 | BC547 or 2N2222 | 1 | Buzzer driver | NPN transistor, TO-92 |
| D1 | 1N4148 | 1 | Across buzzer terminals | Flyback protection |

**Total passive count:** 8 capacitors, 14 resistors, 1 transistor, 1 diode

There is no R9: it was a pull-down on Button 3 that made the button unreliable (see [Boot Safety](#strapping-pin-summary)).

---

## Power Distribution

```
┌──────────────────────────────────┐
│  18650 Battery Shield V3         │
│  1× 18650 cell → 5V boost        │
└──┬─────────────────────┬─────────┘
   │ 5V output           │ 3V output pins: NOT CONNECTED
   │ [C2: 100µF]
   ▼
ESP32 DevKit VIN ──► on-board LDO ──► 3V3 pin = 3.3V rail
                                       ├─[C1: 100µF + C8: 100nF]─► GND
                                       │
                                       ├──────────► NRF24L01 VCC (own wire pair)
                                       │            [C3: 10µF + C4: 100nF to GND at module]
                                       │
                                       ├──────────► OLED VCC [C5: 100nF to GND]
                                       │
                                       ├──────────► Joystick 1 VCC [C6: 100nF to GND]
                                       │
                                       ├──────────► Joystick 2 VCC [C7: 100nF to GND]
                                       │
                                       ├──────────► Potentiometer 1 & 2 (one end each)
                                       │
                                       ├──────────► Button pull-up network (R4–R8, R10–R12)
                                       │
                                       ├──────────► Buzzer (+) (switched by Q1)
                                       │
                                       ├──────────► Power LED1 via R1 (150Ω): always on
                                       └──────────► (GPIO0-switched) Connection LED2 via R15 (150Ω)

GND ─────────────────────────────────────► All GND pins (common ground)
```

### 3.3V Rail Current Budget

The DevKit regulator now powers the ESP32 itself as well as every peripheral, so the ESP32 is
included below. The firmware never runs WiFi or Bluetooth and the nRF24 at the same time, so their
peaks don't add up.

| Consumer | Typical | Peak, nRF24 link | Peak, WiFi link |
|----------|---------|------------------|-----------------|
| ESP32 (240MHz; radio off / WiFi transmitting) | 50–70mA | 70mA | 240mA (brief spikes higher) |
| NRF24L01 (RX / TX at 0dBm) | 13.5mA | 15mA | ~0 (powered down) |
| OLED 128×64 | 10mA | 20mA | 20mA |
| Joysticks 1 + 2 (internal 10kΩ pots) | 0.7mA | 1mA | 1mA |
| Potentiometers (2× 10kΩ) | 0.7mA | 0.7mA | 0.7mA |
| Pull-up resistors (8× 10kΩ, current only while a button is pressed) | 0 | 2.6mA | 2.6mA |
| Power LED1 (always on) | 8.7mA | 8.7mA | 8.7mA |
| Connection LED2 (GPIO0, when on; 4.4mA with R15 = 68Ω) | 2mA | 4.4mA | 4.4mA |
| Buzzer (via transistor) | 0 (off) | 30mA | 30mA |
| **Total** | **~100mA** | **~160mA** | **~330mA (spikes up to ~450mA)** |

> - **Regulator:** DevKitC-class boards use an AMS1117-3.3 (1A) or SGM2212 (800mA) LDO, so both
>   links have plenty of margin. With a 500mA part, the nRF24 link is still fine but WiFi mode is tight.
>   Bluetooth mode peaks lower than WiFi (ESP32 BLE transmit is about 130mA).
> - **Regulator heat:** about (5V − 3.3V) × 100mA average ≈ 0.2W. That's fine for SOT-223 or SOT-89.
> - **Battery side:** the shield's 5V boost converter sees at most about 0.5A, which is about 0.8A
>   from the cell at peak, well within the cell's rating.

---

## Assembly Notes and Boot Safety

### Strapping Pin Summary

The ESP32 samples these pins at reset to determine boot mode and flash voltage. Incorrect logic levels cause boot failure or flash corruption.

| GPIO | Strapping Function | Required Level at Boot | This Design |
|------|--------------------|----------------------|-------------|
| GPIO0 | Boot mode (DOWNLOAD vs NORMAL) | HIGH = normal run | Connection LED2 through R15; the DevKitC onboard pull-up holds it HIGH. Use a blue LED (see §8) |
| GPIO2 | Download mode, together with GPIO0 | LOW or floating to flash the board; any level for a normal run | Not connected (onboard LED only). The optional battery-sense divider keeps it LOW |
| GPIO12 | Flash voltage select (3.3V vs 1.8V) | **LOW = 3.3V flash** | R3 (10kΩ to GND) holds LOW at boot; buzzer driver |
| GPIO15 | MTDO: ROM boot messages on or off | Either works (LOW = no boot messages) | R8 (10kΩ to 3.3V) holds it HIGH. Safe even with Button 3 held at boot |

> **Critical:** R3 (10kΩ, GPIO12 to GND) is mandatory. If GPIO12 floats HIGH at boot, the ESP32 attempts to use 1.8V flash voltage and will not start.

> **Remove R9 if you fitted it.** Earlier versions of this page had a 10kΩ pull-down (R9) from GPIO15 to GND. Together with R8 it holds the released button at about 1.65V, between LOW and HIGH, so Button 3 (LEFT) can read as pressed at random.

### NRF24L01 Decoupling Placement

Place C3 (10µF electrolytic) and C4 (100nF ceramic) **physically as close as possible** to the VCC and GND pins of the NRF24L01 module, ideally within 5mm. C3 handles the transmit bursts; C4 handles high-frequency switching noise. Feed the module through its own short, thick VCC/GND wire pair from the DevKit's 3V3 and GND pins. Without these, the module will fail intermittently.

### OLED I2C Pull-up Resistors

Inspect your OLED module before installing R13/R14. Many modules include two 4.7kΩ resistors on the PCB near the SDA/SCL pins. If present, **omit** R13 and R14 from your build — double pull-ups lower the effective resistance and reduce noise margin.

### Buzzer Transistor Circuit

The active buzzer is driven through Q1 (BC547 NPN) as a low-side switch:
- GPIO12 HIGH → Q1 saturates → buzzer current flows from 3.3V through buzzer → collector → emitter → GND → buzzer activates
- GPIO12 LOW (default/boot) → Q1 off → buzzer silent
- D1 (1N4148) across buzzer clamps any reverse EMF spike from the buzzer's internal coil

### SPI Bus (NRF24L01)

The NRF24L01 uses SPI Mode 0 (CPOL=0, CPHA=0). The firmware uses the ESP32's SPI3 (VSPI) bus, the Arduino default, with SCK moved to GPIO5:
- MOSI: GPIO23
- MISO: GPIO19
- SCK: GPIO5
- CSN: GPIO27 (software CS — drive LOW before transaction, HIGH after)
- CE: GPIO4 (held HIGH during active RX/TX)

No other SPI devices on this bus. CSN and CE are independent GPIO, not tied to the hardware CS pin.

### ADC Linearity Note

The ESP32's onboard ADC has known non-linearity, especially at the top and bottom of the range (< 0.1V and > 3.1V). Joystick center reads ~1.65V, with about ±50mV variation unit-to-unit. The firmware's *Controls → Calibrate sticks* measures the real centers and end points: run it once after building.

---

## Quick-Reference Wiring Summary

```
ESP32-DevKitC                    Components
─────────────────────────────────────────────────────
GPIO36 (ADC1_CH0) ──────────────► Joystick1 VRX
GPIO39 (ADC1_CH3) ──────────────► Joystick1 VRY
GPIO25            ──[R4:10k]3V3──► Joystick1 SW (also to GND)

GPIO34 (ADC1_CH6) ──────────────► Joystick2 VRX
GPIO35 (ADC1_CH7) ──────────────► Joystick2 VRY
GPIO26            ──[R5:10k]3V3──► Joystick2 SW (also to GND)

GPIO32 (ADC1_CH4) ──────────────► Pot1 wiper   (left pin GND, right pin 3V3)
GPIO33 (ADC1_CH5) ──────────────► Pot2 wiper   (left pin GND, right pin 3V3)

GPIO13 ──[R6:10k]3V3──► Button1 (also to GND)
GPIO14 ──[R7:10k]3V3──► Button2 (also to GND)
GPIO15 ──[R8:10k]3V3──► Button3 (also to GND)
GPIO16 ──[R10:10k]3V3─► Button4 (also to GND)
GPIO17 ──[R11:10k]3V3─► Button5 (also to GND)
GPIO18 ──[R12:10k]3V3─► Button6 (also to GND)

GPIO21 ──[R13:4.7k]3V3─► OLED SDA  (omit R13 if module has pull-up)
GPIO22 ──[R14:4.7k]3V3─► OLED SCL  (omit R14 if module has pull-up)

3V3 ═════════════════════► NRF24L01 VCC  (own wire pair; C3 10µF + C4 100nF at module)
GND ═════════════════════► NRF24L01 GND
GPIO23 ──────────────────► NRF24L01 MOSI
GPIO19 ──────────────────► NRF24L01 MISO
GPIO5  ──────────────────► NRF24L01 SCK
GPIO27 ──────────────────► NRF24L01 CSN
GPIO4  ──────────────────► NRF24L01 CE

3.3V ──[R1:150Ω]──► LED1(+) ──► LED1(−) ──► GND   (power-on, always-on)
GPIO0 ──[R15:150Ω]─► LED2(+) ──► LED2(−) ──► GND  (connection, firmware; blue LED)

GPIO12 ──[R2:1kΩ]───► Q1 Base
       ──[R3:10kΩ]──► GND  (boot pull-down)
3.3V ──► Buzzer(+) ──► Buzzer(−) ──► Q1 Collector
D1 (1N4148): cathode to Buzzer(+), anode to Buzzer(−)
Q1 Emitter ──► GND

VIN  ◄── 18650 shield 5V output   (C2 100µF)
3V3  ──► 3.3V rail: the ONLY 3.3V source for all parts above   (C1 100µF + C8 100nF)
GND  ──► Common GND
18650 shield 3V pins: NOT CONNECTED (never tie them to the DevKit 3V3)
```
