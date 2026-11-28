# RC Controller Schematic Design

## Intent and Why

Build a hand-held RC transmitter based on the ESP32-DevKitC that communicates wirelessly via NRF24L01. The document serves as the authoritative connection reference for assembling the hardware.

## Goals

- Full pin assignment for all components on the ESP32-DevKitC
- All passive components (decoupling caps, pull-up/down resistors, current-limiting resistors) specified with values and placement
- Power distribution clearly described (3.3V and 5V rails)
- Feasibility confirmation that the ESP32-DevKitC has sufficient GPIO/ADC resources

## Non-Goals

- Firmware / software
- PCB layout
- Receiver-side schematic

## Anti-Goals

- Overloading the ESP32's 3.3V LDO onboard (must stay within current budget)

## Constraints

- ESP32-DevKitC (38-pin variant, ESP32-WROOM-32 module)
- Power supply module: 3.3V and 5V rails available simultaneously
- NRF24L01 max VCC = 3.6V → must use 3.3V rail
- NRF24L01 is SPI; OLED is I2C
- ADC2 pins (GPIO0,2,4,12-15,25-27) conflict with WiFi — acceptable here since WiFi unused, but prefer ADC1 for analog reads
- GPIO6–11 are connected to the internal flash — must NOT be used
- GPIO34–39 are input-only (no internal pull-up/down)

## Component List

| # | Component | Interface | Supply |
|---|-----------|-----------|--------|
| 1 | ESP32-DevKitC (38-pin) | — | 5V via VIN |
| 2 | Joystick module 1 (X, Y, SW) | 2× ADC, 1× GPIO | 3.3V |
| 3 | Joystick module 2 (X, Y, SW) | 2× ADC, 1× GPIO | 3.3V |
| 4 | Potentiometer 1 | 1× ADC | 3.3V |
| 5 | Potentiometer 2 | 1× ADC | 3.3V |
| 6 | 6× Push buttons | 6× GPIO | — |
| 7 | 0.96" OLED (I2C) | SDA, SCL | 3.3V |
| 8 | NRF24L01 | SPI (MOSI/MISO/SCK) + CE + CSN | 3.3V |
| 9 | Power LED (always-on) | Direct 3.3V rail | 3.3V |
| 10 | Connection established LED | 1× GPIO | 3.3V |
| 10 | Buzzer (active, 3.3V) | 1× GPIO | 3.3V |

## GPIO / ADC Feasibility

### ADC channels required: 6
- Joystick 1 VRX → ADC1_CH0 (GPIO36)
- Joystick 1 VRY → ADC1_CH3 (GPIO39, input-only OK for ADC)
- Joystick 2 VRX → ADC1_CH6 (GPIO34, input-only OK for ADC)
- Joystick 2 VRY → ADC1_CH7 (GPIO35, input-only OK for ADC)
- Potentiometer 1 → ADC1_CH4 (GPIO32)
- Potentiometer 2 → ADC1_CH5 (GPIO33)

All 6 on ADC1 — no ADC2 needed. ✓

### GPIO required: 20
| Function | GPIO |
|----------|------|
| Joystick 1 SW | GPIO25 |
| Joystick 2 SW | GPIO26 |
| Button 1 | GPIO13 |
| Button 2 | GPIO14 |
| Button 3 | GPIO15 |
| Button 4 | GPIO16 |
| Button 5 | GPIO17 |
| Button 6 | GPIO18 |
| OLED SDA | GPIO21 |
| OLED SCL | GPIO22 |
| NRF24L01 MOSI | GPIO23 |
| NRF24L01 MISO | GPIO19 |
| NRF24L01 SCK | GPIO5 |
| NRF24L01 CSN | GPIO27 |
| NRF24L01 CE | GPIO4 |
| Power LED1 (always-on, 3.3V rail direct) | — (no GPIO) |
| Connection LED2 | GPIO0 |
| Buzzer | GPIO12 |

**Total GPIO used: 17 digital + 6 ADC = 23 pins. ESP32-DevKitC has 34 usable GPIOs. Feasible. ✓**

Reserved/unused: GPIO2 (freed — onboard DevKitC LED only), GPIO12 (strapping — must be LOW at boot, pull-down resistor required).

## Passive Components

### Decoupling Capacitors
- NRF24L01 VCC: 10µF electrolytic + 100nF ceramic in parallel, placed as close as possible to module VCC/GND pins
- OLED VCC: 100nF ceramic
- ESP32 3.3V rail: 10µF + 100nF (if not already on the DevKitC board — the DevKitC already has bulk caps, but add 100nF near the 3.3V breakout pin)
- Each joystick VCC: 100nF ceramic
- Power supply output: 100µF electrolytic on 3.3V rail, 100µF on 5V rail (at the supply module output)

### Pull-up Resistors
- OLED SDA (GPIO21): 4.7kΩ to 3.3V
- OLED SCL (GPIO22): 4.7kΩ to 3.3V
- Note: Many OLED modules have onboard pull-ups. If confirmed present, external pull-ups can be omitted.

### Pull-down Resistors
- GPIO12 (Buzzer): 10kΩ to GND — prevents floating high at boot (boot mode strapping)
- GPIO15 (Button 3): 10kΩ to GND — strapping pin, must be LOW at boot if button is not pressed

### Button Pull-up Resistors
Buttons are wired active-LOW (pressed = GND, released = VCC via pull-up).
- Each button: 10kΩ pull-up to 3.3V (or use ESP32 internal pull-ups in firmware; external shown for clarity)
- Buttons 1–6: 6× 10kΩ
- Joystick SW1, SW2: 2× 10kΩ pull-up to 3.3V

### Current-Limiting Resistors — LEDs
- Power LED LED1 (always-on, green, Vf ≈ 2.0V, 10mA): R = (3.3V - 2.0V) / 10mA = 130Ω → use **150Ω** (R1)
- Connection LED LED2 (GPIO0-driven, blue, Vf ≈ 3.0V, ~4mA): R = (3.3V - 3.0V) / 4mA = 75Ω → use **68Ω or 100Ω** (R15)

### Buzzer
- Active buzzer (3.3V rated): driven directly from GPIO12 via NPN transistor (2N2222 or BC547) to avoid exceeding GPIO source current (max 40mA per pin).
  - Base resistor: 1kΩ from GPIO12 to transistor base
  - Collector: buzzer +, emitter: GND
  - Flyback diode (1N4148) across buzzer terminals (cathode to +)

## Power Distribution

```
Power Supply Module
├── 5V rail → ESP32 VIN pin
│             ESP32 onboard LDO → 3.3V (powers ESP32 internally)
└── 3.3V rail → NRF24L01 VCC (with 10µF + 100nF decoupling)
               → OLED VCC (with 100nF decoupling)
               → Joystick 1 VCC (with 100nF decoupling)
               → Joystick 2 VCC (with 100nF decoupling)
               → Potentiometer 1 VCC
               → Potentiometer 2 VCC
               → Button pull-up network
               → Joystick SW pull-up network
               → Power LED1 (always-on, via 150Ω resistor R1)
               → Connection LED2 (via 150Ω/68Ω resistor R15 → GPIO0)
               → ESP32 3.3V pin (supplemental, optional)

GND rail → common ground for all components
```

**Current budget on 3.3V rail:**
| Component | Approx. current |
|-----------|----------------|
| NRF24L01 TX peak | 115mA |
| OLED | 15mA |
| 2× Joystick modules | 2mA |
| 2× Potentiometers | <1mA |
| Power LED1 (always-on) | 10mA |
| Connection LED2 (when on) | 4mA |
| Pull-up resistors | <5mA |
| **Total (peak)** | **~155mA** |

Typical power supply modules of this type provide 700mA–800mA on 3.3V. ✓
