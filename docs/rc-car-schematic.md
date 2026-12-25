# RC Car Schematic Reference

## Overview

The RC car (the "target") is driven by the Mariunder 3 transmitter. An **Arduino Nano** receives
control packets over a standard **nRF24L01** radio (the same module type as the transmitter),
using the transmitter's nRF24 link and protocol v1.
It then:

- drives a **24V brushed motor** at 12V through an **HW-039 (BTS7960 / IBT-2) H-bridge**;
- steers with an **MG995 servo**;
- uses an **MPU-6050** gyro to keep the car going straight (heading hold) when the steering stick
  is centred;
- uses an **HC-SR04** ultrasonic sensor at the front to block forward throttle when an obstacle is
  too close;
- measures its **Parkside X12V** battery and reports voltage and charge back to the transmitter,
  which shows it as "Model battery".

```
                     ┌──────────────────────── Parkside X12V battery (3S Li-ion, 9.0–12.6V, 2Ah)
                     │
                 F1 fuse ─ SW1 main switch
                     │
        ┌────────────┴──────────────────┐
        │ 12V (battery rail)            │
        ▼                               ▼
  HW-039 B+/B−                  12V→5V converter (≥5A)
  (BTS7960 H-bridge)                    │ 5V rail
        │ M+/M−            ┌─────────┬──┴──────┬──────────┬───────────┬──────────┐
        ▼                  ▼         ▼         ▼          ▼           ▼          ▼
   24V motor         Arduino Nano  MG995   HC-SR04   MPU-6050   HW-039 VCC  AMS1117-3.3
                     (5V pin)      servo                                         │ 3.3V
                                                                                 ▼
                                                                            nRF24L01
```

## Component List

| Qty | Component | Notes |
|-----|-----------|-------|
| 1 | Arduino Nano (ATmega328P, 5V / 16MHz) | Main controller; powered through its **5V pin** from the converter |
| 1 | nRF24L01 module (2×4 header, PCB antenna) | Standard module, 1.9–3.6V, 11.3mA transmitting / 13.5mA receiving. The original nRF24L01 and the nRF24L01+ both work: binding uses 1 Mbps. Only the 250 kbps data rate needs a "+" module. A PA/LNA version also works (see §5) |
| 1 | AMS1117-3.3 regulator (or an "nRF24 socket adapter" board, which has one built in) | Dedicated 3.3V supply for the radio |
| 1 | MPU-6050 module (GY-521) | 3-axis gyro + accelerometer, I2C 0x68; has its own 3.3V regulator, so VCC = 5V |
| 1 | HC-SR04 ultrasonic sensor | 5V, ~15mA, 2–400cm, 15° cone, 10µs trigger pulse |
| 1 | HW-039 motor driver (BTS7960 dual half-bridge, "IBT-2") | 43A; logic VCC 5V; motor supply = battery |
| 1 | 24V brushed DC motor (label: ЗАЕ Пловдив, ДПИ 24/5, 24V) | Drive motor, run from the 12V battery: about half its rated speed and stall torque. Measure it at 12V first (see §2) |
| 1 | MG995 servo | Steering; 4.8–7.2V, ~170mA unloaded, 1.2–1.5A loaded, budget **2.5A** peak |
| 1 | 12V → 5V DC-DC buck converter | Input ≥15V rated, output 5.0–5.2V, **≥5A** (servo + logic); see §1 |
| 1 | Parkside X12V battery (e.g. PAPK 12 A3, 12V max / 2Ah) + X12V battery adapter | 3S Li-ion: 12.6V full, ~10.8V nominal, cut off at 9.0V |
| 1 | Blade fuse + holder (F1) | Size to the motor, typically 15A (see §1) |
| 1 | Main switch (SW1), ≥15A DC | No separate power-off otherwise |
| 1 | Push button (bind) | Hold at power-up to enter nRF24 bind mode |
| 1 | LED (3mm/5mm) | Status: link / bind / low battery |
| — | Resistors and capacitors | See BOM |

---

## Arduino Nano Pin Assignment

> D0/D1 are the USB serial port: keep them free for uploading and debug output.
> A6/A7 are **analog input only** on the Nano (no digital I/O, no pull-ups).
> The Servo library uses Timer1, which disables `analogWrite()` on D9/D10. The motor PWM therefore
> uses D5/D6 (Timer0, ~980Hz).

| Pin | Function | Connected To | Direction | Notes |
|-----|----------|--------------|-----------|-------|
| D0 | RX | USB serial | — | Reserved |
| D1 | TX | USB serial | — | Reserved |
| D2 | INT0 | MPU-6050 INT | IN | Optional; the firmware doesn't use it |
| D3 | INT1 | HC-SR04 ECHO | IN | Echo pulse timed by interrupt (non-blocking) |
| D4 | GPIO | HC-SR04 TRIG | OUT | 10µs trigger pulse |
| D5 | PWM (Timer0) | HW-039 RPWM | OUT | Forward speed; 10kΩ pull-down |
| D6 | PWM (Timer0) | HW-039 LPWM | OUT | Reverse speed; 10kΩ pull-down |
| D7 | GPIO | HW-039 R_EN + L_EN (joined) | OUT | HIGH = bridge enabled, LOW = motor free-wheels; 10kΩ pull-down |
| D8 | GPIO | nRF24 CE | OUT | |
| D9 | Timer1 (Servo) | MG995 signal | OUT | 50Hz servo pulse; 10kΩ pull-down |
| D10 | SS | nRF24 CSN | OUT | Must stay an output (SPI master) |
| D11 | MOSI | nRF24 MOSI | OUT | |
| D12 | MISO | nRF24 MISO | IN | |
| D13 | SCK | nRF24 SCK | OUT | The on-board "L" LED flickers with SPI traffic |
| A0 | ADC | Battery voltage divider (100k / 33k) | IN | 12.6V → 3.13V |
| A1 | GPIO | Status LED (via 330Ω) | OUT | |
| A2 | GPIO | Bind button (to GND) | IN | `INPUT_PULLUP` |
| A3 | GPIO | Headlights (optional) | OUT | To the gate of a logic MOSFET, switched by the transmitter's UP button |
| A4 | SDA | MPU-6050 SDA | I/O | I2C |
| A5 | SCL | MPU-6050 SCL | OUT | I2C |
| A6 | ADC only | HW-039 R_IS + L_IS (joined) | IN | Optional motor-current sense; the firmware doesn't read it yet |
| A7 | ADC only | Spare | — | |

---

## Wiring Sections

### 1. Power: battery, fuse, switch and rails

```
Parkside X12V battery (+) ──► F1 fuse ──► SW1 ──┬──[C1: 1000µF 25V low-ESR]── GND
                                                │
                                                ├──► HW-039 B+  (thick wire, 1.5mm² / 16 AWG)
                                                │
                                                ├──► 12V→5V converter IN+
                                                │
                                                └──► R1 100k ─┬─ R2 33k ─ GND
                                                              └─► A0 (+ C11 100nF to GND)

Parkside X12V battery (−) ──► STAR GROUND at HW-039 B−
                                ├──► HW-039 B−   (thick wire)
                                ├──► converter IN−
                                └──► (via converter OUT−) 5V rail GND → Nano GND, all modules

12V→5V converter OUT+ = 5V rail ──┬──[C2: 470µF 10V]── GND   (at the Nano)
                                  ├──► Nano 5V pin   (NOT VIN)
                                  ├──► HW-039 VCC (logic)
                                  ├──► MPU-6050 VCC
                                  ├──► HC-SR04 VCC
                                  ├──► AMS1117-3.3 IN ──► nRF24 VCC (§5)
                                  └──► MG995 V+ ──[C3: 1000µF 10V at the servo plug]── GND
```

- **Feed 5V into the Nano's 5V pin, not VIN.** VIN goes through the Nano's small linear regulator,
  which would burn about 7V × the load as heat. A USB cable may stay connected while the battery
  is on: the Nano's USB diode keeps the converter from back-feeding the PC.
- **Converter rating:** the MG995 alone can pull 1.5–2.5A at stall. Use a converter rated **≥5A**
  (e.g. XL4015-based) so servo spikes don't drag the 5V rail down and reset the Nano. Its input
  must tolerate at least 15V (a full pack is 12.6V).
- **Alternative (recommended if your converter is <5A, or if the Nano resets when steering):**
  give the servo its own regulator. Feed it from the battery rail through a 5–6V, ≥3A UBEC, with
  its ground joined to the common ground. At 6V the MG995 is also faster and stronger.
- **Fuse F1:** about 1.5× the motor's running current, below the battery's limit. 15A suits a
  380/540-size motor. It protects the wiring if the motor stalls or the H-bridge fails short.
- **Star ground:** bring battery −, the converter input − and the HW-039 B− together at the HW-039
  B− terminal. The motor current then stays in the thick wires and out of the logic ground.
- **Low-voltage cut-off is the firmware's job.** The pack's protection specs aren't published, so
  don't rely on them. At 3.4V/cell (10.2V) report "battery low" to the transmitter. Below 3.0V/cell
  (9.0V, averaged over about 2s to ignore load sag), stop the motor.
- **Reverse polarity:** the X12V connector is keyed. With a home-made adapter, check the polarity
  before first power-up; the HW-039 has no reverse protection.

### 2. HW-039 motor driver (BTS7960 / IBT-2)

| HW-039 Pin | Connects To | Note |
|-----------|-------------|------|
| B+ | Battery rail after F1/SW1 | Thick wire; C1 1000µF across B+/B− |
| B− | Battery − (star ground) | Thick wire |
| M+ / M− | Drive motor | Thick wire; swap them if forward/reverse are inverted |
| VCC | 5V rail | Logic supply |
| GND | Nano GND | Logic ground |
| RPWM | D5 | Forward PWM; 10kΩ pull-down (R4) |
| LPWM | D6 | Reverse PWM; 10kΩ pull-down (R5) |
| R_EN + L_EN | D7 (joined) | 10kΩ pull-down (R6). HIGH = drive or brake, LOW = coast |
| R_IS + L_IS | A6 (joined) | Optional current sense: a voltage proportional to motor current |

**The motor is a 24V type on a 12V battery.** A brushed motor's speed and stall torque both follow
the voltage, so expect about half of each. No data sheet was found for it, so measure it before
relying on it: clamp a 50mm arm to the shaft, press its end on a kitchen scale and give the motor 12V
for a second. The car needs roughly 0.15–0.2 N·m for grass or a brisk start, so aim for a stall torque
of at least 0.4 N·m (800g on the scale).

- **Never drive RPWM and LPWM high together.** Keep one at 0 while the other carries the PWM.
  To brake, set both to 0 with EN high; to coast, set EN low. In failsafe the firmware brakes first,
  then sets EN low.
- **The pull-downs (R4–R6) keep the bridge off** while the Nano boots or is being flashed, when its
  pins float.
- Some HW-039 boards have the silkscreen pairs swapped. Check that D5 really drives forward before
  the car is on the ground.
- Motor noise suppression: C4 100nF ceramic across the motor terminals (plus 47nF from each
  terminal to the motor can, if it has a tab). Twist the motor leads.

### 3. MG995 steering servo

| Servo Wire | Connects To | Note |
|-----------|-------------|------|
| Brown / black | GND | |
| Red | 5V rail (or the separate UBEC, §1) | C3 1000µF right at the servo plug |
| Orange / yellow | D9 | 10kΩ pull-down (R7) stops twitching at boot |

The firmware drives it at 50Hz with 1250–1750µs pulses: `SERVO_CENTER_US` ± `SERVO_TRAVEL_US` in
`config.h`. Set the travel to what the steering linkage allows, so the servo never stalls against the
end stops ([how to](../car_firmware/README.md#first-time-setup)).

### 4. MPU-6050 (GY-521) steering assist

| Module Pin | Connects To | Note |
|-----------|-------------|------|
| VCC | 5V rail | The module's own regulator makes 3.3V; C5 100nF at the module |
| GND | GND | |
| SCL | A5 | Keep I2C wires < 20cm, twisted with GND, away from motor wires |
| SDA | A4 | |
| INT | D2 | Optional |
| AD0 | GND (or leave open) | I2C address 0x68 |
| XDA / XCL | Not connected | |

- **Mounting:** flat, with the Z axis vertical, near the car's centre, on double-sided foam tape
  to damp motor vibration.
- **How the assist works:** while the car moves and the steering stick is near centre, the firmware
  holds the heading. It adds up the gyro yaw rate (Z) into a heading error and trims the servo against
  both (a PD controller). When the driver steers, the assist switches off. Pot 2 on the transmitter
  (CH6) sets the gain.
- **Calibration:** the firmware measures the gyro offset whenever the car stands still for a second,
  first after power-up. It uses the ±500°/s range and a ~44Hz digital low-pass filter.
- **Pull-ups:** the module pulls SDA/SCL up to its own 3.3V, which the Nano reads reliably.
  `Wire.begin()` also turns on the AVR's weak internal pull-ups to 5V, and the firmware leaves them
  on. If you want the bus to stay strictly at 3.3V, turn them off after `Wire.begin()`.

### 5. nRF24L01 radio

| nRF24 Pin (2×4 header) | Connects To | Note |
|-----------|-------------|------|
| 1 GND | GND | |
| 2 VCC | AMS1117-3.3 output | **C8 10µF + C9 100nF ≤5mm from the module pins** |
| 3 CE | D8 | |
| 4 CSN | D10 | |
| 5 SCK | D13 | |
| 6 MOSI | D11 | |
| 7 MISO | D12 | |
| 8 IRQ | Not connected | |

- **Don't power it from the Nano's 3V3 pin.** On most Nanos that pin comes from the USB chip and
  supplies only about 50mA or less. Use an AMS1117-3.3 from the 5V rail (C6 10µF in, C7 22µF out),
  or a ready-made nRF24 socket adapter that contains one.
- **The nRF24L01 data pins are 5V-tolerant**, so the Nano's 5V SPI lines connect directly. Only
  VCC must be 3.3V.
- **Radio placement:** away from the motor, HW-039 and converter, with the antenna end clear of
  metal and carbon. With standard modules at both ends, expect a few tens of metres; vendors quote
  up to about 100m in open space. For more range, set 250 kbps on the transmitter (only if both
  modules are nRF24L01+), or fit PA/LNA modules. A PA/LNA module draws up to ~130mA in transmit:
  the AMS1117 handles that, but raise C8 to 47µF.

### 6. HC-SR04 obstacle sensor

| HC-SR04 Pin | Connects To | Note |
|-------------|-------------|------|
| VCC | 5V rail | C10 100nF at the sensor |
| TRIG | D4 | 10µs pulse |
| ECHO | D3 (INT1) | 5V output: direct to the Nano |
| GND | GND | |

- **Mounting:** in [car_chassis](../car_chassis/README.md) it sits inside the cabin and looks out
  through the open windscreen, about 17cm above the ground and tilted 10° up so the beam passes
  over the hood. It never sees the floor there, but it misses obstacles lower than about 12cm
  within 25cm of the car. The firmware subtracts the 16cm setback (`SONAR_SETBACK_CM`). For low
  obstacles, mount it on a front bumper instead: 5–10cm above the ground, tilted about 5° up so
  the 15° beam doesn't see the floor, and set the setback to 0.
- **Timing:** one ping every 60ms (about 16Hz). Time the echo with the INT1 interrupt, never with a
  blocking `pulseIn()`: a missed echo would freeze the control loop for up to 38ms.
- **Behaviour:** only *forward* throttle is limited, to the speed from which the car can still stop
  25cm before the obstacle. Measure your car's braking distance and set it in the firmware
  ([how](../car_firmware/README.md#first-time-setup)). Reverse always works, so the car can back
  away. Soft surfaces and sharp angles can return no echo, which counts as "clear". A sensor that
  gives no pulse at all is reported on the transmitter.

### 7. Bind button and status LED

```
A2 ──► push button ──► GND          (INPUT_PULLUP, no resistor)
A1 ──► R3 330Ω ──► LED anode ──► LED cathode ──► GND
```

| LED pattern | Meaning |
|-------------|---------|
| On | Receiving packets |
| Slow blink (1Hz) | Failsafe: no signal or transmitter menu open (motor stopped, steering centred) |
| On, with a short gap every second | Waiting for the throttle to return to neutral |
| Fast blink (5Hz) | Bind mode |
| Double blink | Battery low |
| Flicker (10Hz) | Battery cut-off: motor disabled until power-off |
| Short flash every 2s | nRF24 module not responding |

---

## Passive Components Bill of Materials

| Ref | Value | Placement | Purpose |
|-----|-------|-----------|---------|
| C1 | 1000µF 25V electrolytic, low-ESR | HW-039 B+ to B− | Absorbs motor current spikes on the battery rail |
| C2 | 470µF 10V electrolytic | 5V rail at the Nano | Holds the logic rail up during servo spikes |
| C3 | 1000µF 10V electrolytic | Servo plug, V+ to GND | Supplies servo current peaks |
| C4 | 100nF ceramic (+ 2× 47nF optional) | Across motor terminals (and to the can) | Motor noise suppression |
| C5 | 100nF ceramic | MPU-6050 VCC to GND | Decoupling |
| C6 | 10µF | AMS1117 input to GND | Regulator input |
| C7 | 22µF (tantalum or electrolytic) | AMS1117 output to GND | AMS1117 stability |
| C8 | 10µF | nRF24 VCC to GND, ≤5mm | Transmit bursts |
| C9 | 100nF ceramic | nRF24 VCC to GND, ≤5mm | High-frequency decoupling |
| C10 | 100nF ceramic | HC-SR04 VCC to GND | Decoupling |
| C11 | 100nF ceramic | A0 to GND | Smooths the battery reading |
| R1 | 100kΩ | Battery rail to A0 | Battery divider, top |
| R2 | 33kΩ | A0 to GND | Battery divider, bottom (V_A0 = V_bat × 33/133) |
| R3 | 330Ω | A1 to status LED | LED current ≈ 9mA |
| R4 | 10kΩ | D5 / RPWM to GND | Bridge off during boot |
| R5 | 10kΩ | D6 / LPWM to GND | Bridge off during boot |
| R6 | 10kΩ | D7 / EN to GND | Bridge disabled during boot |
| R7 | 10kΩ | D9 / servo signal to GND | No servo twitch at boot |

**Total passive count:** 11 capacitors (+2 optional), 7 resistors.

Battery reading: `V_bat = ADC × (5.0 / 1023) × (133 / 33)`, about 19.7mV per step. A full pack reads
about 3.13V at A0, and the divider stays below 5V up to 20V. The 5V reference comes from the
converter, so calibrate once against a multimeter.

---

## Current Budget

### 5V rail

| Consumer | Typical | Peak |
|----------|---------|------|
| Arduino Nano | 20mA | 25mA |
| nRF24L01 (through AMS1117) | 13.5mA (RX) | 13.5mA (PA/LNA module: ~130mA) |
| MPU-6050 (GY-521) | 5mA | 5mA |
| HC-SR04 | 15mA | 15mA |
| HW-039 logic | 10mA | 10mA |
| Status LED | 9mA | 9mA |
| MG995 servo | 10mA (holding) / 170mA (moving) | 1.5–2.5A (loaded / stall) |
| **Total** | **~250mA while steering** | **~2.6A** |

A ≥5A converter covers this with margin. At the worst-case 5V load, the converter draws about 1.3A
from a full battery (12V), rising to about 1.6A near cut-off (9V).

### Battery rail

The motor dominates. The battery delivers the motor current plus ≤1.6A for the converter. A 2Ah
pack at a 6A average motor current lasts about 15–20 minutes. Size F1 and the wire to the motor's
stall current, not just its running current.

---

## Working with the Mariunder 3 transmitter

- **Firmware:** [car_firmware/rc_car](../car_firmware/rc_car/) implements everything below. See
  [car_firmware/README.md](../car_firmware/README.md) for upload, first-time setup and tuning.
- **Link type:** on the transmitter, choose *Connection → Link type → nRF24*. The Nano has no
  Bluetooth or WiFi, so the BLE and WiFi links don't apply to this car.
- **Protocol:** copy `controller_firmware/rc_transmitter/protocol.h` into the car sketch unchanged.
  It compiles on the AVR: packed structs, little-endian, CRC-16. The car must:
  - use the TX's nRF24 settings: 16-bit CRC, dynamic payloads, auto-ack with ack payloads,
    5-byte address, and the channel and rate it learned during binding (defaults: channel 76, 1Mbps);
  - put a fresh `TelemetryPacket` in the ack queue after every received packet, with the battery
    mV/% and the `TLM_FLAG_*` state flags;
  - go to failsafe (motor brakes, then EN low; servo centred) if no valid packet arrives for 300ms,
    or if `CTRL_FLAG_HOLD` is set (transmitter menu open);
  - accept a `PKT_BIND` on its bound address as a channel/rate change.
- **Binding:** hold the bind button (A2) while switching the car on. The car listens on the bind
  rendezvous (address `B3 5C 9E 27 D4`, channel 40, 1 Mbps). Then choose *Connection → Bind
  receiver* on the transmitter, within 1m. The car stores the address, channel and rate in EEPROM.
  The nRF24 part of
  [controller_firmware/rc_receiver_reference](../controller_firmware/rc_receiver_reference/)
  shows the whole sequence.
- **Channel mapping** (`CH_*` and `BTN_*` in the car's `config.h`):

  | Transmitter | Car function |
  |-------------|--------------|
  | CH2 (left stick Y) | Throttle: forward / reverse |
  | CH3 (right stick X) | Steering |
  | CH5 (Pot 1) | Speed limit (fully left = 25%, fully right = 100%) |
  | CH6 (Pot 2) | Steering-assist gain (fully left = off) |
  | J1 click (button bit 6) | Toggle the steering assist |
  | J2 click (button bit 7) | Toggle the obstacle stop (e.g. for pushing objects) |
  | UP (button bit 0) | Toggle the headlights on A3 (optional) |

---

## Assembly Notes

- **Wire gauge:** 1.5mm² (16 AWG) silicone wire for battery → fuse → switch → HW-039 → motor;
  0.25–0.5mm² (22–24 AWG) for logic; 0.5mm² for the servo power.
- **Layout:** keep the radio and the MPU-6050 at the opposite end from the motor and HW-039. Run
  the motor leads away from the I2C and SPI wiring.
- **First power-up:** do it with the wheels off the ground and the transmitter on. Check the
  failsafe by switching the transmitter off: the motor must stop and the steering must centre
  within 0.3s.
- **Flashing:** USB uploads work with the battery connected, but switch SW1 off. A Nano being
  flashed doesn't drive its pins, so only the pull-downs keep the motor off.

---

## Quick-Reference Wiring Summary

```
Arduino Nano                      Components
──────────────────────────────────────────────────────────────
5V   ◄── 12V→5V converter OUT+ (C2 470µF)     NOT VIN
GND  ──► common ground (star point at HW-039 B−)

D2   ◄── MPU-6050 INT (optional)
A4   ◄─► MPU-6050 SDA
A5   ──► MPU-6050 SCL                  MPU VCC = 5V

D3   ◄── HC-SR04 ECHO
D4   ──► HC-SR04 TRIG                  HC-SR04 VCC = 5V

D5   ──[R4 10k to GND]──► HW-039 RPWM
D6   ──[R5 10k to GND]──► HW-039 LPWM
D7   ──[R6 10k to GND]──► HW-039 R_EN + L_EN
A6   ◄── HW-039 R_IS + L_IS (optional)      HW-039 VCC = 5V

D9   ──[R7 10k to GND]──► MG995 signal      MG995 V+ = 5V rail (C3 1000µF) or own UBEC

D8   ──► nRF24 CE
D10  ──► nRF24 CSN
D11  ──► nRF24 MOSI
D12  ◄── nRF24 MISO
D13  ──► nRF24 SCK                     nRF24 VCC = AMS1117-3.3 (C8 10µF + C9 100nF)

A0   ◄── battery divider: VBAT ─ R1 100k ─┬─ R2 33k ─ GND  (C11 100nF)
A1   ──► R3 330Ω ──► status LED ──► GND
A2   ◄── bind button ──► GND (INPUT_PULLUP)
A3   ──► headlight MOSFET gate (optional)

Battery + ─ F1 ─ SW1 ─┬─ HW-039 B+ (C1 1000µF) ─ motor via M+/M− (C4 100nF)
                      └─ converter IN+
Battery − ─────────── HW-039 B− ─ converter IN−   (star ground)
```
