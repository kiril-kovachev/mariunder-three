# Mariunder 3

## ESP32 RC Transmitter

The transmitter is a hand-held radio transmitter for RC models: cars, crawlers, boats and drones. It
looks like a gamepad and is built on an ESP32. It has two analog thumbsticks, two potentiometer
dials on the back, six buttons and a small OLED display. It talks to the model over one of three
radio links:
**nRF24L01** (default), **Bluetooth LE** or **WiFi**.

The project includes the electronics schematic, a parametric 3D-printable case, and the Arduino
firmware for the transmitter, plus a reference receiver for the model side.

![Mariunder 3 case with joysticks](renders/case_iso_joysticks.png)

## RC car

The RC car is a rear-wheel-drive, 3D-printed car driven by the transmitter over its nRF24
link. An Arduino Nano receives the packets, drives a 24 V motor at 12 V through an HW-039 (BTS7960)
driver and steers with a metal-gear MG995/MG996R servo. An MPU-6050 holds the heading while the
steering stick is centred, and an HC-SR04 behind the windscreen slows and then stops the car in
front of obstacles. It runs on a Parkside X12V battery and reports its voltage back to the
transmitter.

One parametric Autodesk Fusion script generates the whole chassis: a rigid rear axle in a split
printed housing on a 4-link, independent front suspension (lower A-arm, C-hub and rod-end upper
link), printed TPU tyres and a Beetle body on top. The car is 382 mm long on a 255 mm wheelbase
and weighs about 2.1 kg without the body.

![Mariunder 3 RC car with its body](car_chassis/renders/01_car_iso.png)

## Contents

| | ESP32 RC Transmitter | RC car |
|---|---|---|
| Overview | [Highlights](#highlights) | [Key numbers](car_chassis/README.md#key-numbers), [layout and why](car_chassis/README.md#layout-and-why) |
| Electronics | [Hardware](#hardware), [schematic](docs/rc-controller-schematic.md) | [Schematic and parts](docs/rc-car-schematic.md) |
| 3D-printed parts | [Case](#cad-3d-printed-case) | [Chassis](car_chassis/README.md), [printed parts](car_chassis/README.md#printed-parts), [suspension check](car_chassis/README.md#suspension-check-travel-clashes-and-weak-points) |
| Hardware and assembly | [Design and assembly notes](#design-and-assembly-notes) | [Purchased parts and hardware](car_chassis/README.md#purchased-parts-and-hardware), [assembly](car_chassis/README.md#assembly) |
| Firmware | [Firmware](#firmware-arduino), [building and flashing](#building-and-flashing), [manual](controller_firmware/README.md) | [Firmware](car_firmware/README.md), [building and uploading](car_firmware/README.md#building-and-uploading) |
| Getting started | [Getting started](#getting-started) | [First-time setup](car_firmware/README.md#first-time-setup), [controls](car_firmware/README.md#controls-default-mapping) |

The sections below cover the transmitter. The car is documented in
[car_chassis/README.md](car_chassis/README.md), [car_firmware/README.md](car_firmware/README.md)
and [docs/rc-car-schematic.md](docs/rc-car-schematic.md); the
[repository layout](#repository-layout) lists both.

## Highlights

- **Ergonomic two-part case**, rounded gamepad style. The halves are joined with M4 screws into
  heat-set inserts, and a USB-C port on the back charges the battery.
- **6 proportional channels**: two joysticks (X/Y each) and two potentiometers.
- **8 buttons**: a 4-button D-pad, OK and BACK, and a click on each stick.
- **Three link types**, chosen in the on-screen menu:
  - nRF24L01 (standard module). Low latency; a PA/LNA module can be fitted for more range.
  - Bluetooth LE, which connects directly to an ESP32-based model.
  - WiFi: the transmitter becomes an access point. It gives the model the login over Bluetooth,
    and the model then joins it.
- **0.96" OLED status screen**: link type and state, link quality, transmitter battery, model
  battery (from telemetry), and live stick and button display.
- **Menu with 6 buttons** for every setting: link, binding and pairing, calibration, channel
  reverse, expo, alarms, sleep and contrast.
- **Buzzer alerts** for connected, disconnected, signal lost, transmitter battery low and model
  battery low. Each alert has its own rhythm.
- **No power switch needed**: the transmitter sleeps after 10 minutes of inactivity (adjustable)
  and wakes on a button press.
- **Failsafe-aware protocol**: while the menu is open, the model is told to hold its failsafe
  position.

## Repository layout

| Path | Contents |
|---|---|
| [docs/rc-controller-schematic.md](docs/rc-controller-schematic.md) | Wiring and schematic reference: pin assignment, passives, power budget, boot-safety notes |
| [docs/rc-car-schematic.md](docs/rc-car-schematic.md) | RC car (receiver) schematic: Arduino Nano, nRF24L01, MPU-6050 steering assist, HC-SR04 obstacle stop, HW-039 motor driver, MG995 steering, Parkside X12V power |
| [car_firmware/](car_firmware/) | Arduino Nano firmware for the RC car: nRF24 receiver, heading-hold steering, obstacle stop, battery telemetry. Setup and tuning in [car_firmware/README.md](car_firmware/README.md) |
| [car_chassis/](car_chassis/) | 3D-printed RC car chassis: the parametric Fusion [generator](car_chassis/car_chassis_generator.py), printable STLs, STEP/F3D and renders. Parts, hardware and assembly in [car_chassis/README.md](car_chassis/README.md) |
| [docs/docs/superpowers/](docs/docs/superpowers/) | Design spec and plan behind the schematic |
| [controller_firmware/](controller_firmware/) | Arduino firmware: [transmitter](controller_firmware/rc_transmitter/) and [reference receiver](controller_firmware/rc_receiver_reference/). Full manual in [controller_firmware/README.md](controller_firmware/README.md) |
| [cad_joystick/](cad_joystick/) | All CAD files: the parametric [case generator](cad_joystick/rc_case_generator.py), the generated case and knob files (`rc_case_*`, `rc_knob*`), and the `joystick.f3d` design with its exports |
| [renders/](renders/) | Rendered views of the case, inside and out |
| [images_rc_controller_parts/](images_rc_controller_parts/) | Reference photos of the PCBs on mm grid paper, used for the CAD measurements |
| [rc_notes.txt](rc_notes.txt) | Original transmitter design notes and measured component dimensions |
| [car_notes.txt](car_notes.txt) | RC car chassis brief and measured dimensions of the axle, bearings, pinion, rims and body |

## Hardware

| Part | Role |
|---|---|
| ESP32 DevKit (ESP32-WROOM-32) | Main controller; runs the firmware, Bluetooth and WiFi |
| 2 × dual-axis joystick module | Sticks (X/Y) plus push-click |
| 2 × 10 kΩ potentiometer, 6 mm T18 shaft | Rear dials, CH5 and CH6 |
| 6 × push button | 4 blue in a diamond (D-pad), 2 yellow (OK and BACK) |
| 0.96" SSD1306 OLED (I2C, 128×64) | Status screen and menu |
| nRF24L01 (standard module) | Default 2.4 GHz link |
| Active buzzer + NPN driver | Audible alerts |
| Green power LED, blue link LED | Power on / connection state |
| 18650 Battery Shield V3 + TP4056 USB-C board | Battery, the 5 V rail (into the DevKit's VIN) and a USB-C charging socket. The DevKit's own regulator makes the single 3.3 V rail for every part; the shield's 3V pins stay unconnected. |

All parts mount on a 130 × 60 mm perfboard. The full pin map, passives and power budget are in
[docs/rc-controller-schematic.md](docs/rc-controller-schematic.md).

## CAD: 3D-printed case

The case is generated by **[cad_joystick/rc_case_generator.py](cad_joystick/rc_case_generator.py)**, a parametric Autodesk
Fusion script (run it from *Utilities → Scripts and Add-Ins*). Every component position was
measured from the [reference photos](images_rc_controller_parts/), and each value is a parameter
at the top of the script. To change a dimension, edit the parameter and run the script again;
it rebuilds the model and re-exports all files.

### Files (all in [cad_joystick/](cad_joystick/))

| File | What it is |
|---|---|
| [rc_case_top.stl](cad_joystick/rc_case_top.stl) | Top shell: button, joystick, display and LED openings, raised centre spine over the ESP32 and nRF24, ESP32 USB port tunnel |
| [rc_case_bottom.stl](cad_joystick/rc_case_bottom.stl) | Bottom shell: battery shield standoffs, TP4056 USB-C cradle, buzzer sound grille, stiffening ribs, "MARIUNDER 3" engraving |
| [rc_knob.stl](cad_joystick/rc_knob.stl) + [rc_knob_pointer.stl](cad_joystick/rc_knob_pointer.stl) | Potentiometer knob (14 mm, splined for a T18 6 mm shaft) and its pointer inlay |
| [rc_knob_2color.3mf](cad_joystick/rc_knob_2color.3mf) | The knob as a ready-to-slice two-colour project (dark grey body, red pointer) |
| [rc_case_assembly.step](cad_joystick/rc_case_assembly.step) | Full assembly for other CAD tools |
| [rc_case.f3d](cad_joystick/rc_case.f3d) | Fusion archive of the generated design |
| [joystick.f3d](cad_joystick/joystick.f3d) | Fusion design with its exports: [joystick.stl](cad_joystick/joystick.stl), [Case_Top.stl](cad_joystick/Case_Top.stl), [Case_Bottom.stl](cad_joystick/Case_Bottom.stl), [Case_Bottom.3mf](cad_joystick/Case_Bottom.3mf) |

### Design and assembly notes

- The case **splits at the potentiometer shaft axis**, so the pot bushings sit in half-holes and
  the main PCB drops straight in.
- The battery shield mounts **under the main PCB, facing it**, on four standoffs in the bottom
  shell.
- **Fasteners:** M4×16 screws into M4 heat-set inserts (8 bosses) join the shells. The joystick
  boards fix to posts with M3 heat-set inserts and M3×8 screws. A lip on the bottom shell aligns
  the two halves.
- **Ports on the back wall:** a USB-C socket for charging (TP4056 board) and a tunnel to the
  ESP32's micro-USB socket for flashing firmware.
- Previews: [front](renders/case_front_iso.png) ·
  [back with knobs](renders/case_back_knobs.png) ·
  [top shell inside](renders/top_shell_inside.png) ·
  [bottom shell inside](renders/bottom_shell_inside.png) ·
  [underside](renders/case_underside_engraving.png) ·
  [USB-C port](renders/usbc_port_outside.png) ·
  [TP4056 cradle](renders/tp4056_cradle.png) ·
  [ESP32 port](renders/esp32_port_inside.png) ·
  [knob](renders/knob_top.png)

## Firmware (Arduino)

The firmware lives in **[controller_firmware/](controller_firmware/)**. The complete user and developer manual is
[controller_firmware/README.md](controller_firmware/README.md).

| Sketch | Purpose |
|---|---|
| [controller_firmware/rc_transmitter/](controller_firmware/rc_transmitter/) | Firmware for this controller |
| [controller_firmware/rc_receiver_reference/](controller_firmware/rc_receiver_reference/) | Minimal ESP32 receiver for the model. It speaks all three links and drives servo/ESC outputs with failsafe. Use it for testing or as a starting point. |

### How the transmitter code works

The firmware runs as **three FreeRTOS tasks**, so the radio timing never waits on the display:

| Task | Core / priority | Job |
|---|---|---|
| `control` | 1 / high, 200 Hz | Scans and debounces the buttons, reads and filters the analog inputs, builds a packet at the set rate (25/50/100 Hz), sends it on the active link, drives the buzzer and LED, and checks the alarms |
| `link` | 0 / medium | Starts and stops links, handles Bluetooth scan/connect/pairing, the WiFi access point and provisioning (operations that may block) |
| Arduino `loop` | 1 / low | User interface: OLED rendering, menu, calibration wizard, saving settings, auto-sleep |

Each packet carries the 6 channels as servo-style 1000–2000 µs values plus an 8-bit button
mask. While the menu is open, the transmitter sends **HOLD** packets instead (neutral channels
and a HOLD flag), so the model goes to failsafe but the link and telemetry stay up.

### Source files (`controller_firmware/rc_transmitter/`)

| File | Responsibility |
|---|---|
| `config.h` | **Every pin and tunable parameter**: pins, timings, radio defaults, sleep strategy |
| `rc_transmitter.ino` | Startup, the control task and the packet scheduler |
| `protocol.h` | Radio protocol v1, shared with the receiver: packet layouts, CRC-16, BLE UUIDs, UDP port, nRF bind address |
| `inputs.*` | Button debounce, long-press and auto-repeat events, ADC oversampling and filtering, calibration, deadband, expo, reverse |
| `link.*` | Common link interface and connection state machine (searching → connected → signal lost → disconnected), link quality |
| `link_nrf24.*` | nRF24 link: ack payloads for telemetry, bind procedure, retuning the receiver when the channel or rate changes, module health check |
| `link_ble.*` | Bluetooth LE client: pairing, auto-reconnect, write-without-response control, telemetry notifications |
| `link_wifi.*` | WiFi access point and UDP link, Bluetooth provisioning of the model, re-provisioning if the model doesn't join |
| `ble_common.*` | Shared Bluetooth helpers: scan, stored target address, encrypted WiFi-login write |
| `link_manager.*` | Owns the active link, runs the link task, gives the UI a thread-safe status copy |
| `ui.*` | Status screen, menu engine and menu tree, calibration wizard, input test, info pages, toasts, auto-sleep countdown |
| `buzzer.*` | Non-blocking buzzer patterns with priorities and sound modes (off / alarms / all) |
| `alarms.*` | Repeating alarms (signal lost, transmitter and model battery) and the link LED patterns |
| `battery.*` | Transmitter battery voltage and charge estimate (18650 curve) |
| `power.*` | Sleep and wake: wake on a ULP-polled button in deep sleep, or any button in light sleep; radio and pin parking |
| `settings.*` | Settings stored in NVS, with version and CRC checks and range sanitising |
| `device_id.h` | Unique IDs from the MAC address: transmitter ID, nRF24 address, access point name |

### Building and flashing

1. Arduino IDE 2.x with the **esp32 by Espressif** core 3.x (tested with 3.3.7).
2. Libraries: **RF24** (TMRh20), **NimBLE-Arduino 2.x** (h2zero), **U8g2** (olikraus).
3. Board **ESP32 Dev Module**, partition scheme **Minimal SPIFFS (1.9MB APP with OTA)**. The
   firmware is about 1.26 MB, which doesn't fit the default 1.2 MB app partition.
4. Open `controller_firmware/rc_transmitter/rc_transmitter.ino` and upload it through the micro-USB port
   tunnel on the back of the case.

## Getting started

1. Print the [case](#cad-3d-printed-case), fit the heat-set inserts, and assemble the
   electronics per the [schematic](docs/rc-controller-schematic.md).
2. [Flash the firmware](#building-and-flashing).
3. Hold **OK** for about 1 s to open the menu, then run **Controls → Calibrate sticks**.
4. Check the stick directions in **Controls → Input test** and fix any with **Reverse channels**.
5. Flash the [reference receiver](controller_firmware/rc_receiver_reference/) (or your own) on the model.
   Then pair it: **Connection → Bind receiver** (nRF24), **Pair target** (Bluetooth) or
   **Provision target** (WiFi).
6. Do a range check, and confirm the model goes to failsafe when the transmitter is switched off.
