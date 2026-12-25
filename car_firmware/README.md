# RC Car Firmware (Arduino Nano)

Firmware for the RC car described in [docs/rc-car-schematic.md](../docs/rc-car-schematic.md). The
car is driven by the Mariunder 3 transmitter
([controller_firmware](../controller_firmware/)) over its **nRF24 link**, using radio protocol v1.

| What | How |
|---|---|
| Drive | 24V motor, run at 12V, through the HW-039 (BTS7960). The output is ramped (0 → full in 250 ms), Pot 1 sets the speed limit, and reverse is capped at 60 % |
| Steering | MG995 servo, plus an **MPU-6050 heading hold** that keeps the car straight while the steering stick is centred. Pot 2 sets the gain |
| Obstacle stop | The HC-SR04 limits the forward speed so that the car can still stop 25 cm before an obstacle, measured from the front of the car (`SONAR_SETBACK_CM`). Set the braking distance of your car ([how](#first-time-setup)). Reverse always works |
| Failsafe | No packet for 300 ms, or the transmitter menu open: the motor brakes to a stop and the steering centres |
| Telemetry | Battery voltage and %, link quality, and the state of the car: low battery, cut-off, failsafe, waiting for neutral throttle, obstacle stop off, sensor faults. The transmitter shows them and sounds the battery alarm |
| Battery protection | "Low" is reported at 10.2 V at rest. Below 9.0 V for 2 s the motor is cut until power-off |

## Files (`rc_car/`)

| File | Responsibility |
|---|---|
| `config.h` | **Every pin and tunable**: radio, channel mapping, motor, servo, assist gains, obstacle distances, battery thresholds |
| `rc_car.ino` | Setup, the 100 Hz control loop, failsafe and arming, obstacle limit, button toggles, bind button, status LED, telemetry, watchdog |
| `radio.*` | nRF24L01 / nRF24L01+ receiver: binding (stored in EEPROM), retune requests, ack-payload telemetry, link quality |
| `motor.*` | HW-039 driver: ramped drive, brake, coast; RPWM and LPWM are never high together |
| `steering.*` | MG995 output and MPU-6050 driver (registers only, no extra library): gyro calibration and heading-hold PD loop |
| `sonar.*` | HC-SR04: interrupt-timed echo, never blocks; median of 3 |
| `battery.*` | 3S Li-ion voltage, charge %, low flag, latched cut-off |
| `protocol.h` | Unchanged copy of `controller_firmware/rc_transmitter/protocol.h` |

## Building and uploading

1. Arduino IDE 2.x with **Arduino AVR Boards**.
2. Libraries: **RF24** (TMRh20), plus the built-in **Servo**, **Wire** and **EEPROM**.
3. Board **Arduino Nano**. Processor: **ATmega328P**, or **ATmega328P (Old Bootloader)** if uploads
   fail with the first one. With the old bootloader the watchdog can't restart the car, see
   [Safety behaviour](#safety-behaviour).
4. Open `rc_car/rc_car.ino` and upload. Turn the car's main switch **off** while uploading: a Nano
   being flashed doesn't drive its pins, and only the pull-downs keep the motor off.

The build uses about 19.4 KB of flash and 772 bytes of RAM.

## First-time setup

Do all of this with the **wheels off the ground**.

1. **Bind:** hold the bind button while switching the car on (the LED blinks fast). On the
   transmitter choose *Connection → Link type → nRF24*, then *Bind receiver*, with the two less
   than 1 m apart. The LED turns solid when packets arrive. The binding is stored in EEPROM. To
   re-bind later, hold the button 3 s while the car is on; a short press leaves bind mode.
2. **Open the Serial Monitor** at 115200 baud. Twice a second you get a status line:
   `RUN live lq=100 thr=0.00 out=0.00 str=0.00 yaw=0.0 corr=0.00 dist=-1 batt=12340mV 95% assist=1 obst=1`
3. **Throttle direction:** push the left stick up. `out` must go positive and the wheels must turn
   forward. If `out` is negative, set `THROTTLE_REVERSE 1` (or reverse CH2 on the transmitter). If
   `out` is positive but the wheels turn backwards, swap the motor wires on M+/M−.
4. **Steering direction:** push the right stick right. If the wheels turn left, set
   `STEERING_REVERSE 1`.
5. **Servo centre and travel:** set `SERVO_CENTER_US` so the wheels point straight. Set
   `SERVO_TRAVEL_US` so full lock stops just short of the linkage's end stops, without the servo
   buzzing against them. On this chassis that is 30° of the steering yoke. It starts at 250 µs, which
   stays inside that with any MG995/MG996R (they turn 0.09–0.12° per µs). Raise it in small steps.
6. **Gyro direction:** let the car stand still for a second, so the gyro can calibrate. Then
   turn it by hand to the right: `yaw` must go **positive**. If it goes negative, set
   `GYRO_DIRECTION -1`.
7. **Motor dead zone (optional):** if the motor hums but doesn't turn at small throttle, set
   `MOTOR_MIN_DUTY` to the PWM value (0–255) where it starts moving.
8. **Failsafe check:** with the wheels spinning, switch the transmitter off. The motor must stop
   and the steering must centre within 0.3 s.
9. **Braking distance:** on open ground, with the obstacle stop off (right stick click), drive past a
   mark at full speed, with Pot 1 fully right, and let go of the stick there. Measure how far and how
   long the car rolls. Set `OBSTACLE_BRAKING_CM` to that distance plus a third, and `MOTOR_BRAKING_S`
   to that time. The defaults (200 cm, 1.2 s) are estimates for a car of about 2–3 m/s. Then switch
   the obstacle stop on and test it on a soft box, starting slowly.
   If the car stops much further away than 25 cm, its motor needs more power to turn than the slow
   approach gives it: set `MOTOR_MIN_DUTY` (step 7).

## Controls (default mapping)

| Transmitter | Car |
|---|---|
| Left stick Y (CH2) | Throttle forward / reverse |
| Right stick X (CH3) | Steering |
| Pot 1 (CH5) | Speed limit: 25 % (left) to 100 % (right) |
| Pot 2 (CH6) | Steering-assist gain: off (left) to full (right) |
| Left stick click (J1) | Toggle the steering assist (default on) |
| Right stick click (J2) | Toggle the obstacle stop (default on) |
| UP | Toggle headlights on A3 |

Change the mapping in `config.h` (`CH_*`, `BTN_*`).

## Safety behaviour

- **Failsafe:** no valid packet for 300 ms, or the transmitter's menu open (`HOLD` flag): the
  motor brakes, the steering centres, and once the car has had time to stop the bridge is switched
  off.
- **Arming:** after power-up, after a link loss longer than 2 s, or after the transmitter menu was
  open, the throttle must return to neutral before the motor responds. Short dropouts while driving
  resume at once.
- **Obstacle stop:** closer than 225 cm (`OBSTACLE_BRAKING_CM` + `OBSTACLE_STOP_CM`), the forward
  speed is limited to what still lets the car stop at 25 cm. A car that is faster than that brakes
  fully until it isn't. There is no speed sensor: the car estimates its speed from the motor output,
  so the settings must fit your car. No echo (open space, soft or angled surfaces) counts as
  "clear". A sensor that doesn't answer at all is reported on the transmitter, and there is no
  obstacle stop then.
- **Battery:** "low" (3.4 V/cell at rest) is reported to the transmitter, which beeps "model battery
  low". The dip while accelerating doesn't count, unless it comes close to the cut-off (3.15 V/cell
  for 1 s). Below 3.0 V/cell for 2 s, the motor is cut and stays off until the car is switched off.
  Steering still works.
- **Watchdog:** if the loop ever hangs (500 ms), the Nano resets. Its pins float during the reset
  and the pull-downs stop the motor. An I2C fault can't hang the loop: Wire has a 3 ms timeout.
  **Old bootloader:** a Nano that needs *ATmega328P (Old Bootloader)* for uploads can't start again
  after a watchdog reset. It stays dead, with the motor off, until you switch it off and on. To fix
  that, burn the newer bootloader (*Tools → Burn Bootloader* with an ISP programmer).

## Messages on the transmitter

The status screen shows these in turn with the link quality:

| Message | Meaning |
|---|---|
| CENTRE THE THROTTLE | The car waits for the throttle to return to neutral (see *Arming* above) |
| MODEL IN FAILSAFE | The car answers but gets no valid commands |
| BATTERY CUT-OFF | The motor is off to protect the battery, until you switch the car off |
| OBSTACLE STOP OFF | You switched it off with a right stick click |
| NO OBSTACLE SENSOR | The HC-SR04 doesn't answer: check its wiring |
| NO STEERING ASSIST | The gyro doesn't answer, or the car hasn't stood still long enough to calibrate it. A left stick click (assist off) hides it |

## Status LED

| Pattern | Meaning |
|---|---|
| Solid | Receiving packets, driving |
| 1 Hz blink | Failsafe: no signal or transmitter menu open |
| Fast blink (5 Hz) | Bind mode |
| On, with a short gap every second | Waiting for the throttle to return to neutral |
| Double blink | Battery low |
| Flicker (10 Hz) | Battery cut-off: motor disabled until power-off |
| Short flash every 2 s | nRF24 module not responding: check wiring and the 3.3 V supply |

## Tuning the steering assist

The assist holds the heading the car had when you let go of the steering stick. It trims the servo
with `−(ASSIST_KP × heading error + ASSIST_KD × yaw rate) × gain`, limited to ±50 % of full lock.

- Start with Pot 2 at about half, on a straight run.
- **Car drifts off line slowly:** raise Pot 2, or `ASSIST_KP`.
- **Car weaves left-right:** lower Pot 2, or raise `ASSIST_KD` for more damping. If the weaving
  grows quickly, `GYRO_DIRECTION` is wrong.
- The gyro calibrates itself in any second in which the car stands still, first after power-up. If it
  loses power for a moment, the car restarts it.
- The assist works only while the car is moving (`ASSIST_MIN_THROTTLE`) and the stick is within
  `ASSIST_CENTER_BAND`. In reverse, the correction is inverted automatically.
