#pragma once
// =============================================================================
//  RC CAR - CONFIGURATION
// -----------------------------------------------------------------------------
//  Every pin and tunable of the car lives here. Pins follow
//  docs/rc-car-schematic.md (Arduino Nano, ATmega328P 5V/16MHz).
// =============================================================================
#include <Arduino.h>

#define FW_NAME    "RC-CAR"
#define FW_VERSION "1.0.0"

#define DEBUG_SERIAL 1          // status line on USB serial every 500 ms
#define SERIAL_BAUD  115200

// -----------------------------------------------------------------------------
//  Pins
// -----------------------------------------------------------------------------
#define PIN_MPU_INT        2    // MPU-6050 INT (wired, not used by this firmware)
#define PIN_SONAR_ECHO     3    // HC-SR04 ECHO - must be an interrupt pin (2 or 3)
#define PIN_SONAR_TRIG     4    // HC-SR04 TRIG
#define PIN_MOTOR_RPWM     5    // HW-039 RPWM (forward PWM, Timer0)
#define PIN_MOTOR_LPWM     6    // HW-039 LPWM (reverse PWM, Timer0)
#define PIN_MOTOR_EN       7    // HW-039 R_EN + L_EN (HIGH = bridge on, LOW = coast)
#define PIN_NRF_CE         8
#define PIN_SERVO          9    // MG995 signal (Servo library uses Timer1)
#define PIN_NRF_CSN        10   // also the SPI SS pin: stays an output
#define PIN_BATTERY        A0   // battery divider 100k / 33k
#define PIN_STATUS_LED     A1
#define PIN_BIND_BUTTON    A2   // to GND, internal pull-up
#define PIN_LIGHTS         A3   // optional headlights (logic MOSFET gate)
#define PIN_MOTOR_CURRENT  A6   // HW-039 R_IS + L_IS (reserved)

// -----------------------------------------------------------------------------
//  Radio (nRF24L01 or nRF24L01+) - channel and rate come from the transmitter when binding
// -----------------------------------------------------------------------------
#define NRF_PA_LEVEL       3    // 0 = MIN, 1 = LOW, 2 = HIGH, 3 = MAX
#define FAILSAFE_MS        300  // no valid packet for this long -> motor brakes to a stop, steering centres
#define REARM_AFTER_MS     2000 // after a loss this long, throttle must return to neutral first
#define BIND_HOLD_MS       3000 // hold the bind button this long (while running) to enter bind mode

// -----------------------------------------------------------------------------
//  Channel / button mapping (indexes into ControlPacket.ch[] and .buttons)
//    ch[0] J1 X   ch[1] J1 Y   ch[2] J2 X   ch[3] J2 Y   ch[4] Pot 1   ch[5] Pot 2
//    buttons: bit0 UP, 1 DOWN, 2 LEFT, 3 RIGHT, 4 OK, 5 BACK, 6 J1 click, 7 J2 click
// -----------------------------------------------------------------------------
#define CH_THROTTLE        1    // CH2: left stick Y
#define CH_STEERING        2    // CH3: right stick X
#define CH_SPEED_LIMIT     4    // CH5: Pot 1 - maximum speed
#define CH_ASSIST_GAIN     5    // CH6: Pot 2 - steering-assist gain (fully left = off)
#define BTN_LIGHTS         0    // UP: toggle headlights
#define BTN_ASSIST         6    // J1 click: toggle steering assist
#define BTN_OBSTACLE       7    // J2 click: toggle obstacle stop
#define THROTTLE_REVERSE   0    // 1 = invert throttle direction
#define STEERING_REVERSE   0    // 1 = invert steering direction

// -----------------------------------------------------------------------------
//  Drive motor (HW-039 / BTS7960)
// -----------------------------------------------------------------------------
#define THROTTLE_DEADBAND  0.05f  // stick fraction treated as neutral
#define MOTOR_MIN_DUTY     0      // PWM (0-255) where the motor starts to turn; skips the dead zone
#define MOTOR_RAMP_PER_S   4.0f   // max output change per second (4.0 = 0 -> full in 250 ms)
#define SPEED_LIMIT_MIN    0.25f  // speed limit with Pot 1 fully left
#define REVERSE_LIMIT      0.60f  // reverse is capped to this fraction of the forward limit
#define MOTOR_BRAKING_S    1.2f   // time the car takes to stop from full speed with the motor braking (measure it, see README)

// -----------------------------------------------------------------------------
//  Steering servo (MG995)
// -----------------------------------------------------------------------------
#define SERVO_CENTER_US    1500   // pulse for straight ahead
#define SERVO_TRIM_US      0      // fine trim, + = more right
#define SERVO_TRAVEL_US    250    // +/- travel from centre; keep the yoke inside its 30 deg lock. 250 us is
                                  // 22-30 deg, depending on the servo: raise it once you have checked yours
#define STEERING_DEADBAND  0.03f

// -----------------------------------------------------------------------------
//  Steering assist (MPU-6050 heading hold)
//  While the steering stick is centred and the car moves, the gyro keeps the
//  heading. If the car weaves more with the assist on, flip GYRO_DIRECTION.
// -----------------------------------------------------------------------------
#define ASSIST_DEFAULT_ON  1
#define MPU_I2C_ADDRESS    0x68
#define GYRO_DIRECTION     1      // +1 or -1, depends on how the MPU-6050 is mounted
#define ASSIST_KP          0.030f // steering per degree of heading error
#define ASSIST_KD          0.004f // steering per deg/s of yaw rate
#define ASSIST_MAX         0.50f  // max correction, fraction of full lock
#define ASSIST_CENTER_BAND 0.06f  // stick within this band = "go straight"
#define ASSIST_MIN_THROTTLE 0.08f // assist only while the car is driven
#define GYRO_CAL_SAMPLES   100    // bias calibration: 1 s of standing still, repeated whenever the car stands
#define GYRO_CAL_MAX_SPREAD 250   // raw counts; more spread = car moved, those samples don't count
#define GYRO_RETRY_MS      500    // try a silent gyro again this often

// -----------------------------------------------------------------------------
//  Obstacle stop (HC-SR04, front)
// -----------------------------------------------------------------------------
#define OBSTACLE_DEFAULT_ON 1
#define SONAR_PERIOD_MS    60     // ping interval (~16 Hz)
#define SONAR_ECHO_WAIT_MS 45     // HC-SR04 holds ECHO ~38 ms when it hears nothing
#define SONAR_FAULT_PINGS  8      // this many pings without any echo pulse = sensor dead or unplugged
#define OBSTACLE_STOP_CM   25     // the car stops this far from an obstacle
#define OBSTACLE_BRAKING_CM 200   // distance the car needs to stop from full speed (measure it, see README).
                                  // Closer than this + OBSTACLE_STOP_CM, the speed is limited to what
                                  // still lets the car stop in time
#define SONAR_SETBACK_CM   16     // sensor face to the front of the car (behind the windscreen
                                  // in car_chassis); distances above are from the front

// -----------------------------------------------------------------------------
//  Battery: Parkside X12V = 3S Li-ion, divider 100k / 33k on A0
// -----------------------------------------------------------------------------
#define BATT_CELLS              3
#define BATT_DIVIDER            ((100.0f + 33.0f) / 33.0f)
#define BATT_VREF_MV            5000.0f  // AVcc from the 5V converter; trim with BATT_CALIBRATION
#define BATT_CALIBRATION        1.00f    // real voltage / displayed voltage
#define BATT_PRESENT_MV         5000     // below this: no battery (running from USB)
#define BATT_LOW_MV_PER_CELL    3400     // resting voltage: report "battery low" to the transmitter
#define BATT_WARN_MV_PER_CELL   3150     // voltage under load, for BATT_WARN_DELAY_MS: close to the cut-off, report it too
#define BATT_WARN_DELAY_MS      1000
#define BATT_REST_MS            1000     // the voltage counts as resting after this long without load
#define BATT_LOAD_SPEED         0.10f    // estimated speed that counts as load
#define BATT_CUTOFF_MV_PER_CELL 3000     // stop the motor (latched until power-off)
#define BATT_CUTOFF_DELAY_MS    2000     // must stay below cut-off this long (ignores load sag)

// -----------------------------------------------------------------------------
//  Loop timing and safety
// -----------------------------------------------------------------------------
#define CONTROL_PERIOD_MS  10     // 100 Hz control loop
#define TELEMETRY_PERIOD_MS 100   // refresh of the ack-payload telemetry
#define USE_WATCHDOG       1      // reset if the loop hangs (pins float -> pull-downs stop the motor)

#if DEBUG_SERIAL
#define CAR_LOG(msg) Serial.println(F(msg))
#else
#define CAR_LOG(msg) do {} while (0)
#endif
