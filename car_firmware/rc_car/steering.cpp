#include "steering.h"
#include "config.h"
#include <Servo.h>
#include <Wire.h>

namespace {

// ---- MPU-6050 registers --------------------------------------------------------------
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_GYRO_ZOUT_H  = 0x47;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;
const float   GYRO_LSB_PER_DPS = 65.5f;  // +/-500 deg/s range

Servo   s_servo;
bool    s_gyroOk = false;
float   s_bias = 0.0f;
float   s_rate = 0.0f;
float   s_heading = 0.0f;
bool    s_holding = false;
float   s_correction = 0.0f;
uint8_t s_gyroErrors = 0;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_I2C_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(MPU_I2C_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_I2C_ADDRESS, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool readGyroZ(int16_t& raw) {
  uint8_t b[2];
  if (!readRegs(REG_GYRO_ZOUT_H, b, 2)) return false;
  raw = (int16_t)((b[0] << 8) | b[1]);
  return true;
}

bool initMpu() {
  uint8_t who = 0;
  if (!readRegs(REG_WHO_AM_I, &who, 1) || who == 0x00 || who == 0xFF) return false;
  writeReg(REG_PWR_MGMT_1, 0x80);  // reset
  delay(100);
  bool ok = writeReg(REG_PWR_MGMT_1, 0x01);  // wake, clock = gyro X PLL
  ok &= writeReg(REG_CONFIG, 0x03);          // DLPF ~44 Hz: filters motor vibration
  ok &= writeReg(REG_SMPLRT_DIV, 0x04);      // 1 kHz / 5 = 200 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 0x08);     // +/-500 deg/s
  delay(50);
#if DEBUG_SERIAL
  Serial.print(F("MPU-6050: WHO_AM_I 0x"));
  Serial.println(who, HEX);
#endif
  return ok;
}

// Average the gyro while the car stands still. If it was moved (too much
// spread), try again; after three tries use the last average anyway.
void calibrate() {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    long sum = 0;
    int16_t lo = 32767, hi = -32768;
    uint16_t n = 0;
    for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++) {
      int16_t raw;
      if (readGyroZ(raw)) {
        sum += raw;
        if (raw < lo) lo = raw;
        if (raw > hi) hi = raw;
        n++;
      }
      delay(2);
    }
    if (n == 0) {
      s_gyroOk = false;
      return;
    }
    s_bias = (float)sum / n;
    if (hi - lo <= GYRO_CAL_MAX_SPREAD) break;
    CAR_LOG("MPU-6050: car moved during calibration, retrying");
  }
}

void writeServo(float x) {
  x = constrain(x, -1.0f, 1.0f);
  if (STEERING_REVERSE) x = -x;
  s_servo.writeMicroseconds(SERVO_CENTER_US + SERVO_TRIM_US + (int)(x * SERVO_TRAVEL_US));
}

}  // namespace

namespace Steering {

void begin() {
  s_servo.writeMicroseconds(SERVO_CENTER_US + SERVO_TRIM_US);  // first pulse is already "centre"
  s_servo.attach(PIN_SERVO, SERVO_CENTER_US - SERVO_TRAVEL_US - 50, SERVO_CENTER_US + SERVO_TRAVEL_US + 50);

  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // a glitch on the bus (motor noise) must never hang the car
  s_gyroOk = initMpu();
  if (s_gyroOk) {
    calibrate();
#if DEBUG_SERIAL
    Serial.print(F("MPU-6050: gyro bias "));
    Serial.println(s_bias);
#endif
  } else {
    CAR_LOG("MPU-6050: not found - steering assist disabled");
  }
}

bool gyroOk() { return s_gyroOk; }

void update(float stick, float motorOut, float gain, bool assistOn, float dt) {
  if (s_gyroOk) {
    int16_t raw;
    if (readGyroZ(raw)) {
      s_rate = ((float)raw - s_bias) / GYRO_LSB_PER_DPS * GYRO_DIRECTION;
      s_gyroErrors = 0;
    } else if (++s_gyroErrors > 20) {  // ~200 ms of failed reads: give up on the assist
      s_gyroOk = false;
      s_rate = 0.0f;
      CAR_LOG("MPU-6050: read errors - steering assist disabled");
    }
  }

  const bool active = assistOn && s_gyroOk && gain > 0.02f &&
                      fabs(stick) < ASSIST_CENTER_BAND && fabs(motorOut) > ASSIST_MIN_THROTTLE;
  s_correction = 0.0f;
  if (active) {
    if (!s_holding) {  // stick just released: hold the current heading
      s_holding = true;
      s_heading = 0.0f;
    }
    s_heading = constrain(s_heading + s_rate * dt, -45.0f, 45.0f);
    float c = -(ASSIST_KP * s_heading + ASSIST_KD * s_rate) * gain;
    if (motorOut < 0.0f) c = -c;  // in reverse, steering turns the car the other way
    s_correction = constrain(c, -ASSIST_MAX, ASSIST_MAX);
  } else {
    s_holding = false;
    s_heading = 0.0f;
  }
  writeServo(stick + s_correction);
}

void center() {
  s_holding = false;
  s_heading = 0.0f;
  s_correction = 0.0f;
  writeServo(0.0f);
}

float yawRate() { return s_rate; }
float correction() { return s_correction; }

}  // namespace Steering
