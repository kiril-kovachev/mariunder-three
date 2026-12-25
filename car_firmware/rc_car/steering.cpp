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
uint32_t s_lastCheck = 0;
uint32_t s_lastRetry = 0;

// Bias calibration
const uint8_t kPowerOn = 0x01;     // PWR_MGMT_1: awake, clock = gyro X PLL
bool    s_calibrated = false;
uint8_t s_settle = 0;              // readings to skip after the chip was started
uint16_t s_calCount = 0;
int32_t s_calSum = 0;
int16_t s_calLo = 0, s_calHi = 0;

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

// Never waits, so it can also run while driving.
bool startMpu() {
  uint8_t who = 0;
  if (!readRegs(REG_WHO_AM_I, &who, 1) || who == 0x00 || who == 0xFF) return false;
  bool ok = writeReg(REG_PWR_MGMT_1, kPowerOn);
  ok &= writeReg(REG_CONFIG, 0x03);          // DLPF ~44 Hz: filters motor vibration
  ok &= writeReg(REG_SMPLRT_DIV, 0x04);      // 1 kHz / 5 = 200 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 0x08);     // +/-500 deg/s
  s_settle = 10;
  s_calCount = 0;
  s_gyroErrors = 0;
#if DEBUG_SERIAL
  Serial.print(F("MPU-6050: WHO_AM_I 0x"));
  Serial.println(who, HEX);
#endif
  return ok;
}

// Average the gyro over a second in which the car stands still. The first good
// second gives the bias, later ones follow its drift with temperature.
void calibrateStep(int16_t raw) {
  if (s_calCount == 0) {
    s_calSum = 0;
    s_calLo = s_calHi = raw;
  }
  s_calSum += raw;
  if (raw < s_calLo) s_calLo = raw;
  if (raw > s_calHi) s_calHi = raw;
  if (++s_calCount < GYRO_CAL_SAMPLES) return;

  s_calCount = 0;
  if ((int32_t)s_calHi - s_calLo > GYRO_CAL_MAX_SPREAD) return;  // it was moved: try the next second
  const float mean = (float)s_calSum / GYRO_CAL_SAMPLES;
  if (s_calibrated) {
    s_bias += 0.2f * (mean - s_bias);
    return;
  }
  s_bias = mean;
  s_calibrated = true;
#if DEBUG_SERIAL
  Serial.print(F("MPU-6050: gyro bias "));
  Serial.println(s_bias);
#endif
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
  s_servo.attach(PIN_SERVO);  // writeServo() limits the pulses; the library's own limits don't fit its 8-bit fields

  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // a glitch on the bus (motor noise) must never hang the car
  writeReg(REG_PWR_MGMT_1, 0x80);  // reset
  delay(100);
  s_gyroOk = startMpu();
  if (!s_gyroOk) CAR_LOG("MPU-6050: not found - no steering assist until it answers");
}

void sense(uint32_t now, bool standing) {
  // A gyro that lost power for a moment wakes up asleep and then reads 0 for
  // ever, which looks like a steady turn. The bias is still good after a restart.
  if (s_gyroOk && now - s_lastCheck >= 100) {
    s_lastCheck = now;
    uint8_t power;
    if (readRegs(REG_PWR_MGMT_1, &power, 1) && power != kPowerOn) {
      CAR_LOG("MPU-6050: lost its settings, restarting it");
      s_gyroOk = startMpu();
    }
  }
  if (!s_gyroOk) {
    s_rate = 0.0f;
    if (now - s_lastRetry >= GYRO_RETRY_MS) {
      s_lastRetry = now;
      s_gyroOk = startMpu();
    }
    return;
  }

  int16_t raw;
  if (!readGyroZ(raw)) {
    if (++s_gyroErrors > 20) {  // ~200 ms of failed reads
      s_gyroOk = false;
      CAR_LOG("MPU-6050: read errors - no steering assist until it answers");
    }
    return;
  }
  s_gyroErrors = 0;
  if (s_settle) {
    s_settle--;
    s_rate = 0.0f;
    return;
  }
  s_rate = s_calibrated ? ((float)raw - s_bias) / GYRO_LSB_PER_DPS * GYRO_DIRECTION : 0.0f;
  if (standing) calibrateStep(raw);
  else s_calCount = 0;
}

bool fault() { return !s_gyroOk || (!s_calibrated && millis() > 5000); }

void update(float stick, float speed, float gain, bool assistOn, float dt) {
  const bool active = assistOn && s_gyroOk && s_calibrated && gain > 0.02f &&
                      fabs(stick) < ASSIST_CENTER_BAND && fabs(speed) > ASSIST_MIN_THROTTLE;
  s_correction = 0.0f;
  if (active) {
    if (!s_holding) {  // stick just released: hold the current heading
      s_holding = true;
      s_heading = 0.0f;
    }
    s_heading = constrain(s_heading + s_rate * dt, -45.0f, 45.0f);
    float c = -(ASSIST_KP * s_heading + ASSIST_KD * s_rate) * gain;
    if (speed < 0.0f) c = -c;  // in reverse, steering turns the car the other way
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
