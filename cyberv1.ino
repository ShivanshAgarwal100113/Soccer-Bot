#include <math.h>
#include <stdint.h>

#if !defined(SMOOTH_CONTROL_TEST) && !defined(SMOOTH_FIRMWARE_TEST)
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <stdio.h>
#include "HTSeeker.h"
#endif

constexpr int MOTOR_PWM = 150;
constexpr int ROTATE_DIR = +1;
constexpr float HEADING_OFFSET_DEG = 0.0f;
constexpr float HEADING_KP = 1.8f;
constexpr float HEADING_KD = 0.25f;
constexpr float MAX_ROTATION_PWM = 45.0f;
constexpr uint32_t BALL_HOLD_MS = 150;
constexpr uint32_t SENSOR_GRACE_MS = 250;
constexpr uint32_t CONTROL_GAP_MS = 250;
constexpr float BALL_FILTER_SECONDS = 0.06f;
constexpr float CENTER_ENTER = 0.18f;
constexpr float CENTER_EXIT = 0.35f;

float limitValue(float value, float low, float high) {
  return value < low ? low : value > high ? high : value;
}

float angleError(float target, float heading) {
  float error = target - heading;
  while (error > 180.0f) error -= 360.0f;
  while (error < -180.0f) error += 360.0f;
  return error;
}

float wrapHeading(float heading) {
  while (heading >= 360.0f) heading -= 360.0f;
  while (heading < 0.0f) heading += 360.0f;
  return heading;
}

float frontBearing(const uint8_t *raw) {
  float total = float(raw[2]) + raw[3] + raw[4];
  return total > 0 ? 2.0f * (float(raw[4]) - raw[2]) / total : 0;
}

float medianThree(float a, float b, float c) {
  return a + b + c - fminf(a, fminf(b, c)) - fmaxf(a, fmaxf(b, c));
}

bool decodeHeading(uint8_t low, uint8_t high, float &heading) {
  unsigned raw = unsigned(low) | (unsigned(high) << 8);
  if (raw > 5760) return false;
  heading = wrapHeading(raw / 16.0f);
  return true;
}

class StartupCapture {
 public:
  float target = 0;
  bool ready = false;

  void update(bool valid, unsigned gyroCalibration, float heading, uint32_t now) {
    if (!valid || gyroCalibration != 3) {
      samples = 0;
      ready = false;
      return;
    }
    if (samples) {
      uint32_t elapsed = now - previousTime;
      float change = fabsf(angleError(heading, previousHeading));
      if (elapsed > 60 || change > 0.125f + 2.0f * elapsed / 1000.0f ||
          fabsf(angleError(heading, reference)) > 1.0f) {
        samples = 0;
        ready = false;
      }
    }
    if (!samples) {
      reference = heading;
      sum = 0;
      started = now;
    }
    sum += angleError(heading, reference);
    ++samples;
    previousHeading = heading;
    previousTime = now;
    ready = samples >= 20 && now - started >= 1000;
    target = wrapHeading(reference + sum / samples + HEADING_OFFSET_DEG);
  }

 private:
  uint32_t samples = 0;
  uint32_t started = 0;
  uint32_t previousTime = 0;
  float reference = 0;
  float previousHeading = 0;
  float sum = 0;
};

class HeadingController {
 public:
  float target = 0;
  float rate = 0;
  float output = 0;

  void reset(float heading, float capturedTarget, uint32_t now) {
    target = capturedTarget;
    previousHeading = heading;
    previousTime = now;
    rate = 0;
    output = 0;
  }

  void update(float heading, uint32_t now) {
    uint32_t elapsed = now - previousTime;
    if (!elapsed) return;
    float dt = elapsed / 1000.0f;
    float measuredRate = angleError(heading, previousHeading) / dt;
    previousHeading = heading;
    previousTime = now;
    rate += dt / (0.08f + dt) * (measuredRate - rate);
    float error = angleError(target, heading);
    float positionError = copysignf(fmaxf(fabsf(error) - 1.5f, 0), error);
    output = limitValue(HEADING_KP * positionError - HEADING_KD * rate,
                        -MAX_ROTATION_PWM, MAX_ROTATION_PWM);
    if (fabsf(error) <= 1.5f && fabsf(rate) < 4.0f) output = 0;
  }

 private:
  float previousHeading = 0;
  uint32_t previousTime = 0;
};

class BallController {
 public:
  float forward = -MOTOR_PWM;
  float side = 0;
  float bearing = 0;
  bool holding = false;
  bool centered = false;

  void update(const uint8_t *raw, uint32_t now) {
    unsigned direction = raw[0];
    unsigned strength = 0;
    for (unsigned i = 2; i <= 4; ++i) strength += raw[i];
    bool front = direction >= 3 && direction <= 7 && strength > 0;
    if (!front) {
      acquiring = false;
      holding = tracking && now - lastFront <= BALL_HOLD_MS;
      if (holding) return;
      tracking = false;
      centered = false;
      forward = -MOTOR_PWM;
      side = 0;
      return;
    }

    float measuredBearing = frontBearing(raw);
    if (!tracking) {
      if (!acquiring || now - candidateTime > 60 ||
          fabsf(measuredBearing - candidateBearing) > 0.5f) {
        candidateBearing = measuredBearing;
        candidateTime = now;
        acquiring = true;
        holding = false;
        return;
      }
      bearing = (candidateBearing + measuredBearing) * 0.5f;
      olderBearing = candidateBearing;
      previousBearing = measuredBearing;
      acquiring = false;
      centered = fabsf(bearing) <= CENTER_ENTER;
    } else {
      float filteredMeasurement = medianThree(measuredBearing, previousBearing, olderBearing);
      olderBearing = previousBearing;
      previousBearing = measuredBearing;
      float dt = fminf((now - lastFront) / 1000.0f, 0.03f);
      bearing += dt / (BALL_FILTER_SECONDS + dt) * (filteredMeasurement - bearing);
    }
    tracking = true;
    holding = false;
    lastFront = now;
    float magnitude = fabsf(bearing);
    if (magnitude <= CENTER_ENTER) centered = true;
    else if (magnitude >= CENTER_EXIT) centered = false;
    float sideFraction = centered ? 0 : limitValue((magnitude - CENTER_ENTER) / 1.32f, 0, 1);
    forward = MOTOR_PWM * (1.0f - sideFraction);
    side = copysignf(MOTOR_PWM * sideFraction, bearing);
  }

 private:
  bool tracking = false;
  uint32_t lastFront = 0;
  float previousBearing = 0;
  float olderBearing = 0;
  bool acquiring = false;
  uint32_t candidateTime = 0;
  float candidateBearing = 0;
};

class SensorFreshness {
 public:
  void accept(uint32_t now) {
    lastGood = now;
    seen = true;
  }

  bool fresh(uint32_t now) const {
    return seen && now - lastGood <= SENSOR_GRACE_MS;
  }

 private:
  bool seen = false;
  uint32_t lastGood = 0;
};

float motorDemand(unsigned motor, float forward, float side, float rotation) {
  const int direction[] = {-1, -1, +1, +1};
  const int strafe[] = {+1, -1, +1, -1};
  const int turn[] = {-1, -1, +1, +1};
  return direction[motor] * (forward + side * strafe[motor] + rotation * turn[motor]);
}

float slewMotor(float current, float demand, float dt) {
  if (current * demand < 0) demand = 0;
  float speed = fabsf(demand) < fabsf(current) ? 2200.0f : 800.0f;
  return current + limitValue(demand - current, -speed * dt, speed * dt);
}

#ifndef SMOOTH_CONTROL_TEST
constexpr uint8_t A_PIN[] = {8, 10, 12, 14};
constexpr uint8_t B_PIN[] = {9, 11, 13, 15};
constexpr bool USE_EXTERNAL_CRYSTAL = true;
constexpr uint32_t IR_READ_MS = 30;
constexpr uint32_t IMU_READ_MS = 20;
constexpr uint32_t MOTOR_TICK_MS = 10;

Adafruit_BNO055 bno(55, 0x28, &Wire);
StartupCapture startup;
HeadingController headingControl;
BallController ballControl;
SensorFreshness imuFreshness;
SensorFreshness irFreshness;
bool bnoReady = false;
bool irReady = false;
bool running = false;
bool faulted = false;
float heading = 0;
float motorOutput[4] = {};
uint8_t gyroCalibration = 0;
uint8_t accelCalibration = 0;
uint8_t irDirection = 0;
uint8_t irStrengths[5] = {};
uint32_t lastInit = 0;
uint32_t lastImuPoll = 0;
uint32_t lastIrPoll = 0;
uint32_t lastMotorTick = 0;
uint32_t lastPrint = 0;
const char *imuReason = "bno_wait";
const char *irReason = "ir_wait";
const char *faultReason = "none";

bool readRegisters(TwoWire &bus, uint8_t address, uint8_t reg,
                   uint8_t *data, size_t count) {
  bus.beginTransmission(address);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) return false;
  if (bus.requestFrom(address, count) != count) {
    while (bus.available()) bus.read();
    return false;
  }
  for (size_t i = 0; i < count; ++i) data[i] = bus.read();
  return true;
}

void drive(unsigned motor, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    analogWrite(B_PIN[motor], 0);
    analogWrite(A_PIN[motor], pwm);
  } else {
    analogWrite(A_PIN[motor], 0);
    analogWrite(B_PIN[motor], -pwm);
  }
}

void stopAll() {
  for (unsigned motor = 0; motor < 4; ++motor) {
    motorOutput[motor] = 0;
    drive(motor, 0);
  }
}

void latchFault(const char *reason) {
  faultReason = reason;
  faulted = true;
  running = false;
  stopAll();
}

void initializeSensors() {
  if (!bnoReady) {
    bnoReady = bno.begin(OPERATION_MODE_IMUPLUS);
    Wire.setClock(50000);
    if (bnoReady) bno.setExtCrystalUse(USE_EXTERNAL_CRYSTAL);
  }
  if (!irReady) {
    HTSeekerV2::Initialize(AC, Wire1);
    uint8_t mode = 255;
    irReady = HTSeekerV2::Verify() &&
              readRegisters(Wire1, 0x08, 0x41, &mode, 1) && mode == 0;
  }
}

void pollImu() {
  uint8_t euler[2];
  uint8_t status[9];
  float sampleHeading = 0;
  bool valid = readRegisters(Wire, 0x28, 0x1a, euler, sizeof(euler)) &&
               readRegisters(Wire, 0x28, 0x35, status, sizeof(status));
  imuReason = "bno_read";
  if (valid) {
    valid = false;
    gyroCalibration = (status[0] >> 4) & 3;
    accelCalibration = (status[0] >> 2) & 3;
    if (status[8] != OPERATION_MODE_IMUPLUS) imuReason = "bno_mode";
    else if (status[5] != 0) imuReason = "bno_error";
    else if ((status[1] & 0x0d) != 0x0d) imuReason = "bno_selftest";
    else if (status[4] != 5) imuReason = "bno_fusion";
    else if (!decodeHeading(euler[0], euler[1], sampleHeading)) imuReason = "bno_heading";
    else {
      imuReason = "ok";
      valid = true;
    }
  }
  uint32_t now = millis();
  if (!running) startup.update(valid, gyroCalibration, sampleHeading, now);
  if (!valid) return;
  heading = sampleHeading;
  imuFreshness.accept(now);
  if (running) headingControl.update(heading, now);
}

void pollIr() {
  uint8_t raw[6];
  if (!readRegisters(Wire1, 0x08, 0x49, raw, sizeof(raw))) {
    irReason = "ir_read";
    return;
  }
  if (raw[0] > 9) {
    irReason = "ir_direction";
    return;
  }
  uint32_t now = millis();
  irReason = "ok";
  irDirection = raw[0];
  for (unsigned i = 0; i < 5; ++i) irStrengths[i] = raw[i + 1];
  irFreshness.accept(now);
  ballControl.update(raw, now);
}

void printStatus() {
  if (!Serial) return;
  char line[224];
  int length = snprintf(line, sizeof(line),
      "run=%u fault=%s bno=%s ir=%s gyro=%u accel=%u ready=%u "
      "head=%.2f target=%.2f dir=%u hold=%u move=%.0f,%.0f "
      "rot=%.0f pwm=%.0f,%.0f,%.0f,%.0f\n",
      unsigned(running), faultReason, imuReason, irReason,
      unsigned(gyroCalibration), unsigned(accelCalibration), unsigned(startup.ready),
      double(heading), double(headingControl.target), unsigned(irDirection),
      unsigned(ballControl.holding), double(ballControl.forward), double(ballControl.side),
      double(ROTATE_DIR * headingControl.output), double(motorOutput[0]),
      double(motorOutput[1]), double(motorOutput[2]), double(motorOutput[3]));
  if (length > 0 && length < int(sizeof(line)) && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t *>(line), size_t(length));
  }
  length = snprintf(line, sizeof(line),
      "ball dir=%u raw=%u,%u,%u,%u,%u bearing=%.3f center=%u hold=%u\n",
      unsigned(irDirection), unsigned(irStrengths[0]), unsigned(irStrengths[1]),
      unsigned(irStrengths[2]), unsigned(irStrengths[3]), unsigned(irStrengths[4]),
      double(ballControl.bearing), unsigned(ballControl.centered), unsigned(ballControl.holding));
  if (length > 0 && length < int(sizeof(line)) && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t *>(line), size_t(length));
  }
}

void setup() {
  analogWriteResolution(8);
  for (unsigned motor = 0; motor < 4; ++motor) {
    pinMode(A_PIN[motor], OUTPUT);
    pinMode(B_PIN[motor], OUTPUT);
  }
  stopAll();
  Serial.begin(115200);
  Wire.setSDA(16);
  Wire.setSCL(17);
  Wire.begin();
  Wire.setClock(50000);
  Wire.setTimeout(10);
  Wire1.setSDA(26);
  Wire1.setSCL(27);
  Wire1.begin();
  Wire1.setClock(100000);
  Wire1.setTimeout(10);
  lastInit = lastMotorTick = millis();
}

void loop() {
  uint32_t now = millis();
  if (faulted) {
    if (now - lastPrint >= 200) {
      lastPrint = now;
      printStatus();
    }
    return;
  }
  if (!bnoReady || !irReady) {
    if (now - lastInit >= 1500) {
      initializeSensors();
      lastInit = lastMotorTick = millis();
    }
    if (now - lastPrint >= 200) {
      lastPrint = now;
      printStatus();
    }
    return;
  }
  if (running && now - lastMotorTick > CONTROL_GAP_MS) {
    latchFault("control_gap");
    return;
  }
  if (now - lastImuPoll >= IMU_READ_MS) {
    lastImuPoll = now;
    pollImu();
  }
  if (now - lastIrPoll >= IR_READ_MS) {
    lastIrPoll = now;
    pollIr();
  }
  now = millis();
  if (running && !imuFreshness.fresh(now)) latchFault(imuReason);
  else if (running && !irFreshness.fresh(now)) latchFault(irReason);
  if (!running && !faulted && startup.ready && imuFreshness.fresh(now) &&
      irFreshness.fresh(now)) {
    headingControl.reset(heading, startup.target, now);
    lastMotorTick = now;
    running = true;
  }
  uint32_t elapsed = now - lastMotorTick;
  if (running && elapsed >= MOTOR_TICK_MS) {
    if (elapsed > CONTROL_GAP_MS) {
      latchFault("control_gap");
      return;
    }
    lastMotorTick = now;
    float dt = fminf(elapsed / 1000.0f, 0.02f);
    for (unsigned motor = 0; motor < 4; ++motor) {
      float demand = motorDemand(motor, ballControl.forward, ballControl.side,
                                  ROTATE_DIR * headingControl.output);
      motorOutput[motor] = slewMotor(motorOutput[motor], demand, dt);
      drive(motor, int(lroundf(motorOutput[motor])));
    }
  }
  if (now - lastPrint >= 200) {
    lastPrint = now;
    printStatus();
  }
}
#endif
