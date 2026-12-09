#include <Wire.h>
#include <Adafruit_BNO055.h>
#include "HTSeeker.h"

#define N 4
// Index: 0=M1(BR) 1=M2(FR) 2=M3(FL) 3=M4(BL)

const uint8_t A_PIN[N] = { 8, 10, 12, 14 };
const uint8_t B_PIN[N] = { 9, 11, 13, 15 };

// BNO055 on Wire (I2C0)
#define SDA_PIN 16
#define SCL_PIN 17
// IR seeker on Wire1 (I2C1)
#define IR_SDA_PIN 26
#define IR_SCL_PIN 27

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);

// ================= SETTINGS =================
// Speed follows IR strength: weak (far) = fast, strong (close) = slow.
const int FAST_PWM = 200;             // ball far, or no ball
const int SLOW_PWM = 100;             // ball close
const int FAR_STRENGTH = 40;          // at or below this the bot runs at FAST_PWM
const int CLOSE_STRENGTH = 100;       // at or above this the bot runs at SLOW_PWM

const float HEADING_DEADBAND = 2.0;   // ignore errors smaller than this
const float HEADING_KP = 2.0;         // correction PWM per degree of error
const float HEADING_KD = 0.2;         // damping per deg/s of turn rate; raise if it overshoots
const int CORRECT_PWM = 80;           // max correction PWM
const float ROT_RAMP = 600.0;         // how fast the correction can change, PWM per second
const int ROTATE_DIR = +1;            // flip to -1 if it turns the wrong way when correcting

const unsigned long IR_READ_MS = 30;  // how often the IR seeker is read
const unsigned long IMU_READ_MS = 20; // how often the BNO055 is read
// ============================================

const int8_t DIR_SIGN[N]    = {-1, -1, +1, +1};
const int8_t STRAFE_SIGN[N] = {+1, -1, +1, -1};
const int8_t ROT_SIGN[N]    = {-1, -1, +1, +1};

int irDir = 0;
int irStrength = 0;
float smoothStrength = 0;
unsigned long lastIR = 0;

float targetHeading = 0;
float heading = 0;
float turnRate = 0;
float rotSmooth = 0;
int rot = 0;
int correctDirection = 0;
unsigned long lastIMU = 0;
unsigned long lastGoodIMU = 0;
unsigned long lastIMURestart = 0;

void drive(int i, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    analogWrite(B_PIN[i], 0);
    analogWrite(A_PIN[i], speed);
  } else {
    analogWrite(A_PIN[i], 0);
    analogWrite(B_PIN[i], -speed);
  }
}

void stopAll() {
  for (int i = 0; i < N; i++) drive(i, 0);
}

// fwd: +1 forward, -1 backward. side: +1 right, -1 left. rot: rotation PWM
void mix(int fwd, int side, int speed, int rot) {
  for (int i = 0; i < N; i++) {
    int move = speed * (fwd + side * STRAFE_SIGN[i]);
    drive(i, DIR_SIGN[i] * (move + rot * ROT_SIGN[i]));
  }
}

float angleError(float to, float from) {
  float e = to - from;
  while (e > 180) e -= 360;
  while (e < -180) e += 360;
  return e;
}

int speedForStrength(float strength) {
  if (strength <= FAR_STRENGTH) return FAST_PWM;
  if (strength >= CLOSE_STRENGTH) return SLOW_PWM;
  float t = (strength - FAR_STRENGTH) / float(CLOSE_STRENGTH - FAR_STRENGTH);
  return FAST_PWM + t * (SLOW_PWM - FAST_PWM);
}

bool readRegister(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(0x28);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x28, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; i++) data[i] = Wire.read();
  return true;
}

// False on a failed read, or when the BNO055 has reset out of IMUPLUS mode.
bool readHeading(float &out) {
  uint8_t data[2];
  uint8_t mode;
  if (!readRegister(0x3D, &mode, 1) || (mode & 0x0F) != OPERATION_MODE_IMUPLUS) return false;
  if (!readRegister(0x1A, data, 2)) return false;
  unsigned raw = data[0] | (data[1] << 8);
  if (raw > 5760) return false;
  out = raw / 16.0;
  return true;
}

void startIMU() {
  bno.begin(OPERATION_MODE_IMUPLUS);
  Wire.setClock(50000);
  bno.setExtCrystalUse(true);
}

// After a restart the BNO055 calls its current direction 0, so move the target with it.
void restartIMU() {
  startIMU();
  delay(50);
  float now;
  if (readHeading(now)) {
    targetHeading = fmod(targetHeading - heading + now + 720.0, 360.0);
    heading = now;
  }
  Serial.printf("BNO055 restarted, target now %.1f\n", targetHeading);
}

void updateHeadingCorrection() {
  unsigned long now = millis();
  if (now - lastIMU < IMU_READ_MS) return;
  float dt = min(now - lastIMU, 100UL) / 1000.0;
  lastIMU = now;

  float sample;
  if (!readHeading(sample)) {
    if (now - lastGoodIMU > 200 && now - lastIMURestart > 1000) {
      lastIMURestart = now;
      restartIMU();
    }
    return;  // keep the last correction
  }
  lastGoodIMU = now;

  float measuredRate = angleError(sample, heading) / dt;
  turnRate += dt / (0.08 + dt) * (measuredRate - turnRate);
  heading = sample;

  float err = angleError(targetHeading, heading);
  float absErr = fabs(err);

  // Near 180 the sign of err flips back and forth; keep turning the same way.
  if (absErr < 90 || correctDirection == 0) correctDirection = err > 0 ? 1 : -1;
  if (absErr >= 90) err = correctDirection * absErr;

  float target = 0;
  if (absErr > HEADING_DEADBAND || fabs(turnRate) > 4.0) {
    float pErr = err - copysignf(min(absErr, HEADING_DEADBAND), err);
    target = constrain(HEADING_KP * pErr - HEADING_KD * turnRate, -CORRECT_PWM, CORRECT_PWM);
  }

  float step = ROT_RAMP * dt;
  rotSmooth += constrain(target - rotSmooth, -step, step);
  rot = ROTATE_DIR * int(lroundf(rotSmooth));
}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < N; i++) {
    pinMode(A_PIN[i], OUTPUT);
    pinMode(B_PIN[i], OUTPUT);
  }
  stopAll();

  // BNO055: IMUPLUS ignores the magnetometer, which the motors disturb.
  Wire.setSDA(SDA_PIN);
  Wire.setSCL(SCL_PIN);
  Wire.begin();
  Wire.setTimeout(10);
  while (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("BNO055 not found. Check wiring and address.");
    delay(500);
  }
  Wire.setClock(50000);
  bno.setExtCrystalUse(true);

  // IR seeker
  Wire1.setSDA(IR_SDA_PIN);
  Wire1.setSCL(IR_SCL_PIN);
  Wire1.begin();
  Wire1.setClock(100000);
  Wire1.setTimeout(10);

  HTSeekerV2::Initialize(AC, Wire1);  // AC = IR ball, DC = unmodulated
  if (HTSeekerV2::Verify()) Serial.println("IRSeeker V2 found");
  else Serial.println("IRSeeker V2 NOT found - check wiring / pull-ups");

  // The gyro only calibrates while still; uncalibrated, the heading drifts.
  Serial.println("Calibrating gyro. Keep the robot still, facing the goal.");
  uint8_t gyro = 0;
  while (gyro < 3) {
    delay(10);
    bno.getCalibration(nullptr, &gyro, nullptr, nullptr);
  }
  delay(500);
  while (!readHeading(targetHeading)) delay(10);
  heading = targetHeading;
  lastGoodIMU = millis();

  Serial.printf("Running, holding heading %.1f\n", targetHeading);
}

void loop() {
  if (millis() - lastIR >= IR_READ_MS) {
    lastIR = millis();
    IR_Result r = HTSeekerV2::Read();
    irDir = r.Dir;
    irStrength = r.Strength;
    smoothStrength += 0.3 * (irStrength - smoothStrength);
  }

  updateHeadingCorrection();

  int speed = irDir == 0 ? FAST_PWM : speedForStrength(smoothStrength);

  switch (irDir) {
    case 3:
    case 4:  mix( 0, -1, speed, rot); break;  // strafe left
    case 6:
    case 7:  mix( 0, +1, speed, rot); break;  // strafe right
    case 5:  mix(+1,  0, speed, rot); break;  // forward
    default: mix(-1,  0, speed, rot); break;  // backward (everything else)
  }

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.printf("dir=%d str=%d smooth=%.0f speed=%d | head=%.1f target=%.1f rate=%.0f rot=%d\n",
                  irDir, irStrength, smoothStrength, speed, heading, targetHeading, turnRate, rot);
  }

  delay(10);
}
