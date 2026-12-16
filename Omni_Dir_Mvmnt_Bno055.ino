// X-drive with BNO055 heading hold - Cytron MOTION 2350 Pro
// forward -> backward -> strafe right -> strafe left
// Motors: M1 FR, M2 BR, M3 FL, M4 BL
// BNO055: SDA = GP28, SCL = GP29
// Libraries: "Adafruit BNO055" and "Adafruit Unified Sensor"

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

const int MOTOR_PWM  = 255;   // full speed
const int STRAFE_PWM = 255;   // full speed
const int MOVE_TIME  = 10000; // ms (10 s per move)
const int STOP_TIME  = 700;   // ms
const int RAMP_TIME  = 250;   // ms, soft start to reduce wheel slip

// ---- tuning ----
float KP = 3.0;              // PWM per degree of heading error
float KD = 0.3;              // PWM per deg/s of rotation (damping)
const int MAX_CORR = 80;
const int MIN_TURN = 60;     // smallest PWM that turns the bot when it is stopped
const float DEADBAND = 2.0;  // degrees of error ignored when stopped
const int YAW_SIGN = 1;      // set to -1 if the bot spins instead of correcting
// per-motor trim, order M1, M2, M3, M4 (lower a faster motor, e.g. 0.95)
const float TRIM[4] = {1.00, 1.00, 1.00, 1.00};

// order: M1, M2, M3, M4
const int pinA[4] = {8, 10, 12, 14};
const int pinB[4] = {9, 11, 13, 15};
const int FR = 0, BR = 1, FL = 2, BL = 3;   // M1, M2, M3, M4

Adafruit_BNO055 bno(55, 0x28, &Wire);  // use 0x29 if ADR is pulled high
float targetHeading = 0;

// This board is PWM/PWM: PWM one pin, hold the other LOW
void setMotor(int m, int speed) {
  speed = constrain((int)(speed * TRIM[m]), -255, 255);
  analogWrite(pinA[m], speed > 0 ?  speed : 0);
  analogWrite(pinB[m], speed < 0 ? -speed : 0);
}

void drive(int fl, int fr, int bl, int br) {
  setMotor(FL, fl);
  setMotor(FR, fr);
  setMotor(BL, bl);
  setMotor(BR, br);
}

void stopAll() { drive(0, 0, 0, 0); }

float readHeading() {
  return bno.getVector(Adafruit_BNO055::VECTOR_EULER).x();  // 0..360, clockwise +
}

float wrap180(float a) {
  while (a > 180)  a -= 360;
  while (a < -180) a += 360;
  return a;
}

// fwd: +forward / -backward, side: +right / -left
void moveStraight(int fwd, int side, unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    float ramp = min(1.0f, (millis() - start) / (float)RAMP_TIME);

    float error = wrap180(targetHeading - readHeading()) * YAW_SIGN;
    float rate  = -bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE).z() * YAW_SIGN;
    int c = constrain((int)(KP * error - KD * rate), -MAX_CORR, MAX_CORR);  // + = turn right

    // when holding still, ignore tiny errors and give enough power to actually move
    if (fwd == 0 && side == 0) {
      if (fabs(error) < DEADBAND) c = 0;
      else if (abs(c) < MIN_TURN) c = error > 0 ? MIN_TURN : -MIN_TURN;
    }

    int f = fwd * ramp;
    int s = side * ramp;

    int fl = f + s + c;
    int fr = f - s - c;
    int bl = f - s + c;
    int br = f + s - c;

    // scale all four together if any exceeds 255, so the correction is not clipped
    int peak = max(max(abs(fl), abs(fr)), max(abs(bl), abs(br)));
    if (peak > 255) {
      fl = fl * 255 / peak;
      fr = fr * 255 / peak;
      bl = bl * 255 / peak;
      br = br * 255 / peak;
    }

    drive(fl, fr, bl, br);
    delay(10);
  }
  stopAll();
}

void setup() {
  analogWriteFreq(20000);
  analogWriteRange(255);
  for (int i = 0; i < 4; i++) {
    pinMode(pinA[i], OUTPUT);
    pinMode(pinB[i], OUTPUT);
  }
  stopAll();

  Serial.begin(115200);

  Wire.setSDA(28);
  Wire.setSCL(29);
  Wire.begin();

  delay(1000);  // BNO055 boot time

  // IMUPLUS = gyro + accel only, so motor magnets don't disturb the heading
  while (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("BNO055 not found - check wiring/address");
    delay(1000);
  }
  bno.setExtCrystalUse(true);

  Serial.println("Place bot on floor and keep it still...");
  delay(3000);
  targetHeading = readHeading();
}

// stay in place and keep correcting the heading
void hold(unsigned long duration) { moveStraight(0, 0, duration); }

void loop() {
  Serial.println("FORWARD");
  moveStraight(MOTOR_PWM, 0, MOVE_TIME);    hold(STOP_TIME);

  Serial.println("BACKWARD");
  moveStraight(-MOTOR_PWM, 0, MOVE_TIME);   hold(STOP_TIME);

  Serial.println("STRAFE RIGHT");
  moveStraight(0, STRAFE_PWM, MOVE_TIME);   hold(STOP_TIME);

  Serial.println("STRAFE LEFT");
  moveStraight(0, -STRAFE_PWM, MOVE_TIME);  hold(STOP_TIME * 3);
}