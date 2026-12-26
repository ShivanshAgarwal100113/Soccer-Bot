#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>

// ===== TUNING =====
const int SPEED = 200;

// travel direction in degrees: 0 = front, + = right, - = left
float FWD_ANGLE  = -8.0;
float BACK_ANGLE = 180.0;

float KP = 3.5;
float KD = 0.15;
const int MAX_TURN = 80;
const int TURN_SIGN = 1;   // -1 if it turns away from heading

const unsigned long MOVE_MS = 1500;
const unsigned long PAUSE_MS = 900;

// Motor order: FR, BR, FL, BL
const int PIN_A[4] = {8, 10, 12, 14};
const int PIN_B[4] = {9, 11, 13, 15};

Adafruit_BNO055 bno(55, 0x28, &Wire);
float target = 0;

void setMotor(int i, int v) {
  v = constrain(v, -255, 255);
  analogWrite(PIN_A[i], v > 0 ? v : 0);
  analogWrite(PIN_B[i], v < 0 ? -v : 0);
}

void stopAll() {
  for (int i = 0; i < 4; i++) setMotor(i, 0);
}

void driveAngle(float angleDeg, float speed, int turn) {
  float rad = angleDeg * DEG_TO_RAD;
  float f = cos(rad) * speed;   // forward part
  float x = sin(rad) * speed;   // sideways part, + = right

  float w[4] = {f - x + turn, f + x + turn, f + x - turn, f - x - turn};

  // keep the ratio between wheels if one goes past 255
  float biggest = 255;
  for (int i = 0; i < 4; i++) biggest = max(biggest, (float)fabs(w[i]));
  for (int i = 0; i < 4; i++) setMotor(i, (int)(w[i] * 255 / biggest));
}

float heading() {
  sensors_event_t e;
  bno.getEvent(&e);
  return e.orientation.x;
}

float getError() {
  float err = heading() - target;
  if (err > 180) err -= 360;
  if (err < -180) err += 360;
  return err;
}

void run(float travelAngle) {
  float previousError = getError(), derivative = 0;
  unsigned long start = millis(), last = start;

  while (millis() - start < MOVE_MS) {
    unsigned long now = millis();
    if (now - last < 10) continue;
    float dt = (now - last) / 1000.0;
    last = now;

    float err = getError();
    derivative = 0.7 * derivative + 0.3 * ((err - previousError) / dt);
    previousError = err;

    int turn = constrain((int)(KP * err + KD * derivative), -MAX_TURN, MAX_TURN) * TURN_SIGN;
    if (fabs(err) < 1.0) turn = 0;

    // subtracting err keeps the path straight even while the bot is turned
    driveAngle(travelAngle - err, SPEED, turn);
  }
  stopAll();
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_A[i], OUTPUT);
    pinMode(PIN_B[i], OUTPUT);
  }
  stopAll();

  Wire.setSDA(16);
  Wire.setSCL(17);
  Wire.begin();
  Wire.setClock(100000);

  while (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("BNO055 not found");
    delay(500);
  }
  delay(2000);
  target = heading();
}

void loop() {
  run(FWD_ANGLE);
  delay(PAUSE_MS);
  run(BACK_ANGLE);
  delay(PAUSE_MS);
}
