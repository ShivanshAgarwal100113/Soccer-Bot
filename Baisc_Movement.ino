// Cytron Motion 2350 Pro, 4 wheel X omni
// A HIGH (PWM) = wheel forward

const int FR_A = 8,  FR_B = 9;   // M1 front right
const int BR_A = 10, BR_B = 11;  // M2 back right
const int FL_A = 12, FL_B = 13;  // M3 front left
const int BL_A = 14, BL_B = 15;  // M4 back left

const int MOTOR_PWM  = 190;  // forward / backward speed (0-255)
const int STRAFE_PWM = 150;  // left / right speed (0-255)

const int MOVE_MS  = 1500;
const int PAUSE_MS = 700;

// speed: -255 to 255, positive = forward
void setMotor(int pinA, int pinB, int speed) {
  speed = constrain(speed, -255, 255);
  analogWrite(pinA, speed > 0 ? speed : 0);
  analogWrite(pinB, speed < 0 ? -speed : 0);
}

void drive(int fr, int br, int fl, int bl) {
  setMotor(FR_A, FR_B, fr);
  setMotor(BR_A, BR_B, br);
  setMotor(FL_A, FL_B, fl);
  setMotor(BL_A, BL_B, bl);
}

void stopMotors()  { drive(0, 0, 0, 0); }
void moveForward() { drive( MOTOR_PWM,  MOTOR_PWM,  MOTOR_PWM,  MOTOR_PWM); }
void moveBack()    { drive(-MOTOR_PWM, -MOTOR_PWM, -MOTOR_PWM, -MOTOR_PWM); }

//                          FR           BR           FL           BL
void strafeLeft()  { drive( STRAFE_PWM, -STRAFE_PWM, -STRAFE_PWM,  STRAFE_PWM); }
void strafeRight() { drive(-STRAFE_PWM,  STRAFE_PWM,  STRAFE_PWM, -STRAFE_PWM); }

void runFor(void (*move)()) {
  move();
  delay(MOVE_MS);
  stopMotors();
  delay(PAUSE_MS);
}

void setup() {
  int pins[] = {FR_A, FR_B, BR_A, BR_B, FL_A, FL_B, BL_A, BL_B};
  for (int p : pins) pinMode(p, OUTPUT);
  stopMotors();
  delay(2000);  // time to put the bot down
}

void loop() {
  runFor(moveForward);
  runFor(moveBack);
  runFor(strafeLeft);
  runFor(strafeRight);
}
