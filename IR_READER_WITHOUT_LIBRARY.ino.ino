// HiTechnic IR Seeker V2 reader - Cytron MOTION 2350 Pro
// I2C: SDA = GP16, SCL = GP17 (Wire). Serial Monitor: 115200 baud.
// No library needed: this reads the sensor's registers directly.
//
// Direction: 0 = no signal, 1..9 = where the IR source is (5 = straight ahead,
//            1 = far left ... 9 = far right).
// Strength:  0..255 for each of the 5 internal sensors.

#include <Wire.h>

const uint8_t SEEKER_ADDR = 0x08;   // 7-bit address (0x10 in 8-bit form)
const bool    USE_AC      = true;   // true = modulated IR (IR ball), false = unmodulated (DC)

// register map (HiTechnic IRSeeker V2)
const uint8_t REG_MANUFACTURER = 0x08;   // "HiTechnc"
const uint8_t REG_SENSOR_TYPE  = 0x10;   // "NewIRDir"
const uint8_t REG_DC_DIR       = 0x41;   // DC direction, then 5 DC strengths
const uint8_t REG_AC_DIR       = 0x49;   // AC direction, then 5 AC strengths

// read n bytes starting at a register; returns false if the sensor did not answer
bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(SEEKER_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(SEEKER_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void printText(const char *label, uint8_t reg) {
  uint8_t b[8];
  Serial.print(label);
  if (!readRegs(reg, b, 8)) { Serial.println("no answer"); return; }
  for (uint8_t i = 0; i < 8; i++) Serial.print((char)b[i]);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.setSDA(28);
  Wire.setSCL(29);
  Wire.begin();
  Wire.setClock(100000);

  Wire.beginTransmission(SEEKER_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("No device at 0x08 - check SDA/SCL on GP16/GP17, power and ground");
  }
  printText("Manufacturer (expect HiTechnc): ", REG_MANUFACTURER);
  printText("Sensor type  (expect NewIRDir): ", REG_SENSOR_TYPE);
  Serial.print("Mode: "); Serial.println(USE_AC ? "AC" : "DC");
}

void loop() {
  uint8_t d[6];
  if (!readRegs(USE_AC ? REG_AC_DIR : REG_DC_DIR, d, 6)) {
    Serial.println("Seeker not answering");
    delay(500);
    return;
  }
  Serial.print("Direction: "); Serial.print(d[0]);
  Serial.print("  Strengths 1-5: ");
  for (uint8_t i = 1; i < 6; i++) { Serial.print(d[i]); Serial.print(i < 5 ? " " : ""); }
  Serial.println();
  delay(100);
}