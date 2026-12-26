// BNO055 + IR Seeker: SDA 16 / SCL 17 (Wire)
// TCS sensors via HW-617 mux: SDA 26 / SCL 27 (Wire1)
// Serial Monitor: 115200

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_TCS34725.h>

const uint8_t SEEKER_ADDR = 0x08;
const uint8_t REG_AC_DIR  = 0x49;
const uint8_t MUX_ADDR    = 0x70;
const uint8_t CH[4]       = {7, 0, 6, 1};
const char *NAME[4]       = {"LEFT", "RIGHT", "BACK", "BALL"};

Adafruit_BNO055 bno(55, 0x28, &Wire);
Adafruit_TCS34725 tcs(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
bool bnoOk = false;
bool tcsOk[4];

bool muxSelect(uint8_t ch) {
  Wire1.beginTransmission(MUX_ADDR);
  Wire1.write(1 << ch);
  return Wire1.endTransmission() == 0;
}

bool readSeeker(uint8_t *buf) {
  Wire.beginTransmission(SEEKER_ADDR);
  Wire.write(REG_AC_DIR);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(SEEKER_ADDR, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 6; i++) buf[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(3000);

  Wire.setSDA(16);
  Wire.setSCL(17);
  Wire.begin();

  Wire1.setSDA(26);
  Wire1.setSCL(27);
  Wire1.begin();

  bnoOk = bno.begin(OPERATION_MODE_IMUPLUS);
  Wire.setClock(100000);   // IR seeker needs a slow bus

  for (int i = 0; i < 4; i++)
    tcsOk[i] = muxSelect(CH[i]) && tcs.begin(TCS34725_ADDRESS, &Wire1);
}

void loop() {
  Serial.print("Heading: ");
  if (bnoOk) {
    sensors_event_t e;
    bno.getEvent(&e);
    Serial.print(e.orientation.x, 1);
  } else {
    Serial.print("not found");
  }

  uint8_t d[6];
  Serial.print("  IR: ");
  if (readSeeker(d)) {
    Serial.print(d[0]);
    Serial.print(" str:");
    for (int i = 1; i < 6; i++) { Serial.print(' '); Serial.print(d[i]); }
  } else {
    Serial.print("not found");
  }

  for (int i = 0; i < 4; i++) {
    Serial.print("  "); Serial.print(NAME[i]); Serial.print(": ");
    if (tcsOk[i] && muxSelect(CH[i])) {
      uint16_t r, g, b, c;
      tcs.getRawData(&r, &g, &b, &c);
      Serial.print(c);
    } else {
      Serial.print("not found");
    }
  }
  Serial.println();
  delay(50);
}
