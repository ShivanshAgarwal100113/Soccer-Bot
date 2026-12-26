// TCS34725 clear values through HW-617 - SDA = GP26, SCL = GP27, Serial 115200
#include <Wire.h>
#include <Adafruit_TCS34725.h>

const uint8_t MUX_ADDR = 0x70;
const uint8_t CH[4]    = {7, 0, 6, 1};
const char *NAME[4]    = {"LEFT", "RIGHT", "BACK", "BALL"};

Adafruit_TCS34725 tcs(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
bool ok[4];

bool muxSelect(uint8_t ch) {
  Wire1.beginTransmission(MUX_ADDR);
  Wire1.write(1 << ch);
  return Wire1.endTransmission() == 0;
}

void setup() {
  Serial.begin(115200);
  delay(3000);
  Wire1.setSDA(26);
  Wire1.setSCL(27);
  Wire1.begin();
  for (int i = 0; i < 4; i++)
    ok[i] = muxSelect(CH[i]) && tcs.begin(TCS34725_ADDRESS, &Wire1);
}

void loop() {
  for (int i = 0; i < 4; i++) {
    Serial.print(NAME[i]);
    Serial.print(": ");
    if (ok[i] && muxSelect(CH[i])) {
      uint16_t r, g, b, c;
      tcs.getRawData(&r, &g, &b, &c);
      Serial.print(c);
    } else {
      Serial.print("not found");
    }
    Serial.print("   ");
  }
  Serial.println();
  delay(100);
}
