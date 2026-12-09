// HiTechnic IRSeeker V2 on Cytron Motion 2350 Pro
// SDA = GP26, SCL = GP27 (I2C1 -> Wire1), serial 115200

#include <Wire.h>
#include "HTSeeker.h"

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  Wire1.setSDA(26);
  Wire1.setSCL(27);
  Wire1.begin();
  Wire1.setClock(100000);

  HTSeekerV2::Initialize(AC, Wire1);   // AC = IR ball, DC = unmodulated

  if (HTSeekerV2::Verify()) Serial.println("IRSeeker V2 found");
  else                      Serial.println("IRSeeker V2 NOT found - check wiring / pull-ups");
}

void loop() {
  IR_Result r = HTSeekerV2::Read();

  Serial.print("Direction: ");
  Serial.print(r.Dir);
  Serial.print("  Strength: ");
  Serial.println(r.Strength);

  delay(100);
}