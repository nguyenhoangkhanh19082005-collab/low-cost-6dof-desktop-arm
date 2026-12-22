// Centre and test the servos before assembly. No library needed.
//
// All six servo outputs start at 90 deg, one after another. Open the Serial Monitor (115200 baud,
// line ending "Newline") and type:
//   90        every servo to 90 deg
//   3 100     servo J3 to 100 deg (1 = base ... 6 = gripper)
//   off       stop the pulses, the servos go limp
//
// The pins are the same as in robot6dof/config.h. Servos turn at full speed: small steps only
// (90 -> 100) once the arm is assembled.
#include <Arduino.h>

const int kPins[6] = {11, 12, 13, 14, 15, 16};   // J1 base ... J6 gripper
const int kBits = 14;
const float kFrameUs = 20000;                    // 50 Hz

void writeDuty(int i, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(kPins[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

void setAngle(int i, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  const float us = 500 + deg / 180 * 2000;       // same pulse range as the robot firmware
  writeDuty(i, (uint32_t)(us / kFrameUs * ((1 << kBits) - 1) + 0.5f));
  Serial.printf("J%d -> %.1f deg (%.0f us)\n", i + 1, deg, us);
}

void allTo90() {
  for (int i = 0; i < 6; ++i) {
    setAngle(i, 90);
    delay(400);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  for (int i = 0; i < 6; ++i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(kPins[i], 50, kBits);
#else
    ledcSetup(i, 50, kBits);
    ledcAttachPin(kPins[i], i);
#endif
    writeDuty(i, 0);
  }
  delay(1000);
  allTo90();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (!line.length()) return;
  int joint;
  float deg;
  if (line == "off") {
    for (int i = 0; i < 6; ++i) writeDuty(i, 0);
    Serial.println("pulses off");
  } else if (sscanf(line.c_str(), "%d %f", &joint, &deg) == 2 && joint >= 1 && joint <= 6) {
    setAngle(joint - 1, deg);
  } else if (line == "90") {
    allTo90();
  } else {
    Serial.println("type: 90 | <joint 1-6> <angle> | off");
  }
}
