// 50 Hz servo pulse generation on the ESP32-S3 LEDC peripheral (ESP-IDF driver, core-version independent).
#pragma once

#include <stdint.h>

namespace servo_output {

void begin();                          // configure timer + 6 channels, all outputs silent (no pulses)
void setPulseUs(int servo, float us);  // takes effect from the next 20 ms frame
void enable(int servo, bool on);       // off = no pulses: an analog servo goes limp
bool enabled(int servo);
void disableAll();
void setRailPower(bool on);            // optional MOSFET on the 6 V servo rail
bool railPower();

}  // namespace servo_output
