// Records the pulses the motion controller writes (stands in for the LEDC driver).
#include "servo_output.h"

namespace servo_output {
float g_us[6] = {0};
void begin() {}
void setPulseUs(int servo, float us) { g_us[servo] = us; }
void enable(int, bool) {}
bool enabled(int) { return true; }
void disableAll() {}
void setRailPower(bool) {}
bool railPower() { return true; }
}  // namespace servo_output
