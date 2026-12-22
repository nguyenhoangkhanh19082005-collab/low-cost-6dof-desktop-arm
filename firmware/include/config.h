// Hardware and behaviour settings. Adjust the pins to your wiring, then rebuild.
#pragma once

#include <stdint.h>

namespace cfg {

// ---- Servo signal pins (ESP32-S3-DevKitC-1). Avoid strapping pins 0/3/45/46, USB 19/20,
// flash and PSRAM 26-37. Order: J1 base, J2 shoulder, J3 elbow, J4 wrist roll, J5 wrist pitch, J6 gripper.
constexpr int kServoPins[6] = {11, 12, 13, 14, 15, 16};

// ---- Optional hardware (-1 = not fitted)
constexpr int kServoPowerPin = -1;     // logic-level MOSFET / relay that switches the 6 V servo rail, e.g. GPIO21
constexpr bool kServoPowerActiveHigh = true;
constexpr int kVbusSensePin = -1;      // servo rail through a 10k / 3.3k divider, e.g. GPIO10 (ADC1)
constexpr float kVbusDivider = (10.0f + 3.3f) / 3.3f;
constexpr float kVbusLowVolts = 5.0f;  // below this the rail is considered lost -> save state, stop
// Potentiometer feedback (servo pot wiper through a 10k / 10k divider, ADC1 pins only: GPIO1-9)
constexpr int kFeedbackPins[6] = {-1, -1, -1, -1, -1, -1};
constexpr int kButtonPin = 0;          // BOOT button: press = stop, hold 2 s = park

// ---- Timing and motion
constexpr int kControlHz = 50;                                         // servo frame rate
constexpr float kMaxJointSpeed[6] = {60, 60, 60, 90, 90, 120};         // deg/s
constexpr float kDefaultLinearSpeed = 60;                              // mm/s
constexpr float kMinMoveTime = 0.25f;                                  // s
constexpr uint32_t kSoftStartGapMs = 250;                              // between servos at power-up
constexpr uint32_t kStatusPeriodMs = 50;                               // 20 Hz to the UI
constexpr uint32_t kSessionSavePeriodMs = 2000;                        // NVS write period while moving

// ---- Network
constexpr const char* kApSsid = "robot6dof";
constexpr const char* kApPassword = "robot6dof";   // >= 8 characters
constexpr const char* kHostname = "robot6dof";     // http://robot6dof.local
constexpr uint16_t kHttpPort = 80;
constexpr uint16_t kWsPort = 81;

}  // namespace cfg
