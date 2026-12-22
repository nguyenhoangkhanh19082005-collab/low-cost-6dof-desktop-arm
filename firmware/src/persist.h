// Non-volatile storage (NVS): calibration, Wi-Fi credentials and the power-loss session record.
#pragma once

#include <Arduino.h>

#include "motion.h"
#include "robot_kinematics.h"

namespace persist {

// Written continuously while the robot works, so that an unexpected power cut can be detected and
// the work resumed. `clean` is set only by an orderly shutdown (park + power off).
struct Session {
  bool clean = true;
  motion::Pose pose;        // last commanded pose
  int16_t programStep = -1; // step being executed when the record was written (-1 = none)
  bool playing = false;
  bool loop = false;
  uint32_t bootCount = 0;
};

// Potentiometer feedback: servo angle = (mV - mv0) * (180 / (mv180 - mv0)), per servo.
struct FeedbackCal {
  float mv0[6] = {0, 0, 0, 0, 0, 0};
  float mv180[6] = {0, 0, 0, 0, 0, 0};
  bool valid[6] = {false, false, false, false, false, false};
};

void begin();
bool loadCalibration(rk::Calibration& c);   // false = none stored (defaults are left in c)
void saveCalibration(const rk::Calibration& c);
bool loadSession(Session& s);
void saveSession(const Session& s);
bool loadFeedback(FeedbackCal& f);
void saveFeedback(const FeedbackCal& f);
void loadWifi(String& ssid, String& pass);
void saveWifi(const String& ssid, const String& pass);

}  // namespace persist
