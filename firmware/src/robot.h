// Robot application layer: boot / power-loss recovery, operating modes, recorded programs,
// supply monitoring, the stop button and optional potentiometer feedback.
#pragma once

#include <Arduino.h>

#include "motion.h"
#include "persist.h"

namespace robot {

enum class Mode : uint8_t { kBoot, kIdle, kMoving, kPlaying, kStreaming, kRecovery, kParked, kFault };
const char* modeName(Mode m);

struct Waypoint {
  motion::Pose pose;
  bool linear = false;   // straight-line approach to this point
  float dwell = 0;       // seconds to wait after reaching it
};
constexpr int kMaxWaypoints = 64;

// Everything below must be called with the lock held (see Lock).
class Lock {
 public:
  Lock();
  ~Lock();
};

void begin();          // boot sequence; decides normal start or recovery
void controlTick();    // 50 Hz, from the control task (takes the lock itself)
void service();        // from loop(): supply monitor, button, feedback, session record

Mode mode();
motion::Controller& controller();
const persist::Session& session();
float vbus();                       // servo rail voltage, NAN if not fitted
bool feedback(float servoDeg[6]);   // measured servo angles; false if feedback not available
bool outputsOn();

// commands (return false + err on refusal)
bool park(String& err);
bool ready(String& err);
bool shutdown(String& err);         // park, then switch the servos off and mark a clean stop
bool powerOn(String& err);          // soft-start the servos again after a shutdown
bool recover(const String& action, String& err);        // "resume" | "park" | "dismiss"
bool stream(const motion::Pose& target, String& err);   // live sliders / ROS 2
void stop();
bool acceptMotion(String& err);     // false in recovery / parked / fault modes
void clearFault();

// recorded program
int programLength();
const Waypoint& waypoint(int i);
bool programAdd(const Waypoint& w, String& err);
void programClear();
bool programDelete(int index, String& err);
bool programSave();
bool play(int from, bool loop, String& err);

// calibration
void setCalibration(const rk::Calibration& c);
persist::FeedbackCal& feedbackCal();
void readFeedbackMv(float mv[6]);   // raw potentiometer voltages (NAN where not fitted)

}  // namespace robot
