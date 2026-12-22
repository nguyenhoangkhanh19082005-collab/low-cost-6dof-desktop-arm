// Motion controller: queues joint / straight-line / dwell segments, interpolates them with a
// minimum-jerk profile at the servo frame rate, enforces joint speed limits, joint limits and
// the collision model on every frame, and writes the servo pulses.
#pragma once

#include <Arduino.h>

#include "robot_kinematics.h"

namespace motion {

using rk::real;
using rk::Vec3;

struct Pose {
  real q[rk::kJoints] = {0, 0, 0, 0, 0};
  real j6 = 10;
};

class Controller {
 public:
  void begin(const Pose& start, const rk::Calibration& cal);
  void setCalibration(const rk::Calibration& cal);
  const rk::Calibration& calibration() const { return cal_; }

  // Queue commands. They return false and fill `err` when the move is impossible.
  bool moveJoints(const Pose& target, real speedScale, int tag, String& err);
  bool movePose(const Vec3& tcp, const Vec3& approach, real j6, real speedScale, int tag, String& err);
  bool moveLinear(const Vec3& tcp, const Vec3& approach, real j6, real speedMmS, int tag, String& err);
  void dwell(real seconds, int tag);
  bool jogJoint(int joint, real deltaDeg, String& err);              // joint 0..5 (5 = gripper)
  bool jogCartesian(const Vec3& delta, String& err);                  // keeps the approach direction
  // ROS 2 / live slider mode: the latest target wins, approached at the joint speed limits. A target
  // that is invalid or behind an obstacle is refused (the arm keeps still); it never raises a fault.
  bool stream(const Pose& target, String& err);
  void settle();   // leave stream mode: later moves start from the commanded pose
  void stop();     // flush the queue, hold the pose
  void resetTo(const Pose& p);                                        // jump (only while outputs are off)

  void tick(real dt);   // called at cfg::kControlHz

  const Pose& commanded() const { return cmd_; }
  const Pose& queueEnd() const { return end_; }
  void servoDegrees(real out[rk::kServos]) const;
  bool busy() const { return count_ > 0 || streaming_; }
  int freeSlots() const { return kQueue - count_; }
  int currentTag() const;
  const char* fault() const { return fault_; }
  void clearFault() { fault_[0] = 0; }

 private:
  enum class Kind : uint8_t { kJoint, kLinear, kDwell };
  struct Segment {
    Kind kind;
    Pose from, to;
    Vec3 p0, p1, a0, a1;
    real duration, t;
    int16_t tag;
  };
  static constexpr int kQueue = 48;

  bool push(const Segment& s, String& err);
  bool pushJoint(const Pose& target, real speedScale, int tag, String& err);
  bool validate(const Pose& p, String& err) const;
  bool solveAlong(const Segment& s, real u, const Pose& ref, Pose& out) const;
  void setFault(const char* msg);
  void output();

  rk::Calibration cal_{};
  Pose cmd_, end_, streamTarget_;
  bool streaming_ = false;
  Segment q_[kQueue];
  int head_ = 0, count_ = 0;
  char fault_[64] = {0};
};

real minJerk(real u);

}  // namespace motion
