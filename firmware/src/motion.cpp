#include "motion.h"

#include <math.h>

#include "config.h"
#include "robot_data.h"
#include "servo_output.h"

namespace motion {

real minJerk(real u) {
  u = u < 0 ? 0 : (u > 1 ? 1 : u);
  return u * u * u * (10 + u * (-15 + 6 * u));
}

namespace {
constexpr real kPeak = 1.875f;   // peak / mean velocity of the minimum-jerk profile

Vec3 lerp(const Vec3& a, const Vec3& b, real s) { return a + (b - a) * s; }
}  // namespace

void Controller::begin(const Pose& start, const rk::Calibration& cal) {
  cal_ = cal;
  resetTo(start);
}

void Controller::setCalibration(const rk::Calibration& cal) { cal_ = cal; }

void Controller::resetTo(const Pose& p) {
  cmd_ = end_ = streamTarget_ = p;
  count_ = 0;
  streaming_ = false;
  output();
}

int Controller::currentTag() const { return count_ ? q_[head_].tag : -1; }

void Controller::setFault(const char* msg) {
  strncpy(fault_, msg, sizeof(fault_) - 1);
  fault_[sizeof(fault_) - 1] = 0;
  count_ = 0;
  streaming_ = false;
  end_ = cmd_;
}

void Controller::stop() {
  count_ = 0;
  streaming_ = false;
  end_ = streamTarget_ = cmd_;
}

bool Controller::validate(const Pose& p, String& err) const {
  if (!rk::inLimits(p.q, cal_.limits)) {
    err = "joint limit exceeded";
    return false;
  }
  if (p.j6 < rk::data::J6_CLOSE_MIN - 0.01f || p.j6 > rk::data::J6_OPEN_MAX + 0.01f) {
    err = "gripper out of range";
    return false;
  }
  if (rk::collides(p.q)) {
    err = "arm would hit the table or the base";
    return false;
  }
  real s[rk::kServos];
  rk::jointToServo(cal_, p.q, p.j6, s);
  if (!rk::servoInRange(s)) {
    err = "servo command outside 0..180 deg";
    return false;
  }
  return true;
}

bool Controller::push(const Segment& s, String& err) {
  if (count_ >= kQueue) {
    err = "motion queue full";
    return false;
  }
  q_[(head_ + count_) % kQueue] = s;
  ++count_;
  end_ = s.to;
  streaming_ = false;
  return true;
}

namespace {

// True when the straight joint-space path a -> b sweeps through the table or the base. Sampled at
// most 1 deg apart on the joint that turns most, finer than one control frame, so a move that
// passes this check cannot fault on collision half way.
bool pathCollides(const real a[rk::kJoints], const real b[rk::kJoints]) {
  real span = 0;
  for (int k = 0; k < rk::kJoints; ++k) span = fmax(span, fabs(b[k] - a[k]));
  const int n = span < 10 ? 10 : static_cast<int>(ceil(span));
  for (int i = 1; i < n; ++i) {
    real mid[rk::kJoints];
    for (int k = 0; k < rk::kJoints; ++k) mid[k] = a[k] + (b[k] - a[k]) * i / n;
    if (rk::collides(mid)) return true;
  }
  return false;
}

}  // namespace

void Controller::settle() {
  if (!streaming_) return;
  streaming_ = false;
  end_ = streamTarget_ = cmd_;
}

// Joint move. When the straight joint path would sweep through the table or the base, the arm
// retracts first: up to the zero pose, J1 turned while raised, then down to the target.
// Same rule as planJointPath() in digital_twin/js/kinematics.js.
bool Controller::moveJoints(const Pose& target, real speedScale, int tag, String& err) {
  settle();
  if (!validate(target, err)) return false;
  if (!pathCollides(end_.q, target.q)) return pushJoint(target, speedScale, tag, err);
  Pose up1, up2;
  up1.q[0] = end_.q[0];
  up2.q[0] = target.q[0];
  up1.j6 = up2.j6 = target.j6;
  const Pose* route[3] = {&up1, &up2, &target};
  const Pose* prev = &end_;
  for (const Pose* p : route) {
    String e;
    if (!validate(*p, e) || pathCollides(prev->q, p->q)) {
      err = "path would hit the table or the base";
      return false;
    }
    prev = p;
  }
  if (freeSlots() < 3) {
    err = "motion queue full";
    return false;
  }
  for (const Pose* p : route)
    if (!pushJoint(*p, speedScale, tag, err)) return false;
  return true;
}

bool Controller::pushJoint(const Pose& target, real speedScale, int tag, String& err) {
  speedScale = speedScale <= 0 ? 1 : (speedScale > 1.5f ? 1.5f : speedScale);
  real T = cfg::kMinMoveTime;
  for (int k = 0; k < rk::kServos; ++k) {
    const real d = fabs((k < rk::kJoints ? target.q[k] - end_.q[k] : target.j6 - end_.j6));
    const real t = kPeak * d / (cfg::kMaxJointSpeed[k] * speedScale);
    if (t > T) T = t;
  }
  Segment s{};
  s.kind = Kind::kJoint;
  s.from = end_;
  s.to = target;
  s.duration = T;
  s.tag = tag;
  return push(s, err);
}

bool Controller::movePose(const Vec3& tcp, const Vec3& approach, real j6, real speedScale, int tag, String& err) {
  settle();
  rk::IkOptions o;
  o.limits = cal_.limits;
  o.qRef = end_.q;
  o.q4PrevDeg = end_.q[3];
  Pose t;
  t.j6 = j6;
  const rk::IkStatus st = rk::inverse(tcp, approach, j6, o, t.q);
  if (st != rk::IkStatus::kOk) {
    err = rk::ikStatusText(st);
    return false;
  }
  return moveJoints(t, speedScale, tag, err);
}

bool Controller::solveAlong(const Segment& s, real u, const Pose& ref, Pose& out) const {
  const real m = minJerk(u);
  rk::IkOptions o;
  o.limits = cal_.limits;
  o.qRef = ref.q;
  o.q4PrevDeg = ref.q[3];
  out.j6 = s.from.j6 + (s.to.j6 - s.from.j6) * m;
  return rk::inverse(lerp(s.p0, s.p1, m), lerp(s.a0, s.a1, m).normalized(), out.j6, o, out.q) == rk::IkStatus::kOk;
}

bool Controller::moveLinear(const Vec3& tcp, const Vec3& approach, real j6, real speedMmS, int tag, String& err) {
  settle();
  Segment s{};
  s.kind = Kind::kLinear;
  s.from = end_;
  rk::forward(end_.q, end_.j6, s.p0, s.a0);
  s.p1 = tcp;
  s.a1 = approach.normalized();
  if (s.a0.dot(s.a1) < -0.95f) {
    err = "approach direction change too large for a straight move";
    return false;
  }
  // pre-check the whole path, chaining the solutions, so the arm never starts a move it cannot finish
  Pose ref = end_, p;
  for (int i = 1; i <= 25; ++i) {
    if (!solveAlong(s, static_cast<real>(i) / 25, ref, p)) {
      err = "straight path leaves the workspace";
      return false;
    }
    for (int k = 0; k < rk::kJoints; ++k)
      if (fabs(p.q[k] - ref.q[k]) > 25) {
        err = "straight path crosses a singularity";
        return false;
      }
    ref = p;
  }
  s.to = p;
  s.to.j6 = j6;
  if (!validate(s.to, err)) return false;
  const real L = (s.p1 - s.p0).norm();
  if (speedMmS <= 0) speedMmS = cfg::kDefaultLinearSpeed;
  s.duration = fmax(cfg::kMinMoveTime, kPeak * L / speedMmS);
  for (int k = 0; k < rk::kServos; ++k) {   // never exceed the joint speed limits
    const real d = fabs(k < rk::kJoints ? s.to.q[k] - s.from.q[k] : s.to.j6 - s.from.j6);
    s.duration = fmax(s.duration, kPeak * d / cfg::kMaxJointSpeed[k]);
  }
  s.tag = tag;
  return push(s, err);
}

void Controller::dwell(real seconds, int tag) {
  settle();
  Segment s{};
  s.kind = Kind::kDwell;
  s.from = s.to = end_;
  s.duration = seconds;
  s.tag = tag;
  String e;
  push(s, e);
}

bool Controller::jogJoint(int j, real d, String& err) {
  if (j < 0 || j >= rk::kServos) {
    err = "bad joint index";
    return false;
  }
  settle();
  Pose t = end_;
  if (j < rk::kJoints)
    t.q[j] += d;
  else
    t.j6 += d;
  return moveJoints(t, 1, -1, err);
}

bool Controller::jogCartesian(const Vec3& d, String& err) {
  Vec3 p, a;
  rk::forward(end_.q, end_.j6, p, a);
  return moveLinear(p + d, a, end_.j6, cfg::kDefaultLinearSpeed, -1, err);
}

bool Controller::stream(const Pose& target, String& err) {
  if (!validate(target, err)) return false;
  if (pathCollides(cmd_.q, target.q)) {
    err = "path would hit the table or the base";
    return false;
  }
  count_ = 0;
  streaming_ = true;
  streamTarget_ = end_ = target;
  return true;
}

void Controller::tick(real dt) {
  Pose next = cmd_;
  if (streaming_) {
    bool reached = true;
    for (int k = 0; k < rk::kServos; ++k) {
      real& v = k < rk::kJoints ? next.q[k] : next.j6;
      const real goal = k < rk::kJoints ? streamTarget_.q[k] : streamTarget_.j6;
      const real step = cfg::kMaxJointSpeed[k] * dt;
      v += fmax(-step, fmin(step, goal - v));
      if (fabs(goal - v) > 1e-4f) reached = false;
    }
    String e;
    if (!validate(next, e)) {   // hold where the arm is rather than fault
      settle();
      return;
    }
    cmd_ = next;
    output();
    if (reached) settle();
    return;
  } else if (count_ > 0) {
    Segment& s = q_[head_];
    s.t += dt;
    const real u = s.duration > 0 ? s.t / s.duration : 1;
    if (s.kind == Kind::kJoint) {
      const real m = minJerk(u);
      for (int k = 0; k < rk::kJoints; ++k) next.q[k] = s.from.q[k] + (s.to.q[k] - s.from.q[k]) * m;
      next.j6 = s.from.j6 + (s.to.j6 - s.from.j6) * m;
    } else if (s.kind == Kind::kLinear) {
      if (!solveAlong(s, u, cmd_, next)) {
        setFault("straight move lost its solution");
        return;
      }
    }
    if (u >= 1) {
      if (s.kind != Kind::kDwell) next = s.to;
      head_ = (head_ + 1) % kQueue;
      --count_;
    }
  } else {
    return;
  }
  // per-frame safety: speed, limits, collision
  for (int k = 0; k < rk::kJoints; ++k)
    if (fabs(next.q[k] - cmd_.q[k]) > 3 * cfg::kMaxJointSpeed[k] * dt + 0.5f) {
      setFault("joint speed jump blocked");
      return;
    }
  String err;
  if (!validate(next, err)) {
    setFault(err.c_str());
    return;
  }
  cmd_ = next;
  output();
}

void Controller::servoDegrees(real out[rk::kServos]) const { rk::jointToServo(cal_, cmd_.q, cmd_.j6, out); }

void Controller::output() {
  real s[rk::kServos];
  servoDegrees(s);
  for (int i = 0; i < rk::kServos; ++i) servo_output::setPulseUs(i, rk::servoToPulseUs(cal_, s[i]));
}

}  // namespace motion
