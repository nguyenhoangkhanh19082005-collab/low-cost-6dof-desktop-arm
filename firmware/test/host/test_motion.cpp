// Host test of the firmware motion controller (src/motion.cpp): live-slider hand-over, refused
// stream targets, detours around the base, and routing parity with the JavaScript planner.
#include <stdio.h>

#include "config.h"
#include "motion.h"
#include "robot_data.h"
#include "route_vectors.h"

using motion::Controller;
using motion::Pose;

static int g_fail = 0;
static void expect(bool ok, const char* what) {
  printf("%s %s\n", ok ? "ok  " : "FAIL", what);
  if (!ok) ++g_fail;
}

static Pose park() {
  Pose p;
  for (int i = 0; i < 5; ++i) p.q[i] = rk::data::PARK_Q[i];
  p.j6 = rk::data::PARK_J6;
  return p;
}

// Runs the controller; returns the worst per-frame joint speed as a fraction of its limit.
static double run(Controller& c, double seconds, bool* collided = nullptr) {
  const double dt = 1.0 / cfg::kControlHz;
  double worst = 0;
  for (int f = 0; f < seconds * cfg::kControlHz; ++f) {
    const Pose before = c.commanded();
    c.tick(dt);
    for (int k = 0; k < 5; ++k)
      worst = fmax(worst, fabs(c.commanded().q[k] - before.q[k]) / dt / cfg::kMaxJointSpeed[k]);
    if (collided && rk::collides(c.commanded().q)) *collided = true;
  }
  return worst;
}

int main() {
  rk::Calibration cal;
  rk::defaultCalibration(cal);
  String err;

  // 1. The reported bug: drag J1 in live mode, then any other command must still move the arm.
  {
    Controller c;
    c.begin(park(), cal);
    for (int a = 0; a <= 50; a += 5) {
      Pose t = park();
      t.q[0] = a;
      c.stream(t, err);
      run(c, 0.1);
    }
    run(c, 2);
    expect(!c.busy() && !c.fault()[0], "live J1 drag ends by itself, no fault");
    const bool ok = c.movePose(rk::Vec3(160, 0, 90), rk::Vec3(0, 0, -1), 30, 0.8f, -1, err);
    const double worst = run(c, 6);
    rk::Vec3 p, a;
    rk::forward(c.commanded().q, c.commanded().j6, p, a);
    expect(ok && !c.fault()[0] && (p - rk::Vec3(160, 0, 90)).norm() < 0.05f, "READY after live drag is accepted and reached");
    expect(worst <= 1.0001, "no speed jump when leaving live mode");
  }
  // 2. Hand-over while the live target is still far ahead of the arm.
  {
    Controller c;
    c.begin(park(), cal);
    Pose t = park();
    t.q[0] = 80;
    c.stream(t, err);
    run(c, 0.2);   // arm is ~12 deg along, target 80 deg
    Pose u = c.commanded();
    u.q[1] = 10;
    const bool ok = c.moveJoints(u, 1, -1, err);
    const double worst = run(c, 4);
    if (!(ok && !c.fault()[0] && worst <= 1.0001)) printf("     ok=%d err=%s fault=%s worst=%.3f\n", ok, err.c_str(), c.fault(), worst);
    expect(ok && !c.fault()[0] && worst <= 1.0001, "move issued mid-drag starts from the real pose");
  }
  // 3. A live target behind the base is refused and does not fault.
  {
    Controller c;
    c.begin(park(), cal);
    Pose t = park();
    t.q[1] = -13;
    const bool ok = c.stream(t, err);
    run(c, 1);
    expect(!ok && !c.fault()[0] && !c.busy(), "blocked live target refused, arm still, no fault");
  }
  // 4. Detour: a move whose straight path hits the base goes up and around.
  {
    Controller c;
    Pose s = park();
    s.q[0] = 50.5f;
    c.begin(s, cal);
    Pose t = s;
    t.q[1] = -13;
    bool hit = false;
    const bool ok = c.moveJoints(t, 1, -1, err);
    run(c, 10, &hit);
    bool arrived = true;
    for (int k = 0; k < 5; ++k) arrived &= fabs(c.commanded().q[k] - t.q[k]) < 1e-3;
    expect(ok && arrived && !hit && !c.fault()[0], "blocked move detours over the base and arrives");
  }
  // 5. Routing parity with digital_twin/js/kinematics.js.
  {
    int agree = 0, n = 0;
    for (const RouteCase& rc : kRouteCases) {
      Controller c;
      Pose a, b;
      for (int k = 0; k < 5; ++k) a.q[k] = rc.from[k], b.q[k] = rc.to[k];
      a.j6 = b.j6 = 0;
      c.begin(a, cal);
      const int before = c.freeSlots();
      const bool ok = c.moveJoints(b, 1, -1, err);
      const int segs = ok ? before - c.freeSlots() : 0;
      agree += segs == rc.segments;
      ++n;
    }
    char msg[96];
    snprintf(msg, sizeof msg, "routing matches the JS planner on %d / %d cases", agree, n);
    expect(agree == n, msg);
  }
  printf(g_fail ? "RESULT: %d FAILED\n" : "RESULT: ALL PASSED\n", g_fail);
  return g_fail ? 1 : 0;
}
