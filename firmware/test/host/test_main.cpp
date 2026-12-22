// Host test: the C++ kinematics must reproduce the Python reference model.
// Build and run (from firmware/):  python test/host/run_host_test.py
#include <math.h>
#include <stdio.h>

#include "robot_kinematics.h"
#include "test_vectors.h"

using rk::real;
using rk::Vec3;

static int g_fail = 0;
static double g_worst[8] = {0};

static void check(bool ok, const char* what, int idx) {
  if (!ok && g_fail < 15) printf("  FAIL %s #%d\n", what, idx);
  if (!ok) ++g_fail;
}

static void worst(int slot, double v) {
  if (v > g_worst[slot]) g_worst[slot] = v;
}

int main() {
#ifdef RK_USE_DOUBLE
  const double tolPos = 1e-6, tolAng = 1e-6, tolTau = 1e-6;
  printf("precision: double\n");
#else
  const double tolPos = 2e-2, tolAng = 2e-2, tolTau = 1e-3;
  printf("precision: float\n");
#endif

  for (int i = 0; i < VEC_FK_N; ++i) {          // q[5] j6 p[3] a[3]
    const double* r = VEC_FK[i];
    real q[5];
    for (int k = 0; k < 5; ++k) q[k] = r[k];
    Vec3 p, a;
    rk::forward(q, r[5], p, a);
    const double e = sqrt(pow(p.x - r[6], 2) + pow(p.y - r[7], 2) + pow(p.z - r[8], 2));
    const double ea = sqrt(pow(a.x - r[9], 2) + pow(a.y - r[10], 2) + pow(a.z - r[11], 2));
    worst(0, e);
    check(e < tolPos && ea < tolAng * 1e-2, "fk", i);
  }

  for (int i = 0; i < VEC_IK_BRANCH_N; ++i) {   // p[3] a[3] j6 q[5]
    const double* r = VEC_IK_BRANCH[i];
    real ref[5];
    for (int k = 0; k < 5; ++k) ref[k] = r[7 + k];
    rk::IkOptions o;
    o.qRef = ref;
    o.elbowPreference = -1;
    o.checkCollision = false;
    real q[5];
    const rk::IkStatus st = rk::inverse(Vec3(r[0], r[1], r[2]), Vec3(r[3], r[4], r[5]), r[6], o, q);
    double e = 0;
    for (int k = 0; k < 5; ++k) e = fmax(e, fabs(q[k] - ref[k]));
    worst(1, e);
    check(st == rk::IkStatus::kOk && e < tolAng, "ik_branch", i);
  }

  int nOk = 0;
  for (int i = 0; i < VEC_IK_DEFAULT_N; ++i) {  // p[3] a[3] code q[5]
    const double* r = VEC_IK_DEFAULT[i];
    rk::IkOptions o;
    real q[5];
    const rk::IkStatus st = rk::inverse(Vec3(r[0], r[1], r[2]), Vec3(r[3], r[4], r[5]), 10, o, q);
    const int code = static_cast<int>(st);
    bool ok = code == static_cast<int>(r[6]);
    if (ok && code == 0) {
      ++nOk;
      double e = 0;
      for (int k = 0; k < 5; ++k) e = fmax(e, fabs(q[k] - r[7 + k]));
      worst(2, e);
      ok = e < tolAng;
    }
    if (!ok) printf("  ik_default #%d: expected code %d, got %d\n", i, static_cast<int>(r[6]), code);
    check(ok, "ik_default", i);
  }

  for (int i = 0; i < VEC_COLLISION_N; ++i) {   // q[5] collides
    const double* r = VEC_COLLISION[i];
    real q[5];
    for (int k = 0; k < 5; ++k) q[k] = r[k];
    check(rk::collides(q) == (r[5] > 0.5), "collision", i);
  }

  for (int i = 0; i < VEC_GRAVITY_N; ++i) {     // q[5] tau[5] (payload 50 g)
    const double* r = VEC_GRAVITY[i];
    real q[5], tau[5];
    for (int k = 0; k < 5; ++k) q[k] = r[k];
    rk::gravityTorques(q, 50, tau);
    double e = 0;
    for (int k = 0; k < 5; ++k) e = fmax(e, fabs(tau[k] - r[5 + k]));
    worst(3, e);
    check(e < tolTau, "gravity", i);
  }

  for (int i = 0; i < VEC_GRIPPER_N; ++i) {     // gap j6 gap(j6) tcp(j6)
    const double* r = VEC_GRIPPER[i];
    const double j6 = rk::gripperJ6ForGap(r[0]);
    check(fabs(j6 - r[1]) < tolAng && fabs(rk::gripperGap(r[1]) - r[2]) < tolPos &&
              fabs(rk::tcpLength(r[1]) - r[3]) < tolPos,
          "gripper", i);
  }

  printf("fk %d | ik_branch %d | ik_default %d (%d reachable) | collision %d | gravity %d | gripper %d\n",
         VEC_FK_N, VEC_IK_BRANCH_N, VEC_IK_DEFAULT_N, nOk, VEC_COLLISION_N, VEC_GRAVITY_N, VEC_GRIPPER_N);
  printf("worst: fk %.2e mm | ik_branch %.2e deg | ik_default %.2e deg | gravity %.2e kg*cm\n", g_worst[0],
         g_worst[1], g_worst[2], g_worst[3]);
  printf(g_fail ? "RESULT: %d FAILED\n" : "RESULT: ALL PASSED%.0d\n", g_fail);
  return g_fail ? 1 : 0;
}
