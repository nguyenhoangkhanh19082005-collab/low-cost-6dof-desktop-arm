// C++ port of kinematics/kinematics.py and kinematics/statics.py. Keep the two in step:
// firmware/test/host checks this file against reference vectors produced by the Python model.
#include "robot_kinematics.h"

#include <math.h>

#include "robot_data.h"

namespace rk {
namespace {

constexpr real kPi = static_cast<real>(3.14159265358979323846);
constexpr real kDeg = kPi / 180;

inline real rad(real d) { return d * kDeg; }
inline real deg(real r) { return r / kDeg; }
inline real wrapRad(real x) {
  x = fmod(x + kPi, 2 * kPi);
  if (x < 0) x += 2 * kPi;
  return x - kPi;
}
inline real clampR(real v, real lo, real hi) { return v < lo ? lo : (v > hi ? hi : v); }

const Vec3 kAxZ(0, 0, 1);
const Vec3 kAxY(0, 1, 0);

Vec3 pJ2() { return Vec3(data::P_J2); }
Vec3 pJ3() { return Vec3(data::P_J3); }
Vec3 pW() { return Vec3(data::P_W); }
Vec3 axJ4() { return Vec3(data::AX_J4).normalized(); }
Vec3 axJ5() { return Vec3(data::AX_J5); }

// Transform for a rotation by angleRad about the line through `point` along `axis`.
Frame about(const Vec3& axis, const Vec3& point, real angleRad) {
  Frame f;
  f.R = rotation(axis, angleRad);
  f.t = point - f.R * point;
  return f;
}

// Rotate an (x, z) vector about +y (same convention as rotation(+y, th)).
inline void ry(real vx, real vz, real th, real& ox, real& oz) {
  const real c = cos(th), s = sin(th);
  ox = c * vx + s * vz;
  oz = -s * vx + c * vz;
}

const real (*defaultLimits())[2] {
  static real lim[kJoints][2];
  static bool init = false;
  if (!init) {
    for (int i = 0; i < kJoints; ++i) {
      lim[i][0] = data::LIMITS[i][0];
      lim[i][1] = data::LIMITS[i][1];
    }
    init = true;
  }
  return lim;
}

template <int N>
bool hullHits(const double (&hull)[N][3], const Frame& T, real& zmin) {
  bool hit = false;
  for (int i = 0; i < N; ++i) {
    const Vec3 p = T.apply(Vec3(hull[i]));
    if (p.z < zmin) zmin = p.z;
    const real r = sqrt(p.x * p.x + p.y * p.y);
    for (int k = 0; k < 2; ++k) {
      if (r < data::OBSTACLES[k][0] && p.z < data::OBSTACLES[k][1]) hit = true;
    }
  }
  return hit;
}

}  // namespace

// ------------------------------------------------------------------ maths
real Vec3::norm() const { return sqrt(x * x + y * y + z * z); }
Vec3 Vec3::normalized() const {
  const real n = norm();
  return n > 0 ? Vec3(x / n, y / n, z / n) : *this;
}

Vec3 Mat3::operator*(const Vec3& v) const {
  return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
          m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}

Mat3 Mat3::operator*(const Mat3& o) const {
  Mat3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
  return r;
}

Mat3 Mat3::transposed() const {
  Mat3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.m[i][j] = m[j][i];
  return r;
}

Mat3 rotation(const Vec3& axis, real a) {
  const Vec3 u = axis.normalized();
  const real c = cos(a), s = sin(a), t = 1 - c;
  Mat3 R;
  R.m[0][0] = c + u.x * u.x * t;
  R.m[0][1] = u.x * u.y * t - u.z * s;
  R.m[0][2] = u.x * u.z * t + u.y * s;
  R.m[1][0] = u.y * u.x * t + u.z * s;
  R.m[1][1] = c + u.y * u.y * t;
  R.m[1][2] = u.y * u.z * t - u.x * s;
  R.m[2][0] = u.z * u.x * t - u.y * s;
  R.m[2][1] = u.z * u.y * t + u.x * s;
  R.m[2][2] = c + u.z * u.z * t;
  return R;
}

real wrapDeg(real d) {
  d = fmod(d + 180, static_cast<real>(360));
  if (d < 0) d += 360;
  return d - 180;
}

bool inLimits(const real q[kJoints], const real (*lim)[2]) {
  for (int i = 0; i < kJoints; ++i)
    if (q[i] < lim[i][0] - static_cast<real>(1e-4) || q[i] > lim[i][1] + static_cast<real>(1e-4)) return false;
  return true;
}

const char* ikStatusText(IkStatus s) {
  switch (s) {
    case IkStatus::kOk: return "ok";
    case IkStatus::kOutOfReach: return "target out of reach";
    case IkStatus::kJointLimit: return "joint limit exceeded";
    case IkStatus::kCollision: return "arm would hit the table or the base";
  }
  return "unknown";
}

void defaultCalibration(Calibration& c) {
  for (int i = 0; i < kServos; ++i) {
    c.dir[i] = 1;
    c.scale[i] = 1;
    c.trim[i] = 0;
  }
  c.pulseMinUs = 500;
  c.pulseMaxUs = 2500;
  for (int i = 0; i < kJoints; ++i) {
    c.limits[i][0] = data::LIMITS[i][0];
    c.limits[i][1] = data::LIMITS[i][1];
  }
}

// ------------------------------------------------------------------ gripper
static real gripperPsi(real j6) { return rad(data::GRIP_PSI_REF - j6); }

real gripperGap(real j6) {
  return 2 * (data::GRIP_GCD / 2 + data::GRIP_CRANK_L * cos(gripperPsi(j6)) - data::GRIP_P_IN);
}

real gripperJ6ForGap(real gap) {
  real c = (gap / 2 - data::GRIP_GCD / 2 + data::GRIP_P_IN) / data::GRIP_CRANK_L;
  c = clampR(c, -1, 1);
  const real j6 = data::GRIP_PSI_REF - deg(acos(c));
  return clampR(j6, data::J6_CLOSE_MIN, data::J6_OPEN_MAX);
}

real tcpLength(real j6) {
  return data::GRIP_XG + data::GRIP_CRANK_L * sin(gripperPsi(j6)) + (data::GRIP_PAD_X0 + data::GRIP_PAD_X1) / 2 -
         data::GRIP_A_J5;
}

// ------------------------------------------------------------------ forward kinematics
void jointFrames(const real q[kJoints], Frame out[kJoints]) {
  const Vec3 axes[kJoints] = {kAxZ, kAxY, kAxY, axJ4(), axJ5()};
  const Vec3 pts[kJoints] = {Vec3(0, 0, 0), pJ2(), pJ3(), pW(), pW()};
  Frame T;
  for (int i = 0; i < kJoints; ++i) {
    T = T * about(axes[i], pts[i], rad(q[i]));
    out[i] = T;
  }
}

void forward(const real q[kJoints], real j6, Vec3& tcp, Vec3& approach) {
  Frame F[kJoints];
  jointFrames(q, F);
  approach = F[4].R * axJ4();
  tcp = F[4].apply(pW()) + approach * tcpLength(j6);
}

Vec3 tipPosition(const real q[kJoints], real j6) {
  Vec3 p, a;
  forward(q, j6, p, a);
  return p + a * data::TIP_BEYOND_TCP;
}

// ------------------------------------------------------------------ collision
static bool collidesImpl(const real q[kJoints], real& zmin) {
  Frame F[kJoints];
  jointFrames(q, F);
  zmin = 1e9f;
  bool hit = hullHits(data::HULL_FOREARM, F[2], zmin);
  hit |= hullHits(data::HULL_WRIST, F[3], zmin);
  hit |= hullHits(data::HULL_GRIPPER, F[4], zmin);
  return hit || zmin < data::TABLE_MARGIN;
}

bool collides(const real q[kJoints]) {
  real z;
  return collidesImpl(q, z);
}

real lowestPoint(const real q[kJoints]) {
  real z;
  collidesImpl(q, z);
  return z;
}

// ------------------------------------------------------------------ inverse kinematics
int inverseAll(const Vec3& tcp, const Vec3& approachIn, real j6, real q4PrevDeg,
               real sols[kMaxIkSolutions][kJoints], bool elbowUp[kMaxIkSolutions], IkStatus& status) {
  const Vec3 a = approachIn.normalized();
  const Vec3 w = tcp - a * tcpLength(j6);   // wrist centre
  const real dOff = data::P_W[1];
  const real r2 = w.x * w.x + w.y * w.y;
  status = IkStatus::kOutOfReach;
  if (r2 < dOff * dOff + static_cast<real>(1e-9)) return 0;
  const real rho = sqrt(r2 - dOff * dOff);

  const real v2x = data::P_J3[0] - data::P_J2[0], v2z = data::P_J3[2] - data::P_J2[2];
  const real v3x = data::P_W[0] - data::P_J3[0], v3z = data::P_W[2] - data::P_J3[2];
  const real A = v2x * v3x + v2z * v3z;
  const real B = v2x * v3z - v2z * v3x;
  const real R = sqrt(A * A + B * B);
  const Vec3 XW = axJ4(), ZW = axJ5(), YW = ZW.cross(XW);

  int n = 0;
  for (int side = 0; side < 2; ++side) {
    const real sgn = side == 0 ? 1 : -1;
    const real q1 = atan2(w.y, w.x) - atan2(dOff, sgn * rho);
    const Vec3 wl = rotation(kAxZ, q1).transposed() * w;
    const real dx = wl.x - data::P_J2[0], dz = wl.z - data::P_J2[2];
    const real k = (dx * dx + dz * dz - (v2x * v2x + v2z * v2z) - (v3x * v3x + v3z * v3z)) / 2;
    if (fabs(k) > R) continue;
    const real base = atan2(B, A);
    const real dlt = acos(k / R);
    real q2s[2], q3s[2], ez[2];
    for (int e = 0; e < 2; ++e) {
      const real q3 = base + (e == 0 ? dlt : -dlt);
      real ux, uz;
      ry(v3x, v3z, q3, ux, uz);
      ux += v2x;
      uz += v2z;
      const real q2 = atan2(uz, ux) - atan2(dz, dx);
      q2s[e] = wrapRad(q2);
      q3s[e] = wrapRad(q3);
      real ex, ezz;
      ry(v2x, v2z, q2s[e], ex, ezz);
      ez[e] = data::P_J2[2] + ezz;
    }
    const real zmax = ez[0] > ez[1] ? ez[0] : ez[1];
    for (int e = 0; e < 2; ++e) {
      const Mat3 R3 = rotation(kAxZ, q1) * rotation(kAxY, q2s[e] + q3s[e]);
      const Vec3 al = R3.transposed() * a;
      const real aw0 = al.dot(XW), aw1 = al.dot(YW), aw2 = al.dot(ZW);
      const real s5 = sqrt(aw1 * aw1 + aw2 * aw2);
      real wr[2][2];
      int nw;
      if (s5 < static_cast<real>(1e-6)) {
        wr[0][0] = rad(q4PrevDeg);
        wr[0][1] = aw0 > 0 ? 0 : kPi;
        nw = 1;
      } else {
        const real q4 = atan2(aw2, aw1), q5 = atan2(s5, aw0);
        wr[0][0] = q4;
        wr[0][1] = q5;
        wr[1][0] = wrapRad(q4 + kPi);
        wr[1][1] = -q5;
        nw = 2;
      }
      for (int j = 0; j < nw && n < kMaxIkSolutions; ++j) {
        sols[n][0] = wrapDeg(deg(q1));
        sols[n][1] = wrapDeg(deg(q2s[e]));
        sols[n][2] = wrapDeg(deg(q3s[e]));
        sols[n][3] = wrapDeg(deg(wr[j][0]));
        sols[n][4] = wrapDeg(deg(wr[j][1]));
        elbowUp[n] = ez[e] >= zmax - static_cast<real>(1e-6);
        ++n;
      }
    }
  }
  if (n > 0) status = IkStatus::kOk;
  return n;
}

IkStatus inverse(const Vec3& tcp, const Vec3& approach, real j6, const IkOptions& opt, real qOut[kJoints]) {
  real sols[kMaxIkSolutions][kJoints];
  bool up[kMaxIkSolutions];
  IkStatus st;
  const int n = inverseAll(tcp, approach, j6, opt.q4PrevDeg, sols, up, st);
  if (n == 0) return st;
  const real(*lim)[2] = opt.limits ? opt.limits : defaultLimits();
  static const real kZero[kJoints] = {0, 0, 0, 0, 0};
  const real* ref = opt.qRef ? opt.qRef : kZero;

  auto dist = [&](int i) {
    real d = 0;
    for (int k = 0; k < kJoints; ++k) d += fabs(sols[i][k] - ref[k]);
    return d;
  };

  bool ok[kMaxIkSolutions];
  int nOk = 0;
  for (int i = 0; i < n; ++i) {
    ok[i] = !opt.checkLimits || inLimits(sols[i], lim);
    nOk += ok[i];
  }
  if (nOk == 0) return IkStatus::kJointLimit;
  if (opt.checkCollision) {
    int nSafe = 0;
    for (int i = 0; i < n; ++i) {
      if (ok[i] && collides(sols[i])) ok[i] = false;
      nSafe += ok[i];
    }
    if (nSafe == 0) return IkStatus::kCollision;
  }
  bool anyPref = false;
  if (opt.elbowPreference >= 0)
    for (int i = 0; i < n; ++i) anyPref |= ok[i] && (up[i] == (opt.elbowPreference == 1));
  int best = -1;
  real bestD = 0;
  for (int i = 0; i < n; ++i) {
    if (!ok[i]) continue;
    if (anyPref && up[i] != (opt.elbowPreference == 1)) continue;
    const real d = dist(i);
    if (best < 0 || d < bestD) {
      best = i;
      bestD = d;
    }
  }
  for (int k = 0; k < kJoints; ++k) qOut[k] = sols[best][k];
  return IkStatus::kOk;
}

// ------------------------------------------------------------------ servo mapping
void jointToServo(const Calibration& c, const real q[kJoints], real j6, real s[kServos]) {
  for (int i = 0; i < kServos; ++i) {
    const real v = i < kJoints ? q[i] : j6;
    s[i] = 90 + c.dir[i] * c.scale[i] * v + c.trim[i];
  }
}

void servoToJoint(const Calibration& c, const real s[kServos], real q[kJoints], real& j6) {
  for (int i = 0; i < kServos; ++i) {
    const real v = (s[i] - 90 - c.trim[i]) / (c.dir[i] * c.scale[i]);
    if (i < kJoints)
      q[i] = v;
    else
      j6 = v;
  }
}

real servoToPulseUs(const Calibration& c, real s) {
  return c.pulseMinUs + clampR(s, 0, 180) / 180 * (c.pulseMaxUs - c.pulseMinUs);
}

bool servoInRange(const real s[kServos]) {
  for (int i = 0; i < kServos; ++i)
    if (s[i] < 0 || s[i] > 180) return false;
  return true;
}

// ------------------------------------------------------------------ statics
void gravityTorques(const real q[kJoints], real payloadG, real tau[kJoints]) {
  Frame F[kJoints];
  jointFrames(q, F);
  Vec3 com[7];
  real mass[7];
  com[0] = Vec3(data::LINK_COM_MM[0]);
  mass[0] = data::LINK_MASS_G[0];
  for (int i = 1; i < 6; ++i) {
    com[i] = F[i - 1].apply(Vec3(data::LINK_COM_MM[i]));
    mass[i] = data::LINK_MASS_G[i];
  }
  int n = 6;
  if (payloadG > 0) {
    Vec3 a;
    forward(q, 10, com[6], a);
    mass[6] = payloadG;
    n = 7;
  }
  const Vec3 axes[kJoints] = {kAxZ, kAxY, kAxY, axJ4(), axJ5()};
  const Vec3 pts[kJoints] = {Vec3(0, 0, 0), pJ2(), pJ3(), pW(), pW()};
  const Vec3 down(0, 0, -1);
  for (int k = 0; k < kJoints; ++k) {
    const Vec3 ax = F[k].R * axes[k];
    const Vec3 p = F[k].apply(pts[k]);
    real t = 0;
    for (int j = k + 1; j < n; ++j) t += mass[j] * (com[j] - p).cross(down).dot(ax);
    tau[k] = t / 10000;
  }
}

}  // namespace rk
