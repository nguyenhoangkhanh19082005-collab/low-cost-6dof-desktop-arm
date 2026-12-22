// robot_kinematics - closed-form kinematics of the robot6dof arm (C++ port of kinematics/kinematics.py).
//
// Base frame: origin on the J1 axis at table level, x forward, y left, z up. Millimetres, degrees.
// Zero pose = assembly pose = every servo at 90 deg. Geometry lives in robot_data.h (generated).
//
// The numeric type is float by default (hardware FPU on the ESP32-S3). Define RK_USE_DOUBLE to
// build the reference/host-test version in double precision.
#pragma once

#include <stdint.h>

namespace rk {

#ifdef RK_USE_DOUBLE
using real = double;
#else
using real = float;
#endif

constexpr int kJoints = 5;   // positioning joints J1..J5
constexpr int kServos = 6;   // J1..J5 + gripper J6
constexpr int kMaxIkSolutions = 8;

struct Vec3 {
  real x = 0, y = 0, z = 0;
  Vec3() = default;
  Vec3(real x_, real y_, real z_) : x(x_), y(y_), z(z_) {}
  explicit Vec3(const double* v) : x(static_cast<real>(v[0])), y(static_cast<real>(v[1])), z(static_cast<real>(v[2])) {}
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(real s) const { return {x * s, y * s, z * s}; }
  real dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
  real norm() const;
  Vec3 normalized() const;
};

struct Mat3 {
  real m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  Vec3 operator*(const Vec3& v) const;
  Mat3 operator*(const Mat3& o) const;
  Mat3 transposed() const;
  Vec3 col(int c) const { return {m[0][c], m[1][c], m[2][c]}; }
};

// Rigid transform x' = R x + t
struct Frame {
  Mat3 R;
  Vec3 t;
  Vec3 apply(const Vec3& v) const { return R * v + t; }
  Frame operator*(const Frame& o) const { return {R * o.R, R * o.t + t}; }
};

enum class IkStatus : uint8_t {
  kOk = 0,
  kOutOfReach = 1,   // also: target too close to the J1 axis
  kJointLimit = 3,
  kCollision = 4,
};
const char* ikStatusText(IkStatus s);

// Servo mapping: servo_deg = 90 + dir * scale * joint_deg + trim
struct Calibration {
  real dir[kServos];
  real scale[kServos];
  real trim[kServos];
  real pulseMinUs;   // pulse width for servo 0 deg
  real pulseMaxUs;   // pulse width for servo 180 deg
  real limits[kJoints][2];
};
void defaultCalibration(Calibration& c);

// ---- basic maths
Mat3 rotation(const Vec3& unitAxis, real angleRad);

// ---- gripper
real gripperGap(real j6Deg);          // distance between the jaw pads (mm)
real gripperJ6ForGap(real gapMm);     // inverse, clamped to the J6 travel
real tcpLength(real j6Deg);           // wrist centre -> TCP along the tool axis (mm)

// ---- forward kinematics
void jointFrames(const real q[kJoints], Frame out[kJoints]);   // cumulative T1..T5
void forward(const real q[kJoints], real j6Deg, Vec3& tcp, Vec3& approach);
Vec3 tipPosition(const real q[kJoints], real j6Deg);           // jaw tips (calibration pointer)

// ---- collision (table + base/waist) using CAD hull points; true = collides
bool collides(const real q[kJoints]);
real lowestPoint(const real q[kJoints]);

// ---- inverse kinematics
// All solutions (up to 8), limits not checked. Returns the count; status set when 0.
int inverseAll(const Vec3& tcp, const Vec3& approach, real j6Deg, real q4PrevDeg,
               real sols[kMaxIkSolutions][kJoints], bool elbowUp[kMaxIkSolutions], IkStatus& status);

struct IkOptions {
  const real (*limits)[2] = nullptr;   // nullptr = limits from robot_data.h
  const real* qRef = nullptr;          // pick the valid solution closest to this pose (default: zero)
  int elbowPreference = 1;             // 1 elbow up, 0 elbow down, -1 no preference
  bool checkLimits = true;
  bool checkCollision = true;
  real q4PrevDeg = 0;                  // J4 to keep at the wrist singularity
};
IkStatus inverse(const Vec3& tcp, const Vec3& approach, real j6Deg, const IkOptions& opt, real qOut[kJoints]);

// ---- servo mapping
void jointToServo(const Calibration& c, const real q[kJoints], real j6Deg, real servoDeg[kServos]);
void servoToJoint(const Calibration& c, const real servoDeg[kServos], real q[kJoints], real& j6Deg);
real servoToPulseUs(const Calibration& c, real servoDeg);
bool servoInRange(const real servoDeg[kServos]);

// ---- statics: gravity torque (kg*cm) about J1..J5, payload in grams at the TCP
void gravityTorques(const real q[kJoints], real payloadG, real tauOut[kJoints]);

// ---- helpers
real wrapDeg(real deg);
bool inLimits(const real q[kJoints], const real (*limits)[2]);

}  // namespace rk
