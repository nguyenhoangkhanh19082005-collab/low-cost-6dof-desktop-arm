#include "protocol.h"

#include <ArduinoJson.h>
#include <WiFi.h>

#include "config.h"
#include "persist.h"
#include "robot.h"
#include "robot_data.h"
#include "robot_kinematics.h"

namespace protocol {
namespace {

using rk::real;
using rk::Vec3;

template <typename T>
void putArray(JsonObject o, const char* key, const T* v, int n, int decimals = 2) {
  JsonArray a = o[key].to<JsonArray>();
  const float f = powf(10, decimals);
  for (int i = 0; i < n; ++i) a.add(roundf(static_cast<float>(v[i]) * f) / f);
}

bool readVec3(JsonVariantConst v, Vec3& out) {
  if (!v.is<JsonArrayConst>() || v.size() != 3) return false;
  out = Vec3(v[0].as<float>(), v[1].as<float>(), v[2].as<float>());
  return true;
}

bool readJoints(JsonVariantConst v, real q[rk::kJoints]) {
  if (!v.is<JsonArrayConst>() || v.size() != rk::kJoints) return false;
  for (int i = 0; i < rk::kJoints; ++i) q[i] = v[i].as<float>();
  return true;
}

void putPose(JsonObject o, const motion::Pose& p) {
  putArray(o, "q", p.q, rk::kJoints);
  o["j6"] = roundf(p.j6 * 100) / 100;
}

// ------------------------------------------------------------------ command handlers
bool cmdMotion(const char* cmd, JsonObjectConst in, String& err) {
  motion::Controller& ctl = robot::controller();
  const motion::Pose& end = ctl.queueEnd();
  const float speed = in["speed"] | 1.0f;
  const float j6 = in["j6"] | static_cast<float>(end.j6);

  if (!strcmp(cmd, "move_joints")) {
    motion::Pose t = end;
    if (!readJoints(in["q"], t.q)) return err = "q must be 5 numbers", false;
    t.j6 = j6;
    return robot::acceptMotion(err) && ctl.moveJoints(t, speed, -1, err);
  }
  if (!strcmp(cmd, "move_pose") || !strcmp(cmd, "move_linear")) {
    Vec3 p, a;
    if (!readVec3(in["p"], p)) return err = "p must be [x, y, z] in mm", false;
    if (!readVec3(in["a"], a)) a = Vec3(0, 0, -1);
    if (!robot::acceptMotion(err)) return false;
    return !strcmp(cmd, "move_pose") ? ctl.movePose(p, a, j6, speed, -1, err)
                                     : ctl.moveLinear(p, a, j6, in["speed"] | cfg::kDefaultLinearSpeed, -1, err);
  }
  if (!strcmp(cmd, "jog_joint")) {
    return robot::acceptMotion(err) && ctl.jogJoint((in["j"] | 0) - 1, in["d"] | 0.0f, err);
  }
  if (!strcmp(cmd, "jog_cart")) {
    Vec3 d;
    if (!readVec3(in["d"], d)) return err = "d must be [dx, dy, dz] in mm", false;
    return robot::acceptMotion(err) && ctl.jogCartesian(d, err);
  }
  if (!strcmp(cmd, "gripper")) {
    motion::Pose t = end;
    t.j6 = in["gap"].is<float>() ? rk::gripperJ6ForGap(in["gap"].as<float>()) : j6;
    return robot::acceptMotion(err) && ctl.moveJoints(t, 1, -1, err);
  }
  if (!strcmp(cmd, "stream")) {   // ROS 2 / live sliders: latest target wins, speed-limited
    motion::Pose t = end;
    if (!readJoints(in["q"], t.q)) return err = "q must be 5 numbers", false;
    t.j6 = j6;
    return robot::stream(t, err);
  }
  if (!strcmp(cmd, "servo_raw")) {   // calibration: command servo angles directly (still limit-checked)
    JsonArrayConst s = in["s"];
    if (s.size() != rk::kServos) return err = "s must be 6 servo angles", false;
    real sd[rk::kServos];
    for (int i = 0; i < rk::kServos; ++i) sd[i] = s[i].as<float>();
    motion::Pose t;
    rk::servoToJoint(ctl.calibration(), sd, t.q, t.j6);
    return robot::acceptMotion(err) && ctl.moveJoints(t, 0.5f, -1, err);
  }
  err = "unknown command";
  return false;
}

}  // namespace

String status() {
  JsonDocument doc;
  JsonObject o = doc.to<JsonObject>();
  robot::Lock l;
  const motion::Controller& ctl = robot::controller();
  const motion::Pose& c = ctl.commanded();
  o["t"] = "status";
  o["mode"] = robot::modeName(robot::mode());
  o["ms"] = millis();
  putPose(o, c);
  real s[rk::kServos], us[rk::kServos], tau[rk::kJoints];
  ctl.servoDegrees(s);
  for (int i = 0; i < rk::kServos; ++i) us[i] = rk::servoToPulseUs(ctl.calibration(), s[i]);
  putArray(o, "servo", s, rk::kServos, 1);
  putArray(o, "us", us, rk::kServos, 0);
  Vec3 p, a;
  rk::forward(c.q, c.j6, p, a);
  const real pv[3] = {p.x, p.y, p.z}, av[3] = {a.x, a.y, a.z};
  putArray(o, "tcp", pv, 3, 1);
  putArray(o, "approach", av, 3, 3);
  o["gap"] = roundf(rk::gripperGap(c.j6) * 10) / 10;
  rk::gravityTorques(c.q, 0, tau);
  putArray(o, "tau", tau, rk::kJoints, 2);
  o["queue"] = ctl.busy();
  o["step"] = ctl.currentTag();
  o["fault"] = ctl.fault();
  o["outputs"] = robot::outputsOn();
  const float vb = robot::vbus();
  if (!isnan(vb)) o["vbus"] = roundf(vb * 100) / 100;
  float fb[6];
  if (robot::feedback(fb)) putArray(o, "fb", fb, 6, 1);
  o["program"] = robot::programLength();
  if (robot::mode() == robot::Mode::kRecovery) {
    const persist::Session& s0 = robot::session();
    JsonObject r = o["recovery"].to<JsonObject>();
    r["playing"] = s0.playing;
    r["step"] = s0.programStep;
  }
  String out;
  serializeJson(doc, out);
  return out;
}

String handle(const String& line) {
  JsonDocument in, outDoc;
  JsonObject out = outDoc.to<JsonObject>();
  out["t"] = "reply";
  if (deserializeJson(in, line) || !in["cmd"].is<const char*>()) {
    out["ok"] = false;
    out["err"] = "expected a JSON object with a \"cmd\" field";
    String s;
    serializeJson(outDoc, s);
    return s;
  }
  const char* cmd = in["cmd"];
  out["cmd"] = cmd;
  if (!in["id"].isNull()) out["id"] = in["id"];
  String err;
  bool ok = true;
  {
    robot::Lock l;
    JsonObjectConst a = in.as<JsonObjectConst>();
    // Any command but a live-slider update ends live control: it starts from the real pose.
    if (strcmp(cmd, "stream") && strcmp(cmd, "status") && strcmp(cmd, "ping")) robot::controller().settle();
    if (!strcmp(cmd, "ping")) {
      out["fw"] = "robot6dof 1.0";
    } else if (!strcmp(cmd, "status")) {
      // the status line follows separately
    } else if (!strcmp(cmd, "stop")) {
      robot::stop();
    } else if (!strcmp(cmd, "clear_fault")) {
      robot::clearFault();
    } else if (!strcmp(cmd, "park")) {
      ok = robot::park(err);
    } else if (!strcmp(cmd, "ready")) {
      ok = robot::ready(err);
    } else if (!strcmp(cmd, "shutdown")) {
      ok = robot::shutdown(err);
    } else if (!strcmp(cmd, "power_on")) {
      ok = robot::powerOn(err);
    } else if (!strcmp(cmd, "recover")) {
      ok = robot::recover(a["action"] | "", err);
    } else if (!strcmp(cmd, "program_add")) {
      robot::Waypoint w;
      w.pose = robot::controller().queueEnd();
      w.linear = a["linear"] | false;
      w.dwell = a["dwell"] | 0.0f;
      ok = robot::programAdd(w, err);
      out["length"] = robot::programLength();
    } else if (!strcmp(cmd, "program_delete")) {
      ok = robot::programDelete(a["index"] | -1, err);
    } else if (!strcmp(cmd, "program_clear")) {
      robot::programClear();
    } else if (!strcmp(cmd, "program_get")) {
      JsonArray steps = out["steps"].to<JsonArray>();
      for (int i = 0; i < robot::programLength(); ++i) {
        JsonObject s = steps.add<JsonObject>();
        putPose(s, robot::waypoint(i).pose);
        s["linear"] = robot::waypoint(i).linear;
        s["dwell"] = robot::waypoint(i).dwell;
      }
    } else if (!strcmp(cmd, "play")) {
      ok = robot::play(a["from"] | 0, a["loop"] | false, err);
    } else if (!strcmp(cmd, "get_calib")) {
      const rk::Calibration& c = robot::controller().calibration();
      putArray(out, "dir", c.dir, 6, 0);
      putArray(out, "scale", c.scale, 6, 5);
      putArray(out, "trim", c.trim, 6, 3);
      out["pulse_min"] = c.pulseMinUs;
      out["pulse_max"] = c.pulseMaxUs;
      JsonArray lim = out["limits"].to<JsonArray>();
      for (int i = 0; i < rk::kJoints; ++i) {
        JsonArray r = lim.add<JsonArray>();
        r.add(c.limits[i][0]);
        r.add(c.limits[i][1]);
      }
    } else if (!strcmp(cmd, "set_calib")) {   // same keys as kinematics/calibration.json
      rk::Calibration c = robot::controller().calibration();
      for (int i = 0; i < rk::kServos; ++i) {
        if (a["dir"][i].is<float>()) c.dir[i] = a["dir"][i].as<float>() < 0 ? -1 : 1;
        if (a["scale"][i].is<float>()) c.scale[i] = a["scale"][i];
        if (a["trim_deg"][i].is<float>()) c.trim[i] = a["trim_deg"][i];
      }
      if (a["pulse_min_us"].is<float>()) c.pulseMinUs = a["pulse_min_us"];
      if (a["pulse_max_us"].is<float>()) c.pulseMaxUs = a["pulse_max_us"];
      for (int i = 0; i < rk::kJoints; ++i)
        if (a["joint_limits_deg"][i].size() == 2) {
          c.limits[i][0] = a["joint_limits_deg"][i][0];
          c.limits[i][1] = a["joint_limits_deg"][i][1];
        }
      ok = c.pulseMinUs >= 400 && c.pulseMaxUs <= 2600 && c.pulseMaxUs - c.pulseMinUs >= 500;
      for (int i = 0; i < rk::kServos; ++i) ok = ok && c.scale[i] > 0.5f && c.scale[i] < 2 && fabs(c.trim[i]) <= 45;
      for (int i = 0; i < rk::kJoints; ++i) ok = ok && c.limits[i][0] < c.limits[i][1];
      if (ok) robot::setCalibration(c);
      else err = "calibration values out of range";
    } else if (!strcmp(cmd, "fb_raw")) {
      float mv[6];
      robot::readFeedbackMv(mv);
      putArray(out, "mv", mv, 6, 0);
    } else if (!strcmp(cmd, "set_fb")) {   // {"mv0":[6], "mv180":[6]} measured at servo 0 and 180 deg
      persist::FeedbackCal& f = robot::feedbackCal();
      for (int i = 0; i < 6; ++i)
        if (a["mv0"][i].is<float>() && a["mv180"][i].is<float>()) {
          f.mv0[i] = a["mv0"][i];
          f.mv180[i] = a["mv180"][i];
          f.valid[i] = fabsf(f.mv180[i] - f.mv0[i]) > 200;
        }
      persist::saveFeedback(f);
    } else if (!strcmp(cmd, "set_wifi")) {
      persist::saveWifi(a["ssid"] | "", a["pass"] | "");
      out["note"] = "saved; reboot to join the network";
    } else if (!strcmp(cmd, "net")) {
      out["ap_ip"] = WiFi.softAPIP().toString();
      out["sta_ip"] = WiFi.localIP().toString();
    } else if (!strcmp(cmd, "reboot")) {
      out["ok"] = true;
      String s;
      serializeJson(outDoc, s);
      ESP.restart();
      return s;
    } else {
      ok = cmdMotion(cmd, a, err);
    }
  }
  out["ok"] = ok;
  if (!ok) out["err"] = err;
  String s;
  serializeJson(outDoc, s);
  return s;
}

}  // namespace protocol
