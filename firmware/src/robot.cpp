#include "robot.h"

#include <ArduinoJson.h>
#include <LittleFS.h>
#include <freertos/semphr.h>

#include "config.h"
#include "robot_data.h"
#include "servo_output.h"

namespace robot {
namespace {

SemaphoreHandle_t g_mutex = nullptr;
motion::Controller g_ctl;
persist::Session g_session;
persist::FeedbackCal g_fb;
Mode g_mode = Mode::kBoot;
Waypoint g_prog[kMaxWaypoints];
int g_progLen = 0;
bool g_playLoop = false;
int g_playNext = -1;   // next program step to put into the motion queue, -1 when all are queued
bool g_shutdownPending = false;
bool g_outputs = false;
float g_vbus = NAN;
float g_fbDeg[6] = {NAN, NAN, NAN, NAN, NAN, NAN};
bool g_fbOk = false;
uint32_t g_lastSave = 0;
bool g_railLost = false;   // servo supply missing (only with kVbusSensePin): pulses are off until it returns
motion::Pose g_savedPose;
int g_savedStep = -2;

constexpr const char* kProgramFile = "/program.json";

motion::Pose parkPose() {
  motion::Pose p;
  for (int i = 0; i < rk::kJoints; ++i) p.q[i] = rk::data::PARK_Q[i];
  p.j6 = rk::data::PARK_J6;
  return p;
}

bool feedbackComplete() {
  for (int i = 0; i < rk::kJoints; ++i)
    if (cfg::kFeedbackPins[i] < 0 || !g_fb.valid[i]) return false;
  return true;
}

void readFeedback() {
  float mv[6];
  readFeedbackMv(mv);
  g_fbOk = feedbackComplete();
  for (int i = 0; i < 6; ++i)
    g_fbDeg[i] = (g_fb.valid[i] && !isnan(mv[i])) ? (mv[i] - g_fb.mv0[i]) * 180.0f / (g_fb.mv180[i] - g_fb.mv0[i]) : NAN;
}

void softStart() {
  servo_output::setRailPower(true);
  delay(150);
  for (int i = rk::kServos - 1; i >= 0; --i) {   // gripper first, base last
    servo_output::enable(i, true);
    delay(cfg::kSoftStartGapMs);
  }
  g_outputs = true;
}

void outputsOff() {
  servo_output::disableAll();
  servo_output::setRailPower(false);
  g_outputs = false;
}

void saveSessionNow() {
  g_session.pose = g_ctl.commanded();
  // During boot and recovery the record still describes the interrupted work: keep it for "resume".
  if (g_mode != Mode::kBoot && g_mode != Mode::kRecovery) {
    const bool playing = g_mode == Mode::kPlaying;
    const int tag = g_ctl.currentTag();
    if (!playing) g_session.programStep = -1;
    else if (tag >= 0 || !g_session.playing) g_session.programStep = tag;   // -1 = lifting before a resume
    g_session.playing = playing;
    g_session.loop = g_playLoop;
  }
  persist::saveSession(g_session);
  g_savedPose = g_session.pose;
  g_savedStep = g_session.programStep;
  g_lastSave = millis();
}

float readVbus() {
  return analogReadMilliVolts(cfg::kVbusSensePin) / 1000.0f * cfg::kVbusDivider;
}

bool poseChanged(const motion::Pose& a, const motion::Pose& b) {
  for (int i = 0; i < rk::kJoints; ++i)
    if (fabs(a.q[i] - b.q[i]) > 0.5f) return true;
  return fabs(a.j6 - b.j6) > 1;
}

void loadProgram() {
  g_progLen = 0;
  File f = LittleFS.open(kProgramFile, "r");
  if (!f) return;
  JsonDocument doc;
  if (deserializeJson(doc, f)) return;
  for (JsonObject s : doc["steps"].as<JsonArray>()) {
    if (g_progLen >= kMaxWaypoints) break;
    Waypoint& w = g_prog[g_progLen++];
    for (int i = 0; i < rk::kJoints; ++i) w.pose.q[i] = s["q"][i] | 0.0f;
    w.pose.j6 = s["j6"] | 10.0f;
    w.linear = s["linear"] | false;
    w.dwell = s["dwell"] | 0.0f;
  }
}

bool enqueueStep(int i, String& err) {
  const Waypoint& w = g_prog[i];
  bool ok;
  if (w.linear) {
    rk::Vec3 p, a;
    rk::forward(w.pose.q, w.pose.j6, p, a);
    ok = g_ctl.moveLinear(p, a, w.pose.j6, cfg::kDefaultLinearSpeed, i, err);
  } else {
    ok = g_ctl.moveJoints(w.pose, 1, i, err);
  }
  if (ok && w.dwell > 0) g_ctl.dwell(w.dwell, i);
  return ok;
}

// Programs can be longer than the motion queue: steps are fed in as the queue drains.
bool feedProgram(String& err) {
  while (g_playNext >= 0 && g_playNext < g_progLen && g_ctl.freeSlots() >= 2) {
    if (!enqueueStep(g_playNext, err)) {
      err = "step " + String(g_playNext + 1) + ": " + err;
      return false;
    }
    ++g_playNext;
  }
  if (g_playNext >= g_progLen) g_playNext = -1;
  return true;
}

bool retreatUp(float mm, String& err) {
  rk::Vec3 p, a;
  const motion::Pose& c = g_ctl.commanded();
  rk::forward(c.q, c.j6, p, a);
  return g_ctl.moveLinear(p + rk::Vec3(0, 0, mm), a, c.j6, 30, -1, err);
}

}  // namespace

Lock::Lock() { xSemaphoreTakeRecursive(g_mutex, portMAX_DELAY); }
Lock::~Lock() { xSemaphoreGiveRecursive(g_mutex); }

const char* modeName(Mode m) {
  switch (m) {
    case Mode::kBoot: return "boot";
    case Mode::kIdle: return "idle";
    case Mode::kMoving: return "moving";
    case Mode::kPlaying: return "playing";
    case Mode::kStreaming: return "streaming";
    case Mode::kRecovery: return "recovery";
    case Mode::kParked: return "parked";
    case Mode::kFault: return "fault";
  }
  return "?";
}

void begin() {
  g_mutex = xSemaphoreCreateRecursiveMutex();
  servo_output::begin();          // pins silent: analog servos stay limp
  persist::begin();
  LittleFS.begin(true);
  if (cfg::kButtonPin >= 0) pinMode(cfg::kButtonPin, INPUT_PULLUP);

  rk::Calibration cal;
  rk::defaultCalibration(cal);
  persist::loadCalibration(cal);
  persist::loadFeedback(g_fb);
  const bool haveSession = persist::loadSession(g_session);
  if (!haveSession) g_session.pose = parkPose();
  loadProgram();

  // 1. Where is the arm? Measured if feedback is fitted, otherwise the last pose we commanded.
  motion::Pose start = g_session.clean ? parkPose() : g_session.pose;
  readFeedback();
  if (g_fbOk) {
    float s[6];
    for (int i = 0; i < 6; ++i) {
      s[i] = isnan(g_fbDeg[i]) ? 0 : g_fbDeg[i];
    }
    rk::real sd[6], q[5], j6;
    for (int i = 0; i < 6; ++i) sd[i] = s[i];
    rk::servoToJoint(cal, sd, q, j6);
    for (int i = 0; i < rk::kJoints; ++i) start.q[i] = q[i];
    if (!isnan(g_fbDeg[5])) start.j6 = j6;
  }
  const bool powerWasLost = haveSession && !g_session.clean;

  // 2. Command that pose before any pulse goes out, then wake the servos one by one.
  g_ctl.begin(start, cal);
  if (cfg::kVbusSensePin >= 0) g_vbus = readVbus();
  if (cfg::kVbusSensePin >= 0 && g_vbus < cfg::kVbusLowVolts)
    g_railLost = true;   // USB powered first: service() wakes the servos when the 6 V supply is on
  else
    softStart();

  // 3. Mark the session as running: an unexpected power cut from now on is detectable.
  g_session.clean = false;
  g_session.bootCount++;
  saveSessionNow();
  g_mode = powerWasLost ? Mode::kRecovery : Mode::kIdle;
}

void controlTick() {
  Lock l;
  g_ctl.tick(1.0f / cfg::kControlHz);
  if (g_ctl.fault()[0] && g_mode != Mode::kFault) g_mode = Mode::kFault;
  if (g_mode == Mode::kPlaying) {
    String e;
    if (g_playNext < 0 && !g_ctl.busy() && g_playLoop) g_playNext = 0;
    if (!feedProgram(e)) {
      g_ctl.stop();
      g_playNext = -1;
      g_mode = Mode::kIdle;
    } else if (g_playNext < 0 && !g_ctl.busy()) {
      g_mode = Mode::kIdle;
    }
  } else if ((g_mode == Mode::kMoving || g_mode == Mode::kStreaming) && !g_ctl.busy()) {
    g_mode = Mode::kIdle;
  }
}

void service() {
  const uint32_t now = millis();
  // ---- supply monitor: save the session the moment the servo rail collapses
  if (cfg::kVbusSensePin >= 0) {
    g_vbus = readVbus();
    static uint32_t since = 0;   // start of the current low (or, after a loss, good) spell
    const bool change = g_railLost ? g_vbus > cfg::kVbusLowVolts + 0.5f : g_outputs && g_vbus < cfg::kVbusLowVolts;
    if (!change) {
      since = 0;
    } else if (!since) {
      since = now ? now : 1;
    } else if (!g_railLost && now - since > 30) {
      Lock l;
      saveSessionNow();             // once, while the mode still tells what was running
      g_ctl.stop();
      g_shutdownPending = false;
      g_playNext = -1;
      g_mode = Mode::kRecovery;     // when the rail returns, the operator decides how to continue
      outputsOff();                 // no pulses: the servos must not all jump when the rail returns
      g_railLost = true;
      since = 0;
    } else if (g_railLost && now - since > 500) {
      Lock l;
      softStart();
      g_railLost = false;
      since = 0;
    }
  }
  // ---- stop button: short press = stop, hold 2 s = park
  if (cfg::kButtonPin >= 0) {
    static uint32_t pressedAt = 0;
    static bool stopped = false, parked = false;
    const bool down = digitalRead(cfg::kButtonPin) == LOW;
    if (down && !pressedAt) {
      pressedAt = now ? now : 1;
      stopped = parked = false;
    } else if (down && !stopped && now - pressedAt > 40) {   // debounced: opening a COM port can blip GPIO0
      stopped = true;
      Lock l;
      stop();
    } else if (down && !parked && now - pressedAt > 2000) {
      parked = true;
      Lock l;
      String e;
      park(e);
    } else if (!down) {
      pressedAt = 0;
    }
  }
  // ---- potentiometer feedback at 10 Hz
  static uint32_t lastFb = 0;
  if (now - lastFb > 100) {
    lastFb = now;
    readFeedback();
  }
  // ---- session record (power-loss recovery)
  Lock l;
  if (g_shutdownPending && !g_ctl.busy()) {
    g_shutdownPending = false;
    g_session.clean = true;
    g_mode = Mode::kParked;
    saveSessionNow();
    outputsOff();
    return;
  }
  if (g_mode == Mode::kParked || g_mode == Mode::kBoot || g_mode == Mode::kRecovery) return;
  const bool moving = g_ctl.busy();
  const int step = g_mode == Mode::kPlaying ? g_ctl.currentTag() : -1;
  const bool due = moving ? (now - g_lastSave > cfg::kSessionSavePeriodMs) : true;
  if (due && (poseChanged(g_ctl.commanded(), g_savedPose) || step != g_savedStep)) saveSessionNow();
}

Mode mode() { return g_mode; }
motion::Controller& controller() { return g_ctl; }
const persist::Session& session() { return g_session; }
float vbus() { return g_vbus; }
bool outputsOn() { return g_outputs; }

bool feedback(float deg[6]) {
  for (int i = 0; i < 6; ++i) deg[i] = g_fbDeg[i];
  return g_fbOk;
}

bool acceptMotion(String& err) {
  if (g_railLost) {
    err = "servo supply is off";
    return false;
  }
  switch (g_mode) {
    case Mode::kRecovery: err = "power was lost: choose resume, park or dismiss first"; return false;
    case Mode::kParked: err = "servos are off: send power_on first"; return false;
    case Mode::kFault: err = String("fault: ") + g_ctl.fault() + " (send clear_fault)"; return false;
    case Mode::kBoot: err = "booting"; return false;
    default: break;
  }
  if (g_mode == Mode::kPlaying) {
    err = "a program is playing: stop it first";
    return false;
  }
  g_mode = Mode::kMoving;
  return true;
}

void clearFault() {
  g_ctl.clearFault();
  if (g_mode == Mode::kFault) g_mode = Mode::kIdle;
}

// Stop also acknowledges a fault: the arm is holding a valid pose, so control can resume.
void stop() {
  g_ctl.stop();
  g_ctl.clearFault();
  g_shutdownPending = false;
  g_playNext = -1;
  if (g_mode == Mode::kMoving || g_mode == Mode::kPlaying || g_mode == Mode::kStreaming || g_mode == Mode::kFault)
    g_mode = Mode::kIdle;
}

bool stream(const motion::Pose& target, String& err) {
  if (g_mode != Mode::kStreaming && !acceptMotion(err)) return false;
  if (!g_ctl.stream(target, err)) {
    if (g_mode == Mode::kMoving && !g_ctl.busy()) g_mode = Mode::kIdle;
    return false;
  }
  g_mode = Mode::kStreaming;
  return true;
}

bool park(String& err) {
  if (g_mode == Mode::kPlaying) stop();
  if (!acceptMotion(err)) return false;
  return g_ctl.moveJoints(parkPose(), 0.7f, -1, err);
}

bool ready(String& err) {
  if (!acceptMotion(err)) return false;
  return g_ctl.movePose(rk::Vec3(rk::data::READY_TCP), rk::Vec3(rk::data::READY_APPROACH), rk::data::READY_J6, 0.8f,
                        -1, err);
}

bool shutdown(String& err) {
  if (!park(err)) return false;
  g_shutdownPending = true;
  return true;
}

bool powerOn(String& err) {
  if (g_mode != Mode::kParked) {
    err = "servos are already on";
    return false;
  }
  if (cfg::kVbusSensePin >= 0 && g_vbus < cfg::kVbusLowVolts) {
    err = "servo supply is off";
    return false;
  }
  g_ctl.resetTo(g_ctl.commanded());
  softStart();
  g_session.clean = false;
  saveSessionNow();
  g_mode = Mode::kIdle;
  return true;
}

bool recover(const String& action, String& err) {
  if (g_mode != Mode::kRecovery) {
    err = "not in recovery";
    return false;
  }
  if (action != "resume" && action != "park" && action != "dismiss") {
    err = "action must be resume, park or dismiss";
    return false;
  }
  if (g_railLost) {
    err = "servo supply is off";
    return false;
  }
  if (action == "dismiss") {
    g_mode = Mode::kIdle;
    return true;
  }
  g_mode = Mode::kMoving;
  String e;
  retreatUp(40, e);   // best effort: lift the gripper clear of whatever it was touching
  if (action == "park") return g_ctl.moveJoints(parkPose(), 0.7f, -1, err);
  if (!g_session.playing || g_session.programStep < 0) return true;   // no program was running: just lifted
  return play(g_session.programStep, g_session.loop, err);
}

int programLength() { return g_progLen; }
const Waypoint& waypoint(int i) { return g_prog[i]; }

bool programAdd(const Waypoint& w, String& err) {
  if (g_progLen >= kMaxWaypoints) {
    err = "program full";
    return false;
  }
  g_prog[g_progLen++] = w;
  return programSave();
}

bool programDelete(int index, String& err) {
  if (index < 0 || index >= g_progLen) {
    err = "bad step index";
    return false;
  }
  if (g_mode == Mode::kPlaying) {
    err = "a program is playing: stop it first";
    return false;
  }
  for (int i = index; i + 1 < g_progLen; ++i) g_prog[i] = g_prog[i + 1];
  --g_progLen;
  return programSave();
}

void programClear() {
  g_progLen = 0;
  programSave();
}

bool programSave() {
  JsonDocument doc;
  JsonArray steps = doc["steps"].to<JsonArray>();
  for (int i = 0; i < g_progLen; ++i) {
    JsonObject s = steps.add<JsonObject>();
    JsonArray q = s["q"].to<JsonArray>();
    for (int k = 0; k < rk::kJoints; ++k) q.add(g_prog[i].pose.q[k]);
    s["j6"] = g_prog[i].pose.j6;
    s["linear"] = g_prog[i].linear;
    s["dwell"] = g_prog[i].dwell;
  }
  File f = LittleFS.open(kProgramFile, "w");
  if (!f) return false;
  serializeJson(doc, f);
  return true;
}

bool play(int from, bool loop, String& err) {
  if (g_progLen == 0) {
    err = "program is empty";
    return false;
  }
  if (from < 0 || from >= g_progLen) from = 0;
  if (!acceptMotion(err)) return false;
  g_playNext = from;
  if (!feedProgram(err)) {
    g_ctl.stop();
    g_playNext = -1;
    g_mode = Mode::kIdle;
    return false;
  }
  g_playLoop = loop;
  g_mode = Mode::kPlaying;
  return true;
}

void setCalibration(const rk::Calibration& c) {
  g_ctl.setCalibration(c);
  persist::saveCalibration(c);
}

persist::FeedbackCal& feedbackCal() { return g_fb; }

void readFeedbackMv(float mv[6]) {
  for (int i = 0; i < 6; ++i) {
    if (cfg::kFeedbackPins[i] < 0) {
      mv[i] = NAN;
      continue;
    }
    uint32_t sum = 0;
    for (int k = 0; k < 8; ++k) sum += analogReadMilliVolts(cfg::kFeedbackPins[i]);
    mv[i] = sum / 8.0f;
  }
}

}  // namespace robot
