// Host test of the application layer (firmware/src/robot.cpp): power-loss recovery, supply
// monitoring and the stop button. Built with kVbusSensePin = 10, see run_host_test.py.
#include "../../src/robot.cpp"   // included as source: a reboot is simulated by resetting its state

#include <cstdio>

uint32_t g_ms = 1000;
float g_railVolts = 6;
int g_button = HIGH;

namespace servo_output {
bool g_enabled[6];
int g_wakeUps = 0;
void begin() {}
void setPulseUs(int, float) {}
void enable(int i, bool on) {
  if (on && !g_enabled[i]) ++g_wakeUps;
  g_enabled[i] = on;
}
bool enabled(int i) { return g_enabled[i]; }
void disableAll() {
  for (bool& e : g_enabled) e = false;
}
void setRailPower(bool) {}
bool railPower() { return true; }
}  // namespace servo_output

namespace persist {   // the flash: survives reboot()
Session g_flash;
bool g_has = false;
int g_writes = 0;
void begin() {}
bool loadCalibration(rk::Calibration&) { return false; }
void saveCalibration(const rk::Calibration&) {}
bool loadSession(Session& s) {
  if (g_has) s = g_flash;
  return g_has;
}
void saveSession(const Session& s) {
  g_flash = s;
  g_has = true;
  ++g_writes;
}
bool loadFeedback(FeedbackCal&) { return false; }
void saveFeedback(const FeedbackCal&) {}
}  // namespace persist

namespace {
int g_failed = 0;
void check(bool ok, const char* what) {
  printf("%s %s\n", ok ? "ok  " : "FAIL", what);
  if (!ok) ++g_failed;
}

void run(int ms) {   // 1 ms main loop, 20 ms control task
  for (int i = 0; i < ms; ++i) {
    ++g_ms;
    robot::service();
    if (g_ms % 20 == 0) robot::controlTick();
  }
}

bool runUntil(robot::Mode m, int ms) {
  for (int i = 0; i < ms && robot::mode() != m; ++i) run(1);
  return robot::mode() == m;
}

void reboot() {
  servo_output::disableAll();
  robot::g_mode = robot::Mode::kBoot;
  robot::g_ctl = motion::Controller();
  robot::g_session = persist::Session();
  robot::g_playNext = -1;
  robot::g_playLoop = robot::g_outputs = robot::g_railLost = robot::g_shutdownPending = false;
  robot::g_savedStep = -2;
  robot::begin();
}

void playToStep(int step) {
  String e;
  check(robot::play(0, false, e), "program starts");
  for (int i = 0; i < 60000 && robot::controller().currentTag() < step; ++i) run(1);
  run(300);
}
}  // namespace

int main() {
  using robot::Mode;
  String e;
  reboot();
  check(robot::mode() == Mode::kIdle && robot::outputsOn(), "first boot: idle, servos on");
  for (float j1 : {20.f, -20.f, 30.f, -30.f}) {
    robot::Waypoint w;
    w.pose = robot::parkPose();
    w.pose.q[0] = j1;
    robot::programAdd(w, e);
  }

  // power cut to the whole robot in the middle of a program
  playToStep(2);
  reboot();
  check(robot::mode() == Mode::kRecovery, "power cut: boots into recovery");
  check(robot::session().playing && robot::session().programStep == 2, "interrupted step is remembered");
  run(3000);
  check(persist::g_flash.playing && persist::g_flash.programStep == 2, "record survives waiting in recovery");
  reboot();
  check(robot::session().playing && robot::session().programStep == 2, "record survives a second power cut");
  check(!robot::recover("bogus", e) && !robot::controller().busy(), "unknown recovery action does not move the arm");
  check(!robot::ready(e), "motion refused before the operator decides");
  check(robot::recover("resume", e) && robot::mode() == Mode::kPlaying, "resume continues the program");
  check(runUntil(Mode::kIdle, 60000) && fabs(robot::controller().commanded().q[0] + 30) < 0.01, "program finishes");

  // servo supply lost while the ESP32 stays on USB power
  playToStep(1);
  int writes = persist::g_writes;
  g_railVolts = 0;
  run(2000);
  check(robot::mode() == Mode::kRecovery && !robot::outputsOn(), "supply lost: stopped, pulses off");
  check(persist::g_writes - writes <= 2, "flash is not written over and over while the supply is off");
  check(robot::session().playing && robot::session().programStep == 1, "supply lost: step is remembered");
  check(!robot::recover("resume", e), "resume refused while the supply is off");
  int wakes = servo_output::g_wakeUps;
  g_railVolts = 6;
  run(700);
  check(robot::outputsOn() && servo_output::g_wakeUps == wakes + 6, "supply back: servos wake one by one");
  check(robot::recover("park", e) && runUntil(Mode::kIdle, 60000), "recover by parking");

  // orderly shutdown
  check(robot::shutdown(e) && runUntil(Mode::kParked, 60000) && !robot::outputsOn(), "shutdown parks, servos off");
  reboot();
  check(robot::mode() == Mode::kIdle, "after an orderly shutdown: normal start");

  // USB plugged in before the 6 V supply
  g_railVolts = 0;
  reboot();
  check(!robot::outputsOn() && !robot::ready(e), "boot without servo supply: silent, motion refused");
  g_railVolts = 6;
  run(700);
  check(robot::outputsOn(), "supply switched on later: servos start");
  check(robot::recover("dismiss", e), "dismiss recovery");

  // stop button (shared with GPIO0 / BOOT)
  check(robot::ready(e), "ready accepted");
  run(200);
  g_button = LOW;
  run(10);
  g_button = HIGH;
  run(10);
  check(robot::mode() == Mode::kMoving, "10 ms blip on GPIO0 is ignored");
  g_button = LOW;
  run(100);
  check(robot::mode() == Mode::kIdle, "button press stops");
  run(2000);
  check(robot::mode() == Mode::kMoving, "holding it 2 s parks");
  g_button = HIGH;

  printf("RESULT: %s\n", g_failed ? "FAILED" : "ALL PASSED");
  return g_failed != 0;
}
