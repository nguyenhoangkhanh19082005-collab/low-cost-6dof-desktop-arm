#include "persist.h"

#include <Preferences.h>

namespace persist {
namespace {

Preferences g_prefs;
constexpr uint16_t kCalVersion = 1;
constexpr uint16_t kSessionVersion = 1;
constexpr uint16_t kFeedbackVersion = 1;

template <typename T>
bool getBlob(const char* key, uint16_t version, T& out) {
  struct {
    uint16_t v;
    T data;
  } buf;
  if (g_prefs.getBytesLength(key) != sizeof(buf)) return false;
  g_prefs.getBytes(key, &buf, sizeof(buf));
  if (buf.v != version) return false;
  out = buf.data;
  return true;
}

template <typename T>
void putBlob(const char* key, uint16_t version, const T& in) {
  struct {
    uint16_t v;
    T data;
  } buf{version, in};
  g_prefs.putBytes(key, &buf, sizeof(buf));
}

}  // namespace

void begin() { g_prefs.begin("robot6dof", false); }

bool loadCalibration(rk::Calibration& c) { return getBlob("cal", kCalVersion, c); }
void saveCalibration(const rk::Calibration& c) { putBlob("cal", kCalVersion, c); }
bool loadSession(Session& s) { return getBlob("session", kSessionVersion, s); }
void saveSession(const Session& s) { putBlob("session", kSessionVersion, s); }
bool loadFeedback(FeedbackCal& f) { return getBlob("fb", kFeedbackVersion, f); }
void saveFeedback(const FeedbackCal& f) { putBlob("fb", kFeedbackVersion, f); }

void loadWifi(String& ssid, String& pass) {
  ssid = g_prefs.getString("wifi_ssid", "");
  pass = g_prefs.getString("wifi_pass", "");
}

void saveWifi(const String& ssid, const String& pass) {
  g_prefs.putString("wifi_ssid", ssid);
  g_prefs.putString("wifi_pass", pass);
}

}  // namespace persist
