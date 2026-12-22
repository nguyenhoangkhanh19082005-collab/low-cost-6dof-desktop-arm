#include "servo_output.h"

#include <Arduino.h>
#include <driver/ledc.h>

#include "config.h"

namespace servo_output {
namespace {

constexpr ledc_mode_t kMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kTimer = LEDC_TIMER_0;
constexpr ledc_timer_bit_t kBits = LEDC_TIMER_14_BIT;
constexpr uint32_t kMaxDuty = (1u << 14) - 1;
constexpr float kFrameUs = 1e6f / cfg::kControlHz;

float g_pulse[6] = {1500, 1500, 1500, 1500, 1500, 1500};
bool g_on[6] = {false, false, false, false, false, false};
bool g_rail = false;

uint32_t dutyFor(float us) { return static_cast<uint32_t>(us / kFrameUs * kMaxDuty + 0.5f); }

void apply(int i) {
  const auto ch = static_cast<ledc_channel_t>(i);
  ledc_set_duty(kMode, ch, g_on[i] ? dutyFor(g_pulse[i]) : 0);
  ledc_update_duty(kMode, ch);
}

}  // namespace

void begin() {
  ledc_timer_config_t t = {};
  t.speed_mode = kMode;
  t.duty_resolution = kBits;
  t.timer_num = kTimer;
  t.freq_hz = cfg::kControlHz;
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);
  for (int i = 0; i < 6; ++i) {
    ledc_channel_config_t c = {};
    c.gpio_num = cfg::kServoPins[i];
    c.speed_mode = kMode;
    c.channel = static_cast<ledc_channel_t>(i);
    c.timer_sel = kTimer;
    c.duty = 0;
    c.hpoint = 0;
    ledc_channel_config(&c);
  }
  if (cfg::kServoPowerPin >= 0) {
    pinMode(cfg::kServoPowerPin, OUTPUT);
    setRailPower(false);
  }
}

void setPulseUs(int servo, float us) {
  if (servo < 0 || servo >= 6) return;
  g_pulse[servo] = constrain(us, 400.0f, 2600.0f);
  apply(servo);
}

void enable(int servo, bool on) {
  if (servo < 0 || servo >= 6) return;
  g_on[servo] = on;
  apply(servo);
}

bool enabled(int servo) { return servo >= 0 && servo < 6 && g_on[servo]; }

void disableAll() {
  for (int i = 0; i < 6; ++i) enable(i, false);
}

void setRailPower(bool on) {
  g_rail = on;
  if (cfg::kServoPowerPin >= 0)
    digitalWrite(cfg::kServoPowerPin, (on == cfg::kServoPowerActiveHigh) ? HIGH : LOW);
}

bool railPower() { return cfg::kServoPowerPin < 0 || g_rail; }

}  // namespace servo_output
