// Arduino stand-ins with a fake clock, for testing firmware/src/robot.cpp on a PC.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <string>

class String : public std::string {
 public:
  String() = default;
  String(const char* s) : std::string(s) {}
  String(const std::string& s) : std::string(s) {}
  explicit String(int v) : std::string(std::to_string(v)) {}
};

constexpr int LOW = 0, HIGH = 1, INPUT_PULLUP = 5;
constexpr uint32_t portMAX_DELAY = 0xffffffffu;

extern uint32_t g_ms;       // fake clock
extern float g_railVolts;   // fake servo supply
extern int g_button;
inline uint32_t millis() { return g_ms; }
inline void delay(uint32_t ms) { g_ms += ms; }
inline void pinMode(int, int) {}
inline int digitalRead(int) { return g_button; }
inline uint32_t analogReadMilliVolts(int) { return static_cast<uint32_t>(g_railVolts * 1000 * 3.3f / 13.3f); }
