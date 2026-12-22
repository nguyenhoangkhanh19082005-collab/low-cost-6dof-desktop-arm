// Minimal Arduino stand-ins so firmware/src/motion.cpp can be tested on a PC.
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
  bool isEmpty() const { return empty(); }
};
