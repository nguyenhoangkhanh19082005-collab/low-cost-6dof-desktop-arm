// One-file in-memory file system.
#pragma once
#include <sstream>
#include <string>

inline std::string g_file;

class File : public std::stringstream {
 public:
  explicit File(bool write) : std::stringstream(write ? std::string() : g_file), write_(write) {
    if (!write && g_file.empty()) setstate(std::ios::failbit);
  }
  ~File() override {
    if (write_) g_file = str();
  }

 private:
  bool write_;
};

struct FakeFs {
  void begin(bool) {}
  File open(const char*, const char* mode) { return File(mode[0] == 'w'); }
};
inline FakeFs LittleFS;
