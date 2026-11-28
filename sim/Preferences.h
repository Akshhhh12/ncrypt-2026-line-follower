// In-memory stand-in for the ESP32 Preferences (NVS) library.
#pragma once
#include <cstring>
#include <map>
#include <string>
#include <vector>

class Preferences {
 public:
  bool begin(const char *, bool = false) { return true; }
  void end() {}
  size_t getBytes(const char *key, void *buf, size_t maxLen) {
    auto it = store().find(key);
    if (it == store().end() || it->second.size() > maxLen) return 0;
    memcpy(buf, it->second.data(), it->second.size());
    return it->second.size();
  }
  size_t putBytes(const char *key, const void *value, size_t len) {
    const unsigned char *p = (const unsigned char *)value;
    store()[key] = std::vector<unsigned char>(p, p + len);
    return len;
  }
  static std::map<std::string, std::vector<unsigned char>> &store() {
    static std::map<std::string, std::vector<unsigned char>> s;
    return s;
  }
};
