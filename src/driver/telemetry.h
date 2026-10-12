// Passive recording helpers: diagnostics never feed inputs or decisions back to the solver.
#pragma once
#include <cstdint>
#include <functional>
#include <string>

using TraceFn = std::function<void(double, const std::string &)>;

inline std::string JsonString(const std::string &s) {
  static const char hex[] = "0123456789abcdef";
  std::string out = "\"";
  for (unsigned char c : s) {
    if (c == '"' || c == '\\') { out += '\\'; out += (char)c; }
    else if (c < 32) { out += "\\u00"; out += hex[c >> 4]; out += hex[c & 15]; }
    else out += (char)c;
  }
  return out + '"';
}

// a camera blob's identity in recordings: it joins the headset's frame, the observation and anything derived from it
inline uint64_t ObservationId(int cam, uint32_t seq, int blob) {
  return ((uint64_t)(cam & 255) << 56) | ((uint64_t)seq << 16) | (uint64_t)(blob + 1);
}