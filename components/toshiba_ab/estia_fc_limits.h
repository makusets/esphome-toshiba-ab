#pragma once

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace toshiba_ab {

// Device FC values are whole degrees C. UI limits are not device evidence.
// No transport, persistence, callbacks, control commands or retry owner here.
struct EstiaFcLimits {
  static constexpr uint32_t MAX_AGE_MS = 26u * 60 * 60 * 1000;
  static constexpr uint32_t REFRESH_MS = 24u * 60 * 60 * 1000;
  static constexpr uint32_t RETRY_MS = 60000;
  static constexpr uint8_t CODES[4] = {0x1A, 0x1B, 0x18, 0x19};
  struct Value {
    bool known{false};
    bool attempted{false};
    bool unsupported{false};
    bool expired{false};
    uint8_t degrees{0};
    uint32_t updated_ms{0};
    uint32_t attempted_ms{0};
  } values[4]{};
  uint8_t next{0};

  static int index(uint8_t code) {
    for (int i = 0; i < 4; ++i) if (CODES[i] == code) return i;
    return -1;
  }
  void clear() { *this = EstiaFcLimits{}; }
  void expire(uint32_t now) {
    // Latch expiry while the loop runs: an old value must not become fresh
    // again after another full 32-bit millis wrap without a new response.
    for (auto &value : values) {
      if (value.known && now - value.updated_ms > MAX_AGE_MS) {
        value.known = false;
        value.expired = true;
      }
    }
  }
  void attempted(uint8_t code, uint32_t now) {
    const int i = index(code);
    if (i < 0) return;
    values[i].attempted = true;
    values[i].attempted_ms = now;
    next = (i + 1) % 4;
  }
  bool update(uint8_t code, uint16_t degrees, uint32_t now) {
    const int i = index(code);
    if (i < 0) return false;
    attempted(code, now);
    values[i].unsupported = false;
    values[i].expired = false;
    values[i].known = degrees <= 127;
    if (!values[i].known) return false;
    values[i].degrees = static_cast<uint8_t>(degrees);
    values[i].updated_ms = now;
    return true;
  }
  void unavailable(uint8_t code) {
    const int i = index(code);
    if (i < 0) return;
    values[i].known = false;
    values[i].unsupported = true;
    values[i].expired = false;
  }
  uint8_t due(uint32_t now, bool heat, bool cool) const {
    for (uint8_t offset = 0; offset < 4; ++offset) {
      const uint8_t i = (next + offset) % 4;
      if ((i < 2 ? !heat : !cool) || values[i].unsupported) continue;
      if (values[i].known && now - values[i].updated_ms < REFRESH_MS) continue;
      if (values[i].attempted && now - values[i].attempted_ms < RETRY_MS) continue;
      return CODES[i];
    }
    return 0;
  }
  const char *reason(bool cooling, uint32_t now) const {
    const uint8_t upper = cooling ? 2 : 0, lower = upper + 1;
    if (values[upper].unsupported || values[lower].unsupported) return "not_available";
    if (values[upper].expired || values[lower].expired) return "stale";
    if (!values[upper].known || !values[lower].known) return "missing";
    if (now - values[upper].updated_ms > MAX_AGE_MS || now - values[lower].updated_ms > MAX_AGE_MS) return "stale";
    if (values[lower].degrees > values[upper].degrees) return "inverted";
    const float minimum = cooling ? 7.0f : 20.0f, maximum = cooling ? 25.0f : 65.0f;
    if (values[upper].degrees < minimum || values[lower].degrees > maximum) return "empty_range";
    return "ready";
  }
  bool contains(bool cooling, float target, uint32_t now) const {
    if (reason(cooling, now)[0] != 'r') return false;
    const uint8_t upper = cooling ? 2 : 0, lower = upper + 1;
    const float minimum = cooling ? 7.0f : 20.0f, maximum = cooling ? 25.0f : 65.0f;
    // Comparisons also reject NaN and infinities without assuming a C library.
    return target >= minimum && target <= maximum &&
           target >= values[lower].degrees && target <= values[upper].degrees;
  }
};

}  // namespace toshiba_ab
}  // namespace esphome
