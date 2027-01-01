#pragma once

#include <cstdint>

namespace esphome::hdmi_syncbox {

// Round a Q8.8 level to quarters of an 8-bit RGB code.
inline constexpr uint16_t strip_quarters(uint16_t target) { return (target + 32U) / 64U; }

// The target and error are both in quarters of one 8-bit RGB code.
inline uint8_t dither_strip_quarters(uint16_t target, int8_t &error) {
  const int value = target + error;
  const int level = (value + 2) / 4;
  error = static_cast<int8_t>(value - level * 4);
  return static_cast<uint8_t>(level);
}

inline uint8_t strip_output_level(uint16_t target, bool dither, int8_t &error) {
  if (dither)
    return dither_strip_quarters(strip_quarters(target), error);
  error = 0;
  return (static_cast<uint32_t>(target) + 128U) / 256U;
}

}  // namespace esphome::hdmi_syncbox
