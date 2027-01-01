#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::hdmi_syncbox {

struct Crop {
  uint8_t x0, y0, x1, y1;
  bool operator==(const Crop &o) const { return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1; }
  bool operator!=(const Crop &o) const { return !(*this == o); }
};

// Require persistent bars before shrinking. Expose newly visible edges
// promptly, even if a different pair of edges has just become dark.
class CropTracker {
 public:
  void reset() { this->count_ = 0; }

  bool observe(Crop &current, const Crop &candidate) {
    if (candidate == current) {
      this->reset();
      return false;
    }
    if (this->count_ == 0 || this->pending_ != candidate) {
      this->pending_ = candidate;
      this->count_ = 1;
    } else {
      ++this->count_;
    }
    if (this->count_ >= SHRINK_FRAMES) {
      current = candidate;
      this->reset();
      return true;
    }
    if (this->count_ != GROW_FRAMES)
      return false;
    const Crop expanded{std::min(current.x0, candidate.x0), std::min(current.y0, candidate.y0),
                        std::max(current.x1, candidate.x1), std::max(current.y1, candidate.y1)};
    if (expanded == current)
      return false;
    current = expanded;
    return true;
  }

 private:
  static constexpr uint8_t GROW_FRAMES = 3;
  static constexpr uint8_t SHRINK_FRAMES = 90;
  Crop pending_{};
  uint8_t count_{0};
};

// Limit the current frame to the actual center brightness. Keep the filtered
// reference across one-frame dips so the next bright frame recovers quickly.
inline float inner_fill_level(float &reference, float center, float weight) {
  reference += (center - reference) * weight;
  return std::min(center, reference);
}

struct CaptureFrame {
  const uint8_t *pixels;
  uint8_t width, height;
  bool sbg2;
  size_t bytes() const { return size_t(width) * height * 3U; }
};

enum class CaptureStatus : uint8_t { INVALID, STATUS_ONLY, IMAGE };

constexpr size_t SBG2_HEADER = 16;
constexpr size_t SBG2_PIXELS = 48 * 27 * 3;

constexpr size_t capture_capacity(size_t stock_size) {
  // Retain a guard word even for large stock transfers. DMA writes whole words.
  return std::max((stock_size + 7U) & ~size_t(3), SBG2_HEADER + SBG2_PIXELS + 512U);
}

// The Beken driver reports the requested length even if CS is released early.
// Clear stale trailers and mark both sides of the headerless frame boundary.
inline void prepare_capture(uint8_t *rx, size_t stock_size, uint8_t marker) {
  std::memset(rx, 0, capture_capacity(stock_size));
  rx[stock_size - 3] = marker;
  rx[stock_size - 2] = static_cast<uint8_t>(~marker);
  rx[stock_size - 1] = marker;
  std::memset(rx + stock_size, 0xA5, 4);
}

inline CaptureStatus parse_capture(const uint8_t *rx, size_t stock_size, uint8_t marker, uint8_t stock_w,
                                   uint8_t stock_h, CaptureFrame &frame) {
  if (std::memcmp(rx, "SBG2", 4) != 0) {
    const bool untouched = rx[stock_size - 3] == marker && rx[stock_size - 2] == static_cast<uint8_t>(~marker) &&
                           rx[stock_size - 1] == marker;
    if (untouched || size_t(stock_w) * stock_h * 3 > stock_size ||
        std::memcmp(rx + stock_size, "\xA5\xA5\xA5\xA5", 4) != 0)
      return CaptureStatus::INVALID;
    frame = {rx, stock_w, stock_h, false};
    return CaptureStatus::IMAGE;
  }

  const uint8_t w = rx[4], h = rx[5];
  if (rx[6] != static_cast<uint8_t>(~w) || rx[7] != static_cast<uint8_t>(~h) || !(rx[11] & 1) ||
      rx[12] != 0x5A || rx[13] != 0xA5 || rx[14] != 0xC3 || rx[15] != 0x3C || w > 48 || h > 27)
    return CaptureStatus::INVALID;
  if (w == 0 || h == 0)
    return w == h ? CaptureStatus::STATUS_ONLY : CaptureStatus::INVALID;

  const uint8_t *pixels = rx + SBG2_HEADER;
  const size_t bytes = size_t(w) * h * 3;
  if (std::memcmp(pixels + bytes, "SBX1", 4) != 0)
    return CaptureStatus::INVALID;
  uint32_t sum = 0;
  for (size_t i = 0; i < bytes; ++i)
    sum += pixels[i];
  if (static_cast<uint16_t>(sum) != (rx[9] | (rx[10] << 8)))
    return CaptureStatus::INVALID;
  frame = {pixels, w, h, true};
  return CaptureStatus::IMAGE;
}

}  // namespace esphome::hdmi_syncbox
