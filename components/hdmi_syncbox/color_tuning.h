#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome::hdmi_syncbox {

// Calibration is independent of the wire order, strip layout and video input.
class ColorTuning {
 public:
  void set_balance(size_t channel, float value) {
    if (channel < 3)
      this->set_(this->balance_[channel], value, 0.0f, 2.0f, 1U << channel);
  }
  void set_gamma_channel(size_t channel, float value) {
    if (channel < 3)
      this->set_(this->gamma_channel_[channel], value, 0.3f, 3.0f, 1U << channel);
  }
  void set_gamma(float value) { this->set_(this->gamma_, value, 0.3f, 4.0f, ALL_CHANNELS); }
  void set_saturation(float value) { this->set_(this->saturation_, value, 0.0f, 3.0f, POST_LUT); }
  void set_levels(uint8_t black, uint8_t white) {
    if (black >= white || (black == this->black_ && white == this->white_))
      return;
    this->black_ = black;
    this->white_ = white;
    this->changes_ |= ALL_CHANNELS;
  }
  void set_mix(size_t from, size_t to, float amount) {
    if (from >= 3 || to >= 3 || from == to)
      return;
    auto &row = this->mix_[to];
    if (!this->set_(row[from], amount, 0.0f, 0.5f, POST_LUT))
      return;
    const float sum = row[(to + 1) % 3] + row[(to + 2) % 3];
    row[to] = 1.0f - sum;
    if (sum > 0.0f)
      this->mixed_rows_ |= 1U << to;
    else
      this->mixed_rows_ &= ~(1U << to);
  }

  uint8_t black() const { return this->black_; }
  uint8_t white() const { return this->white_; }
  float balance(size_t channel) const { return this->balance_[channel]; }
  float gamma() const { return this->gamma_; }
  float saturation() const { return this->saturation_; }
  bool dirty() const { return this->changes_ != 0; }

  // Return true once per settings change so the scene detector can rebase.
  bool prepare() {
    if (!this->dirty())
      return false;
    for (size_t c = 0; c < 3; ++c) {
      if (!(this->changes_ & (1U << c)))
        continue;
      const float exponent = this->gamma_ * this->gamma_channel_[c];
      // Reuse only a curve that is already up to date. Copies stay independent
      // when two channels with identical settings are later adjusted separately.
      size_t other = 0;
      while (other < 3 && ((this->changes_ & (1U << other)) || this->balance_[other] != this->balance_[c] ||
                           this->gamma_ * this->gamma_channel_[other] != exponent))
        ++other;
      if (other < 3) {
        this->lut_[c] = this->lut_[other];
        this->rounded_[c] = this->rounded_[other];
      } else {
        const float span = this->white_ - this->black_;
        for (size_t i = 0; i < 256; ++i) {
          const float normalized = std::clamp((float(i) - this->black_) / span, 0.0f, 1.0f);
          const float level = std::min(normalized * this->balance_[c], 1.0f);
          const float value = 255.0f * (exponent == 1.0f ? level : std::pow(level, exponent));
          this->lut_[c][i] = value;
          this->rounded_[c][i] = static_cast<uint8_t>(value + 0.5f);
        }
      }
      this->changes_ &= ~(1U << c);
    }
    this->changes_ = 0;
    return true;
  }

  float level(size_t channel, uint8_t value) const { return this->lut_[channel][value]; }
  uint8_t rounded(size_t channel, uint8_t value) const { return this->rounded_[channel][value]; }

  // Preserve fractional HDMI zone averages down to the output quantizer.
  float average(size_t channel, uint32_t sum, int count) const {
    const auto &curve = this->lut_[channel];
    const float value = float(sum) / count;
    const int index = static_cast<int>(value);
    if (index >= 255)
      return curve[255];
    return curve[index] + (curve[index + 1] - curve[index]) * (value - index);
  }

  void tune(float &r, float &g, float &b) const {
    if (this->mixed_rows_) {
      const auto mix = [this, r, g, b](size_t c) {
        const auto &row = this->mix_[c];
        return std::clamp(row[0] * r + row[1] * g + row[2] * b, 0.0f, 255.0f);
      };
      r = mix(0);
      g = mix(1);
      b = mix(2);
    }
    const float gray = (r + g + b) / 3.0f;
    r = std::clamp(gray + (r - gray) * this->saturation_, 0.0f, 255.0f);
    g = std::clamp(gray + (g - gray) * this->saturation_, 0.0f, 255.0f);
    b = std::clamp(gray + (b - gray) * this->saturation_, 0.0f, 255.0f);
  }

 private:
  static constexpr uint8_t ALL_CHANNELS = 0b111;
  static constexpr uint8_t POST_LUT = 0b1000;
  bool set_(float &setting, float value, float low, float high, uint8_t changes) {
    if (!std::isfinite(value))
      return false;
    value = std::clamp(value, low, high);
    if (setting == value)
      return false;
    setting = value;
    this->changes_ |= changes;
    return true;
  }

  uint8_t black_{0}, white_{255}, changes_{ALL_CHANNELS}, mixed_rows_{0};
  float balance_[3]{1.0f, 1.0f, 1.0f};
  float gamma_{1.0f}, gamma_channel_[3]{1.0f, 1.0f, 1.0f};
  float saturation_{1.3f};
  float mix_[3][3]{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
  std::array<std::array<float, 256>, 3> lut_{};
  std::array<std::array<uint8_t, 256>, 3> rounded_{};
};

}  // namespace esphome::hdmi_syncbox
