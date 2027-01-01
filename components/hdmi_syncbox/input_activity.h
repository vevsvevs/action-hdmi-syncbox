#pragma once

#include <cstdint>

namespace esphome::hdmi_syncbox {

enum class AmbilightSource : uint8_t { MANUAL, HDMI, UDP };

constexpr AmbilightSource select_ambilight_source(bool armed, bool hdmi, bool udp) {
  if (!armed)
    return AmbilightSource::MANUAL;
  if (udp)
    return AmbilightSource::UDP;
  return hdmi ? AmbilightSource::HDMI : AmbilightSource::MANUAL;
}

class UdpActivity {
 public:
  void packet(uint32_t now) {
    if (this->candidate_ && now - this->last_packet_ <= 400U)
      this->active_ = true;
    this->candidate_ = true;
    this->last_packet_ = now;
  }

  bool expire(uint32_t now, uint32_t timeout_ms) {
    const uint32_t gap = now - this->last_packet_;
    if (!this->candidate_ || (gap < timeout_ms && (this->active_ || gap <= 400U)))
      return false;
    this->reset();
    return true;
  }

  void reset() { *this = {}; }
  bool active() const { return this->active_; }
  bool has_packet() const { return this->candidate_; }

 private:
  uint32_t last_packet_{0};
  bool candidate_{false};
  bool active_{false};
};

// A short burst acquires the signal. Once acquired, isolated corrupt or
// stray captures cannot keep the last image marked as live indefinitely.
class HdmiActivity {
 public:
  bool recently_confirmed(uint32_t now) const {
    return this->active_ && now - this->last_confirmed_ < MAX_FRAME_GAP_MS;
  }

  bool update(uint32_t now, bool received, uint32_t timeout_ms) {
    // Expire before counting a new frame, even when the main loop was delayed.
    if (this->active_ && now - this->last_confirmed_ >= timeout_ms)
      *this = {};
    if (now - this->last_frame_ > MAX_FRAME_GAP_MS || now - this->last_frame_ >= timeout_ms)
      this->consecutive_ = 0;

    if (received) {
      this->last_frame_ = now;
      if (this->consecutive_ < MIN_CONSECUTIVE_FRAMES)
        ++this->consecutive_;
      if (this->consecutive_ == MIN_CONSECUTIVE_FRAMES) {
        this->last_confirmed_ = now;
        this->active_ = true;
      }
    }

    return this->active_;
  }

 private:
  static constexpr uint32_t MAX_FRAME_GAP_MS = 350;
  static constexpr uint8_t MIN_CONSECUTIVE_FRAMES = 3;
  uint32_t last_frame_{0};
  uint32_t last_confirmed_{0};
  uint8_t consecutive_{0};
  bool active_{false};
};

}  // namespace esphome::hdmi_syncbox
