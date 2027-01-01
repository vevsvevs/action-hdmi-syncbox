#pragma once

#include "frame_timing.h"

namespace esphome::hdmi_syncbox {

enum class AmbilightSource : uint8_t { MANUAL, HDMI, UDP };

constexpr AmbilightSource select_ambilight_source(bool armed, bool hdmi, bool udp) {
  if (!armed)
    return AmbilightSource::MANUAL;
  if (udp)
    return AmbilightSource::UDP;
  return hdmi ? AmbilightSource::HDMI : AmbilightSource::MANUAL;
}

// Call update() before draining the socket. A brief connection loss can
// preserve the displayed frame, but never a candidate or old timing samples.
class UdpActivity {
 public:
  void update(uint32_t now, uint32_t timeout_ms, bool armed, bool connected) {
    if (this->state_ == State::IDLE)
      return;
    const uint32_t age = now - this->last_packet_;
    if (!armed || age >= timeout_ms || (!this->active() && (!connected || age > ACQUIRE_MS))) {
      this->reset();
    } else if (!connected && this->state_ == State::LIVE) {
      this->state_ = State::HOLD;
      this->cadence_ = {};
    }
  }

  void received(uint32_t now, uint32_t now_us, uint32_t count) {
    if (count == 0)
      return;
    this->state_ = count > 1 || this->state_ != State::IDLE ? State::LIVE : State::CANDIDATE;
    this->last_packet_ = now;
    this->cadence_.observe_udp(now_us, count);
  }

  void reset() { *this = {}; }
  bool active() const { return this->state_ == State::LIVE || this->state_ == State::HOLD; }
  uint32_t period() const { return this->cadence_.period(); }

 private:
  enum class State : uint8_t { IDLE, CANDIDATE, LIVE, HOLD };
  static constexpr uint32_t ACQUIRE_MS = 400;
  FrameCadence cadence_;
  uint32_t last_packet_{0};
  State state_{State::IDLE};
};

constexpr bool accept_packet(size_t size, size_t expected, uint32_t sender, uint32_t allowed) {
  return size == expected && (allowed == 0 || sender == allowed);
}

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
