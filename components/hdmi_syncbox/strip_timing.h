#pragma once

#include <cstdint>

namespace esphome::hdmi_syncbox {

class StripDmaHealth {
 public:
  bool paused() const { return this->delay_ms_ != 0; }
  bool due(uint32_t now) const { return now - this->last_failure_ms_ >= this->delay_ms_; }

  // Three misses pause DMA. A failed probe extends the pause immediately.
  // Subtraction is unsigned so a retry can cross the millis() rollover.
  void failure(uint32_t now) {
    if (!this->paused() && ++this->misses_ < 3)
      return;
    this->last_failure_ms_ = now;
    if (!this->paused())
      this->delay_ms_ = 1000;
    else
      this->delay_ms_ = this->delay_ms_ >= 15000 ? 30000 : this->delay_ms_ * 2;
  }

  void success() {
    this->misses_ = 0;
    this->delay_ms_ = 0;
  }

 private:
  uint32_t last_failure_ms_{0};
  uint16_t delay_ms_{0};
  uint8_t misses_{0};
};

// Allow one tick for RTOS rounding. A timeout must not preempt a healthy timer.
constexpr uint32_t strip_wait_ticks(uint32_t period_us, uint32_t tick_us) {
  return (period_us + tick_us - 1U) / tick_us + 1U;
}

class StripSchedule {
 public:
  bool due(uint32_t now, uint32_t period_us, bool first, uint32_t timer_tick, uint32_t grace_us) {
    if (period_us == 0)
      return true;
    if (first || timer_tick != this->seen_) {
      this->seen_ = timer_tick;
      this->next_ = now + period_us + grace_us;
      return true;
    }
    // Continue on the software clock if hardware notifications stop.
    // Skip missed slots so a delayed loop never replays old writes.
    if (static_cast<int32_t>(now - this->next_) < 0)
      return false;
    this->next_ += ((now - this->next_) / period_us + 1U) * period_us;
    return true;
  }

 private:
  uint32_t seen_{0}, next_{0};
};

}  // namespace esphome::hdmi_syncbox
