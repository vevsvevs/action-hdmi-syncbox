#pragma once

#include <cstdint>

namespace esphome::hdmi_syncbox {

class StripDmaHealth {
 public:
  // Count a lost interrupt even when the UART received the full frame.
  bool should_disable(bool notified, bool complete) {
    if (notified && complete)
      this->misses_ = 0;
    else
      ++this->misses_;
    return this->misses_ >= 3;
  }

 private:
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
