#include "../components/hdmi_syncbox/strip_timing.h"

#include <cassert>
#include <initializer_list>

using namespace esphome::hdmi_syncbox;

int main() {
  StripDmaHealth dma;
  assert(!dma.paused() && dma.due(0));
  dma.failure(1);
  dma.failure(2);
  assert(!dma.paused());
  dma.success();  // A good transfer clears the streak.
  dma.failure(3);
  dma.failure(4);
  assert(!dma.paused());
  uint32_t now = UINT32_MAX - 100U;
  dma.failure(now);
  for (uint32_t delay : {1000U, 2000U, 4000U, 8000U, 16000U, 30000U, 30000U}) {
    assert(dma.paused());
    assert(!dma.due(now + delay - 1));
    now += delay;
    assert(dma.due(now));
    dma.failure(now);  // One failed probe starts the next delay.
  }
  now += 60000;  // A paused idle strip can wait longer than the deadline.
  assert(dma.due(now));
  dma.success();
  assert(!dma.paused() && dma.due(now));
  dma.failure(now);
  dma.failure(now);
  assert(!dma.paused());
  dma.failure(now);
  assert(dma.paused() && !dma.due(now + 999) && dma.due(now + 1000));

  static_assert(strip_wait_ticks(1250, 2000) == 2);
  static_assert(strip_wait_ticks(2000, 2000) == 2);
  static_assert(strip_wait_ticks(2001, 2000) == 3);

  StripSchedule clock;
  constexpr uint32_t start = UINT32_MAX - 1000U;
  // The timer never starts ticking. The main loop takes over after the grace period.
  assert(clock.due(start, 1250, true, 0, 2000));
  assert(!clock.due(start + 3249, 1250, false, 0, 2000));
  assert(clock.due(start + 3250, 1250, false, 0, 2000));
  assert(!clock.due(start + 4499, 1250, false, 0, 2000));
  assert(clock.due(start + 4500, 1250, false, 0, 2000));
  // A resumed timer takes priority. Coalesce missed interrupts, even on rollover.
  assert(clock.due(4000, 1250, false, UINT32_MAX, 2000));
  assert(!clock.due(6000, 1250, false, UINT32_MAX, 2000));
  assert(clock.due(6100, 1250, false, 0, 2000));
  assert(clock.due(6500, 1250, false, 4, 2000));
  assert(!clock.due(6500, 1250, false, 4, 2000));

  // No hardware timer. Run at the configured period without replaying missed output.
  assert(clock.due(7000, 1250, true, 0, 0));
  assert(!clock.due(8249, 1250, false, 0, 0));
  assert(clock.due(12001, 1250, false, 0, 0));
  assert(!clock.due(12002, 1250, false, 0, 0));
  assert(clock.due(13250, 1250, false, 0, 0));
  assert(clock.due(13251, 0, false, 0, 0));
}
