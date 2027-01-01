#include "../components/hdmi_syncbox/strip_timing.h"

#include <cassert>

using namespace esphome::hdmi_syncbox;

int main() {
  StripDmaHealth dma;
  assert(!dma.should_disable(false, true));   // Late completion interrupt
  assert(!dma.should_disable(false, false));  // Aborted transfer
  assert(!dma.should_disable(true, true));    // Good frame clears the streak
  assert(!dma.should_disable(true, false));   // A stray notification is insufficient
  assert(!dma.should_disable(false, false));
  assert(dma.should_disable(false, true));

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
