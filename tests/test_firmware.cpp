// Run from the repository root with a C++17 compiler and assertions enabled.
#include "../components/hdmi_syncbox/frame_timing.h"
#include "../components/hdmi_syncbox/hdmi_capture.h"
#include "../components/hdmi_syncbox/input_activity.h"
#include "../components/hdmi_syncbox/strip_dither.h"

#include <cassert>

using namespace esphome::hdmi_syncbox;

static void test_activity() {
  using Source = AmbilightSource;
  static_assert(select_ambilight_source(false, true, true) == Source::MANUAL);
  static_assert(select_ambilight_source(true, true, true) == Source::UDP);
  static_assert(select_ambilight_source(true, true, false) == Source::HDMI);

  constexpr uint32_t sender = 0xc0000207;
  static_assert(accept_packet(84, 84, sender, 0));
  static_assert(accept_packet(126, 126, sender, sender));
  static_assert(!accept_packet(84, 84, sender + 1, sender));
  static_assert(!accept_packet(83, 84, sender, 0));
  static_assert(!accept_packet(85, 84, sender, 0));

  UdpActivity udp;
  udp.received(UINT32_MAX - 100, 0, 1);
  udp.update(299, 1000, true, true);
  udp.received(299, 400000, 1);
  assert(udp.active());
  udp.update(1298, 1000, true, true);
  assert(udp.active());
  udp.update(1299, 1000, true, true);
  assert(!udp.active() && udp.period() == 0);
  udp.received(1400, 1400000, 1);
  udp.update(1801, 1000, true, true);
  udp.received(1801, 1801000, 1);
  assert(!udp.active());
  udp.update(1901, 100, true, true);
  udp.received(1901, 1901000, 1);
  assert(!udp.active());

  // A candidate cannot qualify a stream across a Wi-Fi interruption.
  udp.reset();
  udp.received(0, 0, 1);
  udp.update(100, 1000, true, false);
  udp.update(200, 1000, true, true);
  udp.received(200, 200000, 1);
  assert(!udp.active());
  udp.received(201, 201000, 0);
  assert(!udp.active());
  udp.received(210, 210000, 2);
  assert(udp.active());
  udp.update(211, 1000, false, true);
  assert(!udp.active());

  // Confirmed streams keep their original deadline but forget old samples.
  for (uint32_t t = 0; t <= 200; t += 20)
    udp.received(t, t * 1000, 1);
  assert(udp.active() && udp.period() == 20000);
  udp.update(250, 1000, true, false);
  assert(udp.active() && udp.period() == 0);
  auto expired = udp;
  expired.update(1199, 1000, true, true);
  assert(expired.active());
  expired.update(1200, 1000, true, true);
  assert(!expired.active());
  udp.update(700, 1000, true, true);
  udp.received(700, 700000, 1);
  assert(udp.active() && udp.period() == 0);
  udp.received(900, 900000, 5);
  assert(udp.period() == 40000);

  HdmiActivity hdmi;
  assert(!hdmi.update(UINT32_MAX - 15, true, 100));
  assert(!hdmi.update(0, true, 100));
  assert(hdmi.update(16, true, 100));
  assert(hdmi.recently_confirmed(17));
  // An isolated capture after timeout starts acquisition from scratch.
  assert(!hdmi.update(116, true, 100));
  assert(!hdmi.update(130, true, 100));
  assert(hdmi.update(146, true, 100));
  assert(!hdmi.update(246, false, 100));
  assert(!hdmi.recently_confirmed(246));
  for (uint32_t i = 0; i < 3; ++i)
    hdmi.update(300 + i, true, 3000);
  assert(hdmi.recently_confirmed(651));
  assert(!hdmi.recently_confirmed(652));
}

static void test_capture() {
  CaptureFrame frame{};
  constexpr uint8_t marker = 0x5A;
  for (size_t size : {3, 768, 4416, 4417, 8192}) {
    std::vector<uint8_t> rx(capture_capacity(size));
    assert(rx.size() % 4 == 0 && rx.size() >= size + 4);
    const auto parse = [&]() { return parse_capture(rx.data(), size, marker, 1, 1, frame); };
    prepare_capture(rx.data(), size, marker);
    assert(parse() == CaptureStatus::INVALID);
    std::fill_n(rx.begin(), size, 0);  // Black is a valid image.
    assert(parse() == CaptureStatus::IMAGE && !frame.sbg2 && frame.bytes() == 3);
    rx[size] = 0;
    assert(parse() == CaptureStatus::INVALID);
  }

  std::vector<uint8_t> rx(capture_capacity(768));
  const auto parse = [&]() { return parse_capture(rx.data(), 768, marker, 16, 16, frame); };
  // Exercise every supported SBG2 grid and both sides of each dimension limit.
  for (uint8_t w = 0; w <= 49; ++w) {
    for (uint8_t h = 0; h <= 28; ++h) {
      prepare_capture(rx.data(), 768, marker);
      const uint8_t header[] = {'S', 'B', 'G', '2', w, h, uint8_t(~w), uint8_t(~h),
                                0, 0, 0, 1, 0x5A, 0xA5, 0xC3, 0x3C};
      std::memcpy(rx.data(), header, sizeof(header));
      if (w == 0 && h == 0) {
        assert(parse() == CaptureStatus::STATUS_ONLY);
        continue;
      }
      assert(parse() == CaptureStatus::INVALID);
      if (w == 0 || h == 0 || w > 48 || h > 27)
        continue;
      const size_t bytes = size_t(w) * h * 3;
      std::memset(rx.data() + SBG2_HEADER, 255, bytes);
      std::memcpy(rx.data() + SBG2_HEADER + bytes, "SBX1", 4);
      const uint16_t checksum = static_cast<uint16_t>(bytes * 255);
      rx[9] = checksum & 255;
      rx[10] = checksum >> 8;
      assert(parse() == CaptureStatus::IMAGE && frame.sbg2 && frame.bytes() == bytes);
      assert(frame.width == w && frame.height == h && frame.pixels == rx.data() + SBG2_HEADER);
      for (size_t index : {size_t(6), size_t(11), size_t(14), SBG2_HEADER, SBG2_HEADER + bytes}) {
        rx[index] ^= 1;
        assert(parse() == CaptureStatus::INVALID);
        rx[index] ^= 1;
      }
    }
  }
}

static void test_borders_and_fill() {
  constexpr Crop full{0, 0, 15, 15}, wide{0, 2, 15, 13}, narrow{2, 0, 13, 15};
  Crop current = full;
  CropTracker bars;
  for (int i = 0; i < 89; ++i)
    assert(!bars.observe(current, wide));
  bars.reset();  // A pause discards partial evidence.
  for (int i = 0; i < 89; ++i)
    assert(!bars.observe(current, wide));
  assert(bars.observe(current, wide) && current == wide);
  bars.reset();  // A confirmed crop survives the same pause.
  assert(!bars.observe(current, wide) && current == wide);

  // Expose new content immediately after three frames even if the bars
  // switch from horizontal to vertical. Wait for 90 before hiding edges.
  for (int i = 1; i <= 90; ++i) {
    const bool changed = bars.observe(current, narrow);
    assert(changed == (i == 3 || i == 90));
    assert(current == (i < 3 ? wide : i < 90 ? full : narrow));
  }
  assert(!bars.observe(current, full));
  assert(!bars.observe(current, full));
  assert(bars.observe(current, full) && current == full);

  // A single black frame must not leak light or erase the slow reference.
  float reference = 255.0f;
  constexpr float weight = 16667.0f / 200000.0f;
  assert(inner_fill_level(reference, 0.0f, weight) == 0.0f);
  assert(inner_fill_level(reference, 255.0f, weight) > 230.0f);
  for (int i = 0; i < 200; ++i)
    assert(inner_fill_level(reference, 0.0f, weight) == 0.0f);
  assert(inner_fill_level(reference, 255.0f, weight) < 22.0f);
}

static void test_timing() {
  FrameCadence idle;
  idle.observe_udp(0, 1);
  idle.observe_udp(200000, 0);
  assert(idle.period() == 0);
  idle.observe_udp(200000, 10);
  assert(idle.period() == 20000);

  FrameCadence frames;
  frames.observe_udp(UINT32_MAX - 99999, 1);
  frames.observe_udp(0, 5);
  frames.observe_udp(100000, 7);
  assert(frames.period() == 16667);
  frames.observe_udp(1100001, 1);
  assert(frames.period() == 0);

  SceneCutDetector cut;
  std::vector<float> zones(84, 0);
  assert(!cut.observe(zones, true, 5));
  zones[0] = 255;
  assert(!cut.observe(zones, false, 5));
  std::fill(zones.begin(), zones.end(), 255);
  assert(cut.observe(zones, false, 5));
  assert(!cut.observe(zones, false, 5));

  cut.reset();
  std::fill(zones.begin(), zones.end(), 0);
  assert(!cut.observe(zones, false, 5));

  auto timing = video_timing(45, 20000, false, true, 0.8f);
  assert(timing.smoothing_us == 9000 && timing.interpolation_us == 10400);
  timing = video_timing(45, 5000, false, true, 1.0f);
  assert(timing.smoothing_us == 0 && timing.interpolation_us == 5000);
  timing = video_timing(45, 20000, true, false, 0.8f);
  assert(timing.smoothing_us == 0 && timing.interpolation_us == 20000);

  StripTransition t;
  std::vector<uint16_t> target{0};
  const uint32_t start = UINT32_MAX - 5000;
  t.retarget(target, start, 0, 0);
  target = {255 * 256};
  t.retarget(target, start, 10000, 0);
  t.advance(start + 5000);
  assert(t.level(0) == 255 * 128);
  t.advance(start + 10000);
  assert(t.level(0) == 255 * 256);
  target = {0};
  t.retarget(target, start + 10000, 0, 45000);
  t.advance(start + 55000);
  assert(std::abs(t.level(0) - 255 * 256 / std::exp(1.0)) < 1.0);
  t.advance(start + 1000000);
  assert(t.level(0) == 0);

  // A long ramp needs a wide intermediate even if the microsecond clock wraps.
  target = {255 * 256};
  t.retarget(target, start + 1000000, 3000000, 0);
  t.advance(start + 2500000);
  assert(t.level(0) == 255 * 128);
}

static void test_dither() {
  for (unsigned level = 0; level <= 255 * 256; ++level) {
    for (int seed = -2; seed <= 1; ++seed) {
      int8_t error = seed;
      unsigned sum = 0;
      for (int i = 0; i < 4; ++i)
        sum += strip_output_level(level, true, error);
      assert(sum == (level + 32U) / 64U && error == seed);
      assert(strip_output_level(level, false, error) == (level + 128U) / 256U);
      assert(error == 0);
    }
  }
}

int main() {
  test_activity();
  test_capture();
  test_borders_and_fill();
  test_timing();
  test_dither();
}
