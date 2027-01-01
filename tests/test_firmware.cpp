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

  UdpActivity udp;
  udp.packet(UINT32_MAX - 100);
  assert(!udp.expire(299, 1000));
  udp.packet(299);
  assert(udp.active());
  assert(!udp.expire(1298, 1000));
  assert(udp.expire(1299, 1000) && !udp.active());
  udp.packet(1400);
  assert(udp.expire(1801, 1000));
  udp.packet(1801);
  assert(!udp.active() && udp.expire(1901, 100));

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
  for (uint8_t w : {0, 1, 16, 48, 49}) {
    for (uint8_t h : {0, 1, 16, 27, 28}) {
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
      for (size_t index : {size_t(6), size_t(11), size_t(14), SBG2_HEADER, SBG2_HEADER + bytes}) {
        rx[index] ^= 1;
        assert(parse() == CaptureStatus::INVALID);
        rx[index] ^= 1;
      }
    }
  }
}

static void test_timing() {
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

  for (unsigned q = 0; q <= 255 * 4; ++q) {
    int8_t error = 0;
    unsigned sum = 0;
    for (int i = 0; i < 4; ++i)
      sum += strip_output_level(q * 64, true, error);
    assert(sum == q && error == 0);
  }
}

int main() {
  test_activity();
  test_capture();
  test_timing();
}
