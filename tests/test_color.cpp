#include "../components/hdmi_syncbox/color_tuning.h"

#include <cassert>

using namespace esphome::hdmi_syncbox;

// Compare an incremental rebuild with the original full 3 x 256 calculation.
static void check(ColorTuning &color, const std::array<float, 3> &exponents) {
  assert(color.dirty());
  assert(color.prepare());
  assert(!color.dirty() && !color.prepare());
  for (size_t c = 0; c < 3; ++c) {
    for (int i = 0; i < 256; ++i) {
      const float normalized = std::clamp(float(i - color.black()) / (color.white() - color.black()), 0.0f, 1.0f);
      const float scaled = std::min(normalized * color.balance(c), 1.0f);
      const float exponent = color.gamma() * exponents[c];
      const float expected = 255.0f * (exponent == 1.0f ? scaled : std::pow(scaled, exponent));
      assert(std::abs(color.level(c, i) - expected) < 0.0001f);
      assert(color.rounded(c, i) == static_cast<uint8_t>(expected + 0.5f));
      assert(color.average(c, i * 4, 4) == color.level(c, i));
    }
  }
}

int main() {
  ColorTuning color;
  check(color, {1, 1, 1});
  assert(std::abs(color.average(0, 1, 4) - 0.25f) < 0.00001f);
  color.set_levels(16, 235);
  color.set_gamma(1.3f);
  check(color, {1, 1, 1});
  color.set_balance(0, 0.85f);
  check(color, {1, 1, 1});
  color.set_balance(2, 0.85f);
  color.set_gamma_channel(1, 1.4f);
  check(color, {1, 1.4f, 1});
  color.set_balance(0, 1.0f);
  color.set_gamma_channel(0, 1.4f);
  check(color, {1.4f, 1.4f, 1});
  color.set_levels(0, 255);
  color.set_gamma(2.2f);
  check(color, {1.4f, 1.4f, 1});

  color.set_levels(255, 255);
  color.set_levels(199, 100);
  color.set_balance(0, 1);
  color.set_balance(2, NAN);
  color.set_gamma_channel(1, INFINITY);
  color.set_gamma(-INFINITY);
  color.set_mix(0, 1, NAN);
  color.set_saturation(NAN);
  color.set_mix(0, 0, 0.4f);
  color.set_mix(3, 0, 0.4f);
  assert(!color.dirty());
  assert(color.black() == 0 && color.white() == 255);

  // Simultaneous mixing must always use the original inputs, in logical RGB.
  color.set_saturation(1);
  color.set_mix(1, 0, 0.25f);
  color.set_mix(0, 1, 0.5f);
  color.set_mix(2, 1, 0.25f);
  check(color, {1.4f, 1.4f, 1});
  float r = 100, g = 20, b = 60;
  color.tune(r, g, b);
  assert(r == 80 && g == 70 && b == 60);
  r = g = b = 77;
  color.tune(r, g, b);
  assert(r == 77 && g == 77 && b == 77);
  color.set_mix(1, 0, 0);
  color.set_mix(0, 1, 0);
  color.set_mix(2, 1, 0);
  assert(color.prepare());
  r = 100;
  color.tune(r, g, b);
  assert(r == 100 && g == 77 && b == 77);
}
