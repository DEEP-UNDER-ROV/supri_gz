#include "rov_sim/depth_processing.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

namespace
{

int g_failures = 0;

void check(bool cond, const char * msg, int line)
{
  if (!cond) {
    std::fprintf(stderr, "FAIL line %d: %s\n", line, msg);
    ++g_failures;
  }
}

#define CHECK(expr) check((expr), #expr, __LINE__)

std::vector<uint8_t> pack_floats(const std::vector<float> & vals, uint32_t w, uint32_t h, uint32_t step)
{
  std::vector<uint8_t> buf(static_cast<size_t>(h) * step, 0xA5);
  for (uint32_t y = 0; y < h; ++y) {
    for (uint32_t x = 0; x < w; ++x) {
      const float v = vals[static_cast<size_t>(y) * w + x];
      std::memcpy(buf.data() + static_cast<size_t>(y) * step + x * sizeof(float), &v, sizeof(float));
    }
  }
  return buf;
}

uint16_t read_u16(const std::vector<uint8_t> & buf, uint32_t step, uint32_t x, uint32_t y)
{
  uint16_t v = 0;
  std::memcpy(&v, buf.data() + static_cast<size_t>(y) * step + x * sizeof(uint16_t), sizeof(uint16_t));
  return v;
}

void test_validate_image_buffer()
{
  using rov_sim::validate_image_buffer;
  CHECK(validate_image_buffer(0, 0, 0, 4, 0));
  CHECK(validate_image_buffer(10, 0, 0, 4, 0));
  CHECK(validate_image_buffer(4, 3, 16, 4, 48));
  CHECK(validate_image_buffer(4, 3, 20, 4, 60));
  CHECK(!validate_image_buffer(4, 3, 15, 4, 60));
  CHECK(!validate_image_buffer(4, 3, 16, 4, 47));
  CHECK(!validate_image_buffer(4, 3, 16, 0, 48));
  // Overflow guard: width * bpp > uint32_t step
  CHECK(!validate_image_buffer(0x50000000U, 1, 0xFFFFFFFFU, 4, 0xFFFFFFFFU));
}

void test_texture_variance_mask()
{
  using rov_sim::TextureMaskParams;
  using rov_sim::TextureMaskWorkspace;
  using rov_sim::compute_texture_variance_mask;

  TextureMaskWorkspace ws;
  std::vector<uint8_t> mask;
  TextureMaskParams params;
  params.window = 3;
  params.min_stddev = 3.0;

  // Empty image succeeds and clears mask.
  CHECK(compute_texture_variance_mask(nullptr, 0, 0, 0, 0, params, ws, mask));
  CHECK(mask.empty());

  // Uniform image produces all zeros.
  std::vector<uint8_t> uniform(4 * 4, 42);
  CHECK(compute_texture_variance_mask(uniform.data(), uniform.size(), 4, 4, 4, params, ws, mask));
  CHECK(mask.size() == 16);
  for (uint8_t m : mask) {
    CHECK(m == 0);
  }

  // min_stddev == 0 accepts uniform pixels.
  params.min_stddev = 0.0;
  CHECK(compute_texture_variance_mask(uniform.data(), uniform.size(), 4, 4, 4, params, ws, mask));
  for (uint8_t m : mask) {
    CHECK(m == 1);
  }

  // Checkerboard with padded row stride (stride = 7, width = 4, garbage padding = 255).
  params.min_stddev = 3.0;
  std::vector<uint8_t> checker(4 * 7, 255);
  for (uint32_t y = 0; y < 4; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      checker[y * 7 + x] = ((x + y) % 2 == 0) ? 0 : 100;
    }
  }
  CHECK(compute_texture_variance_mask(checker.data(), checker.size(), 4, 4, 7, params, ws, mask));
  for (uint8_t m : mask) {
    CHECK(m == 1);
  }

  // Truncated buffer and nullptr rejected without mutating existing mask.
  const auto saved = mask;
  CHECK(!compute_texture_variance_mask(checker.data(), checker.size() - 1, 4, 4, 7, params, ws, mask));
  CHECK(mask == saved);
  CHECK(!compute_texture_variance_mask(nullptr, 100, 4, 4, 4, params, ws, mask));
  CHECK(!compute_texture_variance_mask(checker.data(), checker.size(), 4, 4, 3, params, ws, mask));

  // Invalid params rejected.
  TextureMaskParams bad_win{0, 3.0};
  CHECK(!compute_texture_variance_mask(uniform.data(), uniform.size(), 4, 4, 4, bad_win, ws, mask));
  TextureMaskParams bad_std{3, std::numeric_limits<double>::quiet_NaN()};
  CHECK(!compute_texture_variance_mask(uniform.data(), uniform.size(), 4, 4, 4, bad_std, ws, mask));
}

void test_convert_depth()
{
  using rov_sim::DepthConvertParams;
  using rov_sim::convert_depth_32fc1_to_16uc1;

  DepthConvertParams params;
  params.scale = 1000.0;
  params.min_range = 0.2;
  params.max_range = 10.0;
  params.noise.enable = false;

  const float nan_v = std::numeric_limits<float>::quiet_NaN();
  const float inf_v = std::numeric_limits<float>::infinity();
  std::vector<float> vals = {
    1.5f, 0.1f, 12.0f, 0.0f,
    -2.0f, nan_v, inf_v, -inf_v,
  };
  const uint32_t w = 4, h = 2, in_step = 20;  // 4 bytes padding per row
  auto in_buf = pack_floats(vals, w, h, in_step);

  std::mt19937 rng(1234);
  std::vector<uint8_t> out;
  uint32_t out_step = 0;

  CHECK(convert_depth_32fc1_to_16uc1(
      in_buf.data(), in_buf.size(), w, h, in_step, params, nullptr, rng, out, out_step));
  CHECK(out_step == w * sizeof(uint16_t));
  CHECK(out.size() == static_cast<size_t>(out_step) * h);
  CHECK(read_u16(out, out_step, 0, 0) == 1500);
  CHECK(read_u16(out, out_step, 1, 0) == 0);
  CHECK(read_u16(out, out_step, 2, 0) == 0);
  CHECK(read_u16(out, out_step, 3, 0) == 0);
  for (uint32_t x = 0; x < 4; ++x) {
    CHECK(read_u16(out, out_step, x, 1) == 0);
  }

  // uint16 overflow -> 0
  params.max_range = 0.0;
  std::vector<float> big = {70.0f};
  auto big_buf = pack_floats(big, 1, 1, 4);
  CHECK(convert_depth_32fc1_to_16uc1(
      big_buf.data(), big_buf.size(), 1, 1, 4, params, nullptr, rng, out, out_step));
  CHECK(read_u16(out, out_step, 0, 0) == 0);

  // Texture mask suppresses masked pixels.
  std::vector<uint8_t> mask = {0, 1, 1, 1, 1, 1, 1, 1};
  CHECK(convert_depth_32fc1_to_16uc1(
      in_buf.data(), in_buf.size(), w, h, in_step, params, &mask, rng, out, out_step));
  CHECK(read_u16(out, out_step, 0, 0) == 0);
  CHECK(read_u16(out, out_step, 2, 0) == 12000);

  // Deterministic seeded noise.
  params.noise.enable = true;
  std::mt19937 r1(42), r2(42);
  std::vector<uint8_t> out1, out2;
  uint32_t s1 = 0, s2 = 0;
  std::vector<float> steady(16, 4.0f);
  auto steady_buf = pack_floats(steady, 4, 4, 16);
  CHECK(convert_depth_32fc1_to_16uc1(
      steady_buf.data(), steady_buf.size(), 4, 4, 16, params, nullptr, r1, out1, s1));
  CHECK(convert_depth_32fc1_to_16uc1(
      steady_buf.data(), steady_buf.size(), 4, 4, 16, params, nullptr, r2, out2, s2));
  CHECK(out1 == out2);
  CHECK(s1 == s2);

  // Reject malformed inputs.
  CHECK(!convert_depth_32fc1_to_16uc1(
      in_buf.data(), in_buf.size() - 1, w, h, in_step, params, nullptr, rng, out, out_step));
  CHECK(!convert_depth_32fc1_to_16uc1(
      nullptr, in_buf.size(), w, h, in_step, params, nullptr, rng, out, out_step));
  std::vector<uint8_t> short_mask(3, 1);
  CHECK(!convert_depth_32fc1_to_16uc1(
      in_buf.data(), in_buf.size(), w, h, in_step, params, &short_mask, rng, out, out_step));
}

void test_randomized_fuzz_loop()
{
  using rov_sim::DepthConvertParams;
  using rov_sim::TextureMaskParams;
  using rov_sim::TextureMaskWorkspace;
  using rov_sim::compute_texture_variance_mask;
  using rov_sim::convert_depth_32fc1_to_16uc1;

  std::mt19937 rng(0xC0FFEEU);
  TextureMaskWorkspace ws;
  std::vector<uint8_t> mask;
  std::vector<uint8_t> out;

  for (int i = 0; i < 500; ++i) {
    const uint32_t w = static_cast<uint32_t>(rng() % 16);
    const uint32_t h = static_cast<uint32_t>(rng() % 12);
    const uint32_t step = static_cast<uint32_t>(rng() % 80);
    const size_t size = static_cast<size_t>(rng() % 600);
    std::vector<uint8_t> buf(size);
    for (auto & b : buf) {
      b = static_cast<uint8_t>(rng() & 0xFFU);
    }

    TextureMaskParams mp;
    mp.window = static_cast<int>(rng() % 11) - 1;
    mp.min_stddev = (i % 25 == 0) ? -1.0 : static_cast<double>(rng() % 20);
    const bool m_ok = compute_texture_variance_mask(
      buf.empty() ? nullptr : buf.data(), buf.size(), w, h, step, mp, ws, mask);
    if (m_ok) {
      CHECK(mask.size() == static_cast<size_t>(w) * h);
    }

    DepthConvertParams dp;
    dp.scale = (i % 20 == 0) ? 0.0 : 1000.0;
    dp.noise.enable = (i % 2 == 0);
    uint32_t out_step = 0;
    const bool c_ok = convert_depth_32fc1_to_16uc1(
      buf.empty() ? nullptr : buf.data(), buf.size(), w, h, step, dp,
      m_ok ? &mask : nullptr, rng, out, out_step);
    if (c_ok) {
      const uint32_t expected_step = (w == 0 || h == 0) ? 0U : static_cast<uint32_t>(w * sizeof(uint16_t));
      CHECK(out_step == expected_step);
      CHECK(out.size() == static_cast<size_t>(out_step) * h);
    }
  }
}

}  // namespace

int main()
{
  test_validate_image_buffer();
  test_texture_variance_mask();
  test_convert_depth();
  test_randomized_fuzz_loop();

  if (g_failures > 0) {
    std::fprintf(stderr, "test_depth_processing: %d failure(s)\n", g_failures);
    return 1;
  }
  std::printf("test_depth_processing: all checks passed\n");
  return 0;
}
