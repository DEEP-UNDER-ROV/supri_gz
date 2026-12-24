#include "rov_sim/depth_processing.hpp"

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  if (size < 6) {
    return 0;
  }
  const uint32_t w = static_cast<uint32_t>(data[0] % 16);
  const uint32_t h = static_cast<uint32_t>(data[1] % 16);
  const uint32_t tex_step = static_cast<uint32_t>(data[2] % 64);
  const uint32_t depth_step = static_cast<uint32_t>(data[3] % 96);
  const int window = static_cast<int>(data[4] % 9) + 1;
  const bool noise_enable = (data[5] & 1U) != 0U;

  const uint8_t * payload = data + 6;
  const size_t payload_size = size - 6;

  rov_sim::TextureMaskWorkspace ws;
  std::vector<uint8_t> mask;
  rov_sim::TextureMaskParams mp{window, 3.0};
  const bool have_mask = rov_sim::compute_texture_variance_mask(
    payload, payload_size, w, h, tex_step, mp, ws, mask);

  rov_sim::DepthConvertParams dp;
  dp.scale = 1000.0;
  dp.noise.enable = noise_enable;
  std::mt19937 rng(0);
  std::vector<uint8_t> out;
  uint32_t out_step = 0;
  (void)rov_sim::convert_depth_32fc1_to_16uc1(
    payload, payload_size, w, h, depth_step, dp,
    have_mask ? &mask : nullptr, rng, out, out_step);
  return 0;
}
