#include "rov_sim/depth_processing.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace rov_sim
{

bool validate_image_buffer(
  uint32_t width,
  uint32_t height,
  uint32_t step,
  size_t bytes_per_pixel,
  size_t data_size) noexcept
{
  if (width == 0 || height == 0) {
    return true;
  }
  if (bytes_per_pixel == 0) {
    return false;
  }
  const uint64_t row_bytes = static_cast<uint64_t>(width) * static_cast<uint64_t>(bytes_per_pixel);
  if (row_bytes > static_cast<uint64_t>(step)) {
    return false;
  }
  const uint64_t max_size = static_cast<uint64_t>(std::numeric_limits<size_t>::max());
  if (static_cast<uint64_t>(height) > max_size / static_cast<uint64_t>(step)) {
    return false;
  }
  const uint64_t required = static_cast<uint64_t>(height) * static_cast<uint64_t>(step);
  return required <= static_cast<uint64_t>(data_size);
}

bool compute_texture_variance_mask(
  const uint8_t * texture_data,
  size_t texture_size,
  uint32_t width,
  uint32_t height,
  uint32_t step,
  const TextureMaskParams & params,
  TextureMaskWorkspace & workspace,
  std::vector<uint8_t> & valid_mask)
{
  if (params.window <= 0 || !std::isfinite(params.min_stddev) || params.min_stddev < 0.0) {
    return false;
  }
  if (width == 0 || height == 0) {
    valid_mask.clear();
    return true;
  }
  if (texture_data == nullptr) {
    return false;
  }
  if (!validate_image_buffer(width, height, step, sizeof(uint8_t), texture_size)) {
    return false;
  }

  const size_t iw = static_cast<size_t>(width) + 1;
  const size_t ih = static_cast<size_t>(height) + 1;
  workspace.sum.assign(iw * ih, 0.0);
  workspace.sum_sq.assign(iw * ih, 0.0);

  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * row = texture_data + static_cast<size_t>(y) * step;
    double run = 0.0;
    double run_sq = 0.0;
    for (uint32_t x = 0; x < width; ++x) {
      const double v = static_cast<double>(row[x]);
      run += v;
      run_sq += v * v;
      workspace.sum[(static_cast<size_t>(y) + 1) * iw + x + 1] =
        workspace.sum[static_cast<size_t>(y) * iw + x + 1] + run;
      workspace.sum_sq[(static_cast<size_t>(y) + 1) * iw + x + 1] =
        workspace.sum_sq[static_cast<size_t>(y) * iw + x + 1] + run_sq;
    }
  }

  const int half = std::max(1, params.window / 2);
  const double min_var = params.min_stddev * params.min_stddev;
  valid_mask.assign(static_cast<size_t>(width) * height, 0);

  for (uint32_t y = 0; y < height; ++y) {
    const size_t y0 = static_cast<size_t>(std::max<int64_t>(0, static_cast<int64_t>(y) - half));
    const size_t y1 = static_cast<size_t>(
      std::min<int64_t>(static_cast<int64_t>(height), static_cast<int64_t>(y) + half + 1));
    for (uint32_t x = 0; x < width; ++x) {
      const size_t x0 = static_cast<size_t>(std::max<int64_t>(0, static_cast<int64_t>(x) - half));
      const size_t x1 = static_cast<size_t>(
        std::min<int64_t>(static_cast<int64_t>(width), static_cast<int64_t>(x) + half + 1));
      const double n = static_cast<double>((y1 - y0) * (x1 - x0));
      const double s =
        workspace.sum[y1 * iw + x1] - workspace.sum[y0 * iw + x1] -
        workspace.sum[y1 * iw + x0] + workspace.sum[y0 * iw + x0];
      const double s2 =
        workspace.sum_sq[y1 * iw + x1] - workspace.sum_sq[y0 * iw + x1] -
        workspace.sum_sq[y1 * iw + x0] + workspace.sum_sq[y0 * iw + x0];
      const double mean = s / n;
      const double var = std::max(0.0, s2 / n - mean * mean);
      valid_mask[static_cast<size_t>(y) * width + x] = var >= min_var ? 1 : 0;
    }
  }
  return true;
}

bool convert_depth_32fc1_to_16uc1(
  const uint8_t * depth_data,
  size_t depth_size,
  uint32_t width,
  uint32_t height,
  uint32_t in_step,
  const DepthConvertParams & params,
  const std::vector<uint8_t> * valid_mask,
  std::mt19937 & rng,
  std::vector<uint8_t> & out_data,
  uint32_t & out_step)
{
  if (!std::isfinite(params.scale) || params.scale <= 0.0) {
    return false;
  }
  if (!std::isfinite(params.min_range) || !std::isfinite(params.max_range)) {
    return false;
  }
  if (width == 0 || height == 0) {
    if (valid_mask != nullptr && !valid_mask->empty()) {
      return false;
    }
    out_step = 0;
    out_data.clear();
    return true;
  }
  if (depth_data == nullptr) {
    return false;
  }
  if (!validate_image_buffer(width, height, in_step, sizeof(float), depth_size)) {
    return false;
  }

  const size_t pixel_count = static_cast<size_t>(width) * height;
  if (valid_mask != nullptr && valid_mask->size() != pixel_count) {
    return false;
  }

  const uint64_t step_u64 = static_cast<uint64_t>(width) * sizeof(uint16_t);
  if (step_u64 > static_cast<uint64_t>(std::numeric_limits<uint32_t>::max())) {
    return false;
  }
  out_step = static_cast<uint32_t>(step_u64);
  out_data.resize(static_cast<size_t>(out_step) * height);

  const bool noise_active =
    params.noise.enable &&
    std::isfinite(params.noise.subpixel) &&
    std::isfinite(params.noise.focal_px) &&
    std::isfinite(params.noise.baseline) &&
    params.noise.focal_px > 0.0 &&
    params.noise.baseline > 0.0;
  const double noise_gain =
    noise_active ? params.noise.subpixel / (params.noise.focal_px * params.noise.baseline) : 0.0;
  std::normal_distribution<double> normal{0.0, 1.0};

  const double max_value = static_cast<double>(std::numeric_limits<uint16_t>::max());
  for (uint32_t row = 0; row < height; ++row) {
    const uint8_t * in_row = depth_data + static_cast<size_t>(row) * in_step;
    auto * out_row = reinterpret_cast<uint16_t *>(
      out_data.data() + static_cast<size_t>(row) * out_step);
    for (uint32_t col = 0; col < width; ++col) {
      float d = 0.0f;
      std::memcpy(&d, in_row + static_cast<size_t>(col) * sizeof(float), sizeof(float));
      uint16_t value = 0;
      const bool textured =
        valid_mask == nullptr || (*valid_mask)[static_cast<size_t>(row) * width + col] != 0;
      if (textured && std::isfinite(d) && d > 0.0f &&
        (params.min_range <= 0.0 || static_cast<double>(d) >= params.min_range) &&
        (params.max_range <= 0.0 || static_cast<double>(d) <= params.max_range))
      {
        double z = static_cast<double>(d);
        if (noise_gain > 0.0) {
          z += noise_gain * z * z * normal(rng);
        }
        const double scaled = std::round(z * params.scale);
        if (std::isfinite(scaled) && scaled > 0.0 && scaled <= max_value) {
          value = static_cast<uint16_t>(scaled);
        }
      }
      out_row[col] = value;
    }
  }

  return true;
}

}  // namespace rov_sim
