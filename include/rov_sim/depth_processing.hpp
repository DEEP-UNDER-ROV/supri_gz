#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace rov_sim
{

struct DepthNoiseParams
{
  bool enable{true};
  double subpixel{0.08};
  double baseline{0.095};
  double focal_px{446.8};
};

struct TextureMaskParams
{
  int window{7};
  double min_stddev{3.0};
};

struct DepthConvertParams
{
  double scale{1000.0};
  double min_range{0.0};
  double max_range{0.0};
  DepthNoiseParams noise{};
};

struct TextureMaskWorkspace
{
  std::vector<double> sum;
  std::vector<double> sum_sq;
};

/// Overflow-safe validation that an image buffer holds `height` rows of `step` bytes
/// with at least `width * bytes_per_pixel` bytes per row. Empty (0x0) images are valid.
bool validate_image_buffer(
  uint32_t width,
  uint32_t height,
  uint32_t step,
  size_t bytes_per_pixel,
  size_t data_size) noexcept;

/// Compute a binary MONO8 local-variance texture mask using integral images.
/// Returns false without modifying `valid_mask` if arguments or buffer bounds are invalid.
bool compute_texture_variance_mask(
  const uint8_t * texture_data,
  size_t texture_size,
  uint32_t width,
  uint32_t height,
  uint32_t step,
  const TextureMaskParams & params,
  TextureMaskWorkspace & workspace,
  std::vector<uint8_t> & valid_mask);

/// Convert a 32FC1 depth buffer to a tightly packed 16UC1 depth buffer with optional
/// quadratic stereo noise and texture-mask hole suppression.
/// Returns false if arguments, buffer bounds, or `valid_mask` size are invalid.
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
  uint32_t & out_step);

}  // namespace rov_sim
