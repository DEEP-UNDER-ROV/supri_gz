#include "rov_sim/depth_converter.hpp"

#include <sensor_msgs/image_encodings.hpp>

#include <cmath>

namespace rov_sim
{

DepthConverter::DepthConverter(const rclcpp::NodeOptions & options)
: Node("depth_converter", options)
{
  input_topic_ = declare_parameter<std::string>("input.topic", "camera/depth/image_float");
  output_topic_ = declare_parameter<std::string>("output.topic", "camera/depth/image_rect_raw");
  scale_ = declare_parameter<double>("depth.scale", 1000.0);
  min_range_ = declare_parameter<double>("depth.min_range", 0.0);
  max_range_ = declare_parameter<double>("depth.max_range", 0.0);
  lazy_ = declare_parameter<bool>("lazy", true);

  noise_enable_ = declare_parameter<bool>("noise.enable", true);
  noise_subpixel_ = declare_parameter<double>("noise.subpixel", 0.08);
  noise_baseline_ = declare_parameter<double>("noise.baseline", 0.095);
  noise_focal_ = declare_parameter<double>("noise.focal_px", 446.8);
  const int seed = declare_parameter<int>("noise.seed", -1);
  rng_.seed(seed < 0 ? std::random_device{}() : static_cast<unsigned>(seed));

  holes_enable_ = declare_parameter<bool>("holes.enable", true);
  holes_topic_ = declare_parameter<std::string>("holes.texture_topic", "camera/infra1/image_rect_raw");
  holes_window_ = declare_parameter<int>("holes.window", 7);
  holes_min_stddev_ = declare_parameter<double>("holes.min_stddev", 3.0);
  holes_max_dt_ = declare_parameter<double>("holes.max_dt", 0.02);

  pub_ = create_publisher<sensor_msgs::msg::Image>(output_topic_, rclcpp::QoS(10));

  if (lazy_) {
    lazy_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {update_subscription();});
  } else {
    update_subscription();
  }
}

void DepthConverter::update_subscription()
{
  const bool wanted = !lazy_ || pub_->get_subscription_count() > 0;
  if (wanted && !sub_) {
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DepthConverter::depth_cb, this, std::placeholders::_1));
    if (holes_enable_) {
      texture_sub_ = create_subscription<sensor_msgs::msg::Image>(
        holes_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DepthConverter::texture_cb, this, std::placeholders::_1));
    }
  } else if (!wanted && sub_) {
    sub_.reset();
    texture_sub_.reset();
    textures_.clear();
    mask_valid_ = false;
  }
}

void DepthConverter::texture_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  textures_.push_back(msg);
  while (textures_.size() > 10) {
    textures_.pop_front();
  }
}

bool DepthConverter::compute_texture_mask(const sensor_msgs::msg::Image & depth)
{
  const rclcpp::Time depth_stamp(depth.header.stamp);
  sensor_msgs::msg::Image::ConstSharedPtr texture;
  double best_dt = holes_max_dt_;
  for (const auto & candidate : textures_) {
    const double dt = std::abs((rclcpp::Time(candidate->header.stamp) - depth_stamp).seconds());
    if (dt <= best_dt) {
      best_dt = dt;
      texture = candidate;
    }
  }
  const size_t expected_pixels = static_cast<size_t>(depth.width) * depth.height;
  if (!texture || texture->encoding != sensor_msgs::image_encodings::MONO8 ||
    texture->width != depth.width || texture->height != depth.height)
  {
    return mask_valid_ && valid_mask_.size() == expected_pixels;
  }

  TextureMaskParams mask_params;
  mask_params.window = holes_window_;
  mask_params.min_stddev = holes_min_stddev_;
  if (!compute_texture_variance_mask(
      texture->data.data(), texture->data.size(),
      depth.width, depth.height, texture->step,
      mask_params, texture_workspace_, valid_mask_))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "invalid texture buffer for %s (%ux%u, step=%u, size=%zu)",
      holes_topic_.c_str(), depth.width, depth.height, texture->step, texture->data.size());
    return mask_valid_ && valid_mask_.size() == expected_pixels;
  }
  mask_valid_ = true;
  return true;
}

void DepthConverter::depth_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  if (msg->encoding != sensor_msgs::image_encodings::TYPE_32FC1) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "expected 32FC1 depth, got %s", msg->encoding.c_str());
    return;
  }

  const bool use_mask = holes_enable_ && compute_texture_mask(*msg);
  if (holes_enable_ && !use_mask) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "waiting for %s, skipping depth frame",
      holes_topic_.c_str());
    return;
  }

  DepthConvertParams convert_params;
  convert_params.scale = scale_;
  convert_params.min_range = min_range_;
  convert_params.max_range = max_range_;
  convert_params.noise.enable = noise_enable_;
  convert_params.noise.subpixel = noise_subpixel_;
  convert_params.noise.baseline = noise_baseline_;
  convert_params.noise.focal_px = noise_focal_;

  auto out = std::make_unique<sensor_msgs::msg::Image>();
  out->header = msg->header;
  out->height = msg->height;
  out->width = msg->width;
  out->encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  out->is_bigendian = false;

  if (!convert_depth_32fc1_to_16uc1(
      msg->data.data(), msg->data.size(),
      msg->width, msg->height, msg->step,
      convert_params,
      use_mask ? &valid_mask_ : nullptr,
      rng_, out->data, out->step))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "invalid depth buffer (%ux%u, step=%u, size=%zu)",
      msg->width, msg->height, msg->step, msg->data.size());
    return;
  }

  pub_->publish(std::move(out));
}

}  // namespace rov_sim
