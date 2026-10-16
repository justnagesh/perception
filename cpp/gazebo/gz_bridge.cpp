#include "gz_bridge.hpp"

#include "slam/image.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace slam_gz {

namespace {

// Turn radius (m) below which the rig drives straight instead of turning.
// Guards the yaw-rate division without a floating-point equality test.
constexpr double kMinTurnRadius = 1e-6;

slam::PixelFormat pixel_format(gz::msgs::PixelFormatType type) {
  switch (type) {
    case gz::msgs::L_INT8:
      return slam::PixelFormat::Mono8;
    case gz::msgs::RGB_INT8:
      return slam::PixelFormat::RGB8;
    case gz::msgs::BGR_INT8:
      return slam::PixelFormat::BGR8;
    case gz::msgs::RGBA_INT8:
      return slam::PixelFormat::RGBA8;
    case gz::msgs::BGRA_INT8:
      return slam::PixelFormat::BGRA8;
    default:
      throw std::runtime_error("Unsupported pixel format: " +
                               gz::msgs::PixelFormatType_Name(type));
  }
}

cv::Matx33d quat_to_rot(double x, double y, double z, double w) {
  return {1.0 - (2.0 * ((y * y) + (z * z))), 2.0 * ((x * y) - (z * w)),
          2.0 * ((x * z) + (y * w)),         2.0 * ((x * y) + (z * w)),
          1.0 - (2.0 * ((x * x) + (z * z))), 2.0 * ((y * z) - (x * w)),
          2.0 * ((x * z) - (y * w)),         2.0 * ((y * z) + (x * w)),
          1.0 - (2.0 * ((x * x) + (y * y)))};
}

int checked_int(std::uint32_t v) {
  if (v > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
    throw std::runtime_error("Image dimension out of range");
  }
  return static_cast<int>(v);
}

}  // namespace

GzBridge::GzBridge(BridgeTopics topics) : topics_(std::move(topics)) {
  cmd_pub_ = node_.Advertise<gz::msgs::Twist>("/model/" + topics_.rig + "/cmd_vel");
  const std::string pose_topic = "/world/" + topics_.world + "/dynamic_pose/info";
  if (!node_.Subscribe(topics_.camera_info, &GzBridge::on_camera_info, this) ||
      !node_.Subscribe(topics_.image, &GzBridge::on_image, this) ||
      !node_.Subscribe(pose_topic, &GzBridge::on_poses, this)) {
    throw std::runtime_error("Failed to subscribe to Gazebo topics");
  }
}

std::optional<slam::Camera> GzBridge::camera() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return camera_;
}

std::optional<Frame> GzBridge::take_frame() {
  std::optional<gz::msgs::Image> msg;
  std::optional<cv::Vec3d> gt;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    msg.swap(latest_image_);
    gt = camera_position_;
  }
  if ((!msg.has_value()) || (!gt.has_value())) {
    return std::nullopt;
  }

  const slam::PixelFormat format = pixel_format(msg->pixel_format_type());
  const int height = checked_int(msg->height());
  const int width = checked_int(msg->width());
  const std::size_t min_step =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(slam::channels(format));
  const std::size_t step = (msg->step() != 0U) ? static_cast<std::size_t>(msg->step()) : min_step;
  if ((step < min_step) || (msg->data().size() < (step * static_cast<std::size_t>(height)))) {
    throw std::runtime_error("Image buffer smaller than height * step");
  }
  return Frame{slam::to_gray(msg->data().data(), height, width, step, format), *gt};
}

void GzBridge::drive(double speed, double radius) {
  gz::msgs::Twist msg;
  msg.mutable_linear()->set_x(speed);
  msg.mutable_angular()->set_z((std::fabs(radius) > kMinTurnRadius) ? (speed / radius) : 0.0);
  if (!cmd_pub_.Publish(msg)) {
    throw std::runtime_error("Failed to publish rig velocity command");
  }
}

void GzBridge::on_camera_info(const gz::msgs::CameraInfo& msg) {
  if (msg.intrinsics().k_size() != 9) {
    return;
  }
  const slam::Camera cam = slam::Camera::from_k(msg.intrinsics().k().data());
  if ((cam.fx <= 0.0) || (cam.fy <= 0.0)) {
    return;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!camera_.has_value()) {
    camera_ = cam;
  }
}

void GzBridge::on_image(const gz::msgs::Image& msg) {
  const std::lock_guard<std::mutex> lock(mutex_);
  latest_image_ = msg;  // latest only: drop frames if SLAM falls behind
}

void GzBridge::on_poses(const gz::msgs::Pose_V& msg) {
  for (const auto& p : msg.pose()) {
    if (p.name() == topics_.rig) {
      const auto& o = p.orientation();
      const cv::Vec3d position(p.position().x(), p.position().y(), p.position().z());
      const cv::Vec3d cam_position =
          position + (quat_to_rot(o.x(), o.y(), o.z(), o.w()) * topics_.camera_offset);
      const std::lock_guard<std::mutex> lock(mutex_);
      camera_position_ = cam_position;
    }
  }
}

}  // namespace slam_gz
