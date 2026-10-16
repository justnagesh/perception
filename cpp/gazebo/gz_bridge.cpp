#include "gz_bridge.hpp"

#include "slam/image.hpp"

#include <stdexcept>

namespace slam_gz {

namespace {

slam::PixelFormat pixel_format(gz::msgs::PixelFormatType type) {
  switch (type) {
    case gz::msgs::L_INT8: return slam::PixelFormat::Mono8;
    case gz::msgs::RGB_INT8: return slam::PixelFormat::RGB8;
    case gz::msgs::BGR_INT8: return slam::PixelFormat::BGR8;
    case gz::msgs::RGBA_INT8: return slam::PixelFormat::RGBA8;
    case gz::msgs::BGRA_INT8: return slam::PixelFormat::BGRA8;
    default:
      throw std::runtime_error("Unsupported pixel format: " +
                               gz::msgs::PixelFormatType_Name(type));
  }
}

int channels(slam::PixelFormat format) {
  switch (format) {
    case slam::PixelFormat::Mono8: return 1;
    case slam::PixelFormat::RGB8:
    case slam::PixelFormat::BGR8: return 3;
    default: return 4;
  }
}

cv::Matx33d quat_to_rot(double x, double y, double z, double w) {
  return {1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),
          2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
          2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)};
}

}  // namespace

GzBridge::GzBridge(BridgeTopics topics) : topics_(std::move(topics)) {
  cmd_pub_ = node_.Advertise<gz::msgs::Twist>("/model/" + topics_.rig + "/cmd_vel");
  const std::string pose_topic = "/world/" + topics_.world + "/dynamic_pose/info";
  if (!node_.Subscribe(topics_.camera_info, &GzBridge::on_camera_info, this) ||
      !node_.Subscribe(topics_.image, &GzBridge::on_image, this) ||
      !node_.Subscribe(pose_topic, &GzBridge::on_poses, this))
    throw std::runtime_error("Failed to subscribe to Gazebo topics");
}

std::optional<slam::Camera> GzBridge::camera() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return camera_;
}

std::optional<Frame> GzBridge::take_frame() {
  std::optional<gz::msgs::Image> msg;
  std::optional<cv::Vec3d> gt;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.swap(latest_image_);
    gt = camera_position_;
  }
  if (!msg || !gt) return std::nullopt;

  const slam::PixelFormat format = pixel_format(msg->pixel_format_type());
  const size_t step = msg->step() ? msg->step() : msg->width() * channels(format);
  if (msg->data().size() < step * msg->height())
    throw std::runtime_error("Image buffer smaller than height * step");
  const auto* data = reinterpret_cast<const uint8_t*>(msg->data().data());
  return Frame{slam::to_gray(data, msg->height(), msg->width(), step, format), *gt};
}

void GzBridge::drive(double speed, double radius) {
  gz::msgs::Twist msg;
  msg.mutable_linear()->set_x(speed);
  msg.mutable_angular()->set_z(speed != 0.0 ? speed / radius : 0.0);
  cmd_pub_.Publish(msg);
}

void GzBridge::on_camera_info(const gz::msgs::CameraInfo& msg) {
  if (msg.intrinsics().k_size() != 9) return;
  const slam::Camera cam = slam::Camera::from_k(msg.intrinsics().k().data());
  if (cam.fx <= 0 || cam.fy <= 0) return;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!camera_) camera_ = cam;
}

void GzBridge::on_image(const gz::msgs::Image& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  latest_image_ = msg;  // latest only: drop frames if SLAM falls behind
}

void GzBridge::on_poses(const gz::msgs::Pose_V& msg) {
  for (const auto& p : msg.pose()) {
    if (p.name() != topics_.rig) continue;
    const auto& o = p.orientation();
    const cv::Vec3d position(p.position().x(), p.position().y(), p.position().z());
    const cv::Vec3d camera = position + quat_to_rot(o.x(), o.y(), o.z(), o.w()) * topics_.camera_offset;
    std::lock_guard<std::mutex> lock(mutex_);
    camera_position_ = camera;
  }
}

}  // namespace slam_gz
