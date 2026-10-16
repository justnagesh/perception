#pragma once

// Wrapper layer between Gazebo and the SLAM core: subscribes to the camera
// rig's sensor streams over gz-transport and drives the rig. Nothing in
// slam_core knows about Gazebo; this is the only code that does.

#include "slam/camera.hpp"

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <mutex>
#include <optional>
#include <string>

#include <opencv2/core.hpp>

namespace slam_gz {

struct BridgeTopics {
  std::string world = "slam_world";
  std::string rig = "camera_rig";
  std::string image = "/camera/image_raw";
  std::string camera_info = "/camera/camera_info";
  cv::Vec3d camera_offset{0.1, 0.0, 0.0};  // camera sensor pose in base_link, see the SDF
};

// A camera frame, converted to grayscale, with the true camera position at
// the time it was taken (from Gazebo's pose stream).
struct Frame {
  cv::Mat gray;
  cv::Vec3d ground_truth;
};

class GzBridge {
 public:
  explicit GzBridge(BridgeTopics topics = {});

  // Intrinsics from the first valid camera_info message, if received yet.
  std::optional<slam::Camera> camera() const;

  // Take the newest frame, if a new one arrived since the last call. Older
  // frames are dropped so SLAM never falls behind the simulation.
  std::optional<Frame> take_frame();

  // Drive the rig around a circle of the given radius; speed 0 stops it.
  // A radius of (almost) zero drives straight rather than dividing by it.
  void drive(double speed, double radius);

 private:
  // gz-transport callbacks run on its own threads; keep them cheap.
  void on_camera_info(const gz::msgs::CameraInfo& msg);
  void on_image(const gz::msgs::Image& msg);
  void on_poses(const gz::msgs::Pose_V& msg);

  BridgeTopics topics_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher cmd_pub_;

  mutable std::mutex mutex_;
  std::optional<slam::Camera> camera_;
  std::optional<gz::msgs::Image> latest_image_;
  std::optional<cv::Vec3d> camera_position_;
};

}  // namespace slam_gz
