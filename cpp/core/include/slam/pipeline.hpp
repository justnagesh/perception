#pragma once

#include "slam/camera.hpp"
#include "slam/features.hpp"
#include "slam/geometry.hpp"
#include "slam/map.hpp"

#include <memory>
#include <string>
#include <vector>

namespace slam {

struct PipelineOptions {
  double min_parallax = 15.0;  // median pixel displacement that triggers a keyframe
  int min_matches = 50;        // fewer matches than this counts as lost tracking
  int min_scale_points = 10;   // shared points needed to re-estimate scale
};

// Monocular SLAM workflow: track -> estimate pose -> select keyframe -> map.
//
// Each incoming frame is matched against the latest keyframe. When the
// median feature displacement exceeds min_parallax pixels, the relative
// pose is estimated, the frame becomes a new keyframe and matched points
// are triangulated into the map.
//
// The first keyframe step defines the map's scale (unit length). Later steps
// are rescaled so that points seen by both pairs keep the same depth, so the
// whole trajectory and map share one scale (still unknown in metres).
class Pipeline {
 public:
  explicit Pipeline(const Camera& camera, PipelineOptions options = {},
                    std::unique_ptr<Extractor> extractor = nullptr);

  // Process one frame and return its estimated camera-to-world pose.
  Pose process(const cv::Mat& image);

  Pose current_pose() const;
  const Camera& camera() const { return camera_; }
  const Map& map() const { return map_; }
  const std::vector<Pose>& trajectory() const { return trajectory_; }
  int lost_frames() const { return lost_frames_; }  // consecutive frames with too few matches

  // Write one line per frame: index tx ty tz (camera position in world).
  void save_trajectory(const std::string& path) const;
  void save_map_points(const std::string& path) const;

 private:
  Pose track(const Keyframe& last_kf, Features features, int index);
  double estimate_scale(const std::vector<double>& prev_depths,
                        const std::vector<double>& unit_depths);

  Camera camera_;
  PipelineOptions options_;
  std::unique_ptr<Extractor> extractor_;
  Map map_;
  std::vector<Pose> trajectory_;
  int frame_index_ = 0;
  double last_scale_ = 1.0;
  int lost_frames_ = 0;
};

}  // namespace slam
