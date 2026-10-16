#pragma once

#include "slam/features.hpp"
#include "slam/geometry.hpp"

#include <vector>

namespace slam {

struct Keyframe {
  int index{0};
  Pose pose{Pose::eye()};  // camera-to-world transform
  Features features;
  // Per-keypoint depth in this keyframe's camera frame at map scale; NaN
  // where the keypoint was not triangulated. Used to keep scale consistent.
  std::vector<double> depths;
};

struct Map {
  std::vector<Keyframe> keyframes;
  std::vector<cv::Point3d> points;  // world frame

  void add_keyframe(Keyframe keyframe) { keyframes.push_back(std::move(keyframe)); }
  void add_points(const std::vector<cv::Point3d>& points_world) {
    points.insert(points.end(), points_world.begin(), points_world.end());
  }
};

}  // namespace slam
