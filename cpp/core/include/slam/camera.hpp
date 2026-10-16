#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace slam {

// Pinhole camera intrinsics.
struct Camera {
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};

  cv::Matx33d K() const { return {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0}; }

  // Build from the row-major 3x3 K of a CameraInfo message.
  static Camera from_k(const double* k) { return {k[0], k[4], k[2], k[5]}; }

  // Project points in the camera frame to pixel coordinates.
  std::vector<cv::Point2d> project(const std::vector<cv::Point3d>& points_cam) const {
    std::vector<cv::Point2d> uv;
    uv.reserve(points_cam.size());
    for (const auto& p : points_cam) {
      uv.emplace_back(((fx * p.x) / p.z) + cx, ((fy * p.y) / p.z) + cy);
    }
    return uv;
  }
};

}  // namespace slam
