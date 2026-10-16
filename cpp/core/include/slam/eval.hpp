#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace slam {

// Similarity transform dst ~= s * R * src + t.
struct Similarity {
  double s{1.0};
  cv::Matx33d R{cv::Matx33d::eye()};
  cv::Vec3d t{0.0, 0.0, 0.0};

  cv::Vec3d apply(const cv::Vec3d& p) const { return (s * (R * p)) + t; }
};

// Least-squares similarity aligning src onto dst (Umeyama 1991).
Similarity umeyama(const std::vector<cv::Vec3d>& src, const std::vector<cv::Vec3d>& dst);

struct TrajectoryError {
  double rmse{0.0};
  double mean{0.0};
  double max{0.0};
  Similarity alignment;
};

// Absolute trajectory error after similarity alignment: monocular SLAM is
// only correct up to scale, so the estimate is aligned before comparing.
TrajectoryError absolute_trajectory_error(const std::vector<cv::Vec3d>& estimated,
                                          const std::vector<cv::Vec3d>& ground_truth);

}  // namespace slam
