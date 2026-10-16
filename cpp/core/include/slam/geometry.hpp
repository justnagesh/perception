#pragma once

#include <opencv2/core.hpp>

#include <optional>
#include <vector>

namespace slam {

using Pose = cv::Matx44d;  // 4x4 homogeneous transform

// Build a homogeneous transform from rotation and translation.
Pose make_pose(const cv::Matx33d& R, const cv::Vec3d& t);
cv::Matx33d rotation(const Pose& T);
cv::Vec3d translation(const Pose& T);
// Inverse of a rigid transform.
Pose inverse(const Pose& T);

struct RelativePose {
  cv::Matx33d R;
  cv::Vec3d t;                // unit norm: monocular scale is unobservable
  std::vector<bool> inliers;  // per input match
};

// Motion from view 1 to view 2 from matched pixel points, such that
// X2 = R * X1 + t for a 3D point expressed in each camera's frame.
// Returns nullopt when there are too few inliers.
std::optional<RelativePose> estimate_relative_pose(const std::vector<cv::Point2d>& pts1,
                                                   const std::vector<cv::Point2d>& pts2,
                                                   const cv::Matx33d& K);

struct Triangulation {
  std::vector<cv::Point3d> points;  // in view 1's frame, in front of both views
  std::vector<bool> keep;           // mask over the inputs that selects them
};

// Triangulate matched points into view 1's frame.
Triangulation triangulate(const std::vector<cv::Point2d>& pts1,
                          const std::vector<cv::Point2d>& pts2, const cv::Matx33d& K,
                          const cv::Matx33d& R, const cv::Vec3d& t);

// True when the matches are explained by a rotation alone (no baseline).
//
// Pure rotation maps pixels by the homography H = K R K^-1, so K^-1 H K is
// (up to scale) orthonormal. A planar scene seen with real translation also
// fits a homography, but K^-1 H K = R + t n^T / d is then not orthonormal.
// The essential matrix is degenerate in the rotation case, so check first.
bool is_pure_rotation(const std::vector<cv::Point2d>& pts1, const std::vector<cv::Point2d>& pts2,
                      const cv::Matx33d& K, double min_inlier_ratio = 0.8,
                      double max_orthogonality_error = 0.02);

}  // namespace slam
