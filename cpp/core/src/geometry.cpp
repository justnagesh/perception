#include "slam/geometry.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <cstddef>

namespace slam {

Pose make_pose(const cv::Matx33d& R, const cv::Vec3d& t) {
  return {R(0, 0), R(0, 1), R(0, 2), t[0],  //
          R(1, 0), R(1, 1), R(1, 2), t[1],  //
          R(2, 0), R(2, 1), R(2, 2), t[2],  //
          0.0,     0.0,     0.0,     1.0};
}

cv::Matx33d rotation(const Pose& T) { return T.get_minor<3, 3>(0, 0); }

cv::Vec3d translation(const Pose& T) { return {T(0, 3), T(1, 3), T(2, 3)}; }

Pose inverse(const Pose& T) {
  const cv::Matx33d Rt = rotation(T).t();
  return make_pose(Rt, -(Rt * translation(T)));
}

std::optional<RelativePose> estimate_relative_pose(const std::vector<cv::Point2d>& pts1,
                                                   const std::vector<cv::Point2d>& pts2,
                                                   const cv::Matx33d& K) {
  if (pts1.size() < 8U) {
    return std::nullopt;
  }
  cv::Mat mask;
  const cv::Mat E = cv::findEssentialMat(pts1, pts2, K, cv::RANSAC, 0.999, 1.0, 1000, mask);
  // Several solutions come back stacked as a 3k x 3 matrix; treat as failure.
  if ((E.rows != 3) || (E.cols != 3)) {
    return std::nullopt;
  }

  cv::Mat R;
  cv::Mat t;
  const int n_inliers = cv::recoverPose(E, pts1, pts2, K, R, t, mask);
  if (n_inliers < 8) {
    return std::nullopt;
  }

  RelativePose rel{cv::Matx33d(R), cv::Vec3d(t), std::vector<bool>(pts1.size(), false)};
  for (int i = 0; i < mask.rows; ++i) {
    rel.inliers[static_cast<std::size_t>(i)] = (mask.at<uchar>(i) != 0U);
  }
  return rel;
}

Triangulation triangulate(const std::vector<cv::Point2d>& pts1,
                          const std::vector<cv::Point2d>& pts2, const cv::Matx33d& K,
                          const cv::Matx33d& R, const cv::Vec3d& t) {
  // Constructed rather than assign()ed: GCC 13 reports a false-positive
  // -Wnull-dereference inside std::vector<bool>::assign.
  Triangulation out{{}, std::vector<bool>(pts1.size(), false)};
  if (pts1.empty()) {
    return out;
  }

  const cv::Matx34d P1 = K * cv::Matx34d::eye();
  const cv::Matx34d Rt(R(0, 0), R(0, 1), R(0, 2), t[0],  //
                       R(1, 0), R(1, 1), R(1, 2), t[1],  //
                       R(2, 0), R(2, 1), R(2, 2), t[2]);
  const cv::Matx34d P2 = K * Rt;

  cv::Mat X_h;
  cv::triangulatePoints(P1, P2, pts1, pts2, X_h);
  X_h.convertTo(X_h, CV_64F);

  for (int i = 0; i < X_h.cols; ++i) {
    const double w = X_h.at<double>(3, i);
    const cv::Vec3d X(X_h.at<double>(0, i) / w, X_h.at<double>(1, i) / w,
                      X_h.at<double>(2, i) / w);
    const double depth2 = ((R * X) + t)[2];
    if ((X[2] > 0.0) && (depth2 > 0.0)) {
      out.keep[static_cast<std::size_t>(i)] = true;
      out.points.emplace_back(X[0], X[1], X[2]);
    }
  }
  return out;
}

bool is_pure_rotation(const std::vector<cv::Point2d>& pts1, const std::vector<cv::Point2d>& pts2,
                      const cv::Matx33d& K, double min_inlier_ratio,
                      double max_orthogonality_error) {
  if (pts1.size() < 4U) {
    return false;
  }
  cv::Mat mask;
  const cv::Mat H = cv::findHomography(pts1, pts2, cv::RANSAC, 2.0, mask);
  if (H.empty() ||
      (static_cast<double>(cv::countNonZero(mask)) < (min_inlier_ratio * static_cast<double>(mask.rows)))) {
    return false;
  }

  cv::Matx33d A = K.inv() * cv::Matx33d(H) * K;
  A *= 1.0 / std::cbrt(cv::determinant(A));
  return cv::norm(A * A.t() - cv::Matx33d::eye()) < max_orthogonality_error;
}

}  // namespace slam
