#include "slam/eval.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace slam {

Similarity umeyama(const std::vector<cv::Vec3d>& src, const std::vector<cv::Vec3d>& dst) {
  if ((src.size() != dst.size()) || src.empty()) {
    throw std::invalid_argument("umeyama: point sets must be non-empty and the same size");
  }
  const double n = static_cast<double>(src.size());

  cv::Vec3d mu_s;
  cv::Vec3d mu_d;
  for (std::size_t i = 0U; i < src.size(); ++i) {
    mu_s += src[i];
    mu_d += dst[i];
  }
  mu_s /= n;
  mu_d /= n;

  cv::Matx33d cov = cv::Matx33d::zeros();
  double var_s = 0.0;
  for (std::size_t i = 0U; i < src.size(); ++i) {
    const cv::Vec3d xs = src[i] - mu_s;
    const cv::Vec3d xd = dst[i] - mu_d;
    cov += xd * xs.t();
    var_s += xs.dot(xs);
  }
  cov *= 1.0 / n;
  var_s /= n;

  cv::Matx33d U;
  cv::Matx33d Vt;
  cv::Vec3d S;
  cv::SVD::compute(cov, S, U, Vt);
  cv::Matx33d D = cv::Matx33d::eye();
  if ((cv::determinant(U) * cv::determinant(Vt)) < 0.0) {
    D(2, 2) = -1.0;
  }

  Similarity sim;
  sim.R = U * D * Vt;
  if (var_s > 0.0) {
    sim.s = ((S[0] * D(0, 0)) + (S[1] * D(1, 1)) + (S[2] * D(2, 2))) / var_s;
  }
  sim.t = mu_d - (sim.s * (sim.R * mu_s));
  return sim;
}

TrajectoryError absolute_trajectory_error(const std::vector<cv::Vec3d>& estimated,
                                          const std::vector<cv::Vec3d>& ground_truth) {
  TrajectoryError e;
  e.alignment = umeyama(estimated, ground_truth);
  for (std::size_t i = 0U; i < estimated.size(); ++i) {
    const double err = cv::norm(e.alignment.apply(estimated[i]) - ground_truth[i]);
    e.rmse += err * err;
    e.mean += err;
    e.max = std::max(e.max, err);
  }
  const double n = static_cast<double>(estimated.size());
  e.rmse = std::sqrt(e.rmse / n);
  e.mean /= n;
  return e;
}

}  // namespace slam
