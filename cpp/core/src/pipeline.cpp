#include "slam/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace slam {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double median(std::vector<double> v) {
  const std::size_t mid = v.size() / 2U;
  const auto mid_it = std::next(v.begin(), static_cast<std::ptrdiff_t>(mid));
  std::nth_element(v.begin(), mid_it, v.end());
  const double upper = *mid_it;
  if ((v.size() % 2U) != 0U) {
    return upper;
  }
  return 0.5 * (*std::max_element(v.begin(), mid_it) + upper);
}

template <typename T>
std::vector<T> select(const std::vector<T>& v, const std::vector<bool>& mask) {
  std::vector<T> out;
  for (std::size_t i = 0U; i < v.size(); ++i) {
    if (mask[i]) {
      out.push_back(v[i]);
    }
  }
  return out;
}

std::ofstream open_for_writing(const std::string& path) {
  std::ofstream out(path);
  if (!out.is_open()) {
    throw std::runtime_error("Could not write " + path);
  }
  out << std::fixed << std::setprecision(6);
  return out;
}

void check_written(const std::ofstream& out, const std::string& path) {
  if (out.fail()) {
    throw std::runtime_error("Error writing " + path);
  }
}

}  // namespace

Pipeline::Pipeline(const Camera& cam, PipelineOptions options, std::unique_ptr<Extractor> extractor)
    : camera_(cam),
      options_(options),
      extractor_((extractor != nullptr) ? std::move(extractor) : std::make_unique<OrbExtractor>()) {}

Pose Pipeline::current_pose() const {
  return map_.keyframes.empty() ? Pose::eye() : map_.keyframes.back().pose;
}

Pose Pipeline::process(const cv::Mat& image) {
  Features features = extractor_->extract(image);
  const int index = frame_index_;
  ++frame_index_;

  if (map_.keyframes.empty()) {
    std::vector<double> depths(features.keypoints.size(), kNaN);
    map_.add_keyframe({index, Pose::eye(), std::move(features), std::move(depths)});
    trajectory_.push_back(Pose::eye());
    return Pose::eye();
  }

  const Pose pose = track(map_.keyframes.back(), std::move(features), index);
  trajectory_.push_back(pose);
  return pose;
}

Pose Pipeline::track(const Keyframe& last_kf, Features features, int index) {
  Matches m = extractor_->match(last_kf.features, features);
  if (m.size() < static_cast<std::size_t>(options_.min_matches)) {
    if (lost_frames_ == 0) {
      std::clog << "Tracking lost at frame " << index << ": " << m.size() << " matches\n";
    }
    ++lost_frames_;
    return last_kf.pose;
  }
  if (lost_frames_ != 0) {
    std::clog << "Tracking recovered at frame " << index << " after " << lost_frames_
              << " frames\n";
    lost_frames_ = 0;
  }

  std::vector<cv::Point2d> pts_kf;
  std::vector<cv::Point2d> pts_cur;
  std::vector<double> displacement;
  for (std::size_t i = 0U; i < m.size(); ++i) {
    pts_kf.push_back(last_kf.features.keypoints[m.a[i]]);
    pts_cur.push_back(features.keypoints[m.b[i]]);
    displacement.push_back(cv::norm(pts_cur.back() - pts_kf.back()));
  }
  if (displacement.empty() || (median(displacement) < options_.min_parallax)) {
    return last_kf.pose;
  }

  const cv::Matx33d K = camera_.K();
  // Mostly-rotational motion: no baseline to triangulate from, and the
  // essential matrix (hence R, t) is degenerate.
  if (is_pure_rotation(pts_kf, pts_cur, K)) {
    return last_kf.pose;
  }

  const auto rel = estimate_relative_pose(pts_kf, pts_cur, K);
  if (!rel.has_value()) {
    return last_kf.pose;
  }
  const cv::Matx33d& R = rel->R;
  m.a = select(m.a, rel->inliers);
  m.b = select(m.b, rel->inliers);
  pts_kf = select(pts_kf, rel->inliers);
  pts_cur = select(pts_cur, rel->inliers);

  Triangulation tri = triangulate(pts_kf, pts_cur, K, R, rel->t);
  m.a = select(m.a, tri.keep);
  m.b = select(m.b, tri.keep);

  std::vector<double> prev_depths;
  std::vector<double> unit_depths;
  for (std::size_t i = 0U; i < m.size(); ++i) {
    prev_depths.push_back(last_kf.depths[m.a[i]]);
    unit_depths.push_back(tri.points[i].z);
  }
  const double scale = estimate_scale(prev_depths, unit_depths);
  for (auto& p : tri.points) {
    p *= scale;
  }
  const cv::Vec3d t = rel->t * scale;

  // recoverPose gives the keyframe->current transform; invert it to get
  // the current camera's pose relative to the keyframe.
  const Pose pose = last_kf.pose * inverse(make_pose(R, t));

  const cv::Matx33d R_kf = rotation(last_kf.pose);
  const cv::Vec3d t_kf = translation(last_kf.pose);
  std::vector<cv::Point3d> points_world;
  std::vector<double> depths(features.keypoints.size(), kNaN);
  for (std::size_t i = 0U; i < tri.points.size(); ++i) {
    const cv::Vec3d p(tri.points[i]);
    const cv::Vec3d w = (R_kf * p) + t_kf;
    points_world.emplace_back(w[0], w[1], w[2]);
    depths[m.b[i]] = ((R * p) + t)[2];
  }

  // last_kf refers into map_.keyframes; it must not be used after this push.
  map_.add_keyframe({index, pose, std::move(features), std::move(depths)});
  map_.add_points(points_world);
  return pose;
}

double Pipeline::estimate_scale(const std::vector<double>& prev_depths,
                                const std::vector<double>& unit_depths) {
  // Scale for a unit-baseline pair, from depths of points the last pair also saw.
  std::vector<double> ratios;
  for (std::size_t i = 0U; i < prev_depths.size(); ++i) {
    if (std::isfinite(prev_depths[i])) {
      ratios.push_back(prev_depths[i] / unit_depths[i]);
    }
  }

  if (ratios.size() >= static_cast<std::size_t>(options_.min_scale_points)) {
    last_scale_ = median(ratios);
  } else if (map_.keyframes.size() > 1U) {
    std::clog << "Too few shared points for scale; reusing the last step's scale\n";
  } else {
    // First keyframe pair: the unit baseline defines the map scale.
  }
  return last_scale_;
}

void Pipeline::save_trajectory(const std::string& path) const {
  std::ofstream out = open_for_writing(path);
  for (std::size_t i = 0U; i < trajectory_.size(); ++i) {
    const cv::Vec3d t = translation(trajectory_[i]);
    out << i << ' ' << t[0] << ' ' << t[1] << ' ' << t[2] << '\n';
  }
  check_written(out, path);
}

void Pipeline::save_map_points(const std::string& path) const {
  std::ofstream out = open_for_writing(path);
  for (const auto& p : map_.points) {
    out << p.x << ' ' << p.y << ' ' << p.z << '\n';
  }
  check_written(out, path);
}

}  // namespace slam
