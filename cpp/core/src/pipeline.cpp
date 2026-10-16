#include "slam/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace slam {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double median(std::vector<double> v) {
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  if (v.size() % 2) return v[mid];
  const double upper = v[mid];
  return 0.5 * (*std::max_element(v.begin(), v.begin() + mid) + upper);
}

template <typename T>
std::vector<T> select(const std::vector<T>& v, const std::vector<bool>& mask) {
  std::vector<T> out;
  for (size_t i = 0; i < v.size(); ++i)
    if (mask[i]) out.push_back(v[i]);
  return out;
}

}  // namespace

Pipeline::Pipeline(const Camera& camera, PipelineOptions options,
                   std::unique_ptr<Extractor> extractor)
    : camera_(camera),
      options_(options),
      extractor_(extractor ? std::move(extractor) : std::make_unique<OrbExtractor>()) {}

Pose Pipeline::current_pose() const {
  return map_.keyframes.empty() ? Pose::eye() : map_.keyframes.back().pose;
}

Pose Pipeline::process(const cv::Mat& image) {
  Features features = extractor_->extract(image);
  const int index = frame_index_++;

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
  if (static_cast<int>(m.size()) < options_.min_matches) {
    if (lost_frames_ == 0)
      std::clog << "Tracking lost at frame " << index << ": " << m.size() << " matches\n";
    ++lost_frames_;
    return last_kf.pose;
  }
  if (lost_frames_) {
    std::clog << "Tracking recovered at frame " << index << " after " << lost_frames_
              << " frames\n";
    lost_frames_ = 0;
  }

  std::vector<cv::Point2d> pts_kf, pts_cur;
  std::vector<double> displacement;
  for (size_t i = 0; i < m.size(); ++i) {
    pts_kf.push_back(last_kf.features.keypoints[m.a[i]]);
    pts_cur.push_back(features.keypoints[m.b[i]]);
    displacement.push_back(cv::norm(pts_cur.back() - pts_kf.back()));
  }
  if (displacement.empty() || median(displacement) < options_.min_parallax) return last_kf.pose;

  const cv::Matx33d K = camera_.K();
  // Mostly-rotational motion: no baseline to triangulate from, and the
  // essential matrix (hence R, t) is degenerate.
  if (is_pure_rotation(pts_kf, pts_cur, K)) return last_kf.pose;

  const auto rel = estimate_relative_pose(pts_kf, pts_cur, K);
  if (!rel) return last_kf.pose;
  const cv::Matx33d& R = rel->R;
  m.a = select(m.a, rel->inliers);
  m.b = select(m.b, rel->inliers);
  pts_kf = select(pts_kf, rel->inliers);
  pts_cur = select(pts_cur, rel->inliers);

  Triangulation tri = triangulate(pts_kf, pts_cur, K, R, rel->t);
  m.a = select(m.a, tri.keep);
  m.b = select(m.b, tri.keep);

  std::vector<double> prev_depths, unit_depths;
  for (size_t i = 0; i < m.size(); ++i) {
    prev_depths.push_back(last_kf.depths[m.a[i]]);
    unit_depths.push_back(tri.points[i].z);
  }
  const double scale = estimate_scale(prev_depths, unit_depths);
  for (auto& p : tri.points) p *= scale;
  const cv::Vec3d t = rel->t * scale;

  // recoverPose gives the keyframe->current transform; invert it to get
  // the current camera's pose relative to the keyframe.
  const Pose pose = last_kf.pose * inverse(make_pose(R, t));

  const cv::Matx33d R_kf = rotation(last_kf.pose);
  const cv::Vec3d t_kf = translation(last_kf.pose);
  std::vector<cv::Point3d> points_world;
  std::vector<double> depths(features.keypoints.size(), kNaN);
  for (size_t i = 0; i < tri.points.size(); ++i) {
    const cv::Vec3d p(tri.points[i]);
    const cv::Vec3d w = R_kf * p + t_kf;
    points_world.emplace_back(w[0], w[1], w[2]);
    depths[m.b[i]] = (R * p + t)[2];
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
  for (size_t i = 0; i < prev_depths.size(); ++i)
    if (std::isfinite(prev_depths[i])) ratios.push_back(prev_depths[i] / unit_depths[i]);

  if (static_cast<int>(ratios.size()) >= options_.min_scale_points)
    last_scale_ = median(ratios);
  else if (map_.keyframes.size() > 1)
    std::clog << "Too few shared points for scale; reusing the last step's scale\n";
  return last_scale_;
}

void Pipeline::save_trajectory(const std::string& path) const {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (!f) throw std::runtime_error("Could not write " + path);
  for (size_t i = 0; i < trajectory_.size(); ++i) {
    const cv::Vec3d t = translation(trajectory_[i]);
    std::fprintf(f, "%zu %.6f %.6f %.6f\n", i, t[0], t[1], t[2]);
  }
  std::fclose(f);
}

void Pipeline::save_map_points(const std::string& path) const {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (!f) throw std::runtime_error("Could not write " + path);
  for (const auto& p : map_.points) std::fprintf(f, "%.6f %.6f %.6f\n", p.x, p.y, p.z);
  std::fclose(f);
}

}  // namespace slam
