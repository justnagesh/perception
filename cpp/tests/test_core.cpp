// Synthetic-data tests for the SLAM core, ported from tests/test_slam.py and
// tests/test_ros_convert.py.

#include "slam/eval.hpp"
#include "slam/image.hpp"
#include "slam/pipeline.hpp"

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <random>

using namespace slam;

namespace {

const Camera kCamera{500.0, 500.0, 320.0, 240.0};

std::vector<cv::Point3d> random_points(int n = 300, unsigned seed = 0) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(-5, 5), uy(-3, 3), uz(8, 20);
  std::vector<cv::Point3d> pts;
  for (int i = 0; i < n; ++i) pts.emplace_back(ux(rng), uy(rng), uz(rng));
  return pts;
}

std::vector<cv::Point3d> transform(const std::vector<cv::Point3d>& pts, const cv::Matx33d& R,
                                   const cv::Vec3d& t) {
  std::vector<cv::Point3d> out;
  for (const auto& p : pts) {
    const cv::Vec3d q = R * cv::Vec3d(p) + t;
    out.emplace_back(q[0], q[1], q[2]);
  }
  return out;
}

std::vector<cv::Point3d> to_camera(const std::vector<cv::Point3d>& world, const Pose& T_wc) {
  const Pose T_cw = inverse(T_wc);
  return transform(world, rotation(T_cw), translation(T_cw));
}

cv::Matx33d rotation_y(double deg) {
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0.0, deg * CV_PI / 180.0, 0.0), R);
  return R;
}

// A "frame" is an Nx2 CV_64F matrix of already-projected points whose row
// index is the point id, so matching is by index.
cv::Mat frame_of(const std::vector<cv::Point2d>& uv) {
  return cv::Mat(static_cast<int>(uv.size()), 2, CV_64F, const_cast<cv::Point2d*>(uv.data())).clone();
}

class ProjectedPointExtractor : public Extractor {
 public:
  Features extract(const cv::Mat& frame) override {
    Features f;
    for (int i = 0; i < frame.rows; ++i)
      f.keypoints.emplace_back(frame.at<double>(i, 0), frame.at<double>(i, 1));
    return f;
  }
  Matches match(const Features& a, const Features& b) override {
    Matches m;
    for (int i = 0; i < static_cast<int>(std::min(a.keypoints.size(), b.keypoints.size())); ++i) {
      m.a.push_back(i);
      m.b.push_back(i);
    }
    return m;
  }
};

Pipeline synthetic_pipeline(double min_parallax = 5.0, int min_matches = 50) {
  PipelineOptions options;
  options.min_parallax = min_parallax;
  options.min_matches = min_matches;
  return Pipeline(kCamera, options, std::make_unique<ProjectedPointExtractor>());
}

void process_at(Pipeline& p, const std::vector<cv::Point3d>& world, const Pose& T_wc) {
  p.process(frame_of(kCamera.project(to_camera(world, T_wc))));
}

}  // namespace

TEST(Geometry, RelativePoseRecoversMotion) {
  const auto X1 = random_points();
  const cv::Matx33d R_true = rotation_y(5);
  const cv::Vec3d t_true(1.0, 0.0, 0.2);
  const auto X2 = transform(X1, R_true, t_true);

  const auto rel = estimate_relative_pose(kCamera.project(X1), kCamera.project(X2), kCamera.K());

  ASSERT_TRUE(rel);
  EXPECT_GT(std::count(rel->inliers.begin(), rel->inliers.end(), true), 250);
  EXPECT_LT(cv::norm(rel->R - R_true), 1e-3);
  EXPECT_LT(cv::norm(rel->t - t_true / cv::norm(t_true)), 1e-3);
}

TEST(Geometry, TriangulateRecoversPoints) {
  const auto X1 = random_points();
  const cv::Matx33d R = rotation_y(3);
  const cv::Vec3d t(1.0, 0.0, 0.0);
  const auto X2 = transform(X1, R, t);

  const Triangulation tri = triangulate(kCamera.project(X1), kCamera.project(X2), kCamera.K(), R, t);

  ASSERT_EQ(tri.points.size(), X1.size());
  for (size_t i = 0; i < X1.size(); ++i) EXPECT_LT(cv::norm(tri.points[i] - X1[i]), 1e-6);
}

TEST(Pipeline, TracksCameraMovingAlongX) {
  const auto world = random_points();
  Pipeline p = synthetic_pipeline();

  for (int i = 0; i <= 8; ++i) process_at(p, world, make_pose(cv::Matx33d::eye(), {0.5 * i, 0, 0}));

  ASSERT_EQ(p.trajectory().size(), 9u);
  EXPECT_GT(p.map().keyframes.size(), 2u);
  double prev_x = 0.0;
  for (const auto& T : p.trajectory()) {
    const cv::Vec3d t = translation(T);
    EXPECT_GE(t[0], prev_x);  // monotonic along +x, no drift in y/z
    EXPECT_NEAR(t[1], 0.0, 1e-3);
    EXPECT_NEAR(t[2], 0.0, 1e-3);
    prev_x = t[0];
  }
  EXPECT_GT(prev_x, 1.0);
  EXPECT_FALSE(p.map().points.empty());
}

TEST(Pipeline, KeepsOneScaleWithUnevenSteps) {
  const auto world = random_points();
  Pipeline p = synthetic_pipeline();
  const std::vector<double> xs{0.0, 0.5, 1.3, 1.6, 2.6, 3.0, 3.9, 5.1};

  for (double x : xs) process_at(p, world, make_pose(cv::Matx33d::eye(), {x, 0, 0}));

  const auto& kfs = p.map().keyframes;
  ASSERT_GE(kfs.size(), 4u);
  // One global scale: estimated positions are a fixed multiple of the truth.
  const double scale = translation(kfs[1].pose)[0] / xs[kfs[1].index];
  for (const auto& kf : kfs)
    EXPECT_NEAR(translation(kf.pose)[0], scale * xs[kf.index], 1e-3 * std::abs(scale * xs[kf.index]) + 1e-6);
  // Map points are at the same scale as the trajectory.
  double z_min = 1e9, z_max = -1e9;
  for (const auto& pt : p.map().points) {
    z_min = std::min(z_min, pt.z);
    z_max = std::max(z_max, pt.z);
  }
  EXPECT_NEAR(z_min / scale, 8.0, 0.1);
  EXPECT_NEAR(z_max / scale, 20.0, 0.1);
}

TEST(Pipeline, PureRotationAddsNoKeyframe) {
  const auto world = random_points();
  Pipeline p = synthetic_pipeline();

  for (int deg = 0; deg < 16; deg += 3) process_at(p, world, make_pose(rotation_y(deg), {0, 0, 0}));

  EXPECT_EQ(p.map().keyframes.size(), 1u);
  EXPECT_TRUE(p.map().points.empty());
}

TEST(Pipeline, PlanarSceneWithTranslationStillTracks) {
  auto world = random_points();
  for (auto& pt : world) pt.z = 10.0;  // all points on one plane: a homography fits exactly
  Pipeline p = synthetic_pipeline();

  for (int i = 0; i <= 6; ++i) process_at(p, world, make_pose(cv::Matx33d::eye(), {0.5 * i, 0, 0}));

  EXPECT_GT(p.map().keyframes.size(), 2u);
}

TEST(Pipeline, LostTrackingIsCounted) {
  Pipeline p = synthetic_pipeline(15.0, 50);
  p.process(cv::Mat::zeros(100, 2, CV_64F));
  p.process(cv::Mat::zeros(10, 2, CV_64F));
  p.process(cv::Mat::zeros(10, 2, CV_64F));
  EXPECT_EQ(p.lost_frames(), 2);
}

TEST(Pipeline, RunsOnRealImages) {
  cv::Mat noise(480, 700, CV_8U), base;
  cv::RNG(1).fill(noise, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(noise, base, {3, 3}, 0);
  Pipeline p(kCamera);

  for (int shift = 0; shift < 60; shift += 10) p.process(base(cv::Rect(shift, 0, 640, 480)));

  EXPECT_EQ(p.trajectory().size(), 6u);
  EXPECT_GT(p.map().keyframes.size(), 1u);
}

TEST(Image, ColorFormatsMatchOpenCvGray) {
  cv::Mat rgb(4, 5, CV_8UC3), bgr, rgba, bgra, expected;
  cv::RNG(0).fill(rgb, cv::RNG::UNIFORM, 0, 256);
  cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
  cv::cvtColor(rgb, rgba, cv::COLOR_RGB2RGBA);
  cv::cvtColor(rgb, bgra, cv::COLOR_RGB2BGRA);
  cv::cvtColor(rgb, expected, cv::COLOR_RGB2GRAY);

  for (const auto& [img, fmt] : {std::pair{rgb, PixelFormat::RGB8}, {bgr, PixelFormat::BGR8},
                                 {rgba, PixelFormat::RGBA8}, {bgra, PixelFormat::BGRA8}}) {
    const cv::Mat gray = to_gray(img.data, img.rows, img.cols, img.step, fmt);
    EXPECT_LE(cv::norm(gray, expected, cv::NORM_INF), 1.0);
  }
}

TEST(Image, MonoWithRowPadding) {
  cv::Mat padded(3, 8, CV_8U);
  for (int i = 0; i < padded.total(); ++i) padded.data[i] = static_cast<uint8_t>(i);

  const cv::Mat gray = to_gray(padded.data, 3, 5, 8, PixelFormat::Mono8);

  ASSERT_EQ(gray.size(), cv::Size(5, 3));
  EXPECT_EQ(cv::norm(gray, padded.colRange(0, 5), cv::NORM_INF), 0.0);
}

TEST(Eval, UmeyamaRecoversSimilarity) {
  const auto pts = random_points(50, 3);
  const cv::Matx33d R = rotation_y(30);
  const cv::Vec3d t(1, -2, 3);
  std::vector<cv::Vec3d> src, dst;
  for (const auto& p : pts) {
    src.emplace_back(p);
    dst.push_back(2.5 * (R * cv::Vec3d(p)) + t);
  }

  const TrajectoryError e = absolute_trajectory_error(src, dst);

  EXPECT_NEAR(e.alignment.s, 2.5, 1e-9);
  EXPECT_LT(cv::norm(e.alignment.R - R), 1e-9);
  EXPECT_LT(e.rmse, 1e-9);
}
