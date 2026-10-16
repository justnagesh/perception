#pragma once

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <cstddef>
#include <vector>

namespace slam {

struct Features {
  std::vector<cv::Point2d> keypoints;  // pixel coordinates
  cv::Mat descriptors;                 // one binary descriptor per row; empty if none
};

// Index pairs of matched keypoints: features_a.keypoints[a[i]] <-> features_b.keypoints[b[i]].
struct Matches {
  std::vector<std::size_t> a;
  std::vector<std::size_t> b;
  std::size_t size() const { return a.size(); }
};

// Feature detection and matching; an interface so tests can substitute a double.
class Extractor {
 public:
  Extractor() = default;
  Extractor(const Extractor&) = delete;
  Extractor& operator=(const Extractor&) = delete;
  Extractor(Extractor&&) = delete;
  Extractor& operator=(Extractor&&) = delete;
  virtual ~Extractor() = default;

  virtual Features extract(const cv::Mat& image) = 0;
  virtual Matches match(const Features& a, const Features& b) = 0;
};

// Detects ORB features and matches them between frames with Lowe's ratio test.
class OrbExtractor : public Extractor {
 public:
  explicit OrbExtractor(int n_features = 2000, double ratio = 0.75);

  Features extract(const cv::Mat& image) override;
  Matches match(const Features& a, const Features& b) override;

 private:
  cv::Ptr<cv::ORB> orb_;
  cv::BFMatcher matcher_;
  double ratio_;
};

}  // namespace slam
