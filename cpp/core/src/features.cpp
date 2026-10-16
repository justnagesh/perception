#include "slam/features.hpp"

#include <opencv2/imgproc.hpp>

namespace slam {

OrbExtractor::OrbExtractor(int n_features, double ratio)
    : orb_(cv::ORB::create(n_features)), matcher_(cv::NORM_HAMMING), ratio_(ratio) {}

Features OrbExtractor::extract(const cv::Mat& image) {
  cv::Mat gray = image;
  if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

  std::vector<cv::KeyPoint> kps;
  Features f;
  orb_->detectAndCompute(gray, cv::noArray(), kps, f.descriptors);
  f.keypoints.reserve(kps.size());
  for (const auto& kp : kps) f.keypoints.emplace_back(kp.pt.x, kp.pt.y);
  return f;
}

Matches OrbExtractor::match(const Features& a, const Features& b) {
  Matches m;
  if (a.descriptors.rows < 2 || b.descriptors.rows < 2) return m;

  std::vector<std::vector<cv::DMatch>> pairs;
  matcher_.knnMatch(a.descriptors, b.descriptors, pairs, 2);
  for (const auto& pair : pairs) {
    if (pair.size() == 2 && pair[0].distance < ratio_ * pair[1].distance) {
      m.a.push_back(pair[0].queryIdx);
      m.b.push_back(pair[0].trainIdx);
    }
  }
  return m;
}

}  // namespace slam
