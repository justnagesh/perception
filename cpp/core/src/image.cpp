#include "slam/image.hpp"

#include <opencv2/imgproc.hpp>

namespace slam {

cv::Mat to_gray(const uint8_t* data, int height, int width, size_t step, PixelFormat format) {
  struct Layout {
    int type;
    int code;  // cvtColor code, -1 for already gray
  };
  Layout layout{};
  switch (format) {
    case PixelFormat::Mono8: layout = {CV_8UC1, -1}; break;
    case PixelFormat::RGB8: layout = {CV_8UC3, cv::COLOR_RGB2GRAY}; break;
    case PixelFormat::BGR8: layout = {CV_8UC3, cv::COLOR_BGR2GRAY}; break;
    case PixelFormat::RGBA8: layout = {CV_8UC4, cv::COLOR_RGBA2GRAY}; break;
    case PixelFormat::BGRA8: layout = {CV_8UC4, cv::COLOR_BGRA2GRAY}; break;
  }

  // Wraps the caller's buffer without copying; the result below is always owned.
  const cv::Mat view(height, width, layout.type, const_cast<uint8_t*>(data), step);
  cv::Mat gray;
  if (layout.code < 0)
    view.copyTo(gray);
  else
    cv::cvtColor(view, gray, layout.code);
  return gray;
}

}  // namespace slam
