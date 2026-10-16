#include "slam/image.hpp"

#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <cstring>

namespace slam {

int channels(PixelFormat format) {
  int n = 1;
  switch (format) {
    case PixelFormat::Mono8:
      n = 1;
      break;
    case PixelFormat::RGB8:
    case PixelFormat::BGR8:
      n = 3;
      break;
    case PixelFormat::RGBA8:
    case PixelFormat::BGRA8:
      n = 4;
      break;
    default:
      break;
  }
  return n;
}

cv::Mat to_gray(const void* data, int height, int width, std::size_t step, PixelFormat format) {
  int code = -1;  // cvtColor code, -1 for already gray
  switch (format) {
    case PixelFormat::RGB8:
      code = cv::COLOR_RGB2GRAY;
      break;
    case PixelFormat::BGR8:
      code = cv::COLOR_BGR2GRAY;
      break;
    case PixelFormat::RGBA8:
      code = cv::COLOR_RGBA2GRAY;
      break;
    case PixelFormat::BGRA8:
      code = cv::COLOR_BGRA2GRAY;
      break;
    case PixelFormat::Mono8:
    default:
      break;
  }

  // Copy row by row into an owned image: drops any row padding and never
  // aliases (or casts away const from) the caller's buffer.
  const int n = channels(format);
  cv::Mat pixels(height, width, CV_8UC(n));
  const auto* src = static_cast<const std::uint8_t*>(data);
  const std::size_t row_bytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(n);
  for (int r = 0; r < height; ++r) {
    (void)std::memcpy(pixels.ptr<std::uint8_t>(r), &src[static_cast<std::size_t>(r) * step],
                      row_bytes);
  }

  if (code < 0) {
    return pixels;
  }
  cv::Mat gray;
  cv::cvtColor(pixels, gray, code);
  return gray;
}

}  // namespace slam
