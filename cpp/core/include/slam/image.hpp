#pragma once

#include <opencv2/core.hpp>

#include <cstdint>

namespace slam {

enum class PixelFormat { Mono8, RGB8, BGR8, RGBA8, BGRA8 };

// Convert a raw image buffer (rows `step` bytes apart) to an owned HxW
// grayscale image, using the same BT.601 weights as cv::cvtColor.
cv::Mat to_gray(const uint8_t* data, int height, int width, size_t step, PixelFormat format);

}  // namespace slam
