#pragma once

#include <opencv2/core.hpp>

#include <cstddef>

namespace slam {

enum class PixelFormat { Mono8, RGB8, BGR8, RGBA8, BGRA8 };

// Bytes per pixel of a format.
int channels(PixelFormat format);

// Convert a raw image buffer (rows `step` bytes apart, at least
// height * step bytes) to an owned HxW grayscale image, using the same
// BT.601 weights as cv::cvtColor. The buffer is copied, never written.
cv::Mat to_gray(const void* data, int height, int width, std::size_t step, PixelFormat format);

}  // namespace slam
