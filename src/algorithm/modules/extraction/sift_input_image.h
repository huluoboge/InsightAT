/**
 * @file  sift_input_image.h
 * @brief Convert extraction inputs to 8-bit grayscale for SIFT.
 */

#pragma once

#include <opencv2/core.hpp>

namespace insight {
namespace modules {

/// Convert an extraction input to 8-bit grayscale.
/// 8-bit gray is returned unchanged. Other depths are scaled by the image's
/// observed min/max so 16-bit values above 255 are not truncated to white.
/// Returns false if the input is empty or has an unsupported channel count.
bool convert_image_to_sift_gray_u8(const cv::Mat& image, cv::Mat* gray_u8);

} // namespace modules
} // namespace insight
