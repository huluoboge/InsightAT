/**
 * @file  sift_input_image.cpp
 * @brief Convert extraction inputs to 8-bit grayscale for SIFT.
 */

#include "sift_input_image.h"

#include <opencv2/imgproc.hpp>

namespace insight {
namespace modules {

bool convert_image_to_sift_gray_u8(const cv::Mat& image, cv::Mat* gray_u8) {
  if (!gray_u8 || image.empty())
    return false;

  cv::Mat gray;
  if (image.channels() == 1) {
    gray = image;
  } else if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else if (image.channels() == 4) {
    cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
  } else {
    return false;
  }

  if (gray.depth() == CV_8U) {
    *gray_u8 = gray;
    return true;
  }

  double min_v = 0.0;
  double max_v = 0.0;
  cv::minMaxLoc(gray, &min_v, &max_v);
  if (!(max_v > min_v)) {
    gray_u8->create(gray.size(), CV_8UC1);
    gray_u8->setTo(0);
    return true;
  }

  const double scale = 255.0 / (max_v - min_v);
  gray.convertTo(*gray_u8, CV_8U, scale, -min_v * scale);
  return true;
}

} // namespace modules
} // namespace insight
