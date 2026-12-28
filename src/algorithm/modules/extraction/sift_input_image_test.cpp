#include "sift_input_image.h"

#include <cstdint>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

namespace insight::modules {
namespace {

TEST(SiftInputImage, KeepsEightBitGrayUnchanged) {
  cv::Mat src(4, 5, CV_8UC1);
  for (int y = 0; y < src.rows; ++y) {
    for (int x = 0; x < src.cols; ++x)
      src.at<uint8_t>(y, x) = static_cast<uint8_t>(10 * y + x);
  }

  cv::Mat gray;
  ASSERT_TRUE(convert_image_to_sift_gray_u8(src, &gray));
  ASSERT_EQ(gray.type(), CV_8UC1);
  ASSERT_EQ(gray.rows, src.rows);
  ASSERT_EQ(gray.cols, src.cols);
  EXPECT_EQ(cv::countNonZero(gray != src), 0);
  EXPECT_EQ(gray.data, src.data);
}

TEST(SiftInputImage, ScalesSixteenBitGrayByObservedRange) {
  cv::Mat src(2, 3, CV_16UC1);
  src.at<uint16_t>(0, 0) = 512;
  src.at<uint16_t>(0, 1) = 4096;
  src.at<uint16_t>(0, 2) = 16384;
  src.at<uint16_t>(1, 0) = 32768;
  src.at<uint16_t>(1, 1) = 49152;
  src.at<uint16_t>(1, 2) = 65520;

  cv::Mat truncated;
  src.convertTo(truncated, CV_8U);
  EXPECT_EQ(cv::countNonZero(truncated != 255), 0);

  cv::Mat gray;
  ASSERT_TRUE(convert_image_to_sift_gray_u8(src, &gray));
  ASSERT_EQ(gray.type(), CV_8UC1);
  EXPECT_EQ(gray.at<uint8_t>(0, 0), 0);
  EXPECT_EQ(gray.at<uint8_t>(1, 2), 255);
  EXPECT_GT(gray.at<uint8_t>(0, 1), 0);
  EXPECT_LT(gray.at<uint8_t>(0, 1), gray.at<uint8_t>(1, 1));
  EXPECT_LT(cv::countNonZero(gray == 255), gray.rows * gray.cols);
}

TEST(SiftInputImage, ConstantSixteenBitImageBecomesZero) {
  cv::Mat src(3, 3, CV_16UC1, cv::Scalar(4096));
  cv::Mat gray;
  ASSERT_TRUE(convert_image_to_sift_gray_u8(src, &gray));
  EXPECT_EQ(cv::countNonZero(gray), 0);
}

TEST(SiftInputImage, RejectsEmptyInput) {
  cv::Mat gray;
  EXPECT_FALSE(convert_image_to_sift_gray_u8(cv::Mat(), &gray));
}

} // namespace
} // namespace insight::modules
