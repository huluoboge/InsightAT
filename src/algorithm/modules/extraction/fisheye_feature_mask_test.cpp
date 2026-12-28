#include "algorithm/modules/camera/camera_utils.h"
#include "algorithm/modules/extraction/fisheye_feature_mask.h"

#include <gtest/gtest.h>

using insight::algorithm::matching::DescriptorType;
using insight::algorithm::matching::FeatureData;
using insight::algorithm::matching::MatchResult;
using insight::camera::CameraModelType;
using insight::camera::Intrinsics;
using insight::modules::camera_uses_fisheye_mask;
using insight::modules::drop_matches_outside_fisheye_mask;
using insight::modules::filter_feature_data;
using insight::modules::fisheye_mask_is_estimated;
using insight::modules::fisheye_pixel_kept;
using insight::modules::remap_match_indices;

namespace {

Intrinsics make_fisheye() {
  Intrinsics K;
  K.model = CameraModelType::kOpenCVFisheye;
  K.fx = 200.0;
  K.fy = 200.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  K.k1 = -0.05;
  K.k2 = 0.01;
  return K;
}

Intrinsics make_brown() {
  Intrinsics K;
  K.model = CameraModelType::kBrownConrady;
  K.fx = 400.0;
  K.fy = 400.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  return K;
}

} // namespace

TEST(FisheyeFeatureMask, BrownSkipsMask) {
  const Intrinsics K = make_brown();
  EXPECT_FALSE(camera_uses_fisheye_mask(K));
  EXPECT_TRUE(fisheye_pixel_kept(K, 1.0, 1.0, 640, 480));
  EXPECT_TRUE(fisheye_pixel_kept(K, 639.0, 479.0, 640, 480));
}

TEST(FisheyeFeatureMask, CircleRejectsOutsidePixels) {
  Intrinsics K = make_fisheye();
  K.image_circle_cx = 320.0;
  K.image_circle_cy = 240.0;
  K.image_circle_radius = 180.0;
  EXPECT_FALSE(fisheye_mask_is_estimated(K));
  EXPECT_TRUE(fisheye_pixel_kept(K, 320.0, 240.0, 640, 480));
  EXPECT_TRUE(fisheye_pixel_kept(K, 320.0 + 100.0, 240.0, 640, 480));
  EXPECT_FALSE(fisheye_pixel_kept(K, 10.0, 10.0, 640, 480));
  EXPECT_FALSE(fisheye_pixel_kept(K, 630.0, 470.0, 640, 480));
}

TEST(FisheyeFeatureMask, EstimatedMaskUsesUnprojection) {
  const Intrinsics K = make_fisheye();
  EXPECT_TRUE(fisheye_mask_is_estimated(K));
  EXPECT_TRUE(fisheye_pixel_kept(K, 320.0, 240.0, 640, 480));
  EXPECT_FALSE(fisheye_pixel_kept(K, -1.0, 10.0, 640, 480));
}

TEST(FisheyeFeatureMask, FullFrameDropsUnprojectFailures) {
  Intrinsics K = make_fisheye();
  K.fx = 80.0;
  K.fy = 80.0;
  EXPECT_TRUE(fisheye_mask_is_estimated(K));
  const Eigen::Vector2d corner(0.0, 0.0);
  ASSERT_FALSE(insight::camera::is_pixel_in_valid_domain(K, corner));
  EXPECT_FALSE(fisheye_pixel_kept(K, corner.x(), corner.y(), 640, 480));
  EXPECT_TRUE(fisheye_pixel_kept(K, 320.0, 240.0, 640, 480));
}

TEST(FisheyeFeatureMask, FilterFeatureDataKeepsOriginalIndices) {
  Intrinsics K = make_fisheye();
  K.image_circle_cx = 320.0;
  K.image_circle_cy = 240.0;
  K.image_circle_radius = 180.0;

  FeatureData features(3, DescriptorType::kUInt8);
  features.keypoints[0] << 320.0f, 240.0f, 1.0f, 0.0f;
  features.keypoints[1] << 8.0f, 8.0f, 1.0f, 0.0f;
  features.keypoints[2] << 330.0f, 250.0f, 1.0f, 0.0f;
  std::vector<uint16_t> orig;
  filter_feature_data(&features, K, &orig);
  ASSERT_EQ(features.num_features, 2u);
  ASSERT_EQ(orig.size(), 2u);
  EXPECT_EQ(orig[0], 0);
  EXPECT_EQ(orig[1], 2);

  MatchResult matches;
  matches.indices.push_back({0, 1});
  matches.coords_pixel.push_back(Eigen::Vector4f(320.f, 240.f, 330.f, 250.f));
  matches.num_matches = 1;
  remap_match_indices(&matches, orig, orig);
  EXPECT_EQ(matches.indices[0].first, 0);
  EXPECT_EQ(matches.indices[0].second, 2);
}

TEST(FisheyeFeatureMask, DropMatchesOutsideCircle) {
  Intrinsics K = make_fisheye();
  K.image_circle_cx = 320.0;
  K.image_circle_cy = 240.0;
  K.image_circle_radius = 180.0;
  MatchResult matches;
  matches.indices.push_back({0, 1});
  matches.coords_pixel.push_back(Eigen::Vector4f(320.f, 240.f, 330.f, 250.f));
  matches.indices.push_back({2, 3});
  matches.coords_pixel.push_back(Eigen::Vector4f(8.f, 8.f, 320.f, 240.f));
  matches.num_matches = 2;
  drop_matches_outside_fisheye_mask(&matches, K, K);
  ASSERT_EQ(matches.num_matches, 1u);
  EXPECT_EQ(matches.indices[0].first, 0);
}
