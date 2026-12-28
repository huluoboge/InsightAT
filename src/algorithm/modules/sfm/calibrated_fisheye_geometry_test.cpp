#include "calibrated_fisheye_geometry.h"
#include "view_graph.h"

#include "../camera/camera_utils.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <random>
#include <set>
#include <vector>

namespace {

using insight::camera::CameraModelType;
using insight::camera::Intrinsics;
using insight::sfm::CalibratedFisheyeRelativePose;
using insight::sfm::GeometryType;
using insight::sfm::PairGeoInfo;
using insight::sfm::ViewGraph;

Intrinsics make_user_fisheye() {
  Intrinsics K;
  K.model = CameraModelType::kOpenCVFisheye;
  K.source = insight::camera::IntrinsicsSource::kUser;
  K.fx = 420.0;
  K.fy = 418.0;
  K.cx = 640.0;
  K.cy = 480.0;
  K.width = 1280;
  K.height = 960;
  K.k1 = -0.08;
  K.k2 = 0.014;
  K.k3 = -0.0016;
  K.k4 = 0.00018;
  K.theta_max = 1.35;
  return K;
}

Intrinsics make_user_brown() {
  Intrinsics K;
  K.model = CameraModelType::kBrownConrady;
  K.source = insight::camera::IntrinsicsSource::kUser;
  K.fx = 760.0;
  K.fy = 758.0;
  K.cx = 640.0;
  K.cy = 480.0;
  K.width = 1280;
  K.height = 960;
  return K;
}

struct SyntheticPair {
  std::vector<float> coords;
  int true_matches = 0;
};

SyntheticPair make_fisheye_pair(const Intrinsics& K, bool add_invalid_rays) {
  SyntheticPair pair;
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.25);
  const Eigen::Matrix3d R =
      Eigen::AngleAxisd(0.12, Eigen::Vector3d(0.1, 1.0, 0.05).normalized()).toRotationMatrix();
  const Eigen::Vector3d t(0.55, -0.04, 0.08);

  for (int ring = 0; ring < 8; ++ring) {
    const double theta = 0.12 + 1.15 * (static_cast<double>(ring) + 0.4) / 8.0;
    for (int sample = 0; sample < 20; ++sample) {
      const double phi = 2.0 * M_PI * (static_cast<double>(sample) + 0.2 * ring) / 20.0;
      const double depth = 4.2 + 0.3 * std::sin(0.5 * ring + 0.4 * sample);
      const Eigen::Vector3d X(depth * std::sin(theta) * std::cos(phi),
                              depth * std::sin(theta) * std::sin(phi), depth * std::cos(theta));
      Eigen::Vector2d p1, p2;
      if (!insight::camera::project_camera_point(K, X, &p1) ||
          !insight::camera::project_camera_point(K, R * X + t, &p2))
        continue;
      if (p1.x() < 2.0 || p1.y() < 2.0 || p1.x() >= K.width - 2.0 || p1.y() >= K.height - 2.0 ||
          p2.x() < 2.0 || p2.y() < 2.0 || p2.x() >= K.width - 2.0 || p2.y() >= K.height - 2.0)
        continue;
      pair.coords.push_back(static_cast<float>(p1.x() + noise(rng)));
      pair.coords.push_back(static_cast<float>(p1.y() + noise(rng)));
      pair.coords.push_back(static_cast<float>(p2.x() + noise(rng)));
      pair.coords.push_back(static_cast<float>(p2.y() + noise(rng)));
      ++pair.true_matches;
    }
  }

  if (add_invalid_rays) {
    for (int i = 0; i < 12; ++i) {
      pair.coords.push_back(-40.0f - static_cast<float>(i));
      pair.coords.push_back(-30.0f);
      pair.coords.push_back(static_cast<float>(K.width) + 20.0f);
      pair.coords.push_back(static_cast<float>(K.height) + 15.0f);
    }
  }
  return pair;
}

SyntheticPair make_mixed_pair(const Intrinsics& K_brown, const Intrinsics& K_fisheye) {
  SyntheticPair pair;
  std::mt19937 rng(11);
  std::normal_distribution<double> noise(0.0, 0.25);
  const Eigen::Matrix3d R =
      Eigen::AngleAxisd(0.10, Eigen::Vector3d(0.05, 1.0, 0.08).normalized()).toRotationMatrix();
  const Eigen::Vector3d t(0.48, -0.03, 0.10);

  for (int ring = 0; ring < 8; ++ring) {
    const double theta = 0.10 + 0.85 * (static_cast<double>(ring) + 0.4) / 8.0;
    for (int sample = 0; sample < 20; ++sample) {
      const double phi = 2.0 * M_PI * (static_cast<double>(sample) + 0.15 * ring) / 20.0;
      const double depth = 4.5 + 0.25 * std::sin(0.4 * ring + 0.3 * sample);
      const Eigen::Vector3d X(depth * std::sin(theta) * std::cos(phi),
                              depth * std::sin(theta) * std::sin(phi), depth * std::cos(theta));
      Eigen::Vector2d p1, p2;
      if (!insight::camera::project_camera_point(K_brown, X, &p1) ||
          !insight::camera::project_camera_point(K_fisheye, R * X + t, &p2))
        continue;
      if (p1.x() < 2.0 || p1.y() < 2.0 || p1.x() >= K_brown.width - 2.0 ||
          p1.y() >= K_brown.height - 2.0 || p2.x() < 2.0 || p2.y() < 2.0 ||
          p2.x() >= K_fisheye.width - 2.0 || p2.y() >= K_fisheye.height - 2.0)
        continue;
      pair.coords.push_back(static_cast<float>(p1.x() + noise(rng)));
      pair.coords.push_back(static_cast<float>(p1.y() + noise(rng)));
      pair.coords.push_back(static_cast<float>(p2.x() + noise(rng)));
      pair.coords.push_back(static_cast<float>(p2.y() + noise(rng)));
      ++pair.true_matches;
    }
  }
  return pair;
}

} // namespace

TEST(CalibratedFisheyeGeometry, UserIntrinsicsGateRejectsMissingOrInvalidInitials) {
  Intrinsics ready = make_user_fisheye();
  EXPECT_TRUE(insight::sfm::fisheye_user_intrinsics_ready(ready));

  Intrinsics missing = ready;
  missing.source = insight::camera::IntrinsicsSource::kDefault;
  std::string reason;
  EXPECT_FALSE(insight::sfm::fisheye_user_intrinsics_ready(missing, &reason));
  EXPECT_FALSE(reason.empty());

  Intrinsics invalid = ready;
  invalid.k4 = -0.5;
  EXPECT_FALSE(insight::sfm::fisheye_user_intrinsics_ready(invalid));

  CalibratedFisheyeRelativePose pose;
  const SyntheticPair pair = make_fisheye_pair(ready, false);
  EXPECT_FALSE(insight::sfm::estimate_calibrated_fisheye_relative_pose(
      pair.coords, pair.true_matches, missing, ready, 2.0f, 400, &pose));
  EXPECT_TRUE(pose.inlier_mask.empty());
  EXPECT_EQ(pose.num_inliers, 0);
}

TEST(CalibratedFisheyeGeometry, ModelGeometrySucceedsWhenPixelFIsAWeakModel) {
  const Intrinsics K = make_user_fisheye();
  ASSERT_TRUE(insight::sfm::fisheye_user_intrinsics_ready(K));
  const SyntheticPair pair = make_fisheye_pair(K, true);
  ASSERT_GT(pair.true_matches, 80);

  const int n = static_cast<int>(pair.coords.size() / 4);
  CalibratedFisheyeRelativePose pose;
  ASSERT_TRUE(insight::sfm::estimate_calibrated_fisheye_relative_pose(pair.coords, n, K, K, 2.0f,
                                                                      800, &pose));
  EXPECT_TRUE(pose.ok);
  EXPECT_EQ(static_cast<int>(pose.inlier_mask.size()), n);
  EXPECT_GT(pose.num_inliers, 60);
  EXPECT_EQ(pose.num_valid_rays, pair.true_matches);
  for (int i = pair.true_matches; i < n; ++i)
    EXPECT_EQ(pose.inlier_mask[static_cast<size_t>(i)], 0);

  // Admission must follow the model-geometry E result even when pixel F fails.
  PairGeoInfo edge;
  edge.image1_index = 0;
  edge.image2_index = 1;
  edge.F_ok = false;
  edge.F_inliers = 0;
  edge.E_ok = pose.num_inliers >= 20;
  edge.E_inliers = pose.num_inliers;
  edge.geometry_type = GeometryType::kCalibratedFisheyeEssential;
  edge.is_degenerate = true;

  ViewGraph graph;
  graph.add_pair(edge);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates[0].image_index, 1u);
  EXPECT_TRUE(candidates[0].E_ok);
  EXPECT_EQ(candidates[0].F_inliers, pose.num_inliers);
}

TEST(CalibratedFisheyeGeometry, FailedModelGeometryDoesNotFallBackToPixelF) {
  PairGeoInfo edge;
  edge.image1_index = 0;
  edge.image2_index = 1;
  edge.F_ok = true;
  edge.F_inliers = 90;
  edge.E_ok = false;
  edge.E_inliers = 0;
  edge.geometry_type = GeometryType::kCalibratedFisheyeEssential;

  ViewGraph graph;
  graph.add_pair(edge);
  EXPECT_TRUE(graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{}).empty());
  EXPECT_FALSE(graph.choose_initial_pair({}).has_value());

  const uint8_t e_mask[4] = {0, 0, 0, 0};
  const uint8_t f_mask[4] = {1, 1, 1, 0};
  size_t mask_size = 0;
  EXPECT_EQ(insight::sfm::select_official_track_inlier_mask(true, e_mask, 4, f_mask, 4, &mask_size),
            nullptr);
  EXPECT_EQ(mask_size, 0u);

  const uint8_t* brown =
      insight::sfm::select_official_track_inlier_mask(false, e_mask, 4, f_mask, 4, &mask_size);
  ASSERT_NE(brown, nullptr);
  EXPECT_EQ(mask_size, 4u);
  EXPECT_EQ(brown, f_mask);
}

TEST(CalibratedFisheyeGeometry, DefaultSfmContractAcceptsUserFisheyeAndBrownMix) {
  Intrinsics fisheye = make_user_fisheye();
  bool has_fisheye = false;
  bool has_equirect = false;
  bool has_brown = false;
  std::string reason;
  EXPECT_TRUE(insight::sfm::check_default_sfm_camera_contract({fisheye}, &has_fisheye,
                                                              &has_equirect, &reason, &has_brown));
  EXPECT_TRUE(has_fisheye);
  EXPECT_FALSE(has_equirect);
  EXPECT_FALSE(has_brown);

  Intrinsics missing = fisheye;
  missing.source = insight::camera::IntrinsicsSource::kDefault;
  EXPECT_FALSE(
      insight::sfm::check_default_sfm_camera_contract({missing}, nullptr, nullptr, &reason));
  EXPECT_NE(reason.find("user initials"), std::string::npos);

  Intrinsics brown = make_user_brown();
  EXPECT_TRUE(insight::sfm::check_default_sfm_camera_contract({brown}, &has_fisheye, &has_equirect,
                                                              &reason, &has_brown));
  EXPECT_FALSE(has_fisheye);
  EXPECT_TRUE(has_brown);
  EXPECT_TRUE(insight::sfm::check_default_sfm_camera_contract({brown, fisheye}, &has_fisheye,
                                                              &has_equirect, &reason, &has_brown));
  EXPECT_TRUE(has_fisheye);
  EXPECT_TRUE(has_brown);

  Intrinsics missing_mix = missing;
  EXPECT_TRUE(insight::sfm::check_default_sfm_camera_contract({brown, missing_mix}, nullptr,
                                                              nullptr, &reason));

  Intrinsics pano;
  pano.model = CameraModelType::kEquirectangular;
  pano.width = 1280;
  pano.height = 640;
  EXPECT_FALSE(
      insight::sfm::check_default_sfm_camera_contract({pano, fisheye}, nullptr, nullptr, &reason));
  EXPECT_NE(reason.find("panorama"), std::string::npos);
  EXPECT_FALSE(
      insight::sfm::check_default_sfm_camera_contract({pano, brown}, nullptr, nullptr, &reason));
  EXPECT_NE(reason.find("panorama"), std::string::npos);
}

TEST(CalibratedFisheyeGeometry, MixedBrownFisheyePoseUsesEachCameraBearing) {
  const Intrinsics brown = make_user_brown();
  const Intrinsics fisheye = make_user_fisheye();
  ASSERT_TRUE(insight::sfm::model_geometry_camera_ready(brown));
  ASSERT_TRUE(insight::sfm::model_geometry_camera_ready(fisheye));
  const SyntheticPair pair = make_mixed_pair(brown, fisheye);
  ASSERT_GT(pair.true_matches, 80);

  const int n = static_cast<int>(pair.coords.size() / 4);
  CalibratedFisheyeRelativePose pose;
  ASSERT_TRUE(insight::sfm::estimate_calibrated_model_relative_pose(pair.coords, n, brown, fisheye,
                                                                    2.0f, 800, &pose));
  EXPECT_TRUE(pose.ok);
  EXPECT_GT(pose.num_inliers, 60);
  const int mixed_inliers = pose.num_inliers;
  EXPECT_FALSE(insight::sfm::estimate_calibrated_fisheye_relative_pose(pair.coords, n, brown,
                                                                       fisheye, 2.0f, 800, &pose));

  PairGeoInfo edge;
  edge.image1_index = 0;
  edge.image2_index = 1;
  edge.F_ok = false;
  edge.F_inliers = 0;
  edge.E_ok = true;
  edge.E_inliers = mixed_inliers;
  edge.geometry_type = GeometryType::kCalibratedMixedEssential;
  edge.is_degenerate = true;

  ViewGraph graph;
  graph.add_pair(edge);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_TRUE(candidates[0].E_ok);
}

TEST(CalibratedFisheyeGeometry, MixedEdgeWithoutFisheyeInitialsIsRejected) {
  const Intrinsics brown = make_user_brown();
  Intrinsics fisheye = make_user_fisheye();
  fisheye.source = insight::camera::IntrinsicsSource::kDefault;
  EXPECT_FALSE(insight::sfm::model_geometry_camera_ready(fisheye));
  const SyntheticPair pair = make_mixed_pair(brown, make_user_fisheye());
  CalibratedFisheyeRelativePose pose;
  EXPECT_FALSE(insight::sfm::estimate_calibrated_model_relative_pose(
      pair.coords, pair.true_matches, brown, fisheye, 2.0f, 400, &pose));
  EXPECT_TRUE(pose.inlier_mask.empty());

  PairGeoInfo edge;
  edge.image1_index = 0;
  edge.image2_index = 1;
  edge.F_ok = true;
  edge.F_inliers = 90;
  edge.E_ok = false;
  edge.geometry_type = GeometryType::kCalibratedMixedEssential;
  ViewGraph graph;
  graph.add_pair(edge);
  EXPECT_TRUE(graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{}).empty());

  const uint8_t e_mask[4] = {0, 0, 0, 0};
  const uint8_t f_mask[4] = {1, 1, 1, 0};
  size_t mask_size = 0;
  EXPECT_EQ(insight::sfm::select_official_track_inlier_mask(true, e_mask, 4, f_mask, 4, &mask_size),
            nullptr);
}

TEST(CalibratedFisheyeGeometry, FisheyeSecondImageRequiresEOkEvenIfTwoviewMissing) {
  PairGeoInfo edge;
  edge.image1_index = 0;
  edge.image2_index = 1;
  edge.F_ok = false;
  edge.E_ok = true;
  edge.E_inliers = 42;
  edge.twoview_ok = false;
  edge.geometry_type = GeometryType::kCalibratedFisheyeEssential;

  ViewGraph graph;
  graph.add_pair(edge);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_TRUE(candidates[0].E_ok);
  EXPECT_FALSE(candidates[0].twoview_ok);
}

TEST(CalibratedFisheyeGeometry, BrownFundamentalAdmissionStillWorks) {
  PairGeoInfo p;
  p.image1_index = 0;
  p.image2_index = 1;
  p.F_ok = true;
  p.F_inliers = 40;
  p.geometry_type = GeometryType::kBrownFundamental;

  ViewGraph graph;
  graph.add_pair(p);
  EXPECT_TRUE(graph.choose_initial_pair({}).has_value());
  EXPECT_TRUE(graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{}).empty());

  p.E_ok = true;
  p.E_inliers = 30;
  p.twoview_ok = true;
  p.stable = true;
  p.stability.median_parallax_deg = 5.0;
  graph.clear();
  graph.add_pair(p);
  const auto candidates = graph.get_second_image_candidates_sorted(0, std::set<uint32_t>{});
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates[0].F_inliers, 40);
}

TEST(CalibratedFisheyeGeometry, DefaultBrownTracksPreferFundamentalMask) {
  const uint8_t e[3] = {1, 0, 1};
  const uint8_t f[3] = {1, 1, 1};
  const uint8_t zero[3] = {0, 0, 0};
  size_t n = 0;
  using insight::sfm::select_official_track_inlier_mask;
  EXPECT_EQ(select_official_track_inlier_mask(false, e, 3, f, 3, &n), f);
  EXPECT_EQ(n, 3u);
  EXPECT_EQ(select_official_track_inlier_mask(false, e, 3, nullptr, 0, &n), e);
  EXPECT_EQ(select_official_track_inlier_mask(false, e, 3, zero, 3, &n), zero);
  EXPECT_EQ(select_official_track_inlier_mask(true, e, 3, f, 3, &n), e);
  EXPECT_EQ(select_official_track_inlier_mask(true, zero, 3, f, 3, &n), nullptr);
}
