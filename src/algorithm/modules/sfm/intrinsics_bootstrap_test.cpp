#include "intrinsics_bootstrap.h"

#include "../camera/camera_utils.h"
#include "track_store.h"
#include "view_graph.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <random>

namespace {

using insight::camera::CameraModelType;
using insight::camera::Intrinsics;
using insight::sfm::BootstrapMatch;
using insight::sfm::IntrinsicsBootstrapPair;
using insight::sfm::IntrinsicsBootstrapOptions;
using insight::sfm::bootstrap_pair_intrinsics;
using insight::sfm::bootstrap_fisheye_intrinsics_graph;
using insight::sfm::collect_fisheye_bootstrap_pairs;

std::vector<BootstrapMatch> make_pair(
    const Intrinsics& camera1, const Intrinsics& camera2,
    int count, bool fisheye, double noise_px = 0.0) {
  std::vector<BootstrapMatch> matches;
  matches.reserve(static_cast<size_t>(count));
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, noise_px);
  // Use a mildly rotated second view.  A pure horizontal translation is a
  // valid epipolar configuration, but it is deliberately close to a focal
  // degeneracy for the Kruppa-style initializer and makes this test measure
  // motion degeneracy rather than focal bootstrap.
  const Eigen::Matrix3d R2 =
      Eigen::AngleAxisd(0.12, Eigen::Vector3d(0.2, 1.0, 0.1).normalized())
          .toRotationMatrix();
  const Eigen::Vector3d C2(0.55, 0.02, 0.0);
  for (int i = 0; i < count; ++i) {
    const double x = -1.0 + 2.0 * (static_cast<double>(i % 10) + 0.37) / 10.0;
    const double y = -0.72 + 1.44 * (static_cast<double>(i / 10) + 0.23) / 6.0;
    const Eigen::Vector3d X(1.7 * x, 1.2 * y, 5.0 + 0.35 * std::sin(i));
    Eigen::Vector2d p1;
    if (!insight::camera::project_camera_point(camera1, X, &p1))
      return {};

    Eigen::Vector3d X2 = R2 * (X - C2);
    Eigen::Vector2d p2;
    if (!insight::camera::project_camera_point(camera2, X2, &p2))
      return {};
    matches.push_back({p1.x() + noise(rng), p1.y() + noise(rng),
                       p2.x() + noise(rng), p2.y() + noise(rng)});
  }
  (void)fisheye;
  return matches;
}

Intrinsics make_camera(CameraModelType model) {
  Intrinsics camera;
  camera.model = model;
  camera.source = insight::camera::IntrinsicsSource::kDefault;
  camera.allow_refinement = true;
  camera.fx = 720.0;
  camera.fy = 715.0;
  camera.cx = 640.0;
  camera.cy = 360.0;
  camera.width = 1280;
  camera.height = 720;
  if (model == CameraModelType::kOpenCVFisheye) {
    camera.k1 = -0.06;
    camera.k2 = 0.008;
    camera.k3 = -0.001;
    camera.k4 = 0.0002;
  } else {
    camera.k1 = -0.08;
    camera.k2 = 0.012;
  }
  return camera;
}

}  // namespace

TEST(IntrinsicsBootstrap, BrownRecoversMissingFocalFromFundamental) {
  Intrinsics truth = make_camera(CameraModelType::kBrownConrady);
  // A standard fundamental matrix is a projective relation for perspective
  // image coordinates.  This test isolates the uncalibrated focal bootstrap;
  // Brown distortion is covered by the pixel-domain projection/BA tests.
  truth.k1 = truth.k2 = truth.k3 = truth.p1 = truth.p2 = 0.0;
  Intrinsics unknown = truth;
  unknown.fx = 0.0;
  unknown.fy = 0.0;
  unknown.k1 = unknown.k2 = 0.0;
  unknown.source = insight::camera::IntrinsicsSource::kDefault;
  const auto matches = make_pair(truth, truth, 60, false, 0.15);

  IntrinsicsBootstrapOptions options;
  options.min_matches = 30;
  options.ransac_iterations = 1000;
  const auto result = bootstrap_pair_intrinsics(matches, unknown, unknown, options);

  ASSERT_TRUE(result.ok) << result.failure_reason;
  ASSERT_TRUE(result.observable);
  EXPECT_NEAR(result.camera1.fx, truth.fx, 90.0);
  EXPECT_NEAR(result.camera1.fy, truth.fy, 90.0);
}

TEST(IntrinsicsBootstrap, FisheyeWithKnownFocalEstimatesLowOrderSeed) {
  Intrinsics truth = make_camera(CameraModelType::kOpenCVFisheye);
  const auto matches = make_pair(truth, truth, 60, true, 0.1);
  Intrinsics initial = truth;
  initial.k1 = initial.k2 = initial.k3 = initial.k4 = 0.0;

  const auto result = bootstrap_pair_intrinsics(matches, initial, initial);

  ASSERT_TRUE(result.ok) << result.failure_reason;
  ASSERT_TRUE(result.observable);
  EXPECT_TRUE(result.used_radial_f);
  EXPECT_TRUE(std::isfinite(result.camera1.k1));
}

TEST(IntrinsicsBootstrap, FisheyeMissingFocalIsExplicitlyUnobservable) {
  Intrinsics truth = make_camera(CameraModelType::kOpenCVFisheye);
  Intrinsics unknown = truth;
  unknown.fx = 0.0;
  unknown.fy = 0.0;
  unknown.k1 = unknown.k2 = unknown.k3 = unknown.k4 = 0.0;
  unknown.source = insight::camera::IntrinsicsSource::kDefault;

  const auto result = bootstrap_pair_intrinsics(
      make_pair(truth, truth, 60, true), unknown, unknown);

  ASSERT_TRUE(result.ok) << result.failure_reason;
  EXPECT_FALSE(result.observable);
  EXPECT_NE(result.failure_reason.find("unobservable"), std::string::npos);
}

namespace {

std::vector<BootstrapMatch> make_camera_edge(
    const Intrinsics& camera1, const Intrinsics& camera2,
    const Eigen::Matrix3d& R1, const Eigen::Vector3d& C1,
    const Eigen::Matrix3d& R2, const Eigen::Vector3d& C2,
    double noise_px = 0.0) {
  std::vector<BootstrapMatch> matches;
  std::mt19937 rng(73);
  std::normal_distribution<double> noise(0.0, noise_px);
  for (int i = 0; i < 180; ++i) {
    const double x = -1.1 + 2.2 * ((i * 37) % 181) / 180.0;
    const double y = -0.75 + 1.5 * ((i * 67) % 179) / 178.0;
    const double z = 4.0 + 5.0 * ((i * 29) % 173) / 172.0;
    const Eigen::Vector3d X(1.8 * x, 1.35 * y, z);
    Eigen::Vector2d p1, p2;
    const Eigen::Vector3d q1 = R1 * (X - C1);
    const Eigen::Vector3d q2 = R2 * (X - C2);
    if (!insight::camera::project_camera_point(camera1, q1, &p1) ||
        !insight::camera::project_camera_point(camera2, q2, &p2))
      continue;
    matches.push_back({p1.x() + noise(rng), p1.y() + noise(rng),
                        p2.x() + noise(rng), p2.y() + noise(rng)});
  }
  return matches;
}

Intrinsics make_fisheye_camera(double focal, double k1, double k2,
                               double k3, double k4) {
  Intrinsics camera;
  camera.model = CameraModelType::kOpenCVFisheye;
  camera.source = insight::camera::IntrinsicsSource::kDefault;
  camera.allow_refinement = true;
  camera.fx = camera.fy = focal;
  camera.cx = 640.0;
  camera.cy = 360.0;
  camera.width = 1280;
  camera.height = 720;
  camera.k1 = k1;
  camera.k2 = k2;
  camera.k3 = k3;
  camera.k4 = k4;
  return camera;
}

}  // namespace

TEST(IntrinsicsBootstrap, JointlyRecoversCameraSpecificFocalAndRadialSeeds) {
  const std::vector<Intrinsics> truth = {
      make_fisheye_camera(690.0, -0.065, 0.006, -0.0005, 0.00003),
      make_fisheye_camera(805.0, -0.025, 0.003, -0.0002, 0.00001),
      make_fisheye_camera(910.0, -0.095, 0.012, -0.0010, 0.00007),
  };
  const std::vector<Eigen::Vector3d> centers = {
      Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.65, 0.02, 0.0),
      Eigen::Vector3d(0.18, 0.58, 0.04)};
  const std::vector<Eigen::Matrix3d> rotations = {
      Eigen::Matrix3d::Identity(),
      Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitY()).toRotationMatrix(),
      Eigen::AngleAxisd(-0.035, Eigen::Vector3d::UnitX()).toRotationMatrix()};

  std::vector<IntrinsicsBootstrapPair> pairs(3);
  pairs[0].camera1_index = 0;
  pairs[0].camera2_index = 1;
  pairs[0].matches = make_camera_edge(truth[0], truth[1], rotations[0], centers[0],
                                      rotations[1], centers[1], 0.04);
  pairs[1].camera1_index = 1;
  pairs[1].camera2_index = 2;
  pairs[1].matches = make_camera_edge(truth[1], truth[2], rotations[1], centers[1],
                                      rotations[2], centers[2], 0.04);
  pairs[2].camera1_index = 2;
  pairs[2].camera2_index = 0;
  pairs[2].matches = make_camera_edge(truth[2], truth[0], rotations[2], centers[2],
                                      rotations[0], centers[0], 0.04);

  std::vector<Intrinsics> unknown = truth;
  for (auto& camera : unknown) {
    camera.fx = camera.fy = 0.0;
    camera.k1 = camera.k2 = camera.k3 = camera.k4 = 0.0;
  }
  IntrinsicsBootstrapOptions options;
  options.min_matches = 30;
  options.ransac_iterations = 2000;
  options.max_network_focal_residual = 0.18;
  const auto result = bootstrap_fisheye_intrinsics_graph(pairs, unknown, options);

  ASSERT_TRUE(result.ok) << result.failure_reason;
  ASSERT_TRUE(result.observable);
  EXPECT_EQ(result.accepted_pairs, 3);
  for (size_t i = 0; i < truth.size(); ++i) {
    EXPECT_NEAR(result.cameras[i].fx, truth[i].fx, 150.0) << "camera " << i;
    EXPECT_NEAR(result.cameras[i].fy, truth[i].fy, 150.0) << "camera " << i;
    EXPECT_NEAR(result.cameras[i].k1, truth[i].k1, 0.25) << "camera " << i;
  }
  EXPECT_GT(std::abs(result.cameras[0].k1 - result.cameras[2].k1), 0.01)
      << "k1 seeds: " << result.cameras[0].k1 << ", " << result.cameras[1].k1
      << ", " << result.cameras[2].k1 << "; focals: "
      << result.cameras[0].fx << ", " << result.cameras[1].fx << ", "
      << result.cameras[2].fx;
}

TEST(IntrinsicsBootstrap, RejectsTreeWithTwoUnknownCameraFocals) {
  const Intrinsics truth1 = make_fisheye_camera(720.0, -0.05, 0.005, 0.0, 0.0);
  const Intrinsics truth2 = make_fisheye_camera(850.0, -0.08, 0.008, 0.0, 0.0);
  Intrinsics unknown1 = truth1, unknown2 = truth2;
  unknown1.fx = unknown1.fy = 0.0;
  unknown2.fx = unknown2.fy = 0.0;
  const Eigen::Matrix3d R1 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R2 =
      Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitY()).toRotationMatrix();
  IntrinsicsBootstrapPair pair;
  pair.camera1_index = 0;
  pair.camera2_index = 1;
  pair.matches = make_camera_edge(truth1, truth2, R1, Eigen::Vector3d::Zero(),
                                  R2, Eigen::Vector3d(0.6, 0.0, 0.0));

  const auto result = bootstrap_fisheye_intrinsics_graph(
      {pair}, {unknown1, unknown2});
  EXPECT_FALSE(result.ok);
  EXPECT_FALSE(result.observable);
  EXPECT_NE(result.failure_reason.find("underconstrained"), std::string::npos);
}

TEST(IntrinsicsBootstrap, CollectsRawTracksEvenWhenOrdinaryFWasRejected) {
  insight::sfm::TrackStore tracks;
  tracks.set_num_images(2);
  for (uint32_t i = 0; i < 24; ++i) {
    const int track = tracks.add_track(0.0f, 0.0f, 0.0f);
    tracks.add_observation(track, 0, i, 200.0f + 13.0f * i,
                           100.0f + 7.0f * i);
    tracks.add_observation(track, 1, i, 215.0f + 13.0f * i,
                           104.0f + 7.0f * i);
  }

  insight::sfm::PairGeoInfo pair;
  pair.image1_index = 0;
  pair.image2_index = 1;
  pair.F_ok = false;
  pair.F_inliers = 0;
  pair.is_degenerate = true;
  insight::sfm::ViewGraph view_graph;
  view_graph.add_pair(pair);

  const std::vector<Intrinsics> cameras = {
      make_fisheye_camera(700.0, 0.0, 0.0, 0.0, 0.0),
      make_fisheye_camera(800.0, 0.0, 0.0, 0.0, 0.0)};
  const auto candidates = collect_fisheye_bootstrap_pairs(
      view_graph, tracks, cameras, {0, 1});

  ASSERT_EQ(candidates.size(), 1);
  EXPECT_EQ(candidates.front().camera1_index, 0);
  EXPECT_EQ(candidates.front().camera2_index, 1);
  ASSERT_EQ(candidates.front().matches.size(), 24);
  EXPECT_DOUBLE_EQ(candidates.front().matches.front().u1, 200.0);
  EXPECT_DOUBLE_EQ(candidates.front().matches.front().u2, 215.0);
}

TEST(IntrinsicsBootstrap, UserFixedMissingFocalFailsWithoutOverwrite) {
  Intrinsics user = make_camera(CameraModelType::kBrownConrady);
  user.fx = 0.0;
  user.fy = 0.0;
  user.source = insight::camera::IntrinsicsSource::kUser;
  user.allow_refinement = false;
  const auto result = bootstrap_pair_intrinsics(
      make_pair(make_camera(CameraModelType::kBrownConrady),
                make_camera(CameraModelType::kBrownConrady), 60, false),
      user, user);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.camera1.fx, 0.0);
  EXPECT_EQ(result.camera1.fy, 0.0);
}
