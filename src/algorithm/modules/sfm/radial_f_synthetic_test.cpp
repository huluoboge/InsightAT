#include "../camera/camera_utils.h"

#include <PoseLib/robust.h>

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

using insight::camera::CameraModelType;
using insight::camera::Intrinsics;

struct SyntheticMatch {
  poselib::Point2D point1;
  poselib::Point2D point2;
  bool is_true_match = false;
  bool is_edge_match = false;
};

struct Scenario {
  const char* name;
  double focal;
  double theta_max;
  double k1;
  double k2;
  double k3;
  double k4;
  double rotation;
  Eigen::Vector3d center;
  double noise_px;
  int outliers;
  uint32_t seed;
};

Intrinsics make_fisheye(const Scenario& scenario) {
  Intrinsics camera;
  camera.model = CameraModelType::kOpenCVFisheye;
  camera.fx = scenario.focal;
  camera.fy = scenario.focal * 0.997;
  camera.cx = 960.0;
  camera.cy = 540.0;
  camera.width = 1920;
  camera.height = 1080;
  camera.k1 = scenario.k1;
  camera.k2 = scenario.k2;
  camera.k3 = scenario.k3;
  camera.k4 = scenario.k4;
  return camera;
}

std::vector<SyntheticMatch> make_matches(const Scenario& scenario,
                                         const Intrinsics& camera) {
  std::vector<SyntheticMatch> matches;
  std::mt19937 rng(scenario.seed);
  std::normal_distribution<double> noise(0.0, scenario.noise_px);
  std::uniform_real_distribution<double> outlier_u(0.0, camera.width);
  std::uniform_real_distribution<double> outlier_v(0.0, camera.height);

  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(scenario.rotation, Eigen::Vector3d(0.15, 1.0, 0.2).normalized())
          .toRotationMatrix();

  // Use a deterministic angular grid.  It deliberately reaches the outer
  // image region so a successful result cannot be explained only by
  // small-angle matches around the principal point.
  constexpr int kRings = 8;
  constexpr int kSamplesPerRing = 24;
  for (int ring = 0; ring < kRings; ++ring) {
    const double theta =
        0.08 + (scenario.theta_max - 0.08) * (static_cast<double>(ring) + 0.35) /
                   static_cast<double>(kRings);
    for (int sample = 0; sample < kSamplesPerRing; ++sample) {
      const double phi =
          2.0 * M_PI * (static_cast<double>(sample) + 0.17 * ring) /
          static_cast<double>(kSamplesPerRing);
      const double depth = 4.0 + 0.35 * std::sin(0.7 * ring + 0.3 * sample);
      const Eigen::Vector3d point(
          depth * std::sin(theta) * std::cos(phi),
          depth * std::sin(theta) * std::sin(phi),
          depth * std::cos(theta));

      Eigen::Vector2d pixel1;
      Eigen::Vector2d pixel2;
      if (!insight::camera::project_camera_point(camera, point, &pixel1) ||
          !insight::camera::project_camera_point(
              camera, rotation * (point - scenario.center), &pixel2)) {
        continue;
      }
      if (pixel1.x() < 2.0 || pixel1.x() >= camera.width - 2.0 ||
          pixel1.y() < 2.0 || pixel1.y() >= camera.height - 2.0 ||
          pixel2.x() < 2.0 || pixel2.x() >= camera.width - 2.0 ||
          pixel2.y() < 2.0 || pixel2.y() >= camera.height - 2.0) {
        continue;
      }

      const double radius = std::hypot(pixel1.x() - camera.cx, pixel1.y() - camera.cy);
      SyntheticMatch match;
      match.point1 = poselib::Point2D(
          pixel1.x() - camera.cx + noise(rng),
          pixel1.y() - camera.cy + noise(rng));
      match.point2 = poselib::Point2D(
          pixel2.x() - camera.cx + noise(rng),
          pixel2.y() - camera.cy + noise(rng));
      match.is_true_match = true;
      match.is_edge_match = radius > 0.78 * scenario.focal * scenario.theta_max;
      matches.push_back(std::move(match));
    }
  }

  for (int i = 0; i < scenario.outliers; ++i) {
    SyntheticMatch match;
    match.point1 = poselib::Point2D(outlier_u(rng) - camera.cx,
                                    outlier_v(rng) - camera.cy);
    match.point2 = poselib::Point2D(outlier_u(rng) - camera.cx,
                                    outlier_v(rng) - camera.cy);
    matches.push_back(std::move(match));
  }
  std::shuffle(matches.begin(), matches.end(), rng);
  return matches;
}

struct EstimateStats {
  poselib::RansacStats ransac;
  poselib::ProjectiveImagePair model;
  std::vector<char> inliers;
  int true_matches = 0;
  int true_positive = 0;
  int true_edge_matches = 0;
  int true_edge_positive = 0;
};

EstimateStats estimate(const Scenario& scenario, const Intrinsics& camera,
                       const std::vector<SyntheticMatch>& matches) {
  std::vector<poselib::Point2D> points1;
  std::vector<poselib::Point2D> points2;
  points1.reserve(matches.size());
  points2.reserve(matches.size());
  EstimateStats result;
  for (const SyntheticMatch& match : matches) {
    points1.push_back(match.point1);
    points2.push_back(match.point2);
    result.true_matches += match.is_true_match ? 1 : 0;
    result.true_edge_matches += match.is_edge_match ? 1 : 0;
  }

  poselib::RelativePoseOptions options;
  const double image_scale = std::max(camera.width, camera.height);
  options.max_error = std::max(1.5, 0.004 * image_scale);
  options.ransac.max_iterations = 2500;
  options.ransac.min_iterations = 100;
  options.ransac.seed = scenario.seed;
  options.bundle.max_iterations = 50;
  options.bundle.loss_scale = options.max_error;

  std::vector<double> radial_initial;
  result.ransac = poselib::estimate_shared_rd_fundamental(
      points1, points2, radial_initial, options, &result.model, &result.inliers);
  for (size_t i = 0; i < matches.size() && i < result.inliers.size(); ++i) {
    if (!result.inliers[i])
      continue;
    if (matches[i].is_true_match) {
      ++result.true_positive;
      if (matches[i].is_edge_match)
        ++result.true_edge_positive;
    }
  }
  return result;
}

}  // namespace

TEST(RadialFSynthetic, HandlesFieldOfViewMotionNoiseAndOutliers) {
  const std::vector<Scenario> scenarios = {
      {"moderate", 820.0, 0.78, -0.035, 0.006, -0.0007, 0.00008,
       0.10, Eigen::Vector3d(0.48, 0.03, 0.02), 0.25, 42, 17},
      {"wide", 540.0, 1.16, -0.075, 0.012, -0.0014, 0.00015,
       0.18, Eigen::Vector3d(0.62, -0.05, 0.04), 0.45, 48, 23},
  };

  for (const Scenario& scenario : scenarios) {
    const Intrinsics camera = make_fisheye(scenario);
    ASSERT_TRUE(insight::camera::is_valid_fisheye_domain(
        camera, scenario.theta_max + 0.05))
        << scenario.name;
    const std::vector<SyntheticMatch> matches = make_matches(scenario, camera);
    ASSERT_GT(matches.size(), 120u) << scenario.name;

    const EstimateStats first = estimate(scenario, camera, matches);
    ASSERT_TRUE(first.model.F.allFinite()) << scenario.name;
    ASSERT_EQ(first.inliers.size(), matches.size()) << scenario.name;
    ASSERT_GT(first.ransac.num_inliers, 0u) << scenario.name;

    const double recall =
        static_cast<double>(first.true_positive) / first.true_matches;
    const double precision =
        static_cast<double>(first.true_positive) /
        static_cast<double>(std::max<size_t>(1, first.ransac.num_inliers));
    const double edge_recall =
        static_cast<double>(first.true_edge_positive) /
        std::max(1, first.true_edge_matches);
    EXPECT_GT(recall, 0.60) << scenario.name;
    EXPECT_GT(precision, 0.70) << scenario.name;
    EXPECT_GT(edge_recall, 0.35) << scenario.name;

    // Re-running the deterministic estimator with a different RANSAC seed
    // checks model stability without asserting an arbitrary scale for F.
    Scenario second_seed = scenario;
    second_seed.seed += 101;
    const std::vector<SyntheticMatch> second_matches =
        make_matches(second_seed, camera);
    const EstimateStats second = estimate(second_seed, camera, second_matches);
    ASSERT_TRUE(second.model.F.allFinite()) << scenario.name;
    const double second_recall =
        static_cast<double>(second.true_positive) / second.true_matches;
    EXPECT_GT(second_recall, 0.50) << scenario.name;
    EXPECT_LT(std::abs(static_cast<double>(first.ransac.num_inliers) -
                       static_cast<double>(second.ransac.num_inliers)),
              0.30 * static_cast<double>(first.true_matches))
        << scenario.name;
  }
}

TEST(RadialFSynthetic, RejectsRandomMismatchesAndKeepsPixelScaleIndependent) {
  Scenario scenario{"resolution", 1010.0, 0.95, -0.045, 0.008, -0.001, 0.0001,
                    0.14, Eigen::Vector3d(0.57, 0.02, 0.0), 0.3, 120, 31};
  Intrinsics camera = make_fisheye(scenario);
  const std::vector<SyntheticMatch> matches = make_matches(scenario, camera);
  const EstimateStats estimate_result = estimate(scenario, camera, matches);

  ASSERT_TRUE(estimate_result.model.F.allFinite());
  ASSERT_GT(estimate_result.ransac.num_inliers, 0u);
  const int rejected_outliers =
      static_cast<int>(matches.size()) - estimate_result.true_matches -
      (static_cast<int>(estimate_result.ransac.num_inliers) -
       estimate_result.true_positive);
  EXPECT_GE(rejected_outliers, 90);

  // The radial estimator operates on centred pixel coordinates.  Its
  // acceptance quality is therefore measured in the original pixel scale,
  // not by comparing a bearing-space residual with a fixed threshold.
  EXPECT_GT(estimate_result.true_positive, 80);
  EXPECT_GT(estimate_result.model.camera1.params.size(), 4u);
  EXPECT_TRUE(std::all_of(estimate_result.model.camera1.params.begin(),
                          estimate_result.model.camera1.params.end(),
                          [](double value) { return std::isfinite(value); }));
  EXPECT_TRUE(std::all_of(estimate_result.model.camera2.params.begin(),
                          estimate_result.model.camera2.params.end(),
                          [](double value) { return std::isfinite(value); }));
}
