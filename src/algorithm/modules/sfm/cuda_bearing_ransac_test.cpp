#include "../camera/camera_utils.h"
#include "../geometry/cuda_bearing_ransac.h"
#include "calibrated_pinhole_geometry.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>

namespace {
using namespace insight::sfm;
using insight::camera::Intrinsics;
constexpr double kPi = 3.14159265358979323846;

Intrinsics pinhole(bool distorted) {
  Intrinsics K;
  K.model = insight::camera::CameraModelType::kBrownConrady;
  K.fx = 458.654;
  K.fy = 457.296;
  K.cx = 367.215;
  K.cy = 248.375;
  K.width = 752;
  K.height = 480;
  if (distorted) {
    K.k1 = -0.28340811;
    K.k2 = 0.07395907;
    K.p1 = 0.0000176187114;
    K.p2 = 0.00019359;
  }
  return K;
}

Intrinsics fisheye(double max_degrees) {
  Intrinsics K;
  K.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K.fx = 120;
  K.fy = 121;
  K.cx = 320;
  K.cy = 320;
  K.width = 640;
  K.height = 640;
  K.k1 = 0.01;
  K.k2 = -0.002;
  K.theta_max = max_degrees * kPi / 180.0;
  return K;
}

struct Scene {
  std::vector<CudaBearingMatch> matches;
  std::vector<Eigen::Vector3d> points;
  std::vector<int> outliers;
  int truth = 0;
  int rear = 0;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

// rear_only generates every true correspondence in the rear hemisphere of both cameras.
Scene make_scene(const Intrinsics& K1, const Intrinsics& K2, double min_angle, double max_angle,
                 double noise_px = 0.0) {
  Scene s;
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  std::normal_distribution<double> normal(0.0, 1.0);
  s.R = Eigen::AngleAxisd(0.12, Eigen::Vector3d(0.2, 1.0, -0.1).normalized()).toRotationMatrix();
  s.t = Eigen::Vector3d(0.5, -0.1, 0.15);
  auto add = [&](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    CudaBearingMatch m{};
    const auto r1 = map_calibrated_feature(K1, a);
    const auto r2 = map_calibrated_feature(K2, b);
    if (r1.valid && r2.valid) {
      for (int r = 0; r < 3; ++r) {
        m.b1[r] = static_cast<float>(r1.bearing[r]);
        m.b2[r] = static_cast<float>(r2.bearing[r]);
        for (int c = 0; c < 2; ++c) {
          m.j1[3 * c + r] = static_cast<float>(r1.jacobian(r, c));
          m.j2[3 * c + r] = static_cast<float>(r2.jacobian(r, c));
        }
      }
      m.valid = 1;
    }
    s.matches.push_back(m);
    return m;
  };
  for (int attempt = 0; attempt < 20000 && s.truth < 160; ++attempt) {
    const double angle = (min_angle + (max_angle - min_angle) * uniform(rng)) * kPi / 180.0;
    const double phi = 2.0 * kPi * uniform(rng);
    const double depth = 2.0 + 4.0 * uniform(rng);
    const Eigen::Vector3d X =
        depth * Eigen::Vector3d(std::sin(angle) * std::cos(phi), std::sin(angle) * std::sin(phi),
                                std::cos(angle));
    const Eigen::Vector3d Y = s.R * X + s.t;
    if (min_angle > 90.0 && Y.z() >= 0.0)
      continue;
    Eigen::Vector2d a, b;
    if (!insight::camera::project_camera_point(K1, X, &a) ||
        !insight::camera::project_camera_point(K2, Y, &b))
      continue;
    a += noise_px * Eigen::Vector2d(normal(rng), normal(rng));
    b += noise_px * Eigen::Vector2d(normal(rng), normal(rng));
    if (a.x() < 0 || b.x() < 0 || a.y() < 0 || b.y() < 0 || a.x() >= K1.width ||
        b.x() >= K2.width || a.y() >= K1.height || b.y() >= K2.height)
      continue;
    const auto m = add(a, b);
    if (!m.valid) {
      s.matches.pop_back();
      continue;
    }
    if (m.b1[2] < 0.0f && m.b2[2] < 0.0f)
      ++s.rear;
    s.points.push_back(X);
    ++s.truth;
  }
  for (int i = 0; i < 40; ++i) {
    const Eigen::Vector2d a(K1.cx + (uniform(rng) - 0.5) * 0.4 * K1.width,
                            K1.cy + (uniform(rng) - 0.5) * 0.4 * K1.height);
    const Eigen::Vector2d b(K2.cx + (uniform(rng) - 0.5) * 0.4 * K2.width,
                            K2.cy + (uniform(rng) - 0.5) * 0.4 * K2.height);
    s.outliers.push_back(static_cast<int>(s.matches.size()));
    add(a, b);
  }
  return s;
}

struct Result {
  explicit Result(const Scene& s) : mask(s.matches.size(), 0), points(3 * s.matches.size(), 0.0f) {
    pair = CudaBearingPair{};
    pair.matches = s.matches.data();
    pair.n = static_cast<int>(s.matches.size());
    pair.threshold_px = 2.0f;
    pair.min_inliers = 20;
    pair.mask = mask.data();
    pair.points = points.data();
  }
  std::vector<uint8_t> mask;
  std::vector<float> points;
  CudaBearingPair pair;
};

void check_scene(const Scene& s, const Result& r) {
  ASSERT_GE(s.truth, 100);
  int found = 0;
  for (int i = 0; i < s.truth; ++i)
    found += r.mask[static_cast<size_t>(i)] != 0;
  EXPECT_GE(found, static_cast<int>(0.9 * s.truth));
  int false_inliers = 0;
  for (int i : s.outliers)
    false_inliers += r.mask[static_cast<size_t>(i)] != 0;
  EXPECT_LE(false_inliers, 12);
  EXPECT_EQ(r.pair.inliers, std::accumulate(r.mask.begin(), r.mask.end(), 0));

  const Eigen::Matrix3d R = calibrated_matrix_from_array(r.pair.R);
  const Eigen::Vector3d t(r.pair.t[0], r.pair.t[1], r.pair.t[2]);
  EXPECT_LT((R.transpose() * R - Eigen::Matrix3d::Identity()).norm(), 1e-3);
  EXPECT_NEAR(R.determinant(), 1.0, 1e-3);
  const double rotation = Eigen::AngleAxisd(R * s.R.transpose()).angle() * 180.0 / kPi;
  EXPECT_LT(rotation, 1.0);
  EXPECT_GT(t.normalized().dot(s.t.normalized()), std::cos(2.0 * kPi / 180.0));

  const Eigen::Matrix3d E = calibrated_matrix_from_array(r.pair.E);
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(E);
  const auto singular = svd.singularValues();
  EXPECT_NEAR(singular[0], singular[1], 1e-3);
  EXPECT_LT(singular[2], 1e-3);

  int triangulated = 0;
  for (int i = 0; i < s.truth; ++i) {
    const Eigen::Vector3d X(r.points[3 * i], r.points[3 * i + 1], r.points[3 * i + 2]);
    if (!X.allFinite())
      continue;
    ++triangulated;
    EXPECT_GT(X.dot(Eigen::Vector3d(s.matches[i].b1[0], s.matches[i].b1[1], s.matches[i].b1[2])),
              0.0);
    const Eigen::Vector3d Y = R * X + t;
    EXPECT_GT(Y.dot(Eigen::Vector3d(s.matches[i].b2[0], s.matches[i].b2[1], s.matches[i].b2[2])),
              0.0);
    EXPECT_GT(X.normalized().dot(s.points[static_cast<size_t>(i)].normalized()), 0.999);
  }
  EXPECT_GE(triangulated, static_cast<int>(0.8 * s.truth));
}

TEST(CudaBearingRansac, EstimatesPinholeDistortedFisheyeAndMixedCameras) {
  const std::vector<Scene> scenes = {
      make_scene(pinhole(false), pinhole(false), 0, 30),
      make_scene(pinhole(true), pinhole(true), 0, 35, 0.2),
      make_scene(fisheye(85), fisheye(85), 0, 80, 0.2),
      make_scene(pinhole(true), fisheye(110), 0, 30, 0.2),
  };
  std::vector<Result> results;
  results.reserve(scenes.size());
  std::vector<CudaBearingPair> pairs;
  for (const auto& s : scenes) {
    results.emplace_back(s);
    pairs.push_back(results.back().pair);
  }
  ASSERT_EQ(cuda_bearing_ransac_batch(pairs.data(), static_cast<int>(pairs.size()), 1000), 0);
  for (size_t i = 0; i < scenes.size(); ++i) {
    SCOPED_TRACE(i);
    results[i].pair = pairs[i];
    check_scene(scenes[i], results[i]);
  }
}

TEST(CudaBearingRansac, UsesOnlyRaysBeyondNinetyDegrees) {
  const Scene s = make_scene(fisheye(120), fisheye(120), 100, 118, 0.2);
  ASSERT_GE(s.truth, 100);
  EXPECT_EQ(s.rear, s.truth);
  Result r(s);
  ASSERT_EQ(cuda_bearing_ransac_batch(&r.pair, 1, 1000), 0);
  check_scene(s, r);

  Result repeat(s);
  ASSERT_EQ(cuda_bearing_ransac_batch(&repeat.pair, 1, 1000), 0);
  EXPECT_EQ(r.mask, repeat.mask);
  for (int i = 0; i < 9; ++i)
    EXPECT_EQ(r.pair.E[i], repeat.pair.E[i]);
}

TEST(CudaBearingRansac, PreservesIndicesAroundInvalidMatches) {
  Scene s = make_scene(fisheye(110), fisheye(110), 0, 105);
  const int original = s.truth;
  s.matches.insert(s.matches.begin(), CudaBearingMatch{});
  CudaBearingMatch bad = s.matches[1];
  bad.b1[0] = std::numeric_limits<float>::quiet_NaN();
  s.matches.insert(s.matches.begin() + 5, bad);
  Result r(s);
  ASSERT_EQ(cuda_bearing_ransac_batch(&r.pair, 1, 500), 0);
  EXPECT_EQ(r.mask[0], 0);
  EXPECT_EQ(r.mask[5], 0);
  EXPECT_FALSE(std::isfinite(r.points[0]));
  EXPECT_FALSE(std::isfinite(r.points[15]));
  EXPECT_GE(r.pair.inliers, static_cast<int>(0.9 * original));
}

TEST(CudaBearingRansac, HandlesInsufficientAndDegenerateInput) {
  EXPECT_EQ(cuda_bearing_ransac_batch(nullptr, 0, 100), 0);
  Scene small;
  small.matches.resize(3);
  Result a(small);
  ASSERT_EQ(cuda_bearing_ransac_batch(&a.pair, 1, 100), 0);
  EXPECT_EQ(a.pair.inliers, 0);

  Scene degenerate = make_scene(pinhole(false), pinhole(false), 0, 30);
  std::fill(degenerate.matches.begin(), degenerate.matches.end(), degenerate.matches.front());
  Result b(degenerate);
  ASSERT_EQ(cuda_bearing_ransac_batch(&b.pair, 1, 100), 0);
  EXPECT_EQ(b.pair.inliers, 0);

  b.pair.threshold_px = 0.0f;
  EXPECT_NE(cuda_bearing_ransac_batch(&b.pair, 1, 100), 0);
  EXPECT_NE(cuda_bearing_ransac_batch(&a.pair, 1, 0), 0);
}

TEST(CudaBearingRansac, ValidatesSupportedCameras) {
  std::string reason;
  EXPECT_TRUE(bearing_cameras_ready({pinhole(false), pinhole(true), fisheye(120)}, &reason));
  EXPECT_FALSE(bearing_cameras_ready({}, &reason));
  Intrinsics invalid = fisheye(120);
  invalid.fx = 0;
  EXPECT_FALSE(bearing_cameras_ready({invalid}, &reason));
  Intrinsics spherical;
  spherical.model = insight::camera::CameraModelType::kEquirectangular;
  spherical.width = 800;
  spherical.height = 400;
  EXPECT_FALSE(bearing_cameras_ready({spherical}, &reason));
}
} // namespace
