#include "calibrated_pinhole_geometry.h"

#include "../camera/camera_utils.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <limits>
#include <random>
#include <thread>

namespace {
using namespace insight::sfm;
using insight::camera::Intrinsics;

Intrinsics camera(bool distorted = true) {
  Intrinsics K;
  K.model = insight::camera::CameraModelType::kBrownConrady;
  K.source = insight::camera::IntrinsicsSource::kUser;
  K.fx = 458.654;
  K.fy = 457.296;
  K.cx = 367.215;
  K.cy = 248.375;
  K.width = 752;
  K.height = 480;
  if (distorted) {
    K.k1 = -0.28340811;
    K.k2 = 0.07395907;
    K.k3 = 0.002;
    K.p1 = 0.0000176187114;
    K.p2 = 0.00019359;
  }
  return K;
}

struct Data {
  std::vector<float> coords;
  std::vector<uint16_t> indices;
  int truth = 0;
  Eigen::Matrix3d E = Eigen::Matrix3d::Zero();
  int size() const { return static_cast<int>(coords.size() / 4); }
};

Data make_data(const Intrinsics& K1, const Intrinsics& K2) {
  Data d;
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> x(-0.75, 0.75), y(-0.5, 0.5), z(2.0, 6.0);
  std::uniform_real_distribution<double> u(10, 740), v(10, 470);
  const Eigen::Matrix3d R =
      Eigen::AngleAxisd(0.08, Eigen::Vector3d(0.1, 1.0, 0.05).normalized()).toRotationMatrix();
  const Eigen::Vector3d t(0.5, -0.05, 0.1);
  Eigen::Matrix3d skew;
  skew << 0, -t.z(), t.y(), t.z(), 0, -t.x(), -t.y(), t.x(), 0;
  d.E = skew * R;
  auto add = [&](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    const uint16_t i = static_cast<uint16_t>(d.size());
    d.coords.insert(d.coords.end(), {static_cast<float>(a.x()), static_cast<float>(a.y()),
                                     static_cast<float>(b.x()), static_cast<float>(b.y())});
    d.indices.insert(d.indices.end(), {i, i});
  };
  for (int i = 0; i < 200; ++i) {
    const double depth = z(rng);
    const Eigen::Vector3d X(x(rng) * depth, y(rng) * depth, depth);
    Eigen::Vector2d a, b;
    if (!insight::camera::project_camera_point(K1, X, &a) ||
        !insight::camera::project_camera_point(K2, R * X + t, &b))
      continue;
    if (a.x() < 0 || a.y() < 0 || a.x() >= K1.width || a.y() >= K1.height || b.x() < 0 ||
        b.y() < 0 || b.x() >= K2.width || b.y() >= K2.height)
      continue;
    add(a, b);
  }
  d.truth = d.size();
  for (int i = 0; i < 20; ++i)
    add(Eigen::Vector2d(u(rng), v(rng)), Eigen::Vector2d(u(rng), v(rng)));
  return d;
}

int true_inliers(const CalibratedFisheyeRelativePose& p, const Data& d) {
  int n = 0;
  for (int i = 0; i < d.truth && i < static_cast<int>(p.inlier_mask.size()); ++i)
    n += p.inlier_mask[static_cast<size_t>(i)] != 0;
  return n;
}
} // namespace

TEST(CalibratedPinholeGeometry, MapsDistortedPixelsAndDerivatives) {
  const Intrinsics K = camera();
  std::vector<Eigen::Vector2d> pixels;
  for (const Eigen::Vector2d n :
       {Eigen::Vector2d(0, 0), Eigen::Vector2d(-1.1, -0.7), Eigen::Vector2d(1.1, 0.7)}) {
    Eigen::Vector2d p;
    ASSERT_TRUE(insight::camera::project_camera_point(K, Eigen::Vector3d(n.x(), n.y(), 1), &p));
    pixels.push_back(p);
  }
  for (const Eigen::Vector2d& p : pixels) {
    const auto ray = map_calibrated_feature(K, p);
    ASSERT_TRUE(ray.valid);
    EXPECT_NEAR(ray.bearing.norm(), 1.0, 1e-12);
    Eigen::Vector2d projected;
    ASSERT_TRUE(insight::camera::bearing_to_pixel(K, ray.bearing, &projected));
    EXPECT_LT((projected - p).norm(), 1e-5);
    for (int c = 0; c < 2; ++c) {
      Eigen::Vector2d delta = Eigen::Vector2d::Zero();
      delta[c] = 0.1;
      const auto a = map_calibrated_feature(K, p + delta);
      const auto b = map_calibrated_feature(K, p - delta);
      ASSERT_TRUE(a.valid && b.valid);
      EXPECT_LT(((a.bearing - b.bearing) / 0.2 - ray.jacobian.col(c)).norm(), 1e-7);
    }
  }
  EXPECT_FALSE(
      map_calibrated_feature(K, Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0))
          .valid);
}

TEST(CalibratedPinholeGeometry, CachesByImageAndRefreshesChangedCameras) {
  const Intrinsics K = camera();
  const Data d = make_data(K, K);
  CalibratedFeatureCache cache;
  auto run = [&](const Intrinsics& a, const Intrinsics& b, const std::vector<uint16_t>& idx) {
    return cache.pair(0, 1, d.coords, d.size(), idx, a, b);
  };
  run(K, K, d.indices);
  auto s = cache.stats();
  EXPECT_EQ(s.misses, static_cast<uint64_t>(2 * d.size()));
  EXPECT_EQ(s.hits, 0u);
  run(K, K, d.indices);
  EXPECT_EQ(cache.stats().hits, static_cast<uint64_t>(2 * d.size()));

  Intrinsics small = K;
  small.cx += 0.1;
  run(small, K, d.indices);
  EXPECT_EQ(cache.stats().invalidations, 0u);

  Intrinsics large = K;
  large.cx += 2.0;
  const auto changed = run(large, K, d.indices);
  EXPECT_EQ(cache.stats().invalidations, 1u);
  const Eigen::Vector2d p(d.coords[0], d.coords[1]);
  EXPECT_LT((changed.first[0].bearing - map_calibrated_feature(large, p).bearing).norm(), 1e-12);

  CalibratedFeatureCache legacy;
  legacy.pair(0, 1, d.coords, d.size(), {}, K, K);
  legacy.pair(0, 1, d.coords, d.size(), {}, K, K);
  EXPECT_EQ(legacy.stats().misses, static_cast<uint64_t>(2 * d.size()));
  EXPECT_EQ(legacy.stats().hits, static_cast<uint64_t>(2 * d.size()));

  CalibratedFeatureCache concurrent;
  std::vector<std::thread> workers;
  for (int w = 0; w < 4; ++w)
    workers.emplace_back([&] { concurrent.pair(0, 1, d.coords, d.size(), d.indices, K, K); });
  for (auto& w : workers)
    w.join();
  EXPECT_EQ(concurrent.stats().misses, static_cast<uint64_t>(2 * d.size()));
  EXPECT_EQ(concurrent.stats().hits, static_cast<uint64_t>(6 * d.size()));
}

TEST(CalibratedPinholeGeometry, EstimatesAndRecoversDistortedAndUndistortedPairs) {
  for (bool distorted : {false, true}) {
    const Intrinsics K1 = camera(distorted);
    Intrinsics K2 = K1;
    K2.fx *= 1.1;
    K2.fy *= 1.1;
    const Data d = make_data(K1, K2);
    ASSERT_GT(d.truth, 80);
    CalibratedFeatureCache cache;
    const auto rays = cache.pair(0, 1, d.coords, d.size(), d.indices, K1, K2);
    float E[9];
    calibrated_matrix_to_array(d.E, E);
    const auto cached = calibrated_pair_mask(d.E, rays, 2.0);
    const auto reference = compute_calibrated_e_mask(E, d.coords, d.size(), K1, K2, 2.0f);
    ASSERT_EQ(cached.size(), reference.size());
    for (int i = 0; i < d.truth; ++i)
      EXPECT_EQ(cached[static_cast<size_t>(i)], 1) << i;
    // Compare with the existing numerical residual wherever its inverse converges.
    for (int i = 0; i < d.size(); ++i) {
      const float* c = &d.coords[static_cast<size_t>(i) * 4];
      bool invertible = true;
      for (int side = 0; side < 2; ++side) {
        for (int axis = 0; axis < 4; ++axis) {
          Eigen::Vector2d p(c[side * 2], c[side * 2 + 1]);
          p[axis / 2] += axis % 2 ? 0.25 : -0.25;
          Eigen::Vector3d b;
          invertible &= insight::camera::pixel_to_bearing(side == 0 ? K1 : K2, p, &b);
        }
      }
      if (invertible)
        EXPECT_EQ(cached[static_cast<size_t>(i)], reference[static_cast<size_t>(i)]) << i;
    }

    CalibratedFisheyeRelativePose pose;
    ASSERT_TRUE(estimate_cached_calibrated_pose(rays, 2.0f, 500, &pose));
    EXPECT_GE(true_inliers(pose, d), static_cast<int>(0.95 * d.truth));
    EXPECT_LT(pose.num_inliers - true_inliers(pose, d), 10);

    CalibratedFisheyeRelativePose recovered;
    ASSERT_TRUE(recover_calibrated_pose_from_fundamental(rays, K1, K2, 2.0f, 500, &recovered));
    EXPECT_GE(true_inliers(recovered, d), static_cast<int>(0.9 * d.truth));
  }
}

TEST(CalibratedPinholeGeometry, RejectsInvalidCamerasAndInsufficientMatches) {
  std::string reason;
  EXPECT_FALSE(calibrated_pinhole_cameras_ready({}, &reason));
  EXPECT_TRUE(calibrated_pinhole_cameras_ready({camera()}, &reason));
  Intrinsics invalid = camera();
  invalid.fx = 0;
  EXPECT_FALSE(calibrated_pinhole_cameras_ready({invalid}, &reason));
  Intrinsics fisheye = camera();
  fisheye.model = insight::camera::CameraModelType::kOpenCVFisheye;
  EXPECT_FALSE(calibrated_pinhole_cameras_ready({fisheye}, &reason));

  CalibratedPairRays empty;
  CalibratedFisheyeRelativePose pose;
  EXPECT_FALSE(estimate_cached_calibrated_pose(empty, 4.0f, 100, &pose));
  EXPECT_FALSE(recover_calibrated_pose_from_fundamental(empty, camera(), camera(), 4.0f, 100,
                                                        &pose));
  const uint8_t f[2] = {1, 1};
  size_t n = 0;
  EXPECT_EQ(select_official_track_inlier_mask(true, nullptr, 0, f, 2, &n), nullptr);
}
