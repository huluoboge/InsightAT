#include "incremental_triangulation.h"
#include "observation_depth.h"
#include "sfm_cpu_postprocess.h"
#include "track_store.h"

#include "../camera/camera_utils.h"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>

TEST(IncrementalTriangulation, UsesFisheyeProjectionAndKeepsPixelResiduals) {
  insight::camera::Intrinsics K;
  K.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K.fx = 640.0;
  K.fy = 638.0;
  K.cx = 640.0;
  K.cy = 480.0;
  K.width = 1280;
  K.height = 960;
  K.k1 = -0.06;
  K.k2 = 0.008;
  K.k3 = -0.0005;
  K.k4 = 0.00004;

  const Eigen::Vector3d truth(1.2, -0.45, 5.0);
  const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d C0 = Eigen::Vector3d::Zero();
  const Eigen::Vector3d C1(0.8, 0.05, 0.0);

  Eigen::Vector2d p0, p1;
  ASSERT_TRUE(insight::camera::project_camera_point(K, R * (truth - C0), &p0));
  ASSERT_TRUE(insight::camera::project_camera_point(K, R * (truth - C1), &p1));

  insight::sfm::TrackStore store;
  store.set_num_images(2);
  const int track = store.add_track(0.0f, 0.0f, 0.0f);
  store.add_observation(track, 0, 0, static_cast<float>(p0.x()), static_cast<float>(p0.y()));
  store.add_observation(track, 1, 0, static_cast<float>(p1.x()), static_cast<float>(p1.y()));

  const std::vector<Eigen::Matrix3d> poses_R = {R, R};
  const std::vector<Eigen::Vector3d> poses_C = {C0, C1};
  const std::vector<bool> registered = {true, true};
  const std::vector<insight::camera::Intrinsics> cameras = {K};
  const std::vector<int> image_to_camera = {0, 0};

  const int newly_triangulated = insight::sfm::run_batch_triangulation(
      &store, {1}, poses_R, poses_C, registered, cameras, image_to_camera,
      0.5, nullptr, 4.0);
  ASSERT_EQ(newly_triangulated, 1);
  ASSERT_TRUE(store.track_has_triangulated_xyz(track));

  float x, y, z;
  store.get_track_xyz(track, &x, &y, &z);
  EXPECT_LT((Eigen::Vector3d(x, y, z) - truth).norm(), 0.1);
}

TEST(IncrementalTriangulation, EquirectangularTriangulatesBehindCamera) {
  insight::camera::Intrinsics K;
  K.model = insight::camera::CameraModelType::kEquirectangular;
  K.width = 1600;
  K.height = 800;
  K.fx = 1600.0 / (2.0 * std::acos(-1.0));
  K.fy = 800.0 / std::acos(-1.0);
  K.cx = 800.0;
  K.cy = 400.0;
  const Eigen::Vector3d truth(0.15, 0.2, -4.0);
  const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d C0 = Eigen::Vector3d::Zero();
  const Eigen::Vector3d C1(0.8, 0.0, 0.0);
  Eigen::Vector2d p0, p1;
  ASSERT_TRUE(insight::camera::project_camera_point(K, truth - C0, &p0));
  ASSERT_TRUE(insight::camera::project_camera_point(K, truth - C1, &p1));
  insight::sfm::TrackStore store;
  store.set_num_images(2);
  const int track = store.add_track(0.0f, 0.0f, 0.0f);
  store.add_observation(track, 0, 0, p0.x(), p0.y());
  store.add_observation(track, 1, 0, p1.x(), p1.y());
  const int triangulated = insight::sfm::run_batch_triangulation(
      &store, {1}, {R, R}, {C0, C1}, {true, true}, {K}, {0, 0},
      0.5, nullptr, 4.0);
  ASSERT_EQ(triangulated, 1);
  ASSERT_TRUE(store.track_has_triangulated_xyz(track));
  float x, y, z;
  store.get_track_xyz(track, &x, &y, &z);
  EXPECT_LT((Eigen::Vector3d(x, y, z) - truth).norm(), 0.1);
}

namespace {

insight::camera::Intrinsics hyper_fisheye() {
  insight::camera::Intrinsics K;
  K.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K.fx = 420.0;
  K.fy = 418.0;
  K.cx = 640.0;
  K.cy = 480.0;
  K.width = 1280;
  K.height = 960;
  K.k1 = -0.04;
  K.k2 = 0.004;
  K.k3 = -0.0002;
  K.k4 = 0.00002;
  K.theta_max = 1.9;
  return K;
}

} // namespace

TEST(IncrementalTriangulation, HyperHemisphereFisheyeKeepsNegativeZ) {
  const insight::camera::Intrinsics K = hyper_fisheye();
  ASSERT_TRUE(insight::camera::is_valid_fisheye_domain(K));

  const Eigen::Vector3d truth(4.6, 0.15, -0.7);
  const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d C0 = Eigen::Vector3d::Zero();
  const Eigen::Vector3d C1(0.7, 0.04, 0.0);
  ASSERT_LT((R * (truth - C0)).z(), 0.0);
  ASSERT_LT((R * (truth - C1)).z(), 0.0);

  Eigen::Vector2d p0, p1;
  ASSERT_TRUE(insight::camera::project_camera_point(K, R * (truth - C0), &p0));
  ASSERT_TRUE(insight::camera::project_camera_point(K, R * (truth - C1), &p1));
  Eigen::Vector3d bearing0;
  ASSERT_TRUE(insight::camera::pixel_to_bearing(K, p0, &bearing0));
  EXPECT_GT(bearing0.dot(R * (truth - C0)), 0.0);

  insight::sfm::TrackStore store;
  store.set_num_images(2);
  const int track = store.add_track(0.0f, 0.0f, 0.0f);
  store.add_observation(track, 0, 0, static_cast<float>(p0.x()), static_cast<float>(p0.y()));
  store.add_observation(track, 1, 0, static_cast<float>(p1.x()), static_cast<float>(p1.y()));

  const int newly_triangulated = insight::sfm::run_batch_triangulation(
      &store, {1}, {R, R}, {C0, C1}, {true, true}, {K}, {0, 0}, 0.5, nullptr, 4.0);
  ASSERT_EQ(newly_triangulated, 1);
  ASSERT_TRUE(store.track_has_triangulated_xyz(track));

  float x, y, z;
  store.get_track_xyz(track, &x, &y, &z);
  EXPECT_LT((Eigen::Vector3d(x, y, z) - truth).norm(), 0.15);
  EXPECT_LT(z, 0.0f);

  const std::vector<insight::camera::Intrinsics> cameras = {K};
  const std::vector<int> image_to_camera = {0, 0};
  const int rejected = insight::sfm::reject_outliers_depth(
      &store, {R, R}, {C0, C1}, {true, true}, 0.0, &cameras, &image_to_camera);
  EXPECT_EQ(rejected, 0);
  EXPECT_TRUE(store.is_obs_valid(0));
  EXPECT_TRUE(store.is_obs_valid(1));
}

TEST(IncrementalTriangulation, FisheyeRejectsPointBehindObservationRay) {
  const insight::camera::Intrinsics K = hyper_fisheye();
  const Eigen::Vector3d truth(4.6, 0.15, -0.7);
  const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d C0 = Eigen::Vector3d::Zero();
  const Eigen::Vector3d C1(0.7, 0.04, 0.0);
  Eigen::Vector2d p0, p1;
  ASSERT_TRUE(insight::camera::project_camera_point(K, R * (truth - C0), &p0));
  ASSERT_TRUE(insight::camera::project_camera_point(K, R * (truth - C1), &p1));

  insight::sfm::TrackStore store;
  store.set_num_images(2);
  const int track = store.add_track(static_cast<float>(-truth.x()), static_cast<float>(-truth.y()),
                                    static_cast<float>(-truth.z()));
  store.set_track_xyz(track, static_cast<float>(-truth.x()), static_cast<float>(-truth.y()),
                      static_cast<float>(-truth.z()));
  store.add_observation(track, 0, 0, static_cast<float>(p0.x()), static_cast<float>(p0.y()));
  store.add_observation(track, 1, 0, static_cast<float>(p1.x()), static_cast<float>(p1.y()));

  EXPECT_FALSE(insight::sfm::observation_in_front(K, R, C0, -truth, p0.x(), p0.y()));
  const std::vector<insight::camera::Intrinsics> cameras = {K};
  const std::vector<int> image_to_camera = {0, 0};
  const int rejected = insight::sfm::reject_outliers_depth(
      &store, {R, R}, {C0, C1}, {true, true}, 0.0, &cameras, &image_to_camera);
  EXPECT_EQ(rejected, 2);
  EXPECT_FALSE(store.is_obs_valid(0));
  EXPECT_FALSE(store.is_obs_valid(1));
}

TEST(IncrementalTriangulation, BrownDepthStillUsesCameraZ) {
  insight::camera::Intrinsics K;
  K.fx = 500.0;
  K.fy = 500.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  const Eigen::Vector3d behind(0.0, 0.0, -4.0);
  const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d C0 = Eigen::Vector3d::Zero();
  const Eigen::Vector3d C1(0.8, 0.0, 0.0);

  insight::sfm::TrackStore store;
  store.set_num_images(2);
  const int track = store.add_track(static_cast<float>(behind.x()), static_cast<float>(behind.y()),
                                    static_cast<float>(behind.z()));
  store.set_track_xyz(track, static_cast<float>(behind.x()), static_cast<float>(behind.y()),
                      static_cast<float>(behind.z()));
  store.add_observation(track, 0, 0, 320.0f, 240.0f);
  store.add_observation(track, 1, 0, 320.0f, 240.0f);

  EXPECT_FALSE(insight::sfm::observation_in_front(K, R, C0, behind, 320.0, 240.0));
  const int rejected =
      insight::sfm::reject_outliers_depth(&store, {R, R}, {C0, C1}, {true, true}, 0.0);
  EXPECT_EQ(rejected, 2);
}
