#include "incremental_triangulation.h"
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
