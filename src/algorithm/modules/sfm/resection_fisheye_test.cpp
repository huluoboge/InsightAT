#include "resection.h"

#include "../camera/camera_utils.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>

TEST(Resection, OpenCvFisheyeUsesPixelDomainPoseRefinement) {
  using insight::camera::CameraModelType;
  using insight::camera::Intrinsics;
  using insight::sfm::ResectionBackend;
  using insight::sfm::TrackStore;

  Intrinsics K;
  K.model = CameraModelType::kOpenCVFisheye;
  K.fx = 700.0;
  K.fy = 705.0;
  K.cx = 640.0;
  K.cy = 360.0;
  K.width = 1280;
  K.height = 720;
  K.k1 = -0.07;
  K.k2 = 0.01;
  K.k3 = -0.0008;
  K.k4 = 0.0001;

  const Eigen::Matrix3d R_truth =
      Eigen::AngleAxisd(0.08, Eigen::Vector3d(0.2, 1.0, 0.1).normalized())
          .toRotationMatrix();
  const Eigen::Vector3d C_truth(0.25, -0.15, 0.1);

  TrackStore store;
  store.set_num_images(1);
  for (int i = 0; i < 80; ++i) {
    const Eigen::Vector3d X(-2.0 + 4.0 * ((i * 17) % 80) / 79.0,
                            -1.2 + 2.4 * ((i * 31) % 80) / 79.0,
                            4.0 + 0.05 * (i % 13));
    const int track = store.add_track(
        static_cast<float>(X.x()), static_cast<float>(X.y()), static_cast<float>(X.z()));
    store.set_track_xyz(track, static_cast<float>(X.x()), static_cast<float>(X.y()),
                        static_cast<float>(X.z()));
    Eigen::Vector2d pixel;
    ASSERT_TRUE(insight::camera::project_camera_point(
        K, R_truth * (X - C_truth), &pixel));
    store.add_observation(track, 0, static_cast<uint32_t>(i),
                          static_cast<float>(pixel.x()), static_cast<float>(pixel.y()));
  }

  const ResectionBackend old_backend = insight::sfm::get_resection_backend();
  insight::sfm::set_resection_backend(ResectionBackend::kPoseLib);
  Eigen::Matrix3d R_est;
  Eigen::Vector3d t_est;
  int inliers = 0;
  double rmse = 0.0;
  const bool ok = insight::sfm::resection_single_image(
      K, store, 0, &R_est, &t_est, 30, 2.0, &inliers, &rmse,
      0.5, false);
  insight::sfm::set_resection_backend(old_backend);

  ASSERT_TRUE(ok);
  EXPECT_GE(inliers, 70);
  EXPECT_LT(rmse, 0.1);
  EXPECT_LT((R_est - R_truth).norm(), 1e-3);
  EXPECT_LT((t_est + R_truth * C_truth).norm(), 1e-3);
}

TEST(Resection, EquirectangularUsesRearHemisphereAndSeam) {
  using insight::camera::CameraModelType;
  using insight::camera::Intrinsics;
  using insight::sfm::TrackStore;

  Intrinsics K;
  K.model = CameraModelType::kEquirectangular;
  K.width = 1600;
  K.height = 800;
  K.fx = 1600.0 / (2.0 * std::acos(-1.0));
  K.fy = 800.0 / std::acos(-1.0);
  K.cx = 800.0;
  K.cy = 400.0;
  const Eigen::Matrix3d R_truth =
      Eigen::AngleAxisd(0.11, Eigen::Vector3d(0.1, 1.0, 0.2).normalized())
          .toRotationMatrix();
  const Eigen::Vector3d C_truth(0.3, -0.2, 0.15);

  TrackStore store;
  store.set_num_images(1);
  int rear = 0;
  int seam = 0;
  for (int i = 0; i < 90; ++i) {
    const double theta = -3.1 + 6.2 * ((i * 37) % 90) / 89.0;
    const double elevation = -0.8 + 1.6 * ((i * 23) % 90) / 89.0;
    const double range = 4.0 + 0.12 * (i % 17);
    const Eigen::Vector3d X = C_truth + R_truth.transpose() *
        (range * Eigen::Vector3d(std::cos(elevation) * std::sin(theta),
                                 std::sin(elevation),
                                 std::cos(elevation) * std::cos(theta)));
    const int track = store.add_track(X.x(), X.y(), X.z());
    store.set_track_xyz(track, X.x(), X.y(), X.z());
    Eigen::Vector2d pixel;
    ASSERT_TRUE(insight::camera::project_camera_point(K, R_truth * (X - C_truth), &pixel));
    rear += theta > std::acos(-1.0) / 2 || theta < -std::acos(-1.0) / 2;
    seam += pixel.x() < 50.0 || pixel.x() > 1550.0;
    store.add_observation(track, 0, i, pixel.x(), pixel.y());
  }
  ASSERT_GT(rear, 30);
  ASSERT_GT(seam, 2);
  Eigen::Matrix3d R_est;
  Eigen::Vector3d t_est;
  int inliers = 0;
  double rmse = 0.0;
  ASSERT_TRUE(insight::sfm::resection_single_image(
      K, store, 0, &R_est, &t_est, 60, 2.0, &inliers, &rmse, 0.6, false));
  EXPECT_GE(inliers, 85);
  EXPECT_LT(rmse, 0.1);
  EXPECT_LT((R_est - R_truth).norm(), 1e-3);
  EXPECT_LT((t_est + R_truth * C_truth).norm(), 1e-3);
}
