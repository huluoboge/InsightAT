#include "../camera/camera_utils.h"
#include "bundle_adjustment_analytic.h"
#include "incremental_sfm_pipeline.h"
#include "track_store.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace insight::sfm {

TEST(IntrinsicsSchedule, UnlocksTheUnifiedLayoutInStages) {
  IntrinsicsSchedule schedule;
  schedule.phase1_min_images = 2;
  schedule.phase2_min_images = 4;
  schedule.phase3_min_images = 6;
  schedule.phase4_min_images = 8;

  EXPECT_EQ(schedule.fix_mask_for(1), static_cast<uint32_t>(kFixIntrAll));

  const uint32_t phase1 = schedule.fix_mask_for(2);
  EXPECT_EQ(phase1 & kFixIntrFx, 0u);
  EXPECT_EQ(phase1 & kFixIntrK1, 0u);
  EXPECT_NE(phase1 & kFixIntrK2, 0u);
  EXPECT_NE(phase1 & kFixIntrK4, 0u);

  const uint32_t phase2 = schedule.fix_mask_for(4);
  EXPECT_EQ(phase2 & kFixIntrK1, 0u);
  EXPECT_EQ(phase2 & kFixIntrK2, 0u);
  EXPECT_NE(phase2 & kFixIntrK3, 0u);

  const uint32_t phase3 = schedule.fix_mask_for(6);
  EXPECT_EQ(phase3 & kFixIntrK3, 0u);
  EXPECT_NE(phase3 & kFixIntrK4, 0u);

  EXPECT_EQ(schedule.fix_mask_for(8), 0u);
}

TEST(IntrinsicsSchedule, CountsRegisteredImagesPerCamera) {
  IntrinsicsSchedule schedule;
  schedule.phase1_min_images = 2;
  schedule.phase2_min_images = 3;
  schedule.phase3_min_images = 4;
  schedule.phase4_min_images = 5;

  const std::vector<bool> registered = {true, true, true, true, true, false};
  const std::vector<int> image_to_camera = {0, 0, 1, 1, 1, 0};
  const auto masks = schedule.fix_masks_per_camera(registered, image_to_camera, 2);
  ASSERT_EQ(masks.size(), 2u);

  // Camera 0 has two registered images; camera 1 has three.
  EXPECT_EQ(masks[0], schedule.fix_mask_for(2));
  EXPECT_EQ(masks[1], schedule.fix_mask_for(3));
}

namespace {

camera::Intrinsics make_fisheye() {
  camera::Intrinsics K;
  K.model = camera::CameraModelType::kOpenCVFisheye;
  K.fx = 360.0;
  K.fy = 360.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  K.k1 = -0.05;
  K.k2 = 0.008;
  K.allow_refinement = true;
  return K;
}

void fill_store(TrackStore* store, const camera::Intrinsics& K,
                const std::vector<Eigen::Matrix3d>& poses_R,
                const std::vector<Eigen::Vector3d>& poses_C, bool edge_coverage) {
  store->set_num_images(static_cast<int>(poses_R.size()));
  int feature = 0;
  for (int i = 0; i < 80; ++i) {
    const double x = edge_coverage ? (-2.4 + 0.06 * i) : (-0.15 + 0.004 * i);
    const double y = edge_coverage ? (1.2 - 0.03 * (i % 9)) : (0.05 - 0.001 * (i % 5));
    const double z = edge_coverage ? (3.2 + 0.04 * (i % 11)) : 4.0;
    const Eigen::Vector3d xyz(x, y, z);
    const int track = store->add_track(static_cast<float>(xyz.x()), static_cast<float>(xyz.y()),
                                       static_cast<float>(xyz.z()));
    store->set_track_xyz(track, static_cast<float>(xyz.x()), static_cast<float>(xyz.y()),
                         static_cast<float>(xyz.z()));
    for (int image = 0; image < static_cast<int>(poses_R.size()); ++image) {
      Eigen::Vector2d uv;
      const Eigen::Vector3d pc =
          poses_R[static_cast<size_t>(image)] * (xyz - poses_C[static_cast<size_t>(image)]);
      if (!camera::project_camera_point(K, pc, &uv))
        continue;
      store->add_observation(track, static_cast<uint32_t>(image), static_cast<uint32_t>(feature++),
                             static_cast<float>(uv.x()), static_cast<float>(uv.y()));
    }
  }
}

} // namespace

TEST(IntrinsicsSchedule, ObservabilityKeepsWeakFisheyeTermsLocked) {
  IntrinsicsSchedule schedule;
  schedule.phase1_min_images = 2;
  schedule.phase2_min_images = 3;
  schedule.phase3_min_images = 4;
  schedule.phase4_min_images = 5;

  const int n_images = 8;
  std::vector<bool> registered(static_cast<size_t>(n_images), true);
  std::vector<int> image_to_camera(static_cast<size_t>(n_images), 0);
  std::vector<camera::Intrinsics> cameras = {make_fisheye()};
  std::vector<Eigen::Matrix3d> poses_R(static_cast<size_t>(n_images), Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> poses_C(static_cast<size_t>(n_images), Eigen::Vector3d::Zero());
  for (int i = 0; i < n_images; ++i)
    poses_C[static_cast<size_t>(i)] = Eigen::Vector3d(0.15 * i, 0.02 * i, 0.0);

  TrackStore center_store;
  fill_store(&center_store, cameras[0], poses_R, poses_C, false);
  const auto locked = schedule.fix_masks_per_camera(registered, image_to_camera, 1, center_store,
                                                    cameras, poses_R, poses_C);
  ASSERT_EQ(locked.size(), 1u);
  EXPECT_NE(locked[0] & kFixIntrK4, 0u);
  EXPECT_NE(locked[0] & kFixIntrK3, 0u);

  TrackStore edge_store;
  fill_store(&edge_store, cameras[0], poses_R, poses_C, true);
  const auto supported = schedule.fix_masks_per_camera(registered, image_to_camera, 1, edge_store,
                                                       cameras, poses_R, poses_C);
  ASSERT_EQ(supported.size(), 1u);
  EXPECT_EQ(supported[0] & kFixIntrCx, 0u);
  EXPECT_EQ(supported[0] & kFixIntrCy, 0u);
}

} // namespace insight::sfm
