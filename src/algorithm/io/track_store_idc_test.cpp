#include "track_store_idc.h"

#include "../modules/sfm/view_graph.h"

#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <vector>

namespace {

insight::sfm::TrackStore MakeOneTrackStore() {
  insight::sfm::TrackStore store;
  store.set_num_images(1);
  const int track = store.add_track(0.0f, 0.0f, 5.0f);
  store.set_track_xyz(track, 0.0f, 0.0f, 5.0f);
  store.add_observation(track, 0, 17, 640.0f, 360.0f, 1.0f);
  return store;
}

insight::sfm::SfMResultData MakePose(uint8_t camera_model, float k4) {
  insight::sfm::SfMResultData pose;
  pose.num_cameras = 1;
  pose.pose_R = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  pose.pose_C = {0.0f, 0.0f, 0.0f};
  pose.registered = {1};
  pose.cam_idx = {0};
  pose.intrinsics = {720.0f, 715.0f, 640.0f,  360.0f, 1280.0f, 720.0f,
                     -0.08f, 0.012f, -0.001f, 0.0f,   0.0f};
  pose.intrinsics_k4 = {k4};
  pose.camera_model = {camera_model};
  return pose;
}

} // namespace

TEST(TrackStoreIdc, RoundTripsBrownFisheyeAndEquirectangularPoseMetadata) {
  const std::vector<uint8_t> models = {0, 1, 2};
  const std::vector<float> k4s = {0.0f, 0.0002f, 0.0f};
  for (size_t i = 0; i < models.size(); ++i) {
    insight::sfm::TrackStore store = MakeOneTrackStore();
    insight::sfm::SfMResultData pose = MakePose(models[i], k4s[i]);

    insight::sfm::TrackSaveOptions options;
    options.is_sfm_result = true;
    options.num_registered_images = 1;
    options.sfm_pose = &pose;

    const std::string path =
        "/tmp/insightat_track_store_model_" + std::to_string(models[i]) + ".isat_tracks";
    ASSERT_TRUE(insight::sfm::save_track_store_to_idc(store, {0}, path, nullptr, &options));

    insight::sfm::TrackStore restored;
    insight::sfm::SfMResultData restored_pose;
    ASSERT_TRUE(
        insight::sfm::load_track_store_from_idc(path, &restored, nullptr, nullptr, &restored_pose));
    ASSERT_EQ(restored_pose.num_cameras, 1);
    ASSERT_EQ(restored_pose.intrinsics_k4.size(), 1u);
    ASSERT_EQ(restored_pose.camera_model.size(), 1u);
    EXPECT_FLOAT_EQ(restored_pose.intrinsics_k4[0], k4s[i]);
    EXPECT_EQ(restored_pose.camera_model[0], models[i]);
    EXPECT_TRUE(restored.track_has_triangulated_xyz(0));
    std::remove(path.c_str());
  }
}

TEST(TrackStoreIdc, MissingOptionalBlobsDefaultToBrownAndZeroK4) {
  insight::sfm::TrackStore store = MakeOneTrackStore();
  insight::sfm::SfMResultData pose = MakePose(1, 0.0002f);
  pose.intrinsics_k4.clear();
  pose.camera_model.clear();

  insight::sfm::TrackSaveOptions options;
  options.is_sfm_result = true;
  options.num_registered_images = 1;
  options.sfm_pose = &pose;

  const std::string path = "/tmp/insightat_track_store_legacy_pose.isat_tracks";
  ASSERT_TRUE(insight::sfm::save_track_store_to_idc(store, {0}, path, nullptr, &options));

  insight::sfm::TrackStore restored;
  insight::sfm::SfMResultData restored_pose;
  ASSERT_TRUE(
      insight::sfm::load_track_store_from_idc(path, &restored, nullptr, nullptr, &restored_pose));
  ASSERT_EQ(restored_pose.num_cameras, 1);
  ASSERT_EQ(restored_pose.intrinsics_k4.size(), 1u);
  ASSERT_EQ(restored_pose.camera_model.size(), 1u);
  EXPECT_FLOAT_EQ(restored_pose.intrinsics_k4[0], 0.0f);
  EXPECT_EQ(restored_pose.camera_model[0], 0u);
  EXPECT_TRUE(restored.track_has_triangulated_xyz(0));
  std::remove(path.c_str());
}

TEST(TrackStoreIdc, TracksWithoutPoseDataRemainReadable) {
  insight::sfm::TrackStore store = MakeOneTrackStore();
  const std::string path = "/tmp/insightat_track_store_no_pose.isat_tracks";
  ASSERT_TRUE(insight::sfm::save_track_store_to_idc(store, {0}, path, nullptr, nullptr));

  insight::sfm::TrackStore restored;
  insight::sfm::SfMResultData restored_pose;
  ASSERT_TRUE(
      insight::sfm::load_track_store_from_idc(path, &restored, nullptr, nullptr, &restored_pose));
  EXPECT_EQ(restored_pose.num_cameras, 0);
  EXPECT_TRUE(restored.track_has_triangulated_xyz(0));
  std::remove(path.c_str());
}
