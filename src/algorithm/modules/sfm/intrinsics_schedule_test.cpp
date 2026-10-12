#include "incremental_sfm_pipeline.h"
#include "bundle_adjustment_analytic.h"

#include <gtest/gtest.h>

namespace insight::sfm {

TEST(IntrinsicsSchedule, UnlocksTheUnifiedLayoutInStages) {
  IntrinsicsSchedule schedule;
  schedule.phase1_min_images = 2;
  schedule.phase2_min_images = 4;
  schedule.phase3_min_images = 6;
  schedule.phase4_min_images = 8;

  EXPECT_EQ(schedule.fix_mask_for(1),
            static_cast<uint32_t>(kFixIntrAll));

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

}  // namespace insight::sfm
