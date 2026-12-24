#include "pinhole_tiles.h"

#include "camera_utils.h"

#include <cmath>

#include <gtest/gtest.h>

namespace insight::camera {
namespace {

Intrinsics make_fisheye() {
  Intrinsics K;
  K.model = CameraModelType::kOpenCVFisheye;
  K.source = IntrinsicsSource::kUser;
  K.fx = 256.21;
  K.fy = 256.21;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  K.k1 = -0.02;
  K.k2 = 0.004;
  K.k3 = -0.0003;
  K.k4 = 0.00002;
  K.theta_max = 1.70;
  K.fov_deg = 190.0;
  return K;
}

} // namespace

TEST(PinholeTiles, SyntheticFisheyePixelsRoundTripThroughRelativeRotation) {
  const Intrinsics K = make_fisheye();
  PinholeTileSpec spec;
  spec.tile_fov_deg = 90.0;
  spec.overlap = 0.2;
  spec.tile_size = 320;
  std::vector<VirtualPinholeTile> tiles;
  std::string reason;
  ASSERT_TRUE(generate_pinhole_tiles(K, spec, &tiles, &reason)) << reason;
  ASSERT_GT(tiles.size(), 1u);

  const Eigen::Vector2d samples[] = {
      {K.cx, K.cy},
      {K.cx + 40.0, K.cy - 25.0},
      {K.cx - 80.0, K.cy + 55.0},
      {K.cx + 120.0, K.cy + 10.0},
  };
  int recovered = 0;
  for (const auto& source_pixel : samples) {
    bool mapped = false;
    for (const auto& tile : tiles) {
      Eigen::Vector2d tile_pixel;
      if (!source_pixel_to_tile_pixel(K, tile, source_pixel, &tile_pixel))
        continue;
      Eigen::Vector2d recovered_pixel;
      ASSERT_TRUE(tile_pixel_to_source_pixel(K, tile, tile_pixel, &recovered_pixel));
      EXPECT_NEAR(recovered_pixel.x(), source_pixel.x(), 0.05);
      EXPECT_NEAR(recovered_pixel.y(), source_pixel.y(), 0.05);
      mapped = true;
      break;
    }
    EXPECT_TRUE(mapped);
    recovered += mapped ? 1 : 0;
  }
  EXPECT_EQ(recovered, 4);

  const auto& center = tiles.front();
  EXPECT_NEAR((center.R_physical_to_virtual - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-12);
  const Eigen::Vector2d tile_center(center.cx, center.cy);
  Eigen::Vector2d source_center;
  ASSERT_TRUE(tile_pixel_to_source_pixel(K, center, tile_center, &source_center));
  EXPECT_NEAR(source_center.x(), K.cx, 0.05);
  EXPECT_NEAR(source_center.y(), K.cy, 0.05);
}

TEST(PinholeTiles, NonCenterTileRoundTripUsesRelativeRotation) {
  const Intrinsics K = make_fisheye();
  PinholeTileSpec spec;
  spec.tile_size = 320;
  std::vector<VirtualPinholeTile> tiles;
  ASSERT_TRUE(generate_pinhole_tiles(K, spec, &tiles, nullptr));
  ASSERT_GT(tiles.size(), 1u);

  bool checked_side = false;
  for (const auto& side : tiles) {
    if ((side.R_physical_to_virtual - Eigen::Matrix3d::Identity()).norm() < 1e-3)
      continue;
    for (int y = 0; y < side.height && !checked_side; y += 16) {
      for (int x = 0; x < side.width && !checked_side; x += 16) {
        const Eigen::Vector2d tile_pixel(static_cast<double>(x), static_cast<double>(y));
        Eigen::Vector2d source_pixel;
        if (!tile_pixel_to_source_pixel(K, side, tile_pixel, &source_pixel))
          continue;
        Eigen::Vector2d recovered;
        ASSERT_TRUE(source_pixel_to_tile_pixel(K, side, source_pixel, &recovered));
        EXPECT_NEAR(recovered.x(), tile_pixel.x(), 0.05);
        EXPECT_NEAR(recovered.y(), tile_pixel.y(), 0.05);
        checked_side = true;
      }
    }
    if (checked_side)
      break;
  }
  EXPECT_TRUE(checked_side);
}

TEST(PinholeTiles, TileObservationReprojectionStaysInPixelDomain) {
  const Intrinsics K = make_fisheye();
  PinholeTileSpec spec;
  spec.tile_size = 320;
  std::vector<VirtualPinholeTile> tiles;
  ASSERT_TRUE(generate_pinhole_tiles(K, spec, &tiles, nullptr));

  const Eigen::Vector3d point_physical(0.15, -0.08, 2.4);
  Eigen::Vector2d source_pixel;
  ASSERT_TRUE(project_camera_point(K, point_physical, &source_pixel));

  bool checked = false;
  for (const auto& tile : tiles) {
    Eigen::Vector2d from_point;
    if (!project_physical_point_to_tile(tile, point_physical, &from_point))
      continue;
    Eigen::Vector2d from_source;
    ASSERT_TRUE(source_pixel_to_tile_pixel(K, tile, source_pixel, &from_source));
    EXPECT_NEAR(from_point.x(), from_source.x(), 0.05);
    EXPECT_NEAR(from_point.y(), from_source.y(), 0.05);
    checked = true;
  }
  EXPECT_TRUE(checked);
}

TEST(PinholeTiles, InvalidFisheyePixelsDoNotEnterTiles) {
  Intrinsics K = make_fisheye();
  K.image_circle_cx = K.cx;
  K.image_circle_cy = K.cy;
  K.image_circle_radius = 80.0;
  PinholeTileSpec spec;
  spec.tile_size = 256;
  std::vector<VirtualPinholeTile> tiles;
  ASSERT_TRUE(generate_pinhole_tiles(K, spec, &tiles, nullptr));
  const Eigen::Vector2d outside(K.cx + 200.0, K.cy);
  EXPECT_FALSE(source_pixel_valid_for_tile(K, outside));
  Eigen::Vector2d tile_pixel;
  EXPECT_FALSE(source_pixel_to_tile_pixel(K, tiles.front(), outside, &tile_pixel));
}

TEST(PinholeTiles, RejectsNonFisheyeAndInvalidSpec) {
  Intrinsics brown;
  brown.fx = 800.0;
  brown.fy = 800.0;
  brown.cx = 400.0;
  brown.cy = 300.0;
  brown.width = 800;
  brown.height = 600;
  std::vector<VirtualPinholeTile> tiles;
  std::string reason;
  EXPECT_FALSE(generate_pinhole_tiles(brown, PinholeTileSpec{}, &tiles, &reason));

  PinholeTileSpec bad;
  bad.tile_fov_deg = 180.0;
  EXPECT_FALSE(generate_pinhole_tiles(make_fisheye(), bad, &tiles, &reason));
}

} // namespace insight::camera
