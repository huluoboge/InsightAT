/**
 * @file  pinhole_tiles.h
 * @brief Overlapping virtual pinhole tiles for fisheye / ultra-wide downstream export.
 *
 * Tiles share the physical camera centre.  Each tile has a known relative
 * rotation from the physical camera frame into the virtual PINHOLE frame.
 * Residual checks stay in pixel space.  This is not an SfM internal model.
 */

#pragma once
#ifndef INSIGHT_CAMERA_PINHOLE_TILES_H
#define INSIGHT_CAMERA_PINHOLE_TILES_H

#include "camera_types.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace insight {
namespace camera {

struct PinholeTileSpec {
  double tile_fov_deg = 90.0;
  double overlap = 0.2;
  /// Square tile size in pixels.  `<= 0` uses min(width, height) of the source camera.
  int tile_size = 0;
};

struct VirtualPinholeTile {
  int tile_index = 0;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  /// Maps a physical-camera ray into the virtual PINHOLE camera frame.
  Eigen::Matrix3d R_physical_to_virtual = Eigen::Matrix3d::Identity();
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  int width = 0;
  int height = 0;
};

/// Build a coverage set of overlapping virtual pinhole cameras for one fisheye.
bool generate_pinhole_tiles(const Intrinsics& K, const PinholeTileSpec& spec,
                            std::vector<VirtualPinholeTile>* tiles, std::string* reason = nullptr);

/// Map a virtual-tile pixel back to an original fisheye pixel.
bool tile_pixel_to_source_pixel(const Intrinsics& source, const VirtualPinholeTile& tile,
                                const Eigen::Vector2d& tile_pixel, Eigen::Vector2d* source_pixel);

/// Map an original fisheye pixel into a virtual tile.  Fails when the ray is
/// outside the tile, behind the virtual camera, or invalid in the source domain.
bool source_pixel_to_tile_pixel(const Intrinsics& source, const VirtualPinholeTile& tile,
                                const Eigen::Vector2d& source_pixel, Eigen::Vector2d* tile_pixel);

/// Project a physical-camera 3D point into a virtual tile.  Requires positive
/// virtual depth.  Points that fall outside the tile rectangle fail.
bool project_physical_point_to_tile(const VirtualPinholeTile& tile,
                                    const Eigen::Vector3d& point_physical,
                                    Eigen::Vector2d* tile_pixel);

/// True when a source pixel is inside the image, optional imaging circle, and
/// invertible fisheye domain.
bool source_pixel_valid_for_tile(const Intrinsics& source, const Eigen::Vector2d& source_pixel);

} // namespace camera
} // namespace insight

#endif // INSIGHT_CAMERA_PINHOLE_TILES_H
