#include "pinhole_tiles.h"

#include "camera_utils.h"

#include <algorithm>
#include <cmath>

namespace insight {
namespace camera {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

bool fail(std::string* reason, const std::string& text) {
  if (reason)
    *reason = text;
  return false;
}

Eigen::Matrix3d rotation_from_look(const Eigen::Vector3d& look) {
  Eigen::Vector3d z = look.normalized();
  Eigen::Vector3d down(0.0, 1.0, 0.0);
  if (std::abs(z.dot(down)) > 0.95)
    down = Eigen::Vector3d(1.0, 0.0, 0.0);
  Eigen::Vector3d x = down.cross(z);
  if (x.norm() < 1e-12)
    x = Eigen::Vector3d(1.0, 0.0, 0.0);
  x.normalize();
  Eigen::Vector3d y = z.cross(x).normalized();
  Eigen::Matrix3d R;
  R.row(0) = x.transpose();
  R.row(1) = y.transpose();
  R.row(2) = z.transpose();
  return R;
}

Eigen::Vector3d look_from_yaw_pitch(double yaw_rad, double pitch_rad) {
  const Eigen::AngleAxisd yaw(yaw_rad, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd pitch(pitch_rad, Eigen::Vector3d::UnitX());
  return (yaw * pitch * Eigen::Vector3d(0.0, 0.0, 1.0)).normalized();
}

double coverage_theta_max(const Intrinsics& K) {
  double theta_max = fisheye_effective_theta_max(K);
  if (K.fov_deg > 0.0)
    theta_max = std::min(theta_max, 0.5 * K.fov_deg * kDegToRad);
  return theta_max;
}

int resolved_tile_size(const Intrinsics& K, const PinholeTileSpec& spec) {
  if (spec.tile_size > 0)
    return spec.tile_size;
  if (K.width > 0 && K.height > 0)
    return std::min(K.width, K.height);
  return 1024;
}

bool tile_contains(const VirtualPinholeTile& tile, const Eigen::Vector2d& pixel) {
  constexpr double kEdgeEps = 1e-6;
  return pixel.x() >= -kEdgeEps && pixel.y() >= -kEdgeEps &&
         pixel.x() < static_cast<double>(tile.width) + kEdgeEps &&
         pixel.y() < static_cast<double>(tile.height) + kEdgeEps;
}

bool tile_sees_source(const Intrinsics& K, const VirtualPinholeTile& tile) {
  const int step = std::max(1, tile.width / 16);
  for (int y = 0; y < tile.height; y += step) {
    for (int x = 0; x < tile.width; x += step) {
      Eigen::Vector2d source_pixel;
      if (tile_pixel_to_source_pixel(K, tile, Eigen::Vector2d(x, y), &source_pixel))
        return true;
    }
  }
  Eigen::Vector2d source_pixel;
  return tile_pixel_to_source_pixel(K, tile, Eigen::Vector2d(tile.cx, tile.cy), &source_pixel);
}

} // namespace

bool source_pixel_valid_for_tile(const Intrinsics& source, const Eigen::Vector2d& source_pixel) {
  if (!source.is_fisheye() || !source_pixel.allFinite())
    return false;
  if (source.width > 0 && source.height > 0 &&
      (source_pixel.x() < 0.0 || source_pixel.y() < 0.0 ||
       source_pixel.x() >= static_cast<double>(source.width) ||
       source_pixel.y() >= static_cast<double>(source.height)))
    return false;
  if (source.has_image_circle()) {
    const double dx = source_pixel.x() - source.image_circle_cx;
    const double dy = source_pixel.y() - source.image_circle_cy;
    if (std::hypot(dx, dy) > source.image_circle_radius)
      return false;
  }
  return is_pixel_in_valid_domain(source, source_pixel);
}

bool generate_pinhole_tiles(const Intrinsics& K, const PinholeTileSpec& spec,
                            std::vector<VirtualPinholeTile>* tiles, std::string* reason) {
  if (!tiles)
    return fail(reason, "tile output is null");
  tiles->clear();
  if (!K.is_fisheye() || !K.is_valid())
    return fail(reason, "pinhole tiles require a valid OpenCV fisheye camera");
  if (!(spec.tile_fov_deg > 1.0 && spec.tile_fov_deg < 170.0))
    return fail(reason, "tile FOV must be in (1, 170) degrees");
  if (!(spec.overlap >= 0.0 && spec.overlap < 0.95))
    return fail(reason, "tile overlap must be in [0, 0.95)");

  const int tile_size = resolved_tile_size(K, spec);
  if (tile_size < 16)
    return fail(reason, "tile size is too small");

  const double fov_rad = spec.tile_fov_deg * kDegToRad;
  const double half = 0.5 * fov_rad;
  const double step = fov_rad * (1.0 - spec.overlap);
  const double max_theta = coverage_theta_max(K);
  const double focal = (0.5 * static_cast<double>(tile_size)) / std::tan(half);
  const double principal = 0.5 * static_cast<double>(tile_size - 1);

  auto append_tile = [&](double yaw_deg, double pitch_deg) {
    VirtualPinholeTile tile;
    tile.tile_index = static_cast<int>(tiles->size());
    tile.yaw_deg = yaw_deg;
    tile.pitch_deg = pitch_deg;
    tile.R_physical_to_virtual =
        rotation_from_look(look_from_yaw_pitch(yaw_deg * kDegToRad, pitch_deg * kDegToRad));
    tile.fx = focal;
    tile.fy = focal;
    tile.cx = principal;
    tile.cy = principal;
    tile.width = tile_size;
    tile.height = tile_size;
    tiles->push_back(tile);
  };

  append_tile(0.0, 0.0);
  for (double pitch = step; pitch - half < max_theta - 1e-9; pitch += step) {
    const double ring = 2.0 * kPi * std::max(std::sin(pitch), 0.20);
    const int n_yaw = std::max(4, static_cast<int>(std::ceil(ring / step)));
    for (int i = 0; i < n_yaw; ++i) {
      const double yaw = (360.0 * static_cast<double>(i)) / static_cast<double>(n_yaw);
      append_tile(yaw, pitch / kDegToRad);
    }
  }

  std::vector<VirtualPinholeTile> kept;
  kept.reserve(tiles->size());
  for (auto& tile : *tiles) {
    if (!tile_sees_source(K, tile))
      continue;
    tile.tile_index = static_cast<int>(kept.size());
    kept.push_back(tile);
  }
  *tiles = std::move(kept);
  if (tiles->empty())
    return fail(reason, "no virtual pinhole tile sees a valid source pixel");
  if (reason)
    reason->clear();
  return true;
}

bool tile_pixel_to_source_pixel(const Intrinsics& source, const VirtualPinholeTile& tile,
                                const Eigen::Vector2d& tile_pixel, Eigen::Vector2d* source_pixel) {
  if (!source_pixel || tile.fx <= 0.0 || tile.fy <= 0.0)
    return false;
  const Eigen::Vector3d bearing_virtual((tile_pixel.x() - tile.cx) / tile.fx,
                                        (tile_pixel.y() - tile.cy) / tile.fy, 1.0);
  const Eigen::Vector3d bearing_physical = tile.R_physical_to_virtual.transpose() * bearing_virtual;
  if (!project_camera_point(source, bearing_physical, source_pixel))
    return false;
  return source_pixel_valid_for_tile(source, *source_pixel);
}

bool source_pixel_to_tile_pixel(const Intrinsics& source, const VirtualPinholeTile& tile,
                                const Eigen::Vector2d& source_pixel, Eigen::Vector2d* tile_pixel) {
  if (!tile_pixel || !source_pixel_valid_for_tile(source, source_pixel))
    return false;
  Eigen::Vector3d bearing_physical;
  if (!pixel_to_bearing(source, source_pixel, &bearing_physical))
    return false;
  return project_physical_point_to_tile(tile, bearing_physical, tile_pixel);
}

bool project_physical_point_to_tile(const VirtualPinholeTile& tile,
                                    const Eigen::Vector3d& point_physical,
                                    Eigen::Vector2d* tile_pixel) {
  if (!tile_pixel || !point_physical.allFinite() || tile.fx <= 0.0 || tile.fy <= 0.0)
    return false;
  const Eigen::Vector3d point_virtual = tile.R_physical_to_virtual * point_physical;
  if (point_virtual.z() <= 1e-12)
    return false;
  (*tile_pixel).x() = tile.fx * (point_virtual.x() / point_virtual.z()) + tile.cx;
  (*tile_pixel).y() = tile.fy * (point_virtual.y() / point_virtual.z()) + tile.cy;
  return tile_pixel->allFinite() && tile_contains(tile, *tile_pixel);
}

} // namespace camera
} // namespace insight
