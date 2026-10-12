/**
 * @file equirectangular_camera.h
 * @brief Full-sphere equirectangular pixel/bearing conversion.
 *
 * Camera coordinates follow the existing convention: +x right, +y down,
 * +z forward. The optical axis is at the image centre. Pixels are addressed
 * by their integer-valued centres. The horizontal image seam is periodic.
 */
#pragma once

#include <Eigen/Core>

#include <cmath>
#include <limits>

namespace insight::camera {

constexpr double kEquirectangularPi = 3.14159265358979323846;

inline bool equirectangular_pixel_to_bearing(int width, int height,
                                             const Eigen::Vector2d& pixel,
                                             Eigen::Vector3d* bearing) {
  if (!bearing || width <= 0 || height <= 0 || !pixel.allFinite() ||
      pixel.x() < 0.0 || pixel.x() >= width ||
      pixel.y() < 0.0 || pixel.y() >= height)
    return false;

  const double longitude = 2.0 * kEquirectangularPi *
                           ((pixel.x() + 0.5) / width - 0.5);
  const double latitude = kEquirectangularPi *
                          (0.5 - (pixel.y() + 0.5) / height);
  const double cos_latitude = std::cos(latitude);
  *bearing = Eigen::Vector3d(cos_latitude * std::sin(longitude),
                             -std::sin(latitude),
                             cos_latitude * std::cos(longitude));
  return bearing->allFinite();
}

inline bool equirectangular_bearing_to_pixel(int width, int height,
                                             const Eigen::Vector3d& bearing,
                                             Eigen::Vector2d* pixel) {
  if (!pixel || width <= 0 || height <= 0 || !bearing.allFinite())
    return false;
  const double norm = bearing.norm();
  if (!std::isfinite(norm) || norm <= 0.0)
    return false;
  const Eigen::Vector3d ray = bearing / norm;
  const double horizontal_norm = std::hypot(ray.x(), ray.z());
  // Longitude is undefined at either pole. These pixels can be observed,
  // but their longitude cannot support a stable two-dimensional residual.
  if (horizontal_norm <= 1e-12)
    return false;
  const double longitude = std::atan2(ray.x(), ray.z());
  const double latitude = std::atan2(-ray.y(), horizontal_norm);
  double u = width * (longitude / (2.0 * kEquirectangularPi) + 0.5) - 0.5;
  u = std::fmod(u + 0.5 + width, static_cast<double>(width)) - 0.5;
  if (u < 0.0)
    u += width;
  const double v = height * (0.5 - latitude / kEquirectangularPi) - 0.5;
  *pixel = Eigen::Vector2d(u, v);
  return pixel->allFinite();
}

/// Project a camera-frame point and return the local pixel derivative.
/// The Jacobian is valid away from the poles and from the horizontal seam;
/// the caller must use a wrapped horizontal residual across that seam.
inline bool equirectangular_project_point_with_jacobian(
    int width, int height, const Eigen::Vector3d& point,
    Eigen::Vector2d* pixel, Eigen::Matrix<double, 2, 3>* jac_point) {
  if (!equirectangular_bearing_to_pixel(width, height, point, pixel))
    return false;
  if (!jac_point)
    return true;
  const double x = point.x();
  const double y = point.y();
  const double z = point.z();
  const double horizontal_sq = x * x + z * z;
  const double horizontal = std::sqrt(horizontal_sq);
  const double norm_sq = horizontal_sq + y * y;
  if (horizontal <= 1e-12 || !std::isfinite(norm_sq) || norm_sq <= 0.0)
    return false;
  const double longitude_scale = width / (2.0 * kEquirectangularPi);
  const double latitude_scale = height / kEquirectangularPi;
  (*jac_point)(0, 0) = longitude_scale * z / horizontal_sq;
  (*jac_point)(0, 1) = 0.0;
  (*jac_point)(0, 2) = -longitude_scale * x / horizontal_sq;
  (*jac_point)(1, 0) = -latitude_scale * y * x /
                       (horizontal * norm_sq);
  (*jac_point)(1, 1) = latitude_scale * horizontal / norm_sq;
  (*jac_point)(1, 2) = -latitude_scale * y * z /
                       (horizontal * norm_sq);
  return jac_point->allFinite();
}

/// Shortest signed horizontal pixel difference, accounting for the seam.
inline double equirectangular_horizontal_delta(double u1, double u2,
                                               int width) {
  if (width <= 0 || !std::isfinite(u1) || !std::isfinite(u2))
    return std::numeric_limits<double>::quiet_NaN();
  return std::remainder(u1 - u2, static_cast<double>(width));
}

}  // namespace insight::camera
