/**
 * @file  observation_depth.h
 * @brief Per-observation cheirality: Brown uses camera z, fisheye/pano use ray depth.
 */

#pragma once

#include "../camera/camera_utils.h"

#include <Eigen/Core>

namespace insight {
namespace sfm {

inline constexpr double kObservationDepthEpsilon = 1e-9;

/// Signed depth of `X` as seen by this observation.
/// Brown keeps camera-frame z. Fisheye and equirectangular use the signed
/// distance along the back-projected observation ray, so z may be negative.
inline bool observation_signed_depth(const camera::Intrinsics& K, const Eigen::Matrix3d& R,
                                     const Eigen::Vector3d& C, const Eigen::Vector3d& X, double u,
                                     double v, double* depth_out) {
  if (!depth_out || !X.allFinite() || !C.allFinite() || !R.allFinite())
    return false;
  if (K.is_fisheye() || K.is_equirectangular()) {
    Eigen::Vector3d bearing;
    if (!camera::pixel_to_bearing(K, Eigen::Vector2d(u, v), &bearing) || !bearing.allFinite())
      return false;
    const Eigen::Vector3d world_ray = R.transpose() * bearing;
    const double norm = world_ray.norm();
    if (!std::isfinite(norm) || norm <= kObservationDepthEpsilon)
      return false;
    *depth_out = (X - C).dot(world_ray / norm);
    return std::isfinite(*depth_out);
  }
  *depth_out = (R * (X - C)).z();
  return std::isfinite(*depth_out);
}

/// True when the 3D point lies in front of this observation.
/// Fisheye requires the point direction to agree with the observation ray and
/// the ray depth to be positive. Camera-frame z is not used.
inline bool observation_in_front(const camera::Intrinsics& K, const Eigen::Matrix3d& R,
                                 const Eigen::Vector3d& C, const Eigen::Vector3d& X, double u,
                                 double v) {
  double depth = 0.0;
  if (!observation_signed_depth(K, R, C, X, u, v, &depth))
    return false;
  return depth > kObservationDepthEpsilon;
}

} // namespace sfm
} // namespace insight
