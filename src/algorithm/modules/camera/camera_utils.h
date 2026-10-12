/**
 * @file  camera_utils.h
 * @brief Camera projection utilities for Brown-Conrady and OpenCV fisheye.
 *
 * Uses algorithm-only Intrinsics (no database dependency). See camera_types.h.
 *
 * Brown distortion model (identical to Bentley ContextCapture perspective camera model):
 *   https://docs.bentley.com/LiveContent/web/ContextCapture%20Help-v17/en/GUID-2D452A8A-A4FE-450D-A0CA-9336DCF1238A.html
 *
 *   Inputs: normalised coordinates (u, v) = K⁻¹ * [px, py, 1]ᵀ,  r² = u² + v²
 *
 *   u_dist = (1 + k1·r² + k2·r⁴ + k3·r⁶)·u  +  2·p2·u·v + p1·(r² + 2·u²)
 *   v_dist = (1 + k1·r² + k2·r⁴ + k3·r⁶)·v  +  2·p1·u·v + p2·(r² + 2·v²)
 *
 * OpenCV fisheye uses theta-domain distortion:
 *   theta_d = theta (1 + k1 theta² + k2 theta⁴ + k3 theta⁶ + k4 theta⁸)
 * where theta = atan(sqrt(x²+y²)).
 *
 * Usage
 * ─────
 *   insight::camera::Intrinsics K = ...;
 *   insight::camera::undistort_point(K, u_px, v_px, &u_out, &v_out);
 *   insight::camera::undistort_points(K, u_in, v_in, u_out, v_out, n);
 */

#pragma once
#ifndef INSIGHT_CAMERA_UTILS_H
#define INSIGHT_CAMERA_UTILS_H

#include "camera_types.h"
#include <Eigen/Core>
#include <cmath>

namespace insight {
namespace camera {

/// Horizontal pixel difference on a periodic equirectangular image.
inline double horizontal_pixel_residual(const Intrinsics& K, double observed,
                                        double predicted) {
  const double delta = observed - predicted;
  return K.is_equirectangular() && K.width > 0
             ? std::remainder(delta, static_cast<double>(K.width))
             : delta;
}

/// Project a camera-frame 3D point into the original image pixel domain.
/// Returns false for non-finite input, z <= 0, invalid intrinsics, or an
/// out-of-domain fisheye projection.
bool project_camera_point(const Intrinsics& K, const Eigen::Vector3d& point_camera,
                          Eigen::Vector2d* pixel);

/// Same as project_camera_point, also returning derivatives with respect to
/// the camera-frame point and the fixed 10-parameter BA block.
bool project_camera_point_with_jacobian(
    const Intrinsics& K, const Eigen::Vector3d& point_camera, Eigen::Vector2d* pixel,
    Eigen::Matrix<double, 2, 3>* jac_point,
    Eigen::Matrix<double, 2, kCameraParameterCount>* jac_intrinsics = nullptr);

/// Project a normalized pinhole point (z=1) through the selected distortion
/// model. This is useful for reference tests and for Brown compatibility.
bool project_normalized_point(const Intrinsics& K, const Eigen::Vector2d& normalized,
                              Eigen::Vector2d* distorted_normalized);

/// OpenCV fisheye normalized projection without the intrinsic matrix.
bool apply_fisheye_distortion(double x, double y, const Intrinsics& K,
                              double* x_distorted, double* y_distorted);

/// Convert an original image pixel to a unit camera bearing. For fisheye this
/// numerically inverts theta_d; the returned vector is not used as a
/// replacement for pixel-domain residuals.
bool pixel_to_bearing(const Intrinsics& K, const Eigen::Vector2d& pixel,
                      Eigen::Vector3d* bearing, int max_iterations = 20,
                      double tolerance = 1e-12);

/// Map an original image pixel into the explicitly defined virtual-pinhole
/// normalized plane of this camera.  Brown pixels are undistorted with the
/// Brown model; fisheye pixels are inverted with the OpenCV theta model.
///
/// The returned coordinates are `(bearing.x / bearing.z,
/// bearing.y / bearing.z)`.  They are intended only for a calibrated
/// projective-geometry stage (for example an ordinary F estimate); they are
/// not a replacement for original-pixel residuals.
bool pixel_to_virtual_pinhole(const Intrinsics& K, const Eigen::Vector2d& pixel,
                              Eigen::Vector2d* normalized,
                              int max_iterations = 20,
                              double tolerance = 1e-12);

/// Project a unit or non-unit camera bearing to an original image pixel.
bool bearing_to_pixel(const Intrinsics& K, const Eigen::Vector3d& bearing,
                      Eigen::Vector2d* pixel);

/// Check that the OpenCV fisheye radial mapping is finite and strictly
/// monotonic over [0, theta_max]. theta_max defaults to the visible
/// positive-z hemisphere.
bool is_valid_fisheye_domain(const Intrinsics& K,
                             double theta_max = 1.5707963267948966 - 1e-9,
                             int samples = 512);

/// Check whether a pixel can be inverse-mapped to a positive-z bearing.
bool is_pixel_in_valid_domain(const Intrinsics& K, const Eigen::Vector2d& pixel);

// ─────────────────────────────────────────────────────────────────────────────
// Forward distortion: normalised → distorted normalised
// ─────────────────────────────────────────────────────────────────────────────

void apply_distortion(double u_n, double v_n, const Intrinsics& K,
                      double* u_d, double* v_d);

// ─────────────────────────────────────────────────────────────────────────────
// Undistortion: distorted pixel → undistorted pixel (single / batch)
//
// Iterates in pixel space until |du|,|dv| < tol_px (default 1e-3 px).
// Typical convergence in 5–15 iterations; max_iter=100 is a safety cap only.
// ─────────────────────────────────────────────────────────────────────────────

void undistort_point(const Intrinsics& K, double u_px_in, double v_px_in,
                     double* u_px_out, double* v_px_out);

void undistort_points(const Intrinsics& K,
                      const float* u_in, const float* v_in,
                      float* u_out, float* v_out, int n);

}  // namespace camera
}  // namespace insight

#endif  // INSIGHT_CAMERA_UTILS_H
