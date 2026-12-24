/**
 * @file  camera_types.h
 * @brief Minimal camera intrinsics for algorithm layer (no database dependency).
 *
 * Database stores full CameraModel (UI/export); algorithms use this struct only.
 * Align with JSON / Bentley 5-parameter model: k1, k2, k3, p1, p2.
 *
 * Reference: Bentley ContextCapture perspective camera model.
 */

#pragma once
#ifndef INSIGHT_CAMERA_TYPES_H
#define INSIGHT_CAMERA_TYPES_H

#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace insight {
namespace camera {

/// Algorithm-level camera models. Pinhole is represented by Brown with all
/// distortion coefficients fixed to zero; it is intentionally not a third
/// projection branch.
enum class CameraModelType : uint8_t {
  kBrownConrady = 0,
  kOpenCVFisheye = 1,
  kEquirectangular = 2,
};

inline bool is_fisheye(CameraModelType model) { return model == CameraModelType::kOpenCVFisheye; }

inline bool is_equirectangular(CameraModelType model) {
  return model == CameraModelType::kEquirectangular;
}

inline const char* camera_model_name(CameraModelType model) {
  if (is_equirectangular(model))
    return "equirectangular";
  return is_fisheye(model) ? "opencv_fisheye" : "brown";
}

inline bool camera_model_from_string(const std::string& name, CameraModelType* model) {
  if (!model)
    return false;
  if (name == "brown" || name == "pinhole" || name == "brown_conrady") {
    *model = CameraModelType::kBrownConrady;
    return true;
  }
  if (name == "opencv_fisheye" || name == "fisheye") {
    *model = CameraModelType::kOpenCVFisheye;
    return true;
  }
  if (name == "equirectangular" || name == "spherical") {
    *model = CameraModelType::kEquirectangular;
    return true;
  }
  return false;
}

/// Fixed continuous BA layout shared by Brown and OpenCV fisheye.
///
/// The model-specific active mask decides which entries are meaningful:
/// Brown uses k1..k3,p1,p2 and fixes k4; fisheye uses k1..k4 and fixes p1,p2.
enum CameraParameterIndex : int {
  kFx = 0,
  kSigma = 1, ///< fy / fx
  kCx = 2,
  kCy = 3,
  kK1 = 4,
  kK2 = 5,
  kK3 = 6,
  kP1 = 7,
  kP2 = 8,
  kK4 = 9,
  kCameraParameterCount = 10,
};

enum class IntrinsicsSource : uint8_t {
  kDefault = 0,
  kUser = 1,
  kExif = 2,
  kEstimated = 3,
  kImported = 4,
};

inline const char* intrinsics_source_name(IntrinsicsSource source) {
  switch (source) {
  case IntrinsicsSource::kUser:
    return "user";
  case IntrinsicsSource::kExif:
    return "exif";
  case IntrinsicsSource::kEstimated:
    return "estimated";
  case IntrinsicsSource::kImported:
    return "imported";
  case IntrinsicsSource::kDefault:
  default:
    return "default";
  }
}

inline bool intrinsics_source_from_string(const std::string& name, IntrinsicsSource* source) {
  if (!source)
    return false;
  if (name == "default")
    *source = IntrinsicsSource::kDefault;
  else if (name == "user")
    *source = IntrinsicsSource::kUser;
  else if (name == "exif")
    *source = IntrinsicsSource::kExif;
  else if (name == "estimated")
    *source = IntrinsicsSource::kEstimated;
  else if (name == "imported")
    *source = IntrinsicsSource::kImported;
  else
    return false;
  return true;
}

/**
 * Convergence delta between two Intrinsics snapshots, with heterogeneous fields
 * decomposed into three independently-thresholded groups.
 *
 *  focal_rel  = (|Δfx|/fx + |Δfy|/fy) / 2   — dimensionless relative focal change
 *  pp_px      = |Δcx| + |Δcy|               — principal-point shift in pixels
 *  distortion = |Δk1|+|Δk2|+|Δk3|+|Δk4|+|Δp1|+|Δp2| — dimensionless distortion delta
 */
struct IntrinsicsDelta {
  double focal_rel = 0.0;
  double pp_px = 0.0;
  double distortion = 0.0;

  /// Returns true when every component is below its respective threshold.
  bool stable(double thr_focal, double thr_pp, double thr_dist) const {
    return focal_rel < thr_focal && pp_px < thr_pp && distortion < thr_dist;
  }
};

/**
 * Minimal intrinsics for distortion/undistortion and PnP/BA.
 *
 * No dependency on database. Call sites (tools, UI) fill this from
 * JSON or from database::CameraModel when crossing the boundary.
 */
struct Intrinsics {
  CameraModelType model = CameraModelType::kBrownConrady;
  IntrinsicsSource source = IntrinsicsSource::kDefault;
  bool allow_refinement = false;

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  /// Image size in pixels (from EXIF / project export). Used for absolute 2D coverage (e.g.
  /// VisibilityPyramid in resection ordering). When zero, algorithms may infer size from cx/cy.
  int width = 0;
  int height = 0;
  double k1 = 0.0, k2 = 0.0, k3 = 0.0, k4 = 0.0;
  /// Maximum invertible fisheye incidence angle in radians.  Values `<= 0`
  /// mean the default front hemisphere `π/2 − 1e-9`.  Values above `π/2` are
  /// allowed when the theta mapping stays strictly monotonic.
  double theta_max = 0.0;
  /// Optional fisheye field of view in degrees.  `<= 0` means unset.
  double fov_deg = 0.0;
  /// Optional imaging-circle center and radius in pixels.  Radius `<= 0` means unset.
  double image_circle_cx = 0.0;
  double image_circle_cy = 0.0;
  double image_circle_radius = 0.0;
  /// Tangential coeffs: Bentley / ContextCapture order (camera_utils.h). COLMAP export uses
  /// OpenCV tangential order (swap): written OpenCV p1 = p2 here, OpenCV p2 = p1 here.
  /// Radial k3: COLMAP ``OPENCV`` has no k3 — use ``FULL_OPENCV`` in exporters when k3 ≠ 0.
  double p1 = 0.0, p2 = 0.0;

  bool has_image_size() const { return width > 0 && height > 0; }
  bool has_image_circle() const { return image_circle_radius > 0.0; }

  bool has_distortion() const {
    return k1 != 0.0 || k2 != 0.0 || k3 != 0.0 || k4 != 0.0 || p1 != 0.0 || p2 != 0.0;
  }

  bool is_fisheye() const { return camera::is_fisheye(model); }
  bool is_equirectangular() const { return camera::is_equirectangular(model); }

  bool is_finite() const {
    return std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) && std::isfinite(cy) &&
           std::isfinite(k1) && std::isfinite(k2) && std::isfinite(k3) && std::isfinite(k4) &&
           std::isfinite(p1) && std::isfinite(p2) && std::isfinite(theta_max) &&
           std::isfinite(fov_deg) && std::isfinite(image_circle_cx) &&
           std::isfinite(image_circle_cy) && std::isfinite(image_circle_radius);
  }

  bool is_valid() const {
    if (is_equirectangular())
      return has_image_size() && std::abs(width - 2 * height) <= 1 && is_finite() &&
             !has_distortion();
    return is_finite() && fx > 0.0 && fy > 0.0 &&
           (model == CameraModelType::kBrownConrady || model == CameraModelType::kOpenCVFisheye);
  }

  /// Compute heterogeneous convergence delta against a previous snapshot.
  IntrinsicsDelta delta(const Intrinsics& prev) const {
    IntrinsicsDelta d;
    double rf = 0.0;
    if (prev.fx > 0.0)
      rf += std::abs(fx - prev.fx) / prev.fx;
    if (prev.fy > 0.0)
      rf += std::abs(fy - prev.fy) / prev.fy;
    d.focal_rel = rf * 0.5;
    d.pp_px = std::abs(cx - prev.cx) + std::abs(cy - prev.cy);
    d.distortion = std::abs(k1 - prev.k1) + std::abs(k2 - prev.k2) + std::abs(k3 - prev.k3) +
                   std::abs(k4 - prev.k4) + std::abs(p1 - prev.p1) + std::abs(p2 - prev.p2);
    return d;
  }

  std::array<double, kCameraParameterCount> ba_parameters() const {
    return {fx, fx != 0.0 ? fy / fx : 1.0, cx, cy, k1, k2, k3, p1, p2, k4};
  }

  void set_from_ba_parameters(const std::array<double, kCameraParameterCount>& params) {
    fx = params[kFx];
    fy = params[kSigma] * params[kFx];
    cx = params[kCx];
    cy = params[kCy];
    k1 = params[kK1];
    k2 = params[kK2];
    k3 = params[kK3];
    p1 = params[kP1];
    p2 = params[kP2];
    k4 = params[kK4];
  }

  /// Build camera matrix K
  Eigen::Matrix3d K() const {
    Eigen::Matrix3d m;
    m << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0;
    return m;
  }
  /// Build K⁻¹ exactly
  Eigen::Matrix3d Kinv() const {
    Eigen::Matrix3d m;
    m << 1.0 / fx, 0.0, -cx / fx, 0.0, 1.0 / fy, -cy / fy, 0.0, 0.0, 1.0;
    return m;
  }
};

} // namespace camera
} // namespace insight

#endif // INSIGHT_CAMERA_TYPES_H
