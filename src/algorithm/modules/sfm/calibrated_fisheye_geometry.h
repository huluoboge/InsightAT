/**
 * @file  calibrated_fisheye_geometry.h
 * @brief Camera-aware two-view geometry for OpenCV fisheye edges with user initials.
 *
 * Residuals stay in the original pixel domain.  Invalid rays are excluded from
 * the RANSAC sample.  Pixel-domain F is not an admission condition.
 */
#pragma once

#include "../camera/camera_types.h"

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace insight {
namespace sfm {

/// True when a fisheye camera has explicit user/imported initials, a valid
/// invertible domain, and a principal point that can be unprojected.
bool fisheye_user_intrinsics_ready(const camera::Intrinsics& K, std::string* reason = nullptr);

/// Default isat_sfm / incremental SfM camera contract for this round.
/// All-fisheye projects require ready user initials. Brown+fisheye is allowed
/// and routed per edge. Panorama mixed with a center camera still fails.
/// Brown-only and all-equirectangular stay allowed.
bool check_default_sfm_camera_contract(const std::vector<camera::Intrinsics>& cameras,
                                       bool* has_fisheye = nullptr,
                                       bool* has_equirectangular = nullptr,
                                       std::string* reason = nullptr, bool* has_brown = nullptr);

/// True when a camera can enter model-geometry E. Fisheye ends need checked
/// user/imported initials. Brown ends need a usable calibration.
bool model_geometry_camera_ready(const camera::Intrinsics& K, std::string* reason = nullptr);

/// Original-pixel Sampson mask for a calibrated essential matrix.
std::vector<uint8_t> compute_calibrated_e_mask(const float E[9], const std::vector<float>& coords,
                                               int num_matches, const camera::Intrinsics& K1,
                                               const camera::Intrinsics& K2, float threshold_px);

struct CalibratedFisheyeRelativePose {
  bool ok = false;
  Eigen::Matrix3d E = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  std::vector<uint8_t> inlier_mask;
  int num_inliers = 0;
  int num_valid_rays = 0;
};

/// Estimate E / relative pose on a fisheye or Brown/fisheye pair.
/// Residuals stay in each camera's original pixels. Returns false without an
/// official mask when a fisheye end is missing initials or estimation fails.
bool estimate_calibrated_model_relative_pose(const std::vector<float>& coords, int num_matches,
                                             const camera::Intrinsics& K1,
                                             const camera::Intrinsics& K2, float thresh_px,
                                             int ransac_iter, CalibratedFisheyeRelativePose* out);

/// Estimate E / relative pose on a fisheye pair using user initials.
/// Returns false without an official mask when initials are missing or
/// estimation fails.
bool estimate_calibrated_fisheye_relative_pose(const std::vector<float>& coords, int num_matches,
                                               const camera::Intrinsics& K1,
                                               const camera::Intrinsics& K2, float thresh_px,
                                               int ransac_iter, CalibratedFisheyeRelativePose* out);

/// Tracks helper: fisheye and calibrated edges consume only the E mask.
/// Default Brown edges prefer F and fall back to E when F is absent.
const uint8_t* select_official_track_inlier_mask(bool require_model_geometry, const uint8_t* e_mask,
                                                 size_t e_size, const uint8_t* f_mask,
                                                 size_t f_size, size_t* mask_size);

} // namespace sfm
} // namespace insight
