#include "track_mode.h"
#include "calibrated_fisheye_geometry.h"

#include "../camera/camera_utils.h"

#include <PoseLib/robust.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace insight {
namespace sfm {
namespace {

poselib::Camera poselib_camera_from_intrinsics(const camera::Intrinsics& K) {
  if (K.is_fisheye()) {
    return poselib::Camera(poselib::CameraModelId::OPENCV_FISHEYE,
                           {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.k3, K.k4}, K.width, K.height);
  }
  if (K.has_distortion()) {
    return poselib::Camera(poselib::CameraModelId::OPENCV,
                           {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p2, K.p1}, K.width, K.height);
  }
  return poselib::Camera(poselib::CameraModelId::PINHOLE, {K.fx, K.fy, K.cx, K.cy}, K.width,
                         K.height);
}

Eigen::Matrix3d skew_symmetric(const Eigen::Vector3d& t) {
  Eigen::Matrix3d S;
  S << 0.0, -t.z(), t.y(), t.z(), 0.0, -t.x(), -t.y(), t.x(), 0.0;
  return S;
}

bool mask_has_inlier(const uint8_t* mask, size_t size) {
  if (!mask || size == 0)
    return false;
  return std::any_of(mask, mask + size, [](uint8_t value) { return value != 0; });
}

} // namespace

bool fisheye_user_intrinsics_ready(const camera::Intrinsics& K, std::string* reason) {
  auto fail = [&](const char* text) {
    if (reason)
      *reason = text;
    return false;
  };
  if (!K.is_fisheye())
    return fail("camera is not OpenCV fisheye");
  if (K.source != camera::IntrinsicsSource::kUser &&
      K.source != camera::IntrinsicsSource::kImported)
    return fail("fisheye geometry requires user or imported initials");
  if (!K.is_valid())
    return fail("fisheye initials are incomplete or non-positive");
  if (K.p1 != 0.0 || K.p2 != 0.0)
    return fail("OpenCV fisheye must not carry tangential distortion");
  if (!camera::is_valid_fisheye_domain(K))
    return fail("fisheye theta mapping is not invertible on the valid domain");
  Eigen::Vector3d bearing;
  if (!camera::pixel_to_bearing(K, Eigen::Vector2d(K.cx, K.cy), &bearing))
    return fail("principal point cannot be unprojected");
  if (reason)
    reason->clear();
  return true;
}

bool model_geometry_camera_ready(const camera::Intrinsics& K, std::string* reason) {
  if (K.is_fisheye())
    return fisheye_user_intrinsics_ready(K, reason);
  if (!K.is_valid()) {
    if (reason)
      *reason = "camera initials are incomplete or non-positive";
    return false;
  }
  if (reason)
    reason->clear();
  return true;
}

bool check_default_sfm_camera_contract(const std::vector<camera::Intrinsics>& cameras,
                                       bool* has_fisheye, bool* has_equirectangular,
                                       std::string* reason, bool* has_brown) {
  bool any_fisheye = false;
  bool any_brown = false;
  bool any_equirect = false;
  for (const auto& K : cameras) {
    if (K.is_fisheye())
      any_fisheye = true;
    else if (K.is_equirectangular())
      any_equirect = true;
    else
      any_brown = true;
  }
  if (has_fisheye)
    *has_fisheye = any_fisheye;
  if (has_equirectangular)
    *has_equirectangular = any_equirect;
  if (has_brown)
    *has_brown = any_brown;

  auto fail = [&](const std::string& text) {
    if (reason)
      *reason = text;
    return false;
  };
  if (any_equirect && (any_fisheye || any_brown))
    return fail("panorama and center cameras cannot share one default project");
  if (any_fisheye && !any_brown) {
    for (size_t i = 0; i < cameras.size(); ++i) {
      std::string why;
      if (!fisheye_user_intrinsics_ready(cameras[i], &why))
        return fail("fisheye camera " + std::to_string(i) +
                    " is missing usable user initials: " + why);
    }
  }
  if (reason)
    reason->clear();
  return true;
}

std::vector<uint8_t> compute_calibrated_e_mask(const float E[9], const std::vector<float>& coords,
                                               int num_matches, const camera::Intrinsics& K1,
                                               const camera::Intrinsics& K2, float threshold_px) {
  std::vector<uint8_t> mask(static_cast<size_t>(std::max(0, num_matches)), 0);
  if (!E || num_matches <= 0 || static_cast<int>(coords.size()) < num_matches * 4)
    return mask;

  constexpr double h = 0.25;
  Eigen::Matrix3d E_matrix;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      E_matrix(r, c) = E[r * 3 + c];

  for (int i = 0; i < num_matches; ++i) {
    const size_t b = static_cast<size_t>(i) * 4u;
    const double u1 = coords[b + 0];
    const double v1 = coords[b + 1];
    const double u2 = coords[b + 2];
    const double v2 = coords[b + 3];
    auto residual_at = [&](double q1, double r1, double q2, double r2) {
      Eigen::Vector3d b1, b2;
      if (!camera::pixel_to_bearing(K1, Eigen::Vector2d(q1, r1), &b1) ||
          !camera::pixel_to_bearing(K2, Eigen::Vector2d(q2, r2), &b2))
        return std::numeric_limits<double>::quiet_NaN();
      return b2.dot(E_matrix * b1);
    };
    const double residual = residual_at(u1, v1, u2, v2);
    if (!std::isfinite(residual))
      continue;
    const double g1x =
        (residual_at(u1 + h, v1, u2, v2) - residual_at(u1 - h, v1, u2, v2)) / (2.0 * h);
    const double g1y =
        (residual_at(u1, v1 + h, u2, v2) - residual_at(u1, v1 - h, u2, v2)) / (2.0 * h);
    const double g2x =
        (residual_at(u1, v1, u2 + h, v2) - residual_at(u1, v1, u2 - h, v2)) / (2.0 * h);
    const double g2y =
        (residual_at(u1, v1, u2, v2 + h) - residual_at(u1, v1, u2, v2 - h)) / (2.0 * h);
    const double denom = g1x * g1x + g1y * g1y + g2x * g2x + g2y * g2y;
    if (std::isfinite(denom) && denom > 1e-18) {
      const double error_sq = residual * residual / denom;
      mask[static_cast<size_t>(i)] =
          std::isfinite(error_sq) &&
          error_sq <= static_cast<double>(threshold_px) * static_cast<double>(threshold_px);
    }
  }
  return mask;
}

bool estimate_calibrated_model_relative_pose(const std::vector<float>& coords, int num_matches,
                                             const camera::Intrinsics& K1,
                                             const camera::Intrinsics& K2, float thresh_px,
                                             int ransac_iter, CalibratedFisheyeRelativePose* out) {
  if (!out)
    return false;
  *out = CalibratedFisheyeRelativePose{};
  if (num_matches < 5 || static_cast<int>(coords.size()) < num_matches * 4)
    return false;
  if (!model_geometry_camera_ready(K1) || !model_geometry_camera_ready(K2))
    return false;
  if (K1.is_equirectangular() || K2.is_equirectangular())
    return false;

  std::vector<poselib::Point2D> x1;
  std::vector<poselib::Point2D> x2;
  std::vector<int> valid_ids;
  x1.reserve(static_cast<size_t>(num_matches));
  x2.reserve(static_cast<size_t>(num_matches));
  valid_ids.reserve(static_cast<size_t>(num_matches));
  for (int i = 0; i < num_matches; ++i) {
    const size_t b = static_cast<size_t>(i) * 4u;
    Eigen::Vector3d b1, b2;
    if (!camera::pixel_to_bearing(K1, Eigen::Vector2d(coords[b], coords[b + 1]), &b1) ||
        !camera::pixel_to_bearing(K2, Eigen::Vector2d(coords[b + 2], coords[b + 3]), &b2))
      continue;
    x1.emplace_back(static_cast<double>(coords[b]), static_cast<double>(coords[b + 1]));
    x2.emplace_back(static_cast<double>(coords[b + 2]), static_cast<double>(coords[b + 3]));
    valid_ids.push_back(i);
  }
  out->num_valid_rays = static_cast<int>(valid_ids.size());
  if (out->num_valid_rays < 5)
    return false;

  poselib::RelativePoseOptions opt;
  if (sfm_random_seed() >= 0)
    opt.ransac.seed = static_cast<unsigned long>(sfm_random_seed());
  opt.max_error = std::max(0.25f, thresh_px);
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, ransac_iter));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, ransac_iter / 4), std::max(100, ransac_iter)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0f, thresh_px);

  poselib::Camera camera1 = poselib_camera_from_intrinsics(K1);
  poselib::Camera camera2 = poselib_camera_from_intrinsics(K2);
  poselib::CameraPose pose;
  std::vector<char> poselib_inliers;
  const poselib::RansacStats stats =
      poselib::ransac_relpose(x1, x2, camera1, camera2, opt, &pose, &poselib_inliers);
  (void)stats;

  out->R = pose.R();
  out->t = pose.t;
  out->E = skew_symmetric(out->t) * out->R;
  if (!out->E.allFinite() || !out->R.allFinite() || !out->t.allFinite())
    return false;

  float E_flat[9];
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      E_flat[r * 3 + c] = static_cast<float>(out->E(r, c));
  out->inlier_mask = compute_calibrated_e_mask(E_flat, coords, num_matches, K1, K2, thresh_px);
  out->num_inliers = static_cast<int>(std::count_if(
      out->inlier_mask.begin(), out->inlier_mask.end(), [](uint8_t value) { return value != 0; }));
  out->ok = out->num_inliers > 0;
  return out->ok;
}

bool estimate_calibrated_fisheye_relative_pose(const std::vector<float>& coords, int num_matches,
                                               const camera::Intrinsics& K1,
                                               const camera::Intrinsics& K2, float thresh_px,
                                               int ransac_iter,
                                               CalibratedFisheyeRelativePose* out) {
  if (!K1.is_fisheye() || !K2.is_fisheye()) {
    if (out)
      *out = CalibratedFisheyeRelativePose{};
    return false;
  }
  return estimate_calibrated_model_relative_pose(coords, num_matches, K1, K2, thresh_px,
                                                 ransac_iter, out);
}

const uint8_t* select_official_track_inlier_mask(bool require_model_geometry, const uint8_t* e_mask,
                                                 size_t e_size, const uint8_t* f_mask,
                                                 size_t f_size, size_t* mask_size) {
  if (!mask_size)
    return nullptr;
  *mask_size = 0;
  if (mask_has_inlier(e_mask, e_size)) {
    *mask_size = e_size;
    return e_mask;
  }
  if (require_model_geometry)
    return nullptr;
  if (mask_has_inlier(f_mask, f_size)) {
    *mask_size = f_size;
    return f_mask;
  }
  return nullptr;
}

} // namespace sfm
} // namespace insight
