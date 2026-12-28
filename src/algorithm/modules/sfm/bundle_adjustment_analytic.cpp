/**
 * @file  bundle_adjustment_analytic.cpp
 * @brief Analytic-Jacobian BA implementation.
 *
 * Camera model: fx + sigma (fy = sigma·fx), Brown-Conrady k1/k2/k3 + p1/p2 (Bentley).
 * Rotation: quaternion [qx,qy,qz,qw] + camera center C.
 * EigenQuaternionManifold × EuclideanManifold<3> applied to pose[7] (Ceres ≥2.1),
 * or EigenQuaternionParameterization × IdentityParameterization(3) on older Ceres.
 *
 * Performance
 * ───────────
 *  · All Jacobian code is pure scalar arithmetic; Evaluate() creates no Eigen
 *    temporaries — the rotation matrix is computed inline from the quaternion
 *    in the q²-form (|q|² terms, NOT 1−2q² form) to stay consistent with the
 *    Sola closed-form dR(q)·p / dq.
 *  · Points are stored in result->points3d and Ceres optimises them in-place
 *    via Eigen::Vector3d::data(), eliminating the final readback copy.
 *  · The 6-scalar "jp" products (d(res)/d(R·col)) are shared between the
 *    camera-center and 3D-point Jacobians (negation relation).
 */

#include "bundle_adjustment_analytic.h"
#ifdef INSIGHTAT_HAS_CUDA_BA
#include "ba_snapshot.h"
#include "cuda_ba_backend.h"
#endif
#include "../camera/equirectangular_camera.h"

#include "../camera/camera_utils.h"
#include <algorithm>
#include <cmath>
#include <glog/logging.h>
#include <limits>
#include <sstream>
#include <thread>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ceres/ceres.h>
#include <ceres/version.h>
#ifdef INSIGHTAT_HAS_CUDA_RUNTIME
#include <cuda_runtime_api.h>
#endif

// Ceres 2.1+ introduced the Manifold API; the old *Parameterization classes
// were deprecated in 2.1 and removed in 2.2+.
// We use a compile-time check so the same source builds with both old and new Ceres.
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
#define CERES_HAS_MANIFOLD 1
#else
#define CERES_HAS_MANIFOLD 0
#endif

namespace insight {
namespace sfm {

// ─────────────────────────────────────────────────────────────────────────────
// Sola closed-form: J[3][4] = d(R(q)·p) / d(qx,qy,qz,qw)
//
// R is the q²-form:
//   R(0,0) = w²+x²−y²−z²,  R(0,1) = 2(xy−zw),  R(0,2) = 2(xz+yw),  …
// ─────────────────────────────────────────────────────────────────────────────

namespace {

bool has_runtime_cuda_device() {
#ifdef INSIGHTAT_HAS_CUDA_RUNTIME
  static const bool available = [] {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
  }();
  return available;
#else
  return false;
#endif
}

inline void sola_dRp_dq(double px, double py, double pz, double qx, double qy, double qz, double qw,
                        double J[3][4]) {
  const double qxpx = qx * px, qxpy = qx * py, qxpz = qx * pz;
  const double qypx = qy * px, qypy = qy * py, qypz = qy * pz;
  const double qzpx = qz * px, qzpy = qz * py, qzpz = qz * pz;
  const double qwpx = qw * px, qwpy = qw * py, qwpz = qw * pz;

  const double d = 2.0 * (qxpx + qypy + qzpz);  // diagonal
  const double a = 2.0 * (qypx - qxpy - qwpz);  // (1,0)
  const double b = 2.0 * (-qzpx + qxpz - qwpy); // (2,0) negated below
  const double c = 2.0 * (qzpy - qypz - qwpx);  // (2,1)

  J[0][0] = d;
  J[0][1] = -a;
  J[0][2] = b;
  J[0][3] = 2.0 * (qwpx + qypz - qzpy);
  J[1][0] = a;
  J[1][1] = d;
  J[1][2] = -c;
  J[1][3] = 2.0 * (qwpy - qxpz + qzpx);
  J[2][0] = -b;
  J[2][1] = c;
  J[2][2] = d;
  J[2][3] = 2.0 * (qwpz + qxpy - qypx);
}

} // namespace

namespace {
/// Same geometry as ReprojectionCostAnalytic + camera_utils distortion (matches pipeline).
double reproj_px_pipeline(const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                          const camera::Intrinsics& K, const Eigen::Vector3d& X, double u_obs,
                          double v_obs, bool* zc_ok) {
  Eigen::Vector3d p = R * (X - C);
  if (K.is_fisheye()) {
    Eigen::Vector3d bearing;
    if (!camera::pixel_to_bearing(K, Eigen::Vector2d(u_obs, v_obs), &bearing) ||
        p.dot(bearing) <= 1e-12) {
      *zc_ok = false;
      return 1e6;
    }
  } else if (!K.is_equirectangular() && p(2) <= 1e-12) {
    *zc_ok = false;
    return 1e6;
  }
  *zc_ok = true;
  Eigen::Vector2d predicted;
  if (!camera::project_camera_point(K, p, &predicted)) {
    *zc_ok = false;
    return 1e6;
  }
  const double u_pred = predicted.x();
  const double v_pred = predicted.y();
  const double du = K.is_equirectangular()
                        ? camera::equirectangular_horizontal_delta(u_obs, u_pred, K.width)
                        : u_obs - u_pred;
  const double dv = v_obs - v_pred;
  return std::sqrt(du * du + dv * dv);
}

/// Fisheye cost path. It deliberately reuses the camera module's reference
/// projection/Jacobian and only composes it with the pose chain here. This
/// keeps the pixel-domain Jacobian identical between BA and standalone
/// projection tests.
bool evaluate_fisheye_reprojection(const double* intr, const double* pose, const double* pt,
                                   double u_obs, double v_obs, double weight,
                                   camera::CameraModelType model, int width, int height,
                                   double theta_max, double* residuals, double** jacobians) {
  camera::Intrinsics K;
  K.model = model;
  K.width = width;
  K.height = height;
  K.theta_max = theta_max;
  K.fx = intr[kFx];
  K.fy = intr[kSigma] * intr[kFx];
  K.cx = intr[kCx];
  K.cy = intr[kCy];
  K.k1 = intr[kK1];
  K.k2 = intr[kK2];
  K.k3 = intr[kK3];
  K.k4 = intr[kK4];

  const double qx = pose[0], qy = pose[1], qz = pose[2], qw = pose[3];
  const double xx = qx * qx, yy = qy * qy, zz = qz * qz, ww = qw * qw;
  const double xy = qx * qy, xz = qx * qz, xw = qx * qw;
  const double yz = qy * qz, yw = qy * qw, zw = qz * qw;
  Eigen::Matrix3d R;
  R << ww + xx - yy - zz, 2.0 * (xy - zw), 2.0 * (xz + yw), 2.0 * (xy + zw), ww - xx + yy - zz,
      2.0 * (yz - xw), 2.0 * (xz - yw), 2.0 * (yz + xw), ww - xx - yy + zz;

  const Eigen::Vector3d Xw(pt[0] - pose[4], pt[1] - pose[5], pt[2] - pose[6]);
  const Eigen::Vector3d Xc = R * Xw;
  Eigen::Vector2d pixel;
  Eigen::Matrix<double, 2, 3> jac_point;
  Eigen::Matrix<double, 2, kAnalyticIntrCount> jac_intrinsics;
  if (!camera::project_camera_point_with_jacobian(K, Xc, &pixel, &jac_point, &jac_intrinsics)) {
    residuals[0] = residuals[1] = 1e6 * weight;
    if (jacobians) {
      if (jacobians[0])
        std::fill_n(jacobians[0], 2 * kAnalyticIntrCount, 0.0);
      if (jacobians[1])
        std::fill_n(jacobians[1], 14, 0.0);
      if (jacobians[2])
        std::fill_n(jacobians[2], 6, 0.0);
    }
    return true;
  }

  residuals[0] =
      (K.is_equirectangular() ? camera::equirectangular_horizontal_delta(pixel.x(), u_obs, K.width)
                              : pixel.x() - u_obs) *
      weight;
  residuals[1] = (pixel.y() - v_obs) * weight;
  if (!jacobians)
    return true;

  if (jacobians[0]) {
    for (int r = 0; r < 2; ++r) {
      for (int c = 0; c < kAnalyticIntrCount; ++c)
        jacobians[0][r * kAnalyticIntrCount + c] = jac_intrinsics(r, c) * weight;
    }
  }

  double dXc_dq[3][4];
  sola_dRp_dq(Xw.x(), Xw.y(), Xw.z(), qx, qy, qz, qw, dXc_dq);
  if (jacobians[1]) {
    for (int c = 0; c < 4; ++c) {
      jacobians[1][c] = (jac_point(0, 0) * dXc_dq[0][c] + jac_point(0, 1) * dXc_dq[1][c] +
                         jac_point(0, 2) * dXc_dq[2][c]) *
                        weight;
      jacobians[1][7 + c] = (jac_point(1, 0) * dXc_dq[0][c] + jac_point(1, 1) * dXc_dq[1][c] +
                             jac_point(1, 2) * dXc_dq[2][c]) *
                            weight;
    }
    const Eigen::Matrix<double, 2, 3> jac_center = -jac_point * R;
    for (int c = 0; c < 3; ++c) {
      jacobians[1][4 + c] = jac_center(0, c) * weight;
      jacobians[1][11 + c] = jac_center(1, c) * weight;
    }
  }

  if (jacobians[2]) {
    const Eigen::Matrix<double, 2, 3> jac_world = jac_point * R;
    for (int c = 0; c < 3; ++c) {
      jacobians[2][c] = jac_world(0, c) * weight;
      jacobians[2][3 + c] = jac_world(1, c) * weight;
    }
  }
  return true;
}

uint32_t model_inactive_intrinsics_mask(const camera::Intrinsics& K) {
  if (K.is_equirectangular())
    return static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll);
  if (K.is_fisheye()) {
    return static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrP1) |
           static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrP2);
  }
  return static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrK4);
}

void diagnose_ba_input_pre_solve(const BAInput& input, const std::vector<Eigen::Vector3d>& points3d,
                                 int n_cams, int n_distinct) {
  int n_obs = 0, n_behind = 0, n_huge = 0;
  double sum_e = 0.0, max_e = 0.0;
  std::vector<double> sum_per_cam(static_cast<size_t>(n_cams), 0.0);
  std::vector<int> cnt_per_cam(static_cast<size_t>(n_cams), 0);
  std::vector<double> max_per_cam(static_cast<size_t>(n_cams), 0.0);
  int fix_pose_true = 0;
  for (size_t i = 0; i < input.fix_pose.size(); ++i)
    if (input.fix_pose[i])
      ++fix_pose_true;

  for (const auto& obs : input.observations) {
    if (obs.image_index < 0 || obs.image_index >= n_cams || obs.point_index < 0 ||
        obs.point_index >= static_cast<int>(points3d.size()))
      continue;
    const int cam_idx = input.image_camera_index[static_cast<size_t>(obs.image_index)];
    if (cam_idx < 0 || cam_idx >= n_distinct)
      continue;
    const Eigen::Matrix3d& R = input.poses_R[static_cast<size_t>(obs.image_index)];
    const Eigen::Vector3d& C = input.poses_C[static_cast<size_t>(obs.image_index)];
    const Eigen::Vector3d& X = points3d[static_cast<size_t>(obs.point_index)];
    const camera::Intrinsics& K = input.cameras[static_cast<size_t>(cam_idx)];
    bool zc_ok = false;
    const double e = reproj_px_pipeline(R, C, K, X, obs.u, obs.v, &zc_ok);
    ++n_obs;
    if (!zc_ok)
      ++n_behind;
    if (e >= 1e5)
      ++n_huge;
    sum_e += e;
    if (e > max_e)
      max_e = e;
    const int bi = obs.image_index;
    sum_per_cam[static_cast<size_t>(bi)] += e;
    ++cnt_per_cam[static_cast<size_t>(bi)];
    if (e > max_per_cam[static_cast<size_t>(bi)])
      max_per_cam[static_cast<size_t>(bi)] = e;
  }

  int worst_bi = -1;
  double worst_mean = 0.0;
  for (int i = 0; i < n_cams; ++i) {
    if (cnt_per_cam[static_cast<size_t>(i)] == 0)
      continue;
    const double m = sum_per_cam[static_cast<size_t>(i)] /
                     static_cast<double>(cnt_per_cam[static_cast<size_t>(i)]);
    if (m > worst_mean) {
      worst_mean = m;
      worst_bi = i;
    }
  }

  const double mean_e = (n_obs > 0) ? (sum_e / static_cast<double>(n_obs)) : 0.0;
  const double frac_behind =
      (n_obs > 0) ? (static_cast<double>(n_behind) / static_cast<double>(n_obs)) : 0.0;

  VLOG(1) << "[BA] pre-solve observations=" << n_obs << " nonpositive_depth=" << n_behind
          << " residual_clamped=" << n_huge << " mean_reproj_px=" << mean_e
          << " max_reproj_px=" << max_e << " worst_ba_image=" << worst_bi
          << " worst_mean_px=" << worst_mean << " fixed_poses=" << fix_pose_true
          << " huber_delta=" << (input.huber_loss_delta > 0.0 ? input.huber_loss_delta : 4.0);
}

struct RawReprojectionStats {
  double rmse_px = 0.0;
  int observations = 0;
  int invalid_observations = 0;
  std::vector<int> invalid_observation_indices;
};

RawReprojectionStats compute_raw_reprojection_stats(const BAInput& input,
                                                    const std::vector<double>& intr_params,
                                                    const std::vector<double>& poses_data,
                                                    const std::vector<Eigen::Vector3d>& points3d) {
  RawReprojectionStats stats;
  const int n_cams = static_cast<int>(input.poses_R.size());
  const int n_distinct = static_cast<int>(input.cameras.size());
  if (intr_params.size() != static_cast<size_t>(n_distinct) * kAnalyticIntrCount ||
      poses_data.size() != static_cast<size_t>(n_cams) * 7)
    return stats;

  std::vector<camera::Intrinsics> solved_cameras = input.cameras;
  std::vector<bool> valid_camera(static_cast<size_t>(n_distinct), true);
  for (int c = 0; c < n_distinct; ++c) {
    const double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
    camera::Intrinsics& K = solved_cameras[static_cast<size_t>(c)];
    K.fx = ip[kFx];
    K.fy = ip[kSigma] * ip[kFx];
    K.cx = ip[kCx];
    K.cy = ip[kCy];
    K.k1 = ip[kK1];
    K.k2 = ip[kK2];
    K.k3 = ip[kK3];
    K.p1 = ip[kP1];
    K.p2 = ip[kP2];
    K.k4 = ip[kK4];
    valid_camera[static_cast<size_t>(c)] =
        K.is_valid() && (!K.is_fisheye() || camera::is_valid_fisheye_domain(K));
  }

  double sum_squared_error = 0.0;
  stats.invalid_observation_indices.reserve(input.observations.size());
  for (size_t obs_index = 0; obs_index < input.observations.size(); ++obs_index) {
    const BAObservation& obs = input.observations[obs_index];
    if (obs.image_index < 0 || obs.image_index >= n_cams || obs.point_index < 0 ||
        obs.point_index >= static_cast<int>(points3d.size()))
      continue;
    const int cam_idx = input.image_camera_index[static_cast<size_t>(obs.image_index)];
    if (cam_idx < 0 || cam_idx >= n_distinct)
      continue;

    const double* pose = poses_data.data() + static_cast<size_t>(obs.image_index) * 7;
    const double q_norm =
        std::sqrt(pose[0] * pose[0] + pose[1] * pose[1] + pose[2] * pose[2] + pose[3] * pose[3]);
    if (!std::isfinite(q_norm) || q_norm <= 1e-12) {
      ++stats.invalid_observations;
      stats.invalid_observation_indices.push_back(static_cast<int>(obs_index));
      continue;
    }

    if (!valid_camera[static_cast<size_t>(cam_idx)]) {
      ++stats.invalid_observations;
      stats.invalid_observation_indices.push_back(static_cast<int>(obs_index));
      continue;
    }

    const camera::Intrinsics& K = solved_cameras[static_cast<size_t>(cam_idx)];
    const Eigen::Quaterniond q(pose[3] / q_norm, pose[0] / q_norm, pose[1] / q_norm,
                               pose[2] / q_norm);
    const Eigen::Vector3d center(pose[4], pose[5], pose[6]);
    const Eigen::Vector3d point_camera =
        q.toRotationMatrix() * (points3d[static_cast<size_t>(obs.point_index)] - center);
    Eigen::Vector2d projected;
    if (!camera::project_camera_point(K, point_camera, &projected) || !projected.allFinite() ||
        !std::isfinite(obs.u) || !std::isfinite(obs.v)) {
      ++stats.invalid_observations;
      stats.invalid_observation_indices.push_back(static_cast<int>(obs_index));
      continue;
    }

    const double du = K.is_equirectangular()
                          ? camera::equirectangular_horizontal_delta(projected.x(), obs.u, K.width)
                          : projected.x() - obs.u;
    const double dv = projected.y() - obs.v;
    if (!std::isfinite(du) || !std::isfinite(dv)) {
      ++stats.invalid_observations;
      stats.invalid_observation_indices.push_back(static_cast<int>(obs_index));
      continue;
    }
    sum_squared_error += du * du + dv * dv;
    ++stats.observations;
  }

  if (stats.observations > 0 && stats.invalid_observations == 0) {
    stats.rmse_px = std::sqrt(sum_squared_error / (2.0 * static_cast<double>(stats.observations)));
  }
  return stats;
}
} // namespace

// ─────────────────────────────────────────────────────────────────────────────
// ReprojectionCostAnalytic::Evaluate
// ─────────────────────────────────────────────────────────────────────────────

bool ReprojectionCostAnalytic::Evaluate(double const* const* params, double* residuals,
                                        double** jacobians) const {
  const double* intr = params[0];
  const double* pose = params[1];
  const double* pt = params[2];
  if (model_ == camera::CameraModelType::kOpenCVFisheye ||
      model_ == camera::CameraModelType::kEquirectangular) {
    return evaluate_fisheye_reprojection(intr, pose, pt, u_obs_, v_obs_, 1.0, model_, width_,
                                         height_, theta_max_, residuals, jacobians);
  }

  // ── Intrinsics ────────────────────────────────────────────────────────────
  const double fx = intr[kFx];
  const double sigma = intr[kSigma];
  const double cx = intr[kCx];
  const double cy = intr[kCy];
  const double k1 = intr[kK1];
  const double k2 = intr[kK2];
  const double k3 = intr[kK3];
  const double p1 = intr[kP1];
  const double p2 = intr[kP2];
  const double fy = sigma * fx;

  // ── Quaternion + camera centre ────────────────────────────────────────────
  const double qx = pose[0], qy = pose[1], qz = pose[2], qw = pose[3];

  // Rotation matrix – q²-form (consistent with Sola Jacobian)
  const double xx = qx * qx, yy = qy * qy, zz = qz * qz, ww = qw * qw;
  const double xy = qx * qy, xz = qx * qz, xw = qx * qw;
  const double yz = qy * qz, yw = qy * qw, zw = qz * qw;

  const double R00 = ww + xx - yy - zz, R01 = 2.0 * (xy - zw), R02 = 2.0 * (xz + yw);
  const double R10 = 2.0 * (xy + zw), R11 = ww - xx + yy - zz, R12 = 2.0 * (yz - xw);
  const double R20 = 2.0 * (xz - yw), R21 = 2.0 * (yz + xw), R22 = ww - xx - yy + zz;

  // Xw = X − C
  const double Xwx = pt[0] - pose[4];
  const double Xwy = pt[1] - pose[5];
  const double Xwz = pt[2] - pose[6];

  // Xc = R · Xw
  const double xc = R00 * Xwx + R01 * Xwy + R02 * Xwz;
  const double yc = R10 * Xwx + R11 * Xwy + R12 * Xwz;
  const double zc = R20 * Xwx + R21 * Xwy + R22 * Xwz;

  if (zc < 1e-12) {
    residuals[0] = residuals[1] = 1e6;
    if (jacobians) {
      if (jacobians[0])
        std::fill_n(jacobians[0], 2 * kAnalyticIntrCount, 0.0);
      if (jacobians[1])
        std::fill_n(jacobians[1], 14, 0.0);
      if (jacobians[2])
        std::fill_n(jacobians[2], 6, 0.0);
    }
    return true;
  }

  // ── Normalised image coordinates ──────────────────────────────────────────
  const double inv_z = 1.0 / zc;
  const double inv_z2 = inv_z * inv_z;
  const double xu = xc * inv_z;
  const double yu = yc * inv_z;
  const double xu2 = xu * xu;
  const double yu2 = yu * yu;
  const double r2 = xu2 + yu2;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;

  const double rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;

  // Tangential distortion (Bentley convention – matches camera_utils.cpp)
  const double tx = 2.0 * p2 * xu * yu + p1 * (r2 + 2.0 * xu2);
  const double ty = 2.0 * p1 * xu * yu + p2 * (r2 + 2.0 * yu2);

  const double dx = xu * rad + tx;
  const double dy = yu * rad + ty;

  // ── Residuals ─────────────────────────────────────────────────────────────
  residuals[0] = fx * dx + cx - u_obs_;
  residuals[1] = fy * dy + cy - v_obs_;

  if (!jacobians)
    return true;

  // ── Intermediate derivatives ──────────────────────────────────────────────
  const double drad_c = 2.0 * (k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4);
  const double drad_dxu = drad_c * xu;
  const double drad_dyu = drad_c * yu;

  // d(tx)/d(xu, yu)
  const double dtx_dxu = 2.0 * p2 * yu + 6.0 * p1 * xu;
  const double dtx_dyu = 2.0 * p2 * xu + 2.0 * p1 * yu;
  // d(ty)/d(xu, yu)
  const double dty_dxu = 2.0 * p1 * yu + 2.0 * p2 * xu; // = dtx_dyu with p1↔p2
  const double dty_dyu = 2.0 * p1 * xu + 6.0 * p2 * yu;

  const double ddx_dxu = rad + xu * drad_dxu + dtx_dxu;
  const double ddx_dyu = xu * drad_dyu + dtx_dyu;
  const double ddy_dxu = yu * drad_dxu + dty_dxu;
  const double ddy_dyu = rad + yu * drad_dyu + dty_dyu;

  // d(res)/d(xc, yc, zc)
  const double dr0_dxc = fx * ddx_dxu * inv_z;
  const double dr0_dyc = fx * ddx_dyu * inv_z;
  const double dr0_dzc = -fx * (ddx_dxu * xu + ddx_dyu * yu) * inv_z;

  const double dr1_dxc = fy * ddy_dxu * inv_z;
  const double dr1_dyc = fy * ddy_dyu * inv_z;
  const double dr1_dzc = -fy * (ddy_dxu * xu + ddy_dyu * yu) * inv_z;

  // Shared R·column products  (point Jacobian = +jp, centre Jacobian = −jp)
  const double jp00 = dr0_dxc * R00 + dr0_dyc * R10 + dr0_dzc * R20;
  const double jp01 = dr0_dxc * R01 + dr0_dyc * R11 + dr0_dzc * R21;
  const double jp02 = dr0_dxc * R02 + dr0_dyc * R12 + dr0_dzc * R22;
  const double jp10 = dr1_dxc * R00 + dr1_dyc * R10 + dr1_dzc * R20;
  const double jp11 = dr1_dxc * R01 + dr1_dyc * R11 + dr1_dzc * R21;
  const double jp12 = dr1_dxc * R02 + dr1_dyc * R12 + dr1_dzc * R22;

  // ── J wrt intrinsics [fx, sigma, cx, cy, k1, k2, k3, p1, p2] ────────────
  if (jacobians[0]) {
    double* J = jacobians[0]; // row-major 2×10
    // k4 is inactive for Brown-Conrady, but the Ceres parameter block always
    // has the unified ten-parameter layout.  Clear the whole block first so
    // the inactive column is explicitly zero rather than left uninitialized.
    std::fill_n(J, 2 * kAnalyticIntrCount, 0.0);
    // row 0
    J[kFx] = dx;
    J[kSigma] = 0.0;
    J[kCx] = 1.0;
    J[kCy] = 0.0;
    J[kK1] = fx * xu * r2;
    J[kK2] = fx * xu * r4;
    J[kK3] = fx * xu * r6;
    J[kP1] = fx * (r2 + 2.0 * xu2); // d(tx)/d(p1)
    J[kP2] = fx * 2.0 * xu * yu;    // d(tx)/d(p2)
    // row 1
    J += kAnalyticIntrCount;
    J[kFx] = sigma * dy;
    J[kSigma] = fx * dy;
    J[kCx] = 0.0;
    J[kCy] = 1.0;
    J[kK1] = fy * yu * r2;
    J[kK2] = fy * yu * r4;
    J[kK3] = fy * yu * r6;
    J[kP1] = fy * 2.0 * xu * yu;    // d(ty)/d(p1)
    J[kP2] = fy * (r2 + 2.0 * yu2); // d(ty)/d(p2)
  }

  // ── J wrt pose [qx, qy, qz, qw, Cx, Cy, Cz] ────────────────────────────
  if (jacobians[1]) {
    double* J = jacobians[1]; // row-major 2×7

    // Quaternion columns 0-3 via Sola d(R·Xw)/dq
    double dXc_dq[3][4];
    sola_dRp_dq(Xwx, Xwy, Xwz, qx, qy, qz, qw, dXc_dq);

    for (int i = 0; i < 4; ++i) {
      J[i] = dr0_dxc * dXc_dq[0][i] + dr0_dyc * dXc_dq[1][i] + dr0_dzc * dXc_dq[2][i];
      J[7 + i] = dr1_dxc * dXc_dq[0][i] + dr1_dyc * dXc_dq[1][i] + dr1_dzc * dXc_dq[2][i];
    }

    // Camera-centre columns 4-6: −jp
    J[4] = -jp00;
    J[5] = -jp01;
    J[6] = -jp02;
    J[11] = -jp10;
    J[12] = -jp11;
    J[13] = -jp12;
  }

  // ── J wrt 3D point [X, Y, Z] ─────────────────────────────────────────────
  if (jacobians[2]) {
    double* J = jacobians[2]; // row-major 2×3
    J[0] = jp00;
    J[1] = jp01;
    J[2] = jp02;
    J[3] = jp10;
    J[4] = jp11;
    J[5] = jp12;
  }

  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// ReprojectionCostAnalyticWeighted::Evaluate (same as above, then scale by 1/scale)
// ─────────────────────────────────────────────────────────────────────────────

bool ReprojectionCostAnalyticWeighted::Evaluate(double const* const* params, double* residuals,
                                                double** jacobians) const {
  const double* intr = params[0];
  const double* pose = params[1];
  const double* pt = params[2];
  if (model_ == camera::CameraModelType::kOpenCVFisheye ||
      model_ == camera::CameraModelType::kEquirectangular) {
    return evaluate_fisheye_reprojection(intr, pose, pt, u_obs_, v_obs_, weight_, model_, width_,
                                         height_, theta_max_, residuals, jacobians);
  }

  const double fx = intr[kFx];
  const double sigma = intr[kSigma];
  const double cx = intr[kCx];
  const double cy = intr[kCy];
  const double k1 = intr[kK1];
  const double k2 = intr[kK2];
  const double k3 = intr[kK3];
  const double p1 = intr[kP1];
  const double p2 = intr[kP2];
  const double fy = sigma * fx;

  const double qx = pose[0], qy = pose[1], qz = pose[2], qw = pose[3];
  const double xx = qx * qx, yy = qy * qy, zz = qz * qz, ww = qw * qw;
  const double xy = qx * qy, xz = qx * qz, xw = qx * qw;
  const double yz = qy * qz, yw = qy * qw, zw = qz * qw;

  const double R00 = ww + xx - yy - zz, R01 = 2.0 * (xy - zw), R02 = 2.0 * (xz + yw);
  const double R10 = 2.0 * (xy + zw), R11 = ww - xx + yy - zz, R12 = 2.0 * (yz - xw);
  const double R20 = 2.0 * (xz - yw), R21 = 2.0 * (yz + xw), R22 = ww - xx - yy + zz;

  const double Xwx = pt[0] - pose[4];
  const double Xwy = pt[1] - pose[5];
  const double Xwz = pt[2] - pose[6];

  const double xc = R00 * Xwx + R01 * Xwy + R02 * Xwz;
  const double yc = R10 * Xwx + R11 * Xwy + R12 * Xwz;
  const double zc = R20 * Xwx + R21 * Xwy + R22 * Xwz;

  if (zc < 1e-12) {
    residuals[0] = residuals[1] = 1e6 * weight_;
    if (jacobians) {
      if (jacobians[0])
        std::fill_n(jacobians[0], 2 * kAnalyticIntrCount, 0.0);
      if (jacobians[1])
        std::fill_n(jacobians[1], 14, 0.0);
      if (jacobians[2])
        std::fill_n(jacobians[2], 6, 0.0);
    }
    return true;
  }

  const double inv_z = 1.0 / zc;
  const double inv_z2 = inv_z * inv_z;
  const double xu = xc * inv_z;
  const double yu = yc * inv_z;
  const double xu2 = xu * xu;
  const double yu2 = yu * yu;
  const double r2 = xu2 + yu2;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
  const double tx = 2.0 * p2 * xu * yu + p1 * (r2 + 2.0 * xu2);
  const double ty = 2.0 * p1 * xu * yu + p2 * (r2 + 2.0 * yu2);
  const double dx = xu * rad + tx;
  const double dy = yu * rad + ty;

  residuals[0] = (fx * dx + cx - u_obs_) * weight_;
  residuals[1] = (fy * dy + cy - v_obs_) * weight_;

  if (!jacobians)
    return true;

  const double drad_c = 2.0 * (k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4);
  const double drad_dxu = drad_c * xu;
  const double drad_dyu = drad_c * yu;
  const double dtx_dxu = 2.0 * p2 * yu + 6.0 * p1 * xu;
  const double dtx_dyu = 2.0 * p2 * xu + 2.0 * p1 * yu;
  const double dty_dxu = 2.0 * p1 * yu + 2.0 * p2 * xu;
  const double dty_dyu = 2.0 * p1 * xu + 6.0 * p2 * yu;
  const double ddx_dxu = rad + xu * drad_dxu + dtx_dxu;
  const double ddx_dyu = xu * drad_dyu + dtx_dyu;
  const double ddy_dxu = yu * drad_dxu + dty_dxu;
  const double ddy_dyu = rad + yu * drad_dyu + dty_dyu;
  const double dr0_dxc = fx * ddx_dxu * inv_z;
  const double dr0_dyc = fx * ddx_dyu * inv_z;
  const double dr0_dzc = -fx * (ddx_dxu * xu + ddx_dyu * yu) * inv_z;
  const double dr1_dxc = fy * ddy_dxu * inv_z;
  const double dr1_dyc = fy * ddy_dyu * inv_z;
  const double dr1_dzc = -fy * (ddy_dxu * xu + ddy_dyu * yu) * inv_z;
  const double jp00 = dr0_dxc * R00 + dr0_dyc * R10 + dr0_dzc * R20;
  const double jp01 = dr0_dxc * R01 + dr0_dyc * R11 + dr0_dzc * R21;
  const double jp02 = dr0_dxc * R02 + dr0_dyc * R12 + dr0_dzc * R22;
  const double jp10 = dr1_dxc * R00 + dr1_dyc * R10 + dr1_dzc * R20;
  const double jp11 = dr1_dxc * R01 + dr1_dyc * R11 + dr1_dzc * R21;
  const double jp12 = dr1_dxc * R02 + dr1_dyc * R12 + dr1_dzc * R22;

  if (jacobians[0]) {
    double* J = jacobians[0];
    // Unified BA blocks always have ten columns; k4 is inactive for Brown.
    std::fill_n(J, 2 * kAnalyticIntrCount, 0.0);
    J[kFx] = dx * weight_;
    J[kSigma] = 0.0;
    J[kCx] = weight_;
    J[kCy] = 0.0;
    J[kK1] = fx * xu * r2 * weight_;
    J[kK2] = fx * xu * r4 * weight_;
    J[kK3] = fx * xu * r6 * weight_;
    J[kP1] = fx * (r2 + 2.0 * xu2) * weight_;
    J[kP2] = fx * 2.0 * xu * yu * weight_;
    J += kAnalyticIntrCount;
    J[kFx] = sigma * dy * weight_;
    J[kSigma] = fx * dy * weight_;
    J[kCx] = 0.0;
    J[kCy] = weight_;
    J[kK1] = fy * yu * r2 * weight_;
    J[kK2] = fy * yu * r4 * weight_;
    J[kK3] = fy * yu * r6 * weight_;
    J[kP1] = fy * 2.0 * xu * yu * weight_;
    J[kP2] = fy * (r2 + 2.0 * yu2) * weight_;
  }
  if (jacobians[1]) {
    double* J = jacobians[1];
    double dXc_dq[3][4];
    sola_dRp_dq(Xwx, Xwy, Xwz, qx, qy, qz, qw, dXc_dq);
    for (int i = 0; i < 4; ++i) {
      J[i] = (dr0_dxc * dXc_dq[0][i] + dr0_dyc * dXc_dq[1][i] + dr0_dzc * dXc_dq[2][i]) * weight_;
      J[7 + i] =
          (dr1_dxc * dXc_dq[0][i] + dr1_dyc * dXc_dq[1][i] + dr1_dzc * dXc_dq[2][i]) * weight_;
    }
    J[4] = -jp00 * weight_;
    J[5] = -jp01 * weight_;
    J[6] = -jp02 * weight_;
    J[11] = -jp10 * weight_;
    J[12] = -jp11 * weight_;
    J[13] = -jp12 * weight_;
  }
  if (jacobians[2]) {
    double* J = jacobians[2];
    J[0] = jp00 * weight_;
    J[1] = jp01 * weight_;
    J[2] = jp02 * weight_;
    J[3] = jp10 * weight_;
    J[4] = jp11 * weight_;
    J[5] = jp12 * weight_;
  }
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Focal-length soft prior (Tikhonov) — single residual, intr[9] only.
//
//   residual = sqrt(w) · (fx − fx₀)           (default, pixels)
//   residual = sqrt(w) · (fx − fx₀) / fx₀     (explicit relative mode)
//
// Jacobian: nonzero only at kFx slot; no off-diagonal entries.
// ─────────────────────────────────────────────────────────────────────────────
class FocalPriorCostAnalytic : public ceres::SizedCostFunction<1, kAnalyticIntrCount> {
public:
  FocalPriorCostAnalytic(double fx0, double weight, BAFocalPriorMode mode)
      : fx0_(fx0), sqrt_w_(std::sqrt(weight)), relative_(mode == BAFocalPriorMode::kRelative) {}

  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override {
    residuals[0] = sqrt_w_ * (params[0][kFx] - fx0_);
    if (relative_)
      residuals[0] /= fx0_;
    if (jacobians && jacobians[0]) {
      std::fill_n(jacobians[0], kAnalyticIntrCount, 0.0);
      jacobians[0][kFx] = relative_ ? sqrt_w_ / fx0_ : sqrt_w_;
    }
    return true;
  }

private:
  double fx0_;
  double sqrt_w_;
  bool relative_;
};

class IntrinsicsPriorCostAnalytic
    : public ceres::SizedCostFunction<kAnalyticIntrCount, kAnalyticIntrCount> {
public:
  IntrinsicsPriorCostAnalytic(const camera::Intrinsics& prior, uint32_t fixed, double focal_weight)
      : target_(prior.ba_parameters()) {
    scale_.fill(0.0);
    const double f = std::max(prior.fx, 1.0);
    // Convert parameter changes into approximate pixel displacements at radius 0.7.
    const double r = 0.7;
    scale_[kFx] = std::sqrt(std::max(0.0, focal_weight)) / f;
    scale_[kSigma] = 0.1 * f;
    scale_[kCx] = 0.1;
    scale_[kCy] = 0.1;
    scale_[kK1] = f * std::pow(r, 3);
    scale_[kK2] = f * std::pow(r, 5);
    scale_[kK3] = f * std::pow(r, 7);
    scale_[kP1] = f * r * r;
    scale_[kP2] = f * r * r;
    scale_[kK4] = f * std::pow(r, 9);
    for (int i = 0; i < kAnalyticIntrCount; ++i)
      if ((fixed >> i) & 1u)
        scale_[static_cast<size_t>(i)] = 0.0;
  }

  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override {
    for (int i = 0; i < kAnalyticIntrCount; ++i) {
      const size_t k = static_cast<size_t>(i);
      residuals[i] = scale_[k] * (params[0][i] - target_[k]);
    }
    if (jacobians && jacobians[0]) {
      std::fill_n(jacobians[0], kAnalyticIntrCount * kAnalyticIntrCount, 0.0);
      for (int i = 0; i < kAnalyticIntrCount; ++i)
        jacobians[0][i * kAnalyticIntrCount + i] = scale_[static_cast<size_t>(i)];
    }
    return true;
  }

private:
  std::array<double, kAnalyticIntrCount> target_;
  std::array<double, kAnalyticIntrCount> scale_{};
};

// ─────────────────────────────────────────────────────────────────────────────
// Camera-centre distance prior — two pose[7] blocks; only C (indices 4–6) contribute.
//
//   residual = sqrt(w) · (‖C_a − C_b‖ − d₀) / d₀
//
// Adds a small positive diagonal on the Schur complement along the baseline direction when
// paired with a fixed anchor, helping metric scale / drift without a full pose-graph.
// ─────────────────────────────────────────────────────────────────────────────
class CameraDistanceCostAnalytic : public ceres::SizedCostFunction<1, 7, 7> {
public:
  CameraDistanceCostAnalytic(double d0, double weight) : d0_(d0), sqrt_w_(std::sqrt(weight)) {}

  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override {
    const double ax = params[0][4], ay = params[0][5], az = params[0][6];
    const double bx = params[1][4], by = params[1][5], bz = params[1][6];
    const double dx = ax - bx, dy = ay - by, dz = az - bz;
    const double dist_sq = dx * dx + dy * dy + dz * dz;
    const double dist = std::sqrt(dist_sq);
    constexpr double kEps = 1e-12;
    if (dist < kEps) {
      residuals[0] = 0.0;
      if (jacobians) {
        if (jacobians[0])
          std::fill_n(jacobians[0], 7, 0.0);
        if (jacobians[1])
          std::fill_n(jacobians[1], 7, 0.0);
      }
      return true;
    }
    const double inv_d = 1.0 / dist;
    const double nx = dx * inv_d, ny = dy * inv_d, nz = dz * inv_d;
    const double scale = sqrt_w_ / d0_;
    residuals[0] = scale * (dist - d0_);
    if (jacobians) {
      if (jacobians[0]) {
        std::fill_n(jacobians[0], 7, 0.0);
        jacobians[0][4] = scale * nx;
        jacobians[0][5] = scale * ny;
        jacobians[0][6] = scale * nz;
      }
      if (jacobians[1]) {
        std::fill_n(jacobians[1], 7, 0.0);
        jacobians[1][4] = -scale * nx;
        jacobians[1][5] = -scale * ny;
        jacobians[1][6] = -scale * nz;
      }
    }
    return true;
  }

private:
  double d0_;
  double sqrt_w_;
};

// ─────────────────────────────────────────────────────────────────────────────
// TikhonovPoseCost — diagonal L2 regularization for a 7-DOF pose block.
// (class declared in bundle_adjustment_analytic.h)
// ─────────────────────────────────────────────────────────────────────────────
void analytic_intrinsics_bounds(bool relaxed, double* lower, double* upper) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::fill_n(lower, kAnalyticIntrCount, -kInf);
  std::fill_n(upper, kAnalyticIntrCount, kInf);
  // sigma = fy/fx: modern camera lenses are very close to square pixels.
  lower[kSigma] = 0.95;
  upper[kSigma] = 1.05;
  // Radial bounds stay finite even when relaxed to prevent r²/r⁴/r⁶ degeneracy in nadir imagery.
  const double k1 = relaxed ? 0.8 : 0.3;
  const double k2 = relaxed ? 0.5 : 0.25;
  const double k3 = relaxed ? 0.3 : 0.2;
  lower[kK1] = -k1;
  upper[kK1] = k1;
  lower[kK2] = -k2;
  upper[kK2] = k2;
  lower[kK3] = -k3;
  upper[kK3] = k3;
  lower[kP1] = -0.05;
  upper[kP1] = 0.05;
  lower[kP2] = -0.05;
  upper[kP2] = 0.05;
}

TikhonovPoseCost::TikhonovPoseCost(const double* pose_snapshot, double lambda)
    : sqrt_lambda_(std::sqrt(lambda)) {
  std::copy(pose_snapshot, pose_snapshot + 7, pose0_);
}

bool TikhonovPoseCost::Evaluate(double const* const* params, double* residuals,
                                double** jacobians) const {
  const double* pose = params[0];
  for (int i = 0; i < 7; ++i)
    residuals[i] = sqrt_lambda_ * (pose[i] - pose0_[i]);
  if (jacobians && jacobians[0]) {
    std::fill_n(jacobians[0], 7 * 7, 0.0);
    for (int i = 0; i < 7; ++i)
      jacobians[0][i * 7 + i] = sqrt_lambda_;
  }
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// TikhonovIntrCost — diagonal L2 regularization for a kAnalyticIntrCount-DOF intrinsics block.
// (class declared in bundle_adjustment_analytic.h)
// ─────────────────────────────────────────────────────────────────────────────
TikhonovIntrCost::TikhonovIntrCost(const double* intr_snapshot, double lambda)
    : sqrt_lambda_(std::sqrt(lambda)) {
  std::copy(intr_snapshot, intr_snapshot + kAnalyticIntrCount, intr0_);
}

bool TikhonovIntrCost::Evaluate(double const* const* params, double* residuals,
                                double** jacobians) const {
  const double* intr = params[0];
  for (int i = 0; i < kAnalyticIntrCount; ++i)
    residuals[i] = sqrt_lambda_ * (intr[i] - intr0_[i]);
  if (jacobians && jacobians[0]) {
    std::fill_n(jacobians[0], kAnalyticIntrCount * kAnalyticIntrCount, 0.0);
    for (int i = 0; i < kAnalyticIntrCount; ++i)
      jacobians[0][i * kAnalyticIntrCount + i] = sqrt_lambda_;
  }
  return true;
}

namespace {

// Penalize fisheye distortion that stops increasing over the camera's angular domain.
// Used only when an otherwise converged solve leaves that domain.
class FisheyeMonotonicityCost : public ceres::SizedCostFunction<64, kAnalyticIntrCount> {
public:
  FisheyeMonotonicityCost(double theta_max, double margin, double weight)
      : theta_max_(theta_max), margin_(margin), weight_(weight) {}

  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override {
    const double* intr = params[0];
    if (jacobians && jacobians[0])
      std::fill_n(jacobians[0], 64 * kAnalyticIntrCount, 0.0);
    for (int i = 0; i < 64; ++i) {
      const double theta = theta_max_ * static_cast<double>(i + 1) / 64.0;
      const double t2 = theta * theta;
      const double basis[4] = {3.0 * t2, 5.0 * t2 * t2, 7.0 * t2 * t2 * t2,
                               9.0 * t2 * t2 * t2 * t2};
      const double derivative = 1.0 + intr[kK1] * basis[0] + intr[kK2] * basis[1] +
                                intr[kK3] * basis[2] + intr[kK4] * basis[3];
      residuals[i] = 0.0;
      if (derivative < margin_) {
        residuals[i] = weight_ * (margin_ - derivative);
        if (jacobians && jacobians[0]) {
          const int indices[4] = {kK1, kK2, kK3, kK4};
          for (int j = 0; j < 4; ++j)
            jacobians[0][i * kAnalyticIntrCount + indices[j]] = -weight_ * basis[j];
        }
      }
    }
    return true;
  }

private:
  double theta_max_;
  double margin_;
  double weight_;
};

// Ceres 2.3+ exposes CUDA_SPARSE (cuDSS / cuSPARSE) for SPARSE_SCHUR / SPARSE_NORMAL_CHOLESKY.
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 3)
#define INSIGHTAT_CERES_HAS_CUDA_SPARSE 1
#else
#define INSIGHTAT_CERES_HAS_CUDA_SPARSE 0
#endif

void fill_common_solver_options(const BAInput& input, int max_iterations,
                                ceres::Solver::Options* o) {
  o->max_num_iterations =
      (input.solver_max_num_iterations > 0) ? input.solver_max_num_iterations : max_iterations;
  o->minimizer_progress_to_stdout = false;
  o->num_threads = input.num_threads > 0 ? input.num_threads
                                         : static_cast<int>(std::thread::hardware_concurrency());
  if (o->num_threads > static_cast<int>(std::thread::hardware_concurrency())) {
    LOG(WARNING) << "Requested num_threads=" << o->num_threads
                 << " exceeds hardware concurrency; using max available threads instead.";
    o->num_threads = static_cast<int>(std::thread::hardware_concurrency());
  }
  if (input.solver_gradient_tolerance > 0.0)
    o->gradient_tolerance = input.solver_gradient_tolerance;
  if (input.solver_function_tolerance > 0.0)
    o->function_tolerance = input.solver_function_tolerance;
  if (input.solver_parameter_tolerance > 0.0)
    o->parameter_tolerance = input.solver_parameter_tolerance;
}

void configure_dense_schur_small_camera(ceres::Solver::Options* o) {
  o->linear_solver_type = ceres::DENSE_SCHUR;
  o->preconditioner_type = ceres::JACOBI;
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 2)
  if (has_runtime_cuda_device() && ceres::IsDenseLinearAlgebraLibraryTypeAvailable(ceres::CUDA)) {
    o->dense_linear_algebra_library_type = ceres::CUDA;
    LOG(INFO) << "global_bundle_analytic: DENSE_SCHUR + dense CUDA (Ceres " << CERES_VERSION_STRING
              << ")";
    return;
  }
#endif
  o->dense_linear_algebra_library_type = ceres::EIGEN;
  LOG(INFO) << "global_bundle_analytic: DENSE_SCHUR + dense Eigen (CUDA/LAPACK not used)";
}

void configure_sparse_schur_large_camera(ceres::Solver::Options* o) {
  o->linear_solver_type = ceres::SPARSE_SCHUR;
  o->preconditioner_type = ceres::JACOBI;

  auto try_sparse_lib = [&](ceres::SparseLinearAlgebraLibraryType lib, const char* label) -> bool {
    if (!ceres::IsSparseLinearAlgebraLibraryTypeAvailable(lib))
      return false;
    o->sparse_linear_algebra_library_type = lib;
    LOG(INFO) << "global_bundle_analytic: SPARSE_SCHUR + " << label;
    return true;
  };

#if INSIGHTAT_CERES_HAS_CUDA_SPARSE
  if (has_runtime_cuda_device() &&
      try_sparse_lib(ceres::CUDA_SPARSE, "CUDA_SPARSE (cuDSS/cuSPARSE)"))
    return;
#endif
  if (try_sparse_lib(ceres::SUITE_SPARSE, "SUITE_SPARSE (CHOLMOD)"))
    return;
  o->sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  LOG(INFO) << "global_bundle_analytic: SPARSE_SCHUR + EIGEN_SPARSE (last resort)";
}

void configure_iterative_schur_retry(ceres::Solver::Options* o) {
  o->linear_solver_type = ceres::ITERATIVE_SCHUR;
  o->preconditioner_type = ceres::JACOBI;
  o->max_linear_solver_iterations = 500;
  o->eta = 0.01;
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 2)
  if (has_runtime_cuda_device() && ceres::IsDenseLinearAlgebraLibraryTypeAvailable(ceres::CUDA)) {
    o->dense_linear_algebra_library_type = ceres::CUDA;
    LOG(INFO) << "global_bundle_analytic: ITERATIVE_SCHUR + JACOBI + dense CUDA (retry; Ceres "
              << CERES_VERSION_STRING << ")";
    return;
  }
#endif
  if (ceres::IsDenseLinearAlgebraLibraryTypeAvailable(ceres::LAPACK)) {
    o->dense_linear_algebra_library_type = ceres::LAPACK;
    LOG(INFO) << "global_bundle_analytic: ITERATIVE_SCHUR + JACOBI + LAPACK (retry)";
    return;
  }
  o->dense_linear_algebra_library_type = ceres::EIGEN;
  LOG(INFO) << "global_bundle_analytic: ITERATIVE_SCHUR + JACOBI + Eigen dense (retry)";
}

} // namespace

// ─────────────────────────────────────────────────────────────────────────────
// global_bundle_analytic
// ─────────────────────────────────────────────────────────────────────────────

bool global_bundle_ceres(const BAInput& input, BAResult* result, int max_iterations) {
  if (!result)
    return false;
  *result = BAResult{};
  if (input.poses_R.size() != input.poses_C.size() || input.poses_R.empty() ||
      input.points3d.empty() || input.observations.empty())
    return false;

  const int n_cams = static_cast<int>(input.poses_R.size());
  const int n_pts = static_cast<int>(input.points3d.size());
  const bool use_multicam = !input.image_camera_index.empty() && !input.cameras.empty() &&
                            static_cast<int>(input.image_camera_index.size()) == n_cams;

  if (!use_multicam) {
    LOG(WARNING) << "global_bundle_analytic: image_camera_index and cameras required";
    return false;
  }

  const int n_distinct = static_cast<int>(input.cameras.size());

  // ── Intrinsics: Intrinsics → analytic block [fx, sigma, cx, cy, k…, p…] ──
  std::vector<double> intr_params(static_cast<size_t>(n_distinct) * kAnalyticIntrCount);
  for (int c = 0; c < n_distinct; ++c) {
    const auto& K = input.cameras[static_cast<size_t>(c)];
    double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
    ip[kFx] = K.fx;
    ip[kSigma] = (K.fx != 0.0) ? K.fy / K.fx : 1.0;
    ip[kCx] = K.cx;
    ip[kCy] = K.cy;
    ip[kK1] = K.k1;
    ip[kK2] = K.k2;
    ip[kK3] = K.k3;
    ip[kP1] = K.p1;
    ip[kP2] = K.p2;
    ip[kK4] = K.k4;
  }

  // ── Poses: R → q,  C taken directly ──────────────────────────────────────
  std::vector<double> poses_data(static_cast<size_t>(n_cams) * 7);
  for (int i = 0; i < n_cams; ++i) {
    const Eigen::Matrix3d& Ri = input.poses_R[static_cast<size_t>(i)];
    const Eigen::Vector3d& C = input.poses_C[static_cast<size_t>(i)];
    const Eigen::Quaterniond q(Ri);
    double* pd = poses_data.data() + static_cast<size_t>(i) * 7;
    pd[0] = q.x();
    pd[1] = q.y();
    pd[2] = q.z();
    pd[3] = q.w();
    pd[4] = C.x();
    pd[5] = C.y();
    pd[6] = C.z();
  }

  // ── Points: write into result for in-place optimisation ───────────────────
  result->points3d = input.points3d;

  // ── Build Ceres problem ───────────────────────────────────────────────────
  ceres::Problem problem;
  ceres::LossFunction* loss =
      new ceres::HuberLoss(input.huber_loss_delta > 0.0 ? input.huber_loss_delta : 4.0);

  for (const auto& obs : input.observations) {
    if (obs.image_index < 0 || obs.image_index >= n_cams || obs.point_index < 0 ||
        obs.point_index >= n_pts)
      continue;
    const int cam_idx = input.image_camera_index[static_cast<size_t>(obs.image_index)];
    if (cam_idx < 0 || cam_idx >= n_distinct)
      continue;

    double* ip = intr_params.data() + static_cast<size_t>(cam_idx) * kAnalyticIntrCount;
    double* pp = poses_data.data() + static_cast<size_t>(obs.image_index) * 7;
    double* xp = result->points3d[static_cast<size_t>(obs.point_index)].data();

    const double std_sigma_obs_px =
        (kAnalyticWeightsObservationsBySigma && obs.std_sigma_obs_px > 1e-12) ? obs.std_sigma_obs_px
                                                                              : 1.0;
    ceres::CostFunction* cost =
        (std_sigma_obs_px == 1.0)
            ? static_cast<ceres::CostFunction*>(new ReprojectionCostAnalytic(
                  obs.u, obs.v, input.cameras[static_cast<size_t>(cam_idx)].model,
                  input.cameras[static_cast<size_t>(cam_idx)].width,
                  input.cameras[static_cast<size_t>(cam_idx)].height,
                  input.cameras[static_cast<size_t>(cam_idx)].theta_max))
            : static_cast<ceres::CostFunction*>(new ReprojectionCostAnalyticWeighted(
                  obs.u, obs.v, std_sigma_obs_px, input.cameras[static_cast<size_t>(cam_idx)].model,
                  input.cameras[static_cast<size_t>(cam_idx)].width,
                  input.cameras[static_cast<size_t>(cam_idx)].height,
                  input.cameras[static_cast<size_t>(cam_idx)].theta_max));
    problem.AddResidualBlock(cost, loss, ip, pp, xp);
  }

  // ── Parameterisation for quaternion+centre (only blocks in the problem) ───
  for (int i = 0; i < n_cams; ++i) {
    double* pp = poses_data.data() + static_cast<size_t>(i) * 7;
    if (!problem.HasParameterBlock(pp))
      continue;
      // Quaternion + translation parameterisation for the 7-element pose block
#if CERES_HAS_MANIFOLD
    problem.SetManifold(
        pp,
        new ceres::ProductManifold<ceres::EigenQuaternionManifold, ceres::EuclideanManifold<3>>{});
#else
    problem.SetParameterization(
        pp, new ceres::ProductParameterization(new ceres::EigenQuaternionParameterization(),
                                               new ceres::IdentityParameterization(3)));
#endif
  }

  // Fix poses: input.fix_pose[i] (gauge anchor, COLMAP constants, local-BA frozen cams).
  // If nothing is marked fixed (e.g. COLMAP local with empty constant_set), fix ba index 0
  // for gauge — but only in that case; do not also fix 0 when anchor_ba_idx≠0 is already set.
  bool any_pose_fixed = false;
  for (int i = 0; i < n_cams; ++i) {
    if (input.fix_pose.size() > static_cast<size_t>(i) && input.fix_pose[static_cast<size_t>(i)])
      any_pose_fixed = true;
  }
  for (int i = 0; i < n_cams; ++i) {
    double* pp = poses_data.data() + static_cast<size_t>(i) * 7;
    if (!problem.HasParameterBlock(pp))
      continue;
    const bool fix_from_input =
        (input.fix_pose.size() > static_cast<size_t>(i) && input.fix_pose[static_cast<size_t>(i)]);
    const bool fix = fix_from_input || (!any_pose_fixed && i == 0);
    if (fix)
      problem.SetParameterBlockConstant(pp);
  }

  // Intrinsics: constant vs optimise (fix_intrinsics_flags per camera, bitmask per parameter)
  for (int c = 0; c < n_distinct; ++c) {
    double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
    if (!problem.HasParameterBlock(ip))
      continue;
    if (!input.optimize_intrinsics) {
      problem.SetParameterBlockConstant(ip);
      continue;
    }
    uint32_t flags = (input.fix_intrinsics_flags.size() > static_cast<size_t>(c))
                         ? static_cast<uint32_t>(input.fix_intrinsics_flags[static_cast<size_t>(c)])
                         : 0u;
    flags |= model_inactive_intrinsics_mask(input.cameras[static_cast<size_t>(c)]);
    flags |= explicit_intrinsics_fix_mask(input.cameras[static_cast<size_t>(c)]);
    std::vector<int> fixed;
    for (int i = 0; i < kAnalyticIntrCount; ++i)
      if ((flags >> i) & 1u)
        fixed.push_back(i);
    if (fixed.size() >= static_cast<size_t>(kAnalyticIntrCount))
      problem.SetParameterBlockConstant(ip);
    else if (!fixed.empty())
#if CERES_HAS_MANIFOLD
      problem.SetManifold(ip, new ceres::SubsetManifold(kAnalyticIntrCount, fixed));
#else
      problem.SetParameterization(ip, new ceres::SubsetParameterization(kAnalyticIntrCount, fixed));
#endif
  }

  // ── Intrinsics parameter bounds (prevent radial-polynomial degeneracy) ────────────────
  //
  // In aerial nadir imagery, feature points are concentrated at r/r_max ≈ 0.4–0.7.
  // In this range, r², r⁴, r⁶ are nearly collinear → the optimizer can trade k1/k2/k3
  // against each other and against focal length, creating a "bowl" or "banana" artifact
  // even when reprojection RMSE is low.
  //
  // Tight bounds on distortion prevent k2/k3 from blowing up (observed k2=0.594, k3=-0.919)
  // and constrain sigma (fy/fx) to physically plausible values for a metric camera lens.
  //
  // Bounds are NOT applied to fully-constant blocks (frozen cameras) — those blocks are
  // already handled by SetParameterBlockConstant and never touch the optimizer.
  //
  // When relax_intrinsics_obs_threshold > 0 and a camera has enough observations, wider
  // bounds are used (k1 ±0.8, k2 ±0.5, k3 ±0.3). Observation counts come from
  // input.camera_total_obs (full scene graph). If that is empty, counts are computed from
  // input.observations as a fallback — note this may be a BA subset and vary between calls.

  // Fallback obs count per distinct camera (used only when camera_total_obs is not set).
  std::vector<int> obs_per_cam_fallback(static_cast<size_t>(n_distinct), 0);
  if (input.relax_intrinsics_obs_threshold > 0 && input.camera_total_obs.empty()) {
    for (const auto& obs : input.observations) {
      if (obs.image_index < 0 || obs.image_index >= n_cams)
        continue;
      const int c = input.image_camera_index[static_cast<size_t>(obs.image_index)];
      if (c >= 0 && c < n_distinct)
        ++obs_per_cam_fallback[static_cast<size_t>(c)];
    }
  }

  if (input.optimize_intrinsics) {
    for (int c = 0; c < n_distinct; ++c) {
      double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
      if (!problem.HasParameterBlock(ip))
        continue;
      // Skip fully-frozen cameras (all bits set → block is SetParameterBlockConstant).
      const uint32_t flags =
          (input.fix_intrinsics_flags.size() > static_cast<size_t>(c))
              ? static_cast<uint32_t>(input.fix_intrinsics_flags[static_cast<size_t>(c)])
              : 0u;
      const uint32_t effective_flags =
          flags | model_inactive_intrinsics_mask(input.cameras[static_cast<size_t>(c)]) |
          explicit_intrinsics_fix_mask(input.cameras[static_cast<size_t>(c)]);
      int n_fixed = 0;
      for (int i = 0; i < kAnalyticIntrCount; ++i)
        n_fixed += static_cast<int>((effective_flags >> i) & 1u);
      if (n_fixed >= kAnalyticIntrCount)
        continue;

      // Radial distortion bounds — tight by default; relaxed when observation count is high.
      // When BA uses a subset, input.camera_total_obs provides stable full-scene counts
      // to avoid oscillation between tight/relaxed strategies across BA calls.
      const int total_obs_c = (input.camera_total_obs.size() > static_cast<size_t>(c))
                                  ? input.camera_total_obs[static_cast<size_t>(c)]
                                  : obs_per_cam_fallback[static_cast<size_t>(c)];
      const bool use_relaxed_bounds = (input.relax_intrinsics_obs_threshold > 0) &&
                                      (total_obs_c >= input.relax_intrinsics_obs_threshold);
      double lower[kAnalyticIntrCount];
      double upper[kAnalyticIntrCount];
      analytic_intrinsics_bounds(use_relaxed_bounds, lower, upper);
      if (input.cameras[static_cast<size_t>(c)].model == camera::CameraModelType::kOpenCVFisheye) {
        // OpenCV fisheye coefficients live in the theta domain, not the
        // Brown r² domain.  Keep all four active coefficients bounded during
        // bootstrap; k4 is especially weakly observable until edge coverage
        // exists.
        const double k1_limit = use_relaxed_bounds ? 1.0 : 0.5;
        const double k2_limit = use_relaxed_bounds ? 0.6 : 0.3;
        const double k3_limit = use_relaxed_bounds ? 0.35 : 0.15;
        const double k4_limit = use_relaxed_bounds ? 0.2 : 0.08;
        lower[kK1] = -k1_limit;
        upper[kK1] = k1_limit;
        lower[kK2] = -k2_limit;
        upper[kK2] = k2_limit;
        lower[kK3] = -k3_limit;
        upper[kK3] = k3_limit;
        lower[kK4] = -k4_limit;
        upper[kK4] = k4_limit;
      }
      for (int i = 0; i < kAnalyticIntrCount; ++i) {
        if (std::isfinite(lower[i]))
          problem.SetParameterLowerBound(ip, i, lower[i]);
        if (std::isfinite(upper[i]))
          problem.SetParameterUpperBound(ip, i, upper[i]);
      }
    }
  }

  // ── Focal soft prior ─────────────────────────────────────────────────────
  // Residual = sqrt(w)·(fx − fx₀) in pixels, where fx₀ is the pre-BA input focal.
  // Only active for cameras where fx is not already fixed.
  // Does NOT add off-diagonal Hessian entries — sparsity is unchanged.
  if (input.focal_prior_weight > 0.0) {
    for (int c = 0; c < n_distinct; ++c) {
      double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
      if (!problem.HasParameterBlock(ip))
        continue;
      const uint32_t flags = (input.fix_intrinsics_flags.size() > static_cast<size_t>(c))
                                 ? input.fix_intrinsics_flags[static_cast<size_t>(c)]
                                 : 0u;
      const uint32_t effective_flags =
          flags | model_inactive_intrinsics_mask(input.cameras[static_cast<size_t>(c)]) |
          explicit_intrinsics_fix_mask(input.cameras[static_cast<size_t>(c)]);
      // Skip if fx is fixed (either via kFixIntrFx or kFixIntrAll).
      if (effective_flags & static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrFx))
        continue;
      const double fx0 = ip[kFx];
      if (fx0 <= 0.0)
        continue;
      problem.AddResidualBlock(
          new FocalPriorCostAnalytic(fx0, input.focal_prior_weight, input.focal_prior_mode),
          nullptr,
          ip); // nullptr: no robust loss on the prior term
    }
  }

  if (input.optimize_intrinsics && input.intrinsics_prior.size() == input.cameras.size()) {
    for (int c = 0; c < n_distinct; ++c) {
      double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
      if (!problem.HasParameterBlock(ip) || problem.IsParameterBlockConstant(ip))
        continue;
      uint32_t flags = input.fix_intrinsics_flags.size() > static_cast<size_t>(c)
                           ? input.fix_intrinsics_flags[static_cast<size_t>(c)]
                           : 0u;
      flags |= model_inactive_intrinsics_mask(input.cameras[static_cast<size_t>(c)]);
      flags |= explicit_intrinsics_fix_mask(input.cameras[static_cast<size_t>(c)]);
      problem.AddResidualBlock(
          new IntrinsicsPriorCostAnalytic(input.intrinsics_prior[static_cast<size_t>(c)], flags,
                                          input.focal_prior_weight),
          nullptr, ip);
    }
  }

  // ── Surveyed control-point constraints (Ceres path; cuda-ba does not consume these) ──
  for (const auto& gcp : input.control_constraints) {
    if (gcp.type == BAControlType::kCheck)
      continue;
    if (gcp.point_index < 0 || gcp.point_index >= n_pts)
      continue;
    double* xp = result->points3d[static_cast<size_t>(gcp.point_index)].data();
    if (!problem.HasParameterBlock(xp))
      continue;

    Eigen::Matrix3d cov = gcp.covariance;
    const double default_var =
        (gcp.default_sigma > 1e-12) ? gcp.default_sigma * gcp.default_sigma : 1.0;
    if (cov.cwiseAbs().maxCoeff() < 1e-18)
      cov = Eigen::Matrix3d::Identity() * default_var;
    for (int i = 0; i < 3; ++i) {
      if (!(cov(i, i) > 1e-18))
        cov(i, i) = default_var;
    }

    Eigen::Matrix3d sqrt_info = Eigen::Matrix3d::Identity();
    Eigen::LLT<Eigen::Matrix3d> llt(cov);
    if (llt.info() == Eigen::Success) {
      sqrt_info = llt.matrixL().solve(Eigen::Matrix3d::Identity());
    } else {
      for (int i = 0; i < 3; ++i)
        sqrt_info(i, i) = 1.0 / std::sqrt(std::max(cov(i, i), 1e-18));
    }

    std::vector<int> axes;
    if (gcp.type == BAControlType::kFull)
      axes = {0, 1, 2};
    else if (gcp.type == BAControlType::kHorizontal)
      axes = {0, 1};
    else if (gcp.type == BAControlType::kVertical)
      axes = {2};
    if (axes.empty())
      continue;

    struct ControlCost : public ceres::CostFunction {
      ControlCost(const Eigen::Vector3d& xyz, const Eigen::Matrix3d& sqrt_info,
                  const std::vector<int>& axes)
          : xyz_(xyz), sqrt_info_(sqrt_info), axes_(axes) {
        set_num_residuals(static_cast<int>(axes_.size()));
        mutable_parameter_block_sizes()->push_back(3);
      }
      bool Evaluate(double const* const* parameters, double* residuals,
                    double** jacobians) const override {
        Eigen::Vector3d delta(parameters[0][0] - xyz_.x(), parameters[0][1] - xyz_.y(),
                              parameters[0][2] - xyz_.z());
        const Eigen::Vector3d weighted = sqrt_info_ * delta;
        for (size_t r = 0; r < axes_.size(); ++r)
          residuals[r] = weighted[axes_[r]];
        if (jacobians && jacobians[0]) {
          for (size_t r = 0; r < axes_.size(); ++r) {
            jacobians[0][r * 3 + 0] = sqrt_info_(axes_[r], 0);
            jacobians[0][r * 3 + 1] = sqrt_info_(axes_[r], 1);
            jacobians[0][r * 3 + 2] = sqrt_info_(axes_[r], 2);
          }
        }
        return true;
      }
      Eigen::Vector3d xyz_;
      Eigen::Matrix3d sqrt_info_;
      std::vector<int> axes_;
    };

    problem.AddResidualBlock(new ControlCost(gcp.xyz, sqrt_info, axes), nullptr, xp);
  }

  // ── Optional camera-centre distance priors (gauge / scale assist with fixed anchor) ──
  for (const auto& dp : input.camera_distance_priors) {
    if (dp.weight <= 0.0 || dp.distance_m <= 1e-12)
      continue;
    if (dp.image_index_a < 0 || dp.image_index_a >= n_cams || dp.image_index_b < 0 ||
        dp.image_index_b >= n_cams || dp.image_index_a == dp.image_index_b)
      continue;
    double* pa = poses_data.data() + static_cast<size_t>(dp.image_index_a) * 7;
    double* pb = poses_data.data() + static_cast<size_t>(dp.image_index_b) * 7;
    if (!problem.HasParameterBlock(pa) || !problem.HasParameterBlock(pb))
      continue;
    problem.AddResidualBlock(new CameraDistanceCostAnalytic(dp.distance_m, dp.weight), nullptr, pa,
                             pb);
  }

  // Fix 3D points: optional fix_point[p]
  for (int p = 0; p < n_pts; ++p) {
    double* xp = result->points3d[static_cast<size_t>(p)].data();
    if (!problem.HasParameterBlock(xp))
      continue;
    if (input.fix_point.size() > static_cast<size_t>(p) && input.fix_point[static_cast<size_t>(p)])
      problem.SetParameterBlockConstant(xp);
  }

  // ── Tikhonov diagonal regularization (optional) ──────────────────────────
  if (input.tikhonov_lambda > 0.0) {
    if (input.tikhonov_lambda > 0.1)
      LOG(WARNING) << "tikhonov_lambda=" << input.tikhonov_lambda
                   << " is very high, may cause pose drift";

    // Pose blocks: only non-fixed blocks
    for (int i = 0; i < n_cams; ++i) {
      double* pp = poses_data.data() + i * 7;
      if (!problem.HasParameterBlock(pp))
        continue;
      if (problem.IsParameterBlockConstant(pp))
        continue;
      problem.AddResidualBlock(new TikhonovPoseCost(pp, input.tikhonov_lambda), nullptr, pp);
    }

    // Intrinsics blocks: only non-fixed blocks
    for (int c = 0; c < n_distinct; ++c) {
      double* ip = intr_params.data() + c * kAnalyticIntrCount;
      if (!problem.HasParameterBlock(ip))
        continue;
      if (problem.IsParameterBlockConstant(ip))
        continue;
      problem.AddResidualBlock(new TikhonovIntrCost(ip, input.tikhonov_lambda), nullptr, ip);
    }

    // Do NOT add regularization to 3D point blocks
  }

  // ── Solve ─────────────────────────────────────────────────────────────────
  // Branch A (small problem): DENSE_SCHUR + dense CUDA if available, else dense Eigen.
  // Branch B (large problem): SPARSE_SCHUR with sparse backend priority
  //   CUDA_SPARSE (Ceres ≥ 2.3) → SUITE_SPARSE → CX_SPARSE (Ceres < 2.3 only) → EIGEN_SPARSE.
  //   If that BA is not usable, retry once with ITERATIVE_SCHUR + JACOBI (legacy large path).
  // Dense path has no automatic retry: failure is final.
  const int kDenseSchurMaxVariableCams = (input.solver_dense_schur_max_variable_cams > 0)
                                             ? input.solver_dense_schur_max_variable_cams
                                             : 300;
  const bool use_dense_schur_branch = (n_cams < kDenseSchurMaxVariableCams);

  ceres::Solver::Options options;
  fill_common_solver_options(input, max_iterations, &options);
  if (use_dense_schur_branch) {
    configure_dense_schur_small_camera(&options);
  } else {
    configure_sparse_schur_large_camera(&options);
  }

  // #region agent log
  if (VLOG_IS_ON(1)) {
    diagnose_ba_input_pre_solve(input, result->points3d, n_cams, n_distinct);
  }
  // #endregion

  // Ceres writes directly into the parameter buffers.  Keep a transaction
  // snapshot so a failed fisheye solve (for example, an invalid high-order
  // bootstrap) cannot leak a partially updated pose/point state to the next
  // retry or incremental stage.
  const std::vector<double> intrinsics_backup = intr_params;
  const std::vector<double> poses_backup = poses_data;
  const std::vector<Eigen::Vector3d> points_backup = result->points3d;
  auto rollback = [&]() {
    intr_params = intrinsics_backup;
    poses_data = poses_backup;
    result->points3d = points_backup;
  };

  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  if (!summary.IsSolutionUsable()) {
    if (use_dense_schur_branch) {
      LOG(INFO) << summary.FullReport();
      LOG(WARNING) << "global_bundle_analytic (dense): " << summary.message;
      rollback();
      return false;
    }
    LOG(WARNING) << "global_bundle_analytic: SPARSE_SCHUR BA not usable (" << summary.message
                 << "); retrying with ITERATIVE_SCHUR + JACOBI";
    fill_common_solver_options(input, max_iterations, &options);
    configure_iterative_schur_retry(&options);
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable()) {
      LOG(INFO) << summary.FullReport();
      LOG(WARNING) << "global_bundle_analytic (iterative retry): " << summary.message;
      rollback();
      return false;
    }
  }
  LOG(INFO) << summary.FullReport();

  const bool camera_aware = ba_uses_camera_aware_result(input.result_mode, input.cameras);
  double solver_cost_rmse = (summary.num_residuals > 0)
                                ? std::sqrt(summary.final_cost * 2.0 / summary.num_residuals)
                                : 0.0;
  double result_rmse = solver_cost_rmse;
  if (camera_aware) {
    bool finite_solution = std::isfinite(summary.initial_cost) &&
                           std::isfinite(summary.final_cost) && summary.initial_cost >= 0.0 &&
                           summary.final_cost >= 0.0;
    for (double value : intr_params)
      finite_solution = finite_solution && std::isfinite(value);
    for (double value : poses_data)
      finite_solution = finite_solution && std::isfinite(value);
    if (finite_solution) {
      for (const Eigen::Vector3d& point : result->points3d)
        finite_solution = finite_solution && point.allFinite();
    }
    if (!finite_solution) {
      LOG(WARNING)
          << "global_bundle_analytic: usable Ceres status but non-finite solution; rolling back";
      rollback();
      return false;
    }

    RawReprojectionStats raw_stats =
        compute_raw_reprojection_stats(input, intr_params, poses_data, result->points3d);

    // Weakly observed distortion coefficients can fit the observations while folding the
    // fisheye mapping near the edge of its angular domain. Retry with a monotonicity penalty,
    // retaining every observation and the original validation.
    if (input.optimize_intrinsics && raw_stats.invalid_observations > 0) {
      std::vector<int> folded_cameras;
      for (int c = 0; c < n_distinct; ++c) {
        const camera::Intrinsics& initial = input.cameras[static_cast<size_t>(c)];
        if (!initial.is_fisheye() || !camera::is_valid_fisheye_domain(initial))
          continue;
        const double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
        if (!problem.HasParameterBlock(ip) || problem.IsParameterBlockConstant(ip))
          continue;
        camera::Intrinsics solved = initial;
        solved.fx = ip[kFx];
        solved.fy = ip[kSigma] * ip[kFx];
        solved.cx = ip[kCx];
        solved.cy = ip[kCy];
        solved.k1 = ip[kK1];
        solved.k2 = ip[kK2];
        solved.k3 = ip[kK3];
        solved.k4 = ip[kK4];
        if (!solved.is_valid() || camera::is_valid_fisheye_domain(solved))
          continue;
        bool distortion_variable = false;
        for (int index : {kK1, kK2, kK3, kK4}) {
          uint32_t flags = (input.fix_intrinsics_flags.size() > static_cast<size_t>(c))
                               ? input.fix_intrinsics_flags[static_cast<size_t>(c)]
                               : 0u;
          flags |= model_inactive_intrinsics_mask(initial) | explicit_intrinsics_fix_mask(initial);
          if (((flags >> index) & 1u) == 0u)
            distortion_variable = true;
        }
        if (distortion_variable)
          folded_cameras.push_back(c);
      }

      if (!folded_cameras.empty()) {
        const std::vector<double> first_intrinsics = intr_params;
        const std::vector<double> first_poses = poses_data;
        const std::vector<Eigen::Vector3d> first_points = result->points3d;
        const ceres::Solver::Summary first_summary = summary;
        const RawReprojectionStats first_stats = raw_stats;
        bool recovered = false;
        std::vector<ceres::ResidualBlockId> penalty_blocks;
        for (double weight : {1000.0, 10000.0}) {
          for (ceres::ResidualBlockId id : penalty_blocks)
            problem.RemoveResidualBlock(id);
          penalty_blocks.clear();
          for (int c : folded_cameras) {
            const camera::Intrinsics& initial = input.cameras[static_cast<size_t>(c)];
            const double theta_max = camera::fisheye_effective_theta_max(initial);
            // Keep the initial camera feasible even when it is already close to the boundary.
            double margin = 0.01;
            for (int i = 1; i <= 64; ++i) {
              const double theta = theta_max * static_cast<double>(i) / 64.0;
              const double t2 = theta * theta;
              const double derivative = 1.0 + 3.0 * initial.k1 * t2 + 5.0 * initial.k2 * t2 * t2 +
                                        7.0 * initial.k3 * t2 * t2 * t2 +
                                        9.0 * initial.k4 * t2 * t2 * t2 * t2;
              margin = std::min(margin, 0.5 * derivative);
            }
            double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
            penalty_blocks.push_back(problem.AddResidualBlock(
                new FisheyeMonotonicityCost(theta_max, margin, weight), nullptr, ip));
          }
          LOG(WARNING) << "global_bundle_analytic: fisheye domain is not monotonic; "
                          "retrying with a distortion constraint";
          ceres::Solve(options, &problem, &summary);
          if (!summary.IsSolutionUsable())
            break;
          bool finite_retry = std::isfinite(summary.final_cost) && summary.final_cost >= 0.0;
          for (double value : intr_params)
            finite_retry = finite_retry && std::isfinite(value);
          for (double value : poses_data)
            finite_retry = finite_retry && std::isfinite(value);
          for (const Eigen::Vector3d& point : result->points3d)
            finite_retry = finite_retry && point.allFinite();
          if (!finite_retry)
            break;
          RawReprojectionStats retry_stats =
              compute_raw_reprojection_stats(input, intr_params, poses_data, result->points3d);
          bool domains_valid = true;
          for (int c : folded_cameras) {
            const double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
            camera::Intrinsics solved = input.cameras[static_cast<size_t>(c)];
            solved.fx = ip[kFx];
            solved.fy = ip[kSigma] * ip[kFx];
            solved.cx = ip[kCx];
            solved.cy = ip[kCy];
            solved.k1 = ip[kK1];
            solved.k2 = ip[kK2];
            solved.k3 = ip[kK3];
            solved.k4 = ip[kK4];
            domains_valid = domains_valid && camera::is_valid_fisheye_domain(solved);
          }
          if (domains_valid) {
            raw_stats = std::move(retry_stats);
            recovered = true;
            break;
          }
        }
        if (recovered) {
          // Report the cost of the original problem, excluding the recovery penalty.
          for (ceres::ResidualBlockId id : penalty_blocks)
            problem.RemoveResidualBlock(id);
          penalty_blocks.clear();
          double original_cost = 0.0;
          if (!problem.Evaluate(ceres::Problem::EvaluateOptions(), &original_cost, nullptr, nullptr,
                                nullptr) ||
              !std::isfinite(original_cost)) {
            recovered = false;
          } else {
            summary.initial_cost = first_summary.initial_cost;
            summary.final_cost = original_cost;
            summary.num_residuals = first_summary.num_residuals;
            summary.num_residual_blocks = first_summary.num_residual_blocks;
            solver_cost_rmse = (summary.num_residuals > 0)
                                   ? std::sqrt(summary.final_cost * 2.0 / summary.num_residuals)
                                   : 0.0;
          }
        }
        if (!recovered) {
          intr_params = first_intrinsics;
          poses_data = first_poses;
          result->points3d = first_points;
          summary = first_summary;
          raw_stats = first_stats;
        }
      }
    }
    if (raw_stats.observations <= 0 || raw_stats.invalid_observations > 0 ||
        !std::isfinite(raw_stats.rmse_px)) {
      result->invalid_observation_indices = raw_stats.invalid_observation_indices;
      LOG(WARNING) << "global_bundle_analytic: invalid pixel-domain solution (valid_obs="
                   << raw_stats.observations << ", invalid_obs=" << raw_stats.invalid_observations
                   << ", rmse_px=" << raw_stats.rmse_px << "); rolling back";
      rollback();
      return false;
    }
    result_rmse = raw_stats.rmse_px;
    LOG(INFO) << "global_bundle_analytic: raw pixel RMSE=" << raw_stats.rmse_px
              << " px  solver_cost_equivalent=" << solver_cost_rmse
              << "  iters=" << summary.iterations.size() << "  " << summary.BriefReport();
  } else {
    const double rmse_before = (summary.num_residuals > 0)
                                   ? std::sqrt(summary.initial_cost * 2.0 / summary.num_residuals)
                                   : 0.0;
    LOG(INFO) << "global_bundle_analytic: RMSE  before=" << rmse_before
              << " px  after=" << solver_cost_rmse << " px";
  }
  // ── Extract poses: q → R,  C stored directly ─────────────────────────────
  result->poses_R.resize(static_cast<size_t>(n_cams));
  result->poses_C.resize(static_cast<size_t>(n_cams));
  for (int i = 0; i < n_cams; ++i) {
    const double* pd = poses_data.data() + static_cast<size_t>(i) * 7;
    const Eigen::Quaterniond q(pd[3], pd[0], pd[1], pd[2]); // (w,x,y,z)
    result->poses_R[static_cast<size_t>(i)] = q.normalized().toRotationMatrix();
    result->poses_C[static_cast<size_t>(i)] = Eigen::Vector3d(pd[4], pd[5], pd[6]);
  }

  // ── Extract cameras ───────────────────────────────────────────────────────
  result->cameras.resize(static_cast<size_t>(n_distinct));
  for (int c = 0; c < n_distinct; ++c) {
    const double* ip = intr_params.data() + static_cast<size_t>(c) * kAnalyticIntrCount;
    auto& K = result->cameras[static_cast<size_t>(c)];
    K.fx = ip[kFx];
    K.fy = ip[kSigma] * ip[kFx];
    K.cx = ip[kCx];
    K.cy = ip[kCy];
    K.model = input.cameras[static_cast<size_t>(c)].model;
    K.source = input.cameras[static_cast<size_t>(c)].source;
    K.allow_refinement = input.cameras[static_cast<size_t>(c)].allow_refinement;
    K.k1 = ip[kK1];
    K.k2 = ip[kK2];
    K.k3 = ip[kK3];
    K.p1 = ip[kP1];
    K.p2 = ip[kP2];
    K.k4 = ip[kK4];
    // Preserve width/height and the fisheye valid domain from input.
    K.width = input.cameras[static_cast<size_t>(c)].width;
    K.height = input.cameras[static_cast<size_t>(c)].height;
    K.theta_max = input.cameras[static_cast<size_t>(c)].theta_max;
    K.fov_deg = input.cameras[static_cast<size_t>(c)].fov_deg;
    K.image_circle_cx = input.cameras[static_cast<size_t>(c)].image_circle_cx;
    K.image_circle_cy = input.cameras[static_cast<size_t>(c)].image_circle_cy;
    K.image_circle_radius = input.cameras[static_cast<size_t>(c)].image_circle_radius;
  }

  // points are already in result->points3d (optimised in-place)
  result->success = true;
  result->backend = "ceres";
  result->num_residuals = static_cast<int>(summary.num_residuals);
  result->rmse_px = result_rmse;
  return true;
}

static bool global_bundle_analytic_once(const BAInput& input, BAResult* result,
                                        int max_iterations) {
  if (!result)
    return false;
#ifdef INSIGHTAT_HAS_CUDA_BA
  BAResult cuda_result;
  // One workspace per calling thread; no full BAProblem copy on the runtime path.
  thread_local BAFactorGraph graph;
  std::string error;
  const auto graph_start = std::chrono::steady_clock::now();
  bool cuda_ba_supported = true;
  if (!input.control_constraints.empty()) {
    cuda_ba_supported = false;
    error = "control-point constraints require the Ceres BA path";
  }
  for (const auto& camera : input.cameras) {
    if (camera.is_fisheye() || camera.is_equirectangular()) {
      cuda_ba_supported = false;
      error = "cuda-ba currently supports Brown cameras only";
      break;
    }
  }
  if (!has_runtime_cuda_device()) {
    error = "no CUDA-capable device is detected";
  } else if (cuda_ba_supported && build_ba_factor_graph(input, &graph, &error)) {
    LOG(INFO) << "  [cuda_ba][detail_ms] factor_graph="
              << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                           graph_start)
                     .count();
    if (solve_cuda_ba(graph, &cuda_result, max_iterations, &error)) {
      if (!ba_uses_camera_aware_result(input.result_mode, input.cameras) ||
          apply_camera_aware_ba_result(input, &cuda_result)) {
        *result = std::move(cuda_result);
        return true;
      }
      error = "cuda-ba returned invalid pixel-domain observations";
    }
  }
  LOG(WARNING) << "global_bundle_analytic: cuda-ba failed; falling back to Ceres: "
               << (error.empty() ? "could not construct BA factor graph" : error);
#endif
  return global_bundle_ceres(input, result, max_iterations);
}

bool ba_observation_projectable(const BAInput& input, int observation_index) {
  if (observation_index < 0 || static_cast<size_t>(observation_index) >= input.observations.size())
    return false;
  const BAObservation& obs = input.observations[static_cast<size_t>(observation_index)];
  if (obs.image_index < 0 || static_cast<size_t>(obs.image_index) >= input.poses_R.size() ||
      static_cast<size_t>(obs.image_index) >= input.poses_C.size() ||
      static_cast<size_t>(obs.image_index) >= input.image_camera_index.size() ||
      obs.point_index < 0 || static_cast<size_t>(obs.point_index) >= input.points3d.size())
    return false;
  const int c = input.image_camera_index[static_cast<size_t>(obs.image_index)];
  if (c < 0 || static_cast<size_t>(c) >= input.cameras.size())
    return false;
  const camera::Intrinsics& K = input.cameras[static_cast<size_t>(c)];
  if (!K.is_valid() || (K.is_fisheye() && !camera::is_valid_fisheye_domain(K)))
    return false;
  const Eigen::Vector3d point_camera = input.poses_R[static_cast<size_t>(obs.image_index)] *
                                       (input.points3d[static_cast<size_t>(obs.point_index)] -
                                        input.poses_C[static_cast<size_t>(obs.image_index)]);
  Eigen::Vector2d projected;
  return point_camera.allFinite() && camera::project_camera_point(K, point_camera, &projected) &&
         projected.allFinite() && std::isfinite(obs.u) && std::isfinite(obs.v);
}

bool apply_camera_aware_ba_result(const BAInput& input, BAResult* result) {
  if (!result)
    return false;
  BAInput solved;
  solved.poses_R = result->poses_R;
  solved.poses_C = result->poses_C;
  solved.points3d = result->points3d;
  solved.cameras = result->cameras.empty() ? input.cameras : result->cameras;
  solved.image_camera_index = input.image_camera_index;
  solved.observations = input.observations;
  double sum = 0.0;
  int count = 0;
  std::vector<int> invalid;
  for (size_t i = 0; i < solved.observations.size(); ++i) {
    const BAObservation& obs = solved.observations[i];
    // Structurally invalid indices are ignored by the solver, as in the Ceres statistics.
    if (obs.image_index < 0 || static_cast<size_t>(obs.image_index) >= input.poses_R.size() ||
        obs.point_index < 0 || static_cast<size_t>(obs.point_index) >= input.points3d.size())
      continue;
    if (static_cast<size_t>(obs.image_index) < input.image_camera_index.size()) {
      const int c = input.image_camera_index[static_cast<size_t>(obs.image_index)];
      if (c < 0 || static_cast<size_t>(c) >= input.cameras.size())
        continue;
    }
    if (!ba_observation_projectable(solved, static_cast<int>(i))) {
      invalid.push_back(static_cast<int>(i));
      continue;
    }
    const size_t im = static_cast<size_t>(obs.image_index);
    const camera::Intrinsics& K =
        solved.cameras[static_cast<size_t>(solved.image_camera_index[im])];
    Eigen::Vector2d projected;
    camera::project_camera_point(
        K,
        solved.poses_R[im] *
            (solved.points3d[static_cast<size_t>(obs.point_index)] - solved.poses_C[im]),
        &projected);
    const double du = K.is_equirectangular()
                          ? camera::equirectangular_horizontal_delta(projected.x(), obs.u, K.width)
                          : projected.x() - obs.u;
    const double dv = projected.y() - obs.v;
    sum += du * du + dv * dv;
    ++count;
  }
  result->invalid_observation_indices = invalid;
  if (count == 0 || !invalid.empty() || !std::isfinite(sum)) {
    result->success = false;
    return false;
  }
  result->rmse_px = std::sqrt(sum / (2.0 * static_cast<double>(count)));
  return true;
}

bool global_bundle_analytic(const BAInput& input, BAResult* result, int max_iterations) {
  if (!result)
    return false;
  if (global_bundle_analytic_once(input, result, max_iterations))
    return true;
  if (!ba_uses_camera_aware_result(input.result_mode, input.cameras) ||
      result->invalid_observation_indices.empty())
    return false;

  // Retry from the original state without the observations that could not be projected.
  // The caller's input and stored reconstruction are left unchanged.
  const BAResult first_failure = *result;
  BAInput retry = input;
  retry.result_mode = BAResultMode::kCameraAware;
  std::vector<int> mapping(input.observations.size());
  for (size_t i = 0; i < mapping.size(); ++i)
    mapping[i] = static_cast<int>(i);
  std::vector<int> excluded;

  // Keep the original distortion-bound selection when observations are removed.
  if (retry.camera_total_obs.empty() && retry.relax_intrinsics_obs_threshold > 0) {
    retry.camera_total_obs.assign(input.cameras.size(), 0);
    for (const auto& obs : input.observations) {
      if (obs.image_index < 0 || static_cast<size_t>(obs.image_index) >= input.poses_R.size() ||
          static_cast<size_t>(obs.image_index) >= input.image_camera_index.size())
        continue;
      const int c = input.image_camera_index[static_cast<size_t>(obs.image_index)];
      if (c >= 0 && static_cast<size_t>(c) < input.cameras.size())
        ++retry.camera_total_obs[static_cast<size_t>(c)];
    }
  }

  BAResult current = first_failure;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (current.invalid_observation_indices.empty())
      break;
    std::vector<char> remove(retry.observations.size(), 0);
    size_t removed = 0;
    for (int index : current.invalid_observation_indices) {
      if (index >= 0 && static_cast<size_t>(index) < remove.size() &&
          !remove[static_cast<size_t>(index)]) {
        remove[static_cast<size_t>(index)] = 1;
        excluded.push_back(mapping[static_cast<size_t>(index)]);
        ++removed;
      }
    }
    if (removed == 0 || removed == retry.observations.size())
      break;
    std::vector<BAObservation> kept;
    std::vector<int> kept_mapping;
    kept.reserve(retry.observations.size() - removed);
    kept_mapping.reserve(retry.observations.size() - removed);
    for (size_t i = 0; i < retry.observations.size(); ++i) {
      if (!remove[i]) {
        kept.push_back(retry.observations[i]);
        kept_mapping.push_back(mapping[i]);
      }
    }
    retry.observations.swap(kept);
    mapping.swap(kept_mapping);
    LOG(WARNING) << "global_bundle_analytic: retrying without " << excluded.size()
                 << " unprojectable observations";
    current = BAResult{};
    if (global_bundle_analytic_once(retry, &current, max_iterations)) {
      std::sort(excluded.begin(), excluded.end());
      current.excluded_observation_indices = std::move(excluded);
      *result = std::move(current);
      return true;
    }
  }

  for (int index : current.invalid_observation_indices) {
    if (index >= 0 && static_cast<size_t>(index) < mapping.size())
      excluded.push_back(mapping[static_cast<size_t>(index)]);
  }
  std::sort(excluded.begin(), excluded.end());
  excluded.erase(std::unique(excluded.begin(), excluded.end()), excluded.end());
  *result = first_failure;
  result->invalid_observation_indices = std::move(excluded);
  return false;
}

} // namespace sfm
} // namespace insight
