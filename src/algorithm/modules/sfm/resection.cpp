/**
 * @file  resection.cpp
 * @brief Resection via GPU PnP RANSAC + lightweight Gauss-Newton pose refinement (6-DOF).
 */

#include "resection.h"
#include "../camera/equirectangular_camera.h"
#include "poselib_camera.h"
#include "track_mode.h"

#include "../camera/camera_utils.h"
#include "observation_depth.h"
#include "../geometry/gpu_geo_ransac.h"

#include <PoseLib/robust.h>
#include <PoseLib/solvers/p3p.h>

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <glog/logging.h>
#include <limits>
#include <random>
#include <unordered_set>
#include <vector>

namespace insight {
namespace sfm {

namespace {

ResectionBackend g_resection_backend = ResectionBackend::kGpuRansac;

/// Ensure GPU RANSAC (EGL) is initialised once for resection PnP.
static void ensure_gpu_geo_init() {
  static bool inited = false;
  if (inited)
    return;
  if (gpu_geo_init(nullptr) == 0)
    inited = true;
}

static poselib::Camera poselib_camera_from_intrinsics(const camera::Intrinsics& K) {
  return to_poselib_camera(K);
}

void float_rt_to_eigen(const float R[9], const float t[3], Eigen::Matrix3d* R_out,
                       Eigen::Vector3d* t_out) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      (*R_out)(i, j) = static_cast<double>(R[i * 3 + j]);
  (*t_out)(0) = static_cast<double>(t[0]);
  (*t_out)(1) = static_cast<double>(t[1]);
  (*t_out)(2) = static_cast<double>(t[2]);
}

/// Lightweight pose-only refinement: Gauss-Newton, 6-DOF (so3 + t), fixed 3D points.
/// Replaces the previous Ceres-based BA call; ~10x faster for single-image refinement.
static bool pose_refine_gn(const std::vector<Eigen::Vector3d>& pts3d,
                           const std::vector<Eigen::Vector2d>& pts2d, double fx, double fy,
                           double cx, double cy, const Eigen::Matrix3d& R_in,
                           const Eigen::Vector3d& t_in, Eigen::Matrix3d* R_out,
                           Eigen::Vector3d* t_out, double* rmse_px, int max_iterations) {
  if (!R_out || !t_out || pts3d.size() != pts2d.size() || pts3d.empty())
    return false;

  Eigen::Matrix3d R = R_in;
  Eigen::Vector3d t = t_in;
  const int n = static_cast<int>(pts3d.size());
  const double lambda_init = 1e-3; // LM damping start
  double lambda = lambda_init;

  auto evaluate_cost = [&](const Eigen::Matrix3d& R_eval, const Eigen::Vector3d& t_eval,
                           int* valid_count_out) -> double {
    double cost = 0.0;
    int valid_count = 0;
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3d p = R_eval * pts3d[i] + t_eval;
      if (p(2) < 1e-6)
        continue;
      const double inv_z = 1.0 / p(2);
      const double u_proj = fx * p(0) * inv_z + cx;
      const double v_proj = fy * p(1) * inv_z + cy;
      const double ru = u_proj - pts2d[i](0);
      const double rv = v_proj - pts2d[i](1);
      cost += ru * ru + rv * rv;
      ++valid_count;
    }
    if (valid_count_out)
      *valid_count_out = valid_count;
    return cost;
  };

  int valid_count = 0;
  double prev_cost = evaluate_cost(R, t, &valid_count);
  for (int iter = 0; iter < max_iterations; ++iter) {
    Eigen::Matrix<double, 6, 6> JtJ = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> Jtr = Eigen::Matrix<double, 6, 1>::Zero();
    double cost = 0.0;
    int used_obs = 0;

    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3d p = R * pts3d[i] + t; // camera-space
      if (p(2) < 1e-6)
        continue;
      const double inv_z = 1.0 / p(2);
      const double inv_z2 = inv_z * inv_z;
      const double u_proj = fx * p(0) * inv_z + cx;
      const double v_proj = fy * p(1) * inv_z + cy;
      const double ru = u_proj - pts2d[i](0);
      const double rv = v_proj - pts2d[i](1);
      cost += ru * ru + rv * rv;
      ++used_obs;

      // Jacobian of (u_proj, v_proj) w.r.t. [omega (so3), t]
      // du/dp = [fx/z, 0, -fx*px/z^2]
      // dv/dp = [0, fy/z, -fy*py/z^2]
      // dp/domega = -[p]_x (skew), dp/dt = I
      Eigen::Matrix<double, 2, 3> Jproj;
      Jproj(0, 0) = fx * inv_z;
      Jproj(0, 1) = 0.0;
      Jproj(0, 2) = -fx * p(0) * inv_z2;
      Jproj(1, 0) = 0.0;
      Jproj(1, 1) = fy * inv_z;
      Jproj(1, 2) = -fy * p(1) * inv_z2;

      // dp/domega = -[p]_x
      Eigen::Matrix3d skew_p;
      skew_p << 0.0, -p(2), p(1), p(2), 0.0, -p(0), -p(1), p(0), 0.0;
      // Jw = Jproj * (-skew_p)
      Eigen::Matrix<double, 2, 3> Jw = Jproj * (-skew_p);
      // Jt = Jproj
      // Full J row: [Jw | Jproj]  (6 cols)
      Eigen::Matrix<double, 2, 6> J;
      J.leftCols<3>() = Jw;
      J.rightCols<3>() = Jproj;

      Eigen::Vector2d r(ru, rv);
      JtJ += J.transpose() * J;
      Jtr += J.transpose() * r;
    }

    if (used_obs <= 0)
      break;

    // LM damping
    for (int d = 0; d < 6; ++d)
      JtJ(d, d) *= (1.0 + lambda);

    // Solve
    Eigen::Matrix<double, 6, 1> delta = JtJ.ldlt().solve(-Jtr);

    // Update pose: so3 perturbation for rotation, direct for translation
    Eigen::Vector3d omega = delta.head<3>();
    double angle = omega.norm();
    Eigen::Matrix3d R_new = R;
    if (angle > 1e-10) {
      Eigen::AngleAxisd aa(angle, omega / angle);
      R_new = aa.toRotationMatrix() * R;
    }
    Eigen::Vector3d t_new = t + delta.tail<3>();

    int new_valid_count = 0;
    const double new_cost = evaluate_cost(R_new, t_new, &new_valid_count);

    if (new_valid_count > 0 && new_cost < prev_cost) {
      R = R_new;
      t = t_new;
      lambda *= 0.5;
      prev_cost = new_cost;
      valid_count = new_valid_count;
    } else {
      lambda *= 2.0;
    }
    if (lambda > 1e8 || delta.norm() < 1e-10)
      break;
  }

  *R_out = R;
  *t_out = t;
  if (rmse_px)
    *rmse_px = std::sqrt(prev_cost / std::max(valid_count, 1));
  return true;
}

/// Pose-only LM refinement with full Brown-Conrady distortion model.
/// Observations pts2d are in *distorted* pixel space (original observations).
/// Jacobian chain: d(u,v)/d(omega,t) = d(u,v)/d(xd,yd) * d(xd,yd)/d(xn,yn) * d(xn,yn)/d(Xc) * d(Xc)/d(omega,t)
static bool pose_refine_gn(const std::vector<Eigen::Vector3d>& pts3d,
                           const std::vector<Eigen::Vector2d>& pts2d,
                           const camera::Intrinsics& K,
                           const Eigen::Matrix3d& R_in, const Eigen::Vector3d& t_in,
                           Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out,
                           double* rmse_px, int max_iterations) {
  if (!R_out || !t_out || pts3d.size() != pts2d.size() || pts3d.empty())
    return false;

  const double fx = K.fx, fy = K.fy, cx = K.cx, cy = K.cy;
  const double k1 = K.k1, k2 = K.k2, k3 = K.k3, p1 = K.p1, p2 = K.p2;

  // Project with distortion, return residual. Returns false if behind camera.
  auto project = [&](const Eigen::Matrix3d& R, const Eigen::Vector3d& t,
                     const Eigen::Vector3d& X, double& u_proj, double& v_proj) -> bool {
    const Eigen::Vector3d p = R * X + t;
    if (p(2) < 1e-6) return false;
    const double inv_z = 1.0 / p(2);
    const double xn = p(0) * inv_z, yn = p(1) * inv_z;
    const double r2 = xn*xn + yn*yn, r4 = r2*r2, r6 = r4*r2;
    const double rad = 1.0 + k1*r2 + k2*r4 + k3*r6;
    const double xd = xn*rad + 2.0*p2*xn*yn + p1*(r2 + 2.0*xn*xn);
    const double yd = yn*rad + 2.0*p1*xn*yn + p2*(r2 + 2.0*yn*yn);
    u_proj = fx*xd + cx;
    v_proj = fy*yd + cy;
    return true;
  };

  auto evaluate_cost = [&](const Eigen::Matrix3d& R, const Eigen::Vector3d& t,
                           int* valid_out) -> double {
    double cost = 0.0; int valid = 0;
    for (int i = 0; i < static_cast<int>(pts3d.size()); ++i) {
      double u, v;
      if (!project(R, t, pts3d[i], u, v)) continue;
      const double ru = u - pts2d[i](0), rv = v - pts2d[i](1);
      cost += ru*ru + rv*rv; ++valid;
    }
    if (valid_out) *valid_out = valid;
    return cost;
  };

  Eigen::Matrix3d R = R_in;
  Eigen::Vector3d t = t_in;
  double lambda = 1e-3;
  int valid_count = 0;
  double prev_cost = evaluate_cost(R, t, &valid_count);

  for (int iter = 0; iter < max_iterations; ++iter) {
    Eigen::Matrix<double, 6, 6> JtJ = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> Jtr = Eigen::Matrix<double, 6, 1>::Zero();
    int used = 0;

    for (int i = 0; i < static_cast<int>(pts3d.size()); ++i) {
      const Eigen::Vector3d p = R * pts3d[i] + t;
      if (p(2) < 1e-6) continue;
      const double inv_z = 1.0 / p(2), inv_z2 = inv_z * inv_z;
      const double xn = p(0)*inv_z, yn = p(1)*inv_z;
      const double r2 = xn*xn + yn*yn, r4 = r2*r2, r6 = r4*r2;
      const double rad = 1.0 + k1*r2 + k2*r4 + k3*r6;
      const double xd = xn*rad + 2.0*p2*xn*yn + p1*(r2 + 2.0*xn*xn);
      const double yd = yn*rad + 2.0*p1*xn*yn + p2*(r2 + 2.0*yn*yn);
      const double ru = fx*xd + cx - pts2d[i](0);
      const double rv = fy*yd + cy - pts2d[i](1);
      ++used;

      // d(xd,yd)/d(xn,yn) — 2×2 distortion Jacobian
      const double drad_dr2 = k1 + 2.0*k2*r2 + 3.0*k3*r4;
      // dxd/dxn = rad + xn*(2*xn*drad_dr2) + 2*p2*yn + p1*6*xn
      //         = rad + 2*xn^2*drad_dr2 + 2*p2*yn + 6*p1*xn
      const double dxd_dxn = rad + 2.0*xn*xn*drad_dr2 + 2.0*p2*yn + 6.0*p1*xn;
      const double dxd_dyn = 2.0*xn*yn*drad_dr2 + 2.0*p2*xn + 2.0*p1*yn;
      const double dyd_dxn = 2.0*xn*yn*drad_dr2 + 2.0*p1*yn + 2.0*p2*xn;
      const double dyd_dyn = rad + 2.0*yn*yn*drad_dr2 + 2.0*p1*xn + 6.0*p2*yn;

      // d(u,v)/d(xn,yn) = diag(fx,fy) * [[dxd_dxn, dxd_dyn],[dyd_dxn, dyd_dyn]]
      Eigen::Matrix<double, 2, 2> Jdist;
      Jdist(0,0) = fx*dxd_dxn; Jdist(0,1) = fx*dxd_dyn;
      Jdist(1,0) = fy*dyd_dxn; Jdist(1,1) = fy*dyd_dyn;

      // d(xn,yn)/d(Xc): xn=px/pz, yn=py/pz
      Eigen::Matrix<double, 2, 3> Jnorm;
      Jnorm(0,0) = inv_z;  Jnorm(0,1) = 0.0;    Jnorm(0,2) = -p(0)*inv_z2;
      Jnorm(1,0) = 0.0;    Jnorm(1,1) = inv_z;  Jnorm(1,2) = -p(1)*inv_z2;

      // d(u,v)/d(Xc)
      const Eigen::Matrix<double, 2, 3> Jpc = Jdist * Jnorm;

      // d(Xc)/d(omega,t): Xc = R*X + t, so d(Xc)/dt = I, d(Xc)/domega = -[Xc]_x
      Eigen::Matrix3d skew;
      skew << 0.0, -p(2), p(1), p(2), 0.0, -p(0), -p(1), p(0), 0.0;
      Eigen::Matrix<double, 2, 6> J;
      J.leftCols<3>() = Jpc * (-skew);
      J.rightCols<3>() = Jpc;

      Eigen::Vector2d r(ru, rv);
      JtJ += J.transpose() * J;
      Jtr += J.transpose() * r;
    }

    if (used <= 0) break;
    for (int d = 0; d < 6; ++d) JtJ(d,d) *= (1.0 + lambda);
    const Eigen::Matrix<double, 6, 1> delta = JtJ.ldlt().solve(-Jtr);

    Eigen::Matrix3d R_new = R;
    const Eigen::Vector3d omega = delta.head<3>();
    const double angle = omega.norm();
    if (angle > 1e-10)
      R_new = Eigen::AngleAxisd(angle, omega/angle).toRotationMatrix() * R;
    const Eigen::Vector3d t_new = t + delta.tail<3>();

    int new_valid = 0;
    const double new_cost = evaluate_cost(R_new, t_new, &new_valid);
    if (new_valid > 0 && new_cost < prev_cost) {
      R = R_new; t = t_new; lambda *= 0.5; prev_cost = new_cost; valid_count = new_valid;
    } else {
      lambda *= 2.0;
    }
    if (lambda > 1e8 || delta.norm() < 1e-10) break;
  }

  *R_out = R; *t_out = t;
  if (rmse_px) *rmse_px = std::sqrt(prev_cost / std::max(valid_count, 1));
  return true;
}

// Model-independent fallback used for OpenCV fisheye pose refinement.  The
// RANSAC hypothesis is camera-aware through PoseLib; this small numeric LM
// keeps the refinement in the original pixel domain without duplicating a
// second hand-derived fisheye Jacobian in the SfM module.
static bool camera_reprojection_residual(const camera::Intrinsics& K, const Eigen::Matrix3d& R,
                                         const Eigen::Vector3d& t, const Eigen::Vector3d& X,
                                         const Eigen::Vector2d& pixel, Eigen::Vector2d* residual) {
  Eigen::Vector2d projected;
  if (!camera::project_camera_point(K, R * X + t, &projected) || !projected.allFinite())
    return false;
  (*residual)(0) = K.is_equirectangular()
                       ? camera::equirectangular_horizontal_delta(projected.x(), pixel.x(), K.width)
                       : projected.x() - pixel.x();
  (*residual)(1) = projected.y() - pixel.y();
  return residual->allFinite();
}

static bool pose_refine_gn_camera(const std::vector<Eigen::Vector3d>& pts3d,
                                  const std::vector<Eigen::Vector2d>& pts2d,
                                  const camera::Intrinsics& K,
                                  const Eigen::Matrix3d& R_in,
                                  const Eigen::Vector3d& t_in,
                                  Eigen::Matrix3d* R_out,
                                  Eigen::Vector3d* t_out,
                                  double* rmse_px, int max_iterations) {
  if (!R_out || !t_out || pts3d.size() != pts2d.size() || pts3d.empty())
    return false;

  // A failed projection must increase the cost; a zero residual would reward moving points
  // outside the camera domain.
  const double penalty =
      std::max({1000.0, static_cast<double>(K.width), static_cast<double>(K.height)});
  auto evaluate = [&](const Eigen::Matrix3d& R, const Eigen::Vector3d& t,
                      Eigen::VectorXd* residuals, std::vector<char>* valid) {
    residuals->setZero(static_cast<Eigen::Index>(2 * pts3d.size()));
    valid->assign(pts3d.size(), 0);
    for (size_t i = 0; i < pts3d.size(); ++i) {
      Eigen::Vector2d residual(penalty, penalty);
      if (camera_reprojection_residual(K, R, t, pts3d[i], pts2d[i], &residual)) {
        (*valid)[i] = 1;
      } else {
        residual.setConstant(penalty);
      }
      (*residuals)(static_cast<Eigen::Index>(2 * i)) = residual.x();
      (*residuals)(static_cast<Eigen::Index>(2 * i + 1)) = residual.y();
    }
  };

  Eigen::Matrix3d R = R_in;
  Eigen::Vector3d t = t_in;
  Eigen::VectorXd residuals;
  std::vector<char> valid, valid_p, valid_m;
  evaluate(R, t, &residuals, &valid);
  double cost = residuals.squaredNorm();
  double lambda = 1e-3;
  constexpr double h = 1e-6;
  for (int iter = 0; iter < max_iterations; ++iter) {
    Eigen::MatrixXd J(residuals.size(), 6);
    for (int c = 0; c < 6; ++c) {
      Eigen::Matrix3d Rp = R, Rm = R;
      Eigen::Vector3d tp = t, tm = t;
      if (c < 3) {
        Rp = Eigen::AngleAxisd(h, Eigen::Vector3d::Unit(c)).toRotationMatrix() * R;
        Rm = Eigen::AngleAxisd(-h, Eigen::Vector3d::Unit(c)).toRotationMatrix() * R;
      } else {
        tp[c - 3] += h;
        tm[c - 3] -= h;
      }
      Eigen::VectorXd rp, rm;
      evaluate(Rp, tp, &rp, &valid_p);
      evaluate(Rm, tm, &rm, &valid_m);
      J.col(c) = (rp - rm) / (2.0 * h);
      for (size_t i = 0; i < pts3d.size(); ++i) {
        if (!valid[i] || !valid_p[i] || !valid_m[i]) {
          J(static_cast<Eigen::Index>(2 * i), c) = 0.0;
          J(static_cast<Eigen::Index>(2 * i + 1), c) = 0.0;
        }
      }
    }
    Eigen::Matrix<double, 6, 6> H = J.transpose() * J;
    H.diagonal().array() += lambda;
    const Eigen::Matrix<double, 6, 1> delta =
        H.ldlt().solve(-J.transpose() * residuals);
    if (!delta.allFinite())
      break;

    Eigen::Matrix3d R_new = R;
    const Eigen::Vector3d omega = delta.head<3>();
    if (omega.norm() > 1e-12)
      R_new = Eigen::AngleAxisd(omega.norm(), omega.normalized()).toRotationMatrix() * R;
    const Eigen::Vector3d t_new = t + delta.tail<3>();
    Eigen::VectorXd residuals_new;
    std::vector<char> valid_new;
    evaluate(R_new, t_new, &residuals_new, &valid_new);
    const double new_cost = residuals_new.squaredNorm();
    if (std::isfinite(new_cost) && new_cost < cost) {
      R = R_new;
      t = t_new;
      residuals = std::move(residuals_new);
      valid = std::move(valid_new);
      cost = new_cost;
      lambda *= 0.5;
    } else {
      lambda *= 2.0;
    }
    if (delta.norm() < 1e-9 || lambda > 1e10)
      break;
  }

  *R_out = R;
  *t_out = t;
  if (rmse_px)
    *rmse_px = std::sqrt(cost / static_cast<double>(pts3d.size()));
  return std::any_of(valid.begin(), valid.end(), [](char v) { return v != 0; });
}

// Remove inliers that cannot be projected by the refined pose and recompute the Euclidean
// per-point RMSE over the remaining inliers.
static bool finalize_camera_resection(const std::vector<Eigen::Vector3d>& pts3d,
                                      const std::vector<Eigen::Vector2d>& pts2d,
                                      const camera::Intrinsics& K, const Eigen::Matrix3d& R,
                                      const Eigen::Vector3d& t, int min_inliers,
                                      std::vector<char>* mask, int* inliers, double* rmse) {
  double cost = 0.0;
  int count = 0;
  for (size_t i = 0; i < mask->size(); ++i) {
    if (!(*mask)[i])
      continue;
    Eigen::Vector2d residual;
    if (i >= pts3d.size() || i >= pts2d.size() ||
        !camera_reprojection_residual(K, R, t, pts3d[i], pts2d[i], &residual)) {
      (*mask)[i] = 0;
      continue;
    }
    cost += residual.squaredNorm();
    ++count;
  }
  *inliers = count;
  *rmse = count > 0 ? std::sqrt(cost / static_cast<double>(count))
                    : std::numeric_limits<double>::infinity();
  return count > 0 && count >= min_inliers && std::isfinite(*rmse);
}

static double compute_pose_rmse_pinhole(const std::vector<Eigen::Vector3d>& pts3d,
                                        const std::vector<Eigen::Vector2d>& pts2d, double fx,
                                        double fy, double cx, double cy, const Eigen::Matrix3d& R,
                                        const Eigen::Vector3d& t) {
  if (pts3d.empty() || pts3d.size() != pts2d.size())
    return std::numeric_limits<double>::infinity();

  double cost = 0.0;
  int valid_count = 0;
  for (size_t i = 0; i < pts3d.size(); ++i) {
    const Eigen::Vector3d p = R * pts3d[i] + t;
    if (p(2) < 1e-6)
      continue;
    const double inv_z = 1.0 / p(2);
    const double u_proj = fx * p(0) * inv_z + cx;
    const double v_proj = fy * p(1) * inv_z + cy;
    const double du = u_proj - pts2d[i](0);
    const double dv = v_proj - pts2d[i](1);
    cost += du * du + dv * dv;
    ++valid_count;
  }
  if (valid_count <= 0)
    return std::numeric_limits<double>::infinity();
  return std::sqrt(cost / static_cast<double>(valid_count));
}

static void mark_pnp_outliers_deleted(TrackStore& store, const std::vector<int>& pnp_obs_ids,
                                      const std::vector<char>& inlier_mask) {
  if (pnp_obs_ids.size() != inlier_mask.size())
    return;
  for (size_t i = 0; i < pnp_obs_ids.size(); ++i) {
    if (!inlier_mask[i]) {
      if (store.has_components() && !store.twoview_neighbors().empty())
        store.mark_observation_deleted_restorable(pnp_obs_ids[i]);
      else
        store.mark_observation_deleted(pnp_obs_ids[i]);
    }
  }
}

static bool resection_poselib_pinhole(const std::vector<Eigen::Vector3d>& pts3d,
                                      const std::vector<Eigen::Vector2d>& pts2d, double fx,
                                      double fy, double cx, double cy, int min_inliers,
                                      double ransac_thresh_px, Eigen::Matrix3d* R_out,
                                      Eigen::Vector3d* t_out, int* inliers_out, double* rmse_px_out,
                                      std::vector<char>* inlier_mask_full_out,
                                      double min_inlier_ratio, int image_index) {
  if (!R_out || !t_out || pts3d.size() != pts2d.size() || pts3d.empty())
    return false;

  using Clock = std::chrono::steady_clock;
  auto t0 = Clock::now();

  std::vector<poselib::Point2D> points2d;
  std::vector<poselib::Point3D> points3d;
  points2d.reserve(pts2d.size());
  points3d.reserve(pts3d.size());
  for (size_t i = 0; i < pts2d.size(); ++i) {
    points2d.push_back(pts2d[i]);
    points3d.push_back(pts3d[i]);
  }

  poselib::AbsolutePoseOptions opt;
  if (sfm_random_seed() >= 0)
    opt.ransac.seed = static_cast<unsigned long>(sfm_random_seed());
  opt.max_error = ransac_thresh_px;
  opt.ransac.max_iterations = 10000;
  opt.ransac.min_iterations = 1000;
  opt.bundle.max_iterations = 250;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0, ransac_thresh_px);

  poselib::Image image;
  image.camera = poselib::Camera(poselib::CameraModelId::PINHOLE, {fx, fy, cx, cy});
  std::vector<char> inlier_mask;
  const poselib::RansacStats stats =
      poselib::estimate_absolute_pose(points2d, points3d, opt, &image, &inlier_mask);

  auto t1 = Clock::now();
  const int n_inliers = static_cast<int>(stats.num_inliers);
  static const bool diag_pnp_calls = [] {
    const char* value = std::getenv("ISAT_DIAG_PNP_CALLS");
    return value && value[0] == '1';
  }();
  if (diag_pnp_calls)
    LOG(INFO) << "[pnp_call] image=" << image_index << " points=" << pts3d.size()
              << " inliers=" << n_inliers << " ms="
              << std::chrono::duration<double, std::milli>(t1 - t0).count();
  if (inliers_out)
    *inliers_out = n_inliers;
  if (n_inliers < min_inliers) {
    VLOG(1) << "[PERF] resection_single_image(poselib)"
            << "  pts=" << pts3d.size() << "  poselib="
            << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << "ms"
            << "  FAILED inliers=" << n_inliers;
    return false;
  }

  Eigen::Matrix3d R = image.pose.R();
  Eigen::Vector3d t = image.pose.t;

  std::vector<Eigen::Vector3d> inlier_pts3d;
  std::vector<Eigen::Vector2d> inlier_pts2d;
  inlier_pts3d.reserve(static_cast<size_t>(n_inliers));
  inlier_pts2d.reserve(static_cast<size_t>(n_inliers));
  for (size_t i = 0; i < inlier_mask.size() && i < pts3d.size(); ++i) {
    if (!inlier_mask[i])
      continue;
    inlier_pts3d.push_back(pts3d[i]);
    inlier_pts2d.push_back(pts2d[i]);
  }

  Eigen::Matrix3d R_refined = R;
  Eigen::Vector3d t_refined = t;
  double gn_rmse = 0.0;
  if (!inlier_pts3d.empty()) {
    pose_refine_gn(inlier_pts3d, inlier_pts2d, fx, fy, cx, cy, R, t, &R_refined, &t_refined,
                   &gn_rmse, 10);
  }
  auto t2 = Clock::now();

  const double rmse =
      compute_pose_rmse_pinhole(inlier_pts3d, inlier_pts2d, fx, fy, cx, cy, R_refined, t_refined);
  VLOG(1) << "[PERF] resection_single_image(poselib)"
          << "  pts=" << pts3d.size() << "  inliers=" << n_inliers
          << "  poselib=" << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count()
          << "ms"
          << "  gn_refine="
          << std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count() << "ms"
          << "  rmse=" << rmse;
  if (rmse_px_out)
    *rmse_px_out = rmse;
  if (!is_resection_stable(n_inliers, static_cast<int>(pts3d.size()), rmse,
                           /*min_inlier_ratio=*/min_inlier_ratio,
                           /*max_rmse_px=*/std::max(6.0, 1.5 * ransac_thresh_px))) {
    VLOG(1) << "[PERF] resection_single_image(poselib)"
            << "  rejected_by_stability: inlier_ratio="
            << (pts3d.empty() ? 0.0
                              : static_cast<double>(n_inliers) / static_cast<double>(pts3d.size()))
            << "  rmse=" << rmse;
    return false;
  }

  if (inlier_mask_full_out)
    *inlier_mask_full_out = inlier_mask;

  *R_out = R_refined;
  *t_out = t_refined;
  return true;
}

static bool resection_spherical_camera(
    const std::vector<Eigen::Vector3d>& pts3d,
    const std::vector<Eigen::Vector2d>& pts2d,
    const camera::Intrinsics& K, int min_inliers, double threshold_px,
    Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out, int* inliers_out,
    double* rmse_px_out, std::vector<char>* inlier_mask_out,
    double min_inlier_ratio) {
  if (pts3d.size() != pts2d.size() || pts3d.size() < 3 || !K.is_valid())
    return false;
  std::vector<Eigen::Vector3d> bearings(pts2d.size());
  for (size_t i = 0; i < pts2d.size(); ++i) {
    if (!camera::pixel_to_bearing(K, pts2d[i], &bearings[i]))
      return false;
  }
  std::mt19937 rng(sfm_random_seed() >= 0 ? static_cast<unsigned>(sfm_random_seed()) : 0x53f3u);
  std::uniform_int_distribution<size_t> sample(0, pts3d.size() - 1);
  int best_count = 0;
  double best_error = std::numeric_limits<double>::infinity();
  Eigen::Matrix3d best_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d best_t = Eigen::Vector3d::Zero();
  std::vector<char> best_mask(pts3d.size(), 0);
  const double threshold_sq = threshold_px * threshold_px;
  for (int iteration = 0; iteration < 2000; ++iteration) {
    const size_t a = sample(rng), b = sample(rng), c = sample(rng);
    if (a == b || a == c || b == c)
      continue;
    const std::vector<Eigen::Vector3d> sample_bearings =
        {bearings[a], bearings[b], bearings[c]};
    const std::vector<Eigen::Vector3d> sample_points =
        {pts3d[a], pts3d[b], pts3d[c]};
    std::vector<poselib::CameraPose> poses;
    poselib::p3p(sample_bearings, sample_points, &poses);
    for (const auto& pose : poses) {
      const Eigen::Matrix3d R = pose.R();
      std::vector<char> mask(pts3d.size(), 0);
      int count = 0;
      double error = 0.0;
      for (size_t i = 0; i < pts3d.size(); ++i) {
        const Eigen::Vector3d camera_point = R * pts3d[i] + pose.t;
        if (camera_point.dot(bearings[i]) <= 0.0)
          continue;
        Eigen::Vector2d projected;
        if (!camera::project_camera_point(K, camera_point, &projected))
          continue;
        const double du = camera::equirectangular_horizontal_delta(
            projected.x(), pts2d[i].x(), K.width);
        const double dv = projected.y() - pts2d[i].y();
        const double error_sq = du * du + dv * dv;
        if (error_sq <= threshold_sq) {
          mask[i] = 1;
          ++count;
          error += error_sq;
        }
      }
      if (count > best_count || (count == best_count && error < best_error)) {
        best_count = count;
        best_error = error;
        best_mask = std::move(mask);
        best_R = R;
        best_t = pose.t;
      }
    }
  }
  if (best_count < min_inliers)
    return false;
  std::vector<Eigen::Vector3d> inlier_points;
  std::vector<Eigen::Vector2d> inlier_pixels;
  for (size_t i = 0; i < pts3d.size(); ++i) {
    if (!best_mask[i])
      continue;
    inlier_points.push_back(pts3d[i]);
    inlier_pixels.push_back(pts2d[i]);
  }
  double rmse = 0.0;
  if (!pose_refine_gn_camera(inlier_points, inlier_pixels, K, best_R, best_t, &best_R, &best_t,
                             &rmse, 20))
    return false;
  if (!finalize_camera_resection(pts3d, pts2d, K, best_R, best_t, min_inliers, &best_mask,
                                 &best_count, &rmse)) {
    if (inliers_out)
      *inliers_out = best_count;
    if (rmse_px_out)
      *rmse_px_out = rmse;
    return false;
  }
  if (!is_resection_stable(best_count, static_cast<int>(pts3d.size()),
                           rmse, min_inlier_ratio,
                           std::max(6.0, 1.5 * threshold_px)))
    return false;
  if (inliers_out) *inliers_out = best_count;
  if (rmse_px_out) *rmse_px_out = rmse;
  if (inlier_mask_out) *inlier_mask_out = std::move(best_mask);
  *R_out = best_R;
  *t_out = best_t;
  return true;
}

static bool resection_poselib_camera(
    const std::vector<Eigen::Vector3d>& pts3d,
    const std::vector<Eigen::Vector2d>& pts2d,
    const camera::Intrinsics& K, int min_inliers, double ransac_thresh_px,
    Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out, int* inliers_out,
    double* rmse_px_out, std::vector<char>* inlier_mask_full_out,
    double min_inlier_ratio) {
  if (!R_out || !t_out || pts3d.size() != pts2d.size() || pts3d.empty())
    return false;
  if (K.is_equirectangular())
    return resection_spherical_camera(
        pts3d, pts2d, K, min_inliers, ransac_thresh_px,
        R_out, t_out, inliers_out, rmse_px_out,
        inlier_mask_full_out, min_inlier_ratio);

  std::vector<poselib::Point2D> points2d;
  std::vector<poselib::Point3D> points3d_poselib;
  points2d.reserve(pts2d.size());
  points3d_poselib.reserve(pts3d.size());
  for (size_t i = 0; i < pts2d.size(); ++i) {
    points2d.push_back(pts2d[i]);
    points3d_poselib.push_back(pts3d[i]);
  }

  poselib::AbsolutePoseOptions opt;
  if (sfm_random_seed() >= 0)
    opt.ransac.seed = static_cast<unsigned long>(sfm_random_seed());
  opt.max_error = ransac_thresh_px;
  opt.ransac.max_iterations = 10000;
  opt.ransac.min_iterations = 1000;
  opt.bundle.max_iterations = 250;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0, ransac_thresh_px);

  poselib::Image image;
  image.camera = poselib_camera_from_intrinsics(K);
  std::vector<char> inlier_mask;
  const poselib::RansacStats stats =
      poselib::estimate_absolute_pose(points2d, points3d_poselib, opt,
                                      &image, &inlier_mask);
  const int n_inliers = static_cast<int>(stats.num_inliers);
  if (inliers_out)
    *inliers_out = n_inliers;
  if (n_inliers < min_inliers)
    return false;

  std::vector<Eigen::Vector3d> inlier_pts3d;
  std::vector<Eigen::Vector2d> inlier_pts2d;
  inlier_pts3d.reserve(static_cast<size_t>(n_inliers));
  inlier_pts2d.reserve(static_cast<size_t>(n_inliers));
  for (size_t i = 0; i < inlier_mask.size() && i < pts3d.size(); ++i) {
    if (!inlier_mask[i])
      continue;
    inlier_pts3d.push_back(pts3d[i]);
    inlier_pts2d.push_back(pts2d[i]);
  }

  Eigen::Matrix3d R_refined = image.pose.R();
  Eigen::Vector3d t_refined = image.pose.t;
  double rmse = std::numeric_limits<double>::infinity();
  if (inlier_pts3d.empty() ||
      !pose_refine_gn_camera(inlier_pts3d, inlier_pts2d, K, R_refined, t_refined, &R_refined,
                             &t_refined, &rmse, 20)) {
    if (rmse_px_out)
      *rmse_px_out = std::numeric_limits<double>::infinity();
    return false;
  }
  int refined_inliers = 0;
  const bool valid = finalize_camera_resection(pts3d, pts2d, K, R_refined, t_refined, min_inliers,
                                               &inlier_mask, &refined_inliers, &rmse);
  if (inliers_out)
    *inliers_out = refined_inliers;
  if (rmse_px_out)
    *rmse_px_out = rmse;
  if (!valid || !is_resection_stable(refined_inliers, static_cast<int>(pts3d.size()), rmse,
                                     min_inlier_ratio, std::max(6.0, 1.5 * ransac_thresh_px)))
    return false;
  if (inlier_mask_full_out)
    *inlier_mask_full_out = inlier_mask;
  *R_out = R_refined;
  *t_out = t_refined;
  return true;
}

} // namespace

int prune_resection_observations_reprojection(TrackStore* store, int image_index,
                                              const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                                              const camera::Intrinsics& K, double threshold_px,
                                              const std::vector<int>* only_obs_ids) {
  if (!store || threshold_px <= 0.0)
    return 0;
  const int n_images = store->num_images();
  if (image_index < 0 || image_index >= n_images)
    return 0;

  const double thresh_sq = threshold_px * threshold_px;
  int marked = 0;
  // For a candidate group, failing projection against the first XYZ does not
  // rule out a second model. Keep the observation available to the refiner.
  const auto reject = [&](int oid) {
    if (store->has_components() && !store->twoview_neighbors().empty())
      store->mark_observation_deleted_restorable(oid);
    else
      store->mark_observation_deleted(oid);
  };
  std::unordered_set<int> dirty_tracks;
  std::vector<int> obs_ids;
  store->get_image_observation_indices(image_index, &obs_ids);
  std::unordered_set<int> only;
  if (only_obs_ids)
    only.insert(only_obs_ids->begin(), only_obs_ids->end());

  for (int obs_id : obs_ids) {
    if (only_obs_ids && only.find(obs_id) == only.end())
      continue;
    if (!store->is_obs_valid(obs_id))
      continue;
    const int tid = store->obs_track_id(obs_id);
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;

    float tx, ty, tz;
    store->get_track_xyz(tid, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    const Eigen::Vector3d p = R * (X - C);
    Observation depth_obs;
    store->get_obs(obs_id, &depth_obs);
    if (!observation_in_front(K, R, C, X, static_cast<double>(depth_obs.u),
                              static_cast<double>(depth_obs.v))) {
      reject(obs_id);
      dirty_tracks.insert(tid);
      ++marked;
      continue;
    }

    Eigen::Vector2d predicted;
    if (!camera::project_camera_point(K, p, &predicted)) {
      reject(obs_id);
      dirty_tracks.insert(tid);
      ++marked;
      continue;
    }
    const double u_pred = predicted.x();
    const double v_pred = predicted.y();

    Observation obs;
    store->get_obs(obs_id, &obs);
    const double du = K.is_equirectangular()
        ? camera::equirectangular_horizontal_delta(
              static_cast<double>(obs.u), u_pred, K.width)
        : static_cast<double>(obs.u) - u_pred;
    const double dv = static_cast<double>(obs.v) - v_pred;
    if (du * du + dv * dv > thresh_sq) {
      reject(obs_id);
      dirty_tracks.insert(tid);
      ++marked;
    }
  }

  std::vector<int> track_obs_ids;
  for (int tid : dirty_tracks) {
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;
    track_obs_ids.clear();
    store->get_track_obs_ids(tid, &track_obs_ids);
    if (track_obs_ids.size() < 2)
      store->clear_track_xyz(tid);
  }
  return marked;
}

void resection_init_gpu() {
  if (resection_backend_uses_gpu(g_resection_backend))
    ensure_gpu_geo_init();
}

void set_resection_backend(ResectionBackend backend) { g_resection_backend = backend; }

ResectionBackend get_resection_backend() { return g_resection_backend; }

const char* resection_backend_name(ResectionBackend backend) {
  switch (backend) {
  case ResectionBackend::kGpuRansac:
    return "gpu";
  case ResectionBackend::kPoseLib:
    return "poselib";
  }
  return "unknown";
}

bool resection_backend_uses_gpu(ResectionBackend backend) {
  return backend == ResectionBackend::kGpuRansac;
}

bool is_resection_stable(int inlier_count, int total_correspondences, double rmse_px,
                         double min_inlier_ratio, double max_rmse_px) {
  if (total_correspondences <= 0)
    return false;
  double ratio = static_cast<double>(inlier_count) / static_cast<double>(total_correspondences);
  return ratio >= min_inlier_ratio && rmse_px <= max_rmse_px;
}

bool resection_single_image(TrackStore& store, int image_index, double fx, double fy, double cx,
                            double cy, Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out,
                            int min_inliers, double ransac_thresh_px, int* inliers_out,
                            double* rmse_px_out, double min_inlier_ratio, bool commit_outliers,
                            std::vector<int>* pnp_obs_ids_out,
                            std::vector<char>* inlier_mask_out,
                            const std::vector<int>* allowed_obs_ids) {
  if (!R_out || !t_out)
    return false;
  if (pnp_obs_ids_out)
    pnp_obs_ids_out->clear();
  if (inlier_mask_out)
    inlier_mask_out->clear();

  using Clock = std::chrono::steady_clock;
  auto t0 = Clock::now();

  std::vector<int> obs_ids_all;
  const int n_obs = store.get_image_observation_indices(image_index, &obs_ids_all);
  if (n_obs < static_cast<int>(min_inliers))
    return false;
  std::unordered_set<int> allowed_obs;
  if (allowed_obs_ids) {
    allowed_obs.insert(allowed_obs_ids->begin(), allowed_obs_ids->end());
    if (static_cast<int>(allowed_obs.size()) < min_inliers)
      return false;
  }

  std::vector<int> pnp_obs_ids;
  std::vector<Point3D2D> pts_pnp;
  pnp_obs_ids.reserve(static_cast<size_t>(n_obs));
  pts_pnp.reserve(static_cast<size_t>(n_obs));
  for (int obs_id : obs_ids_all) {
    if (allowed_obs_ids && allowed_obs.find(obs_id) == allowed_obs.end())
      continue;
    const int tid = store.obs_track_id(obs_id);
    if (!store.track_has_triangulated_xyz(tid))
      continue;
    Observation o;
    store.get_obs(obs_id, &o);
    float x, y, z;
    store.get_track_xyz(tid, &x, &y, &z);
    Point3D2D pt;
    pt.x = x;
    pt.y = y;
    pt.z = z;
    pt.u = o.u;
    pt.v = o.v;
    pnp_obs_ids.push_back(obs_id);
    pts_pnp.push_back(pt);
  }
  if (static_cast<int>(pts_pnp.size()) < min_inliers)
    return false;
  if (pnp_obs_ids_out)
    *pnp_obs_ids_out = pnp_obs_ids;

  if (g_resection_backend == ResectionBackend::kPoseLib) {
    std::vector<Eigen::Vector3d> pts3d;
    std::vector<Eigen::Vector2d> pts2d;
    pts3d.reserve(pts_pnp.size());
    pts2d.reserve(pts_pnp.size());
    for (const Point3D2D& pt : pts_pnp) {
      pts3d.emplace_back(static_cast<double>(pt.x), static_cast<double>(pt.y),
                         static_cast<double>(pt.z));
      pts2d.emplace_back(static_cast<double>(pt.u), static_cast<double>(pt.v));
    }
    std::vector<char> inlier_full;
    if (!resection_poselib_pinhole(pts3d, pts2d, fx, fy, cx, cy, min_inliers, ransac_thresh_px,
                                   R_out, t_out, inliers_out, rmse_px_out, &inlier_full,
                                   min_inlier_ratio, image_index))
      return false;
    if (inlier_mask_out)
      *inlier_mask_out = inlier_full;
    if (commit_outliers)
      mark_pnp_outliers_deleted(store, pnp_obs_ids, inlier_full);
    return true;
  }

  auto t1 = Clock::now(); // after data prep
  const int num_pts = static_cast<int>(pts_pnp.size());
  float K[9] = {static_cast<float>(fx),
                0.f,
                static_cast<float>(cx),
                0.f,
                static_cast<float>(fy),
                static_cast<float>(cy),
                0.f,
                0.f,
                1.f};
  const float thresh_sq = static_cast<float>(ransac_thresh_px * ransac_thresh_px);
  float R_init[9], t_init[3];
  std::vector<unsigned char> inlier_mask(static_cast<size_t>(num_pts), 0);

  ensure_gpu_geo_init();
  const int n_inliers =
      gpu_ransac_pnp(pts_pnp.data(), num_pts, K, R_init, t_init, thresh_sq, inlier_mask.data());

  auto t2 = Clock::now(); // after gpu_ransac_pnp
  if (n_inliers < min_inliers) {
    if (inliers_out)
      *inliers_out = n_inliers >= 0 ? n_inliers : 0;
    VLOG(1) << "[PERF] resection_single_image im=" << image_index << "  pts=" << num_pts
            << "  data_prep="
            << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << "ms"
            << "  gpu_ransac="
            << std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count() << "ms"
            << "  FAILED inliers=" << n_inliers;
    return false;
  }

  Eigen::Matrix3d R_eig;
  Eigen::Vector3d t_eig;
  float_rt_to_eigen(R_init, t_init, &R_eig, &t_eig);

  std::vector<Eigen::Vector3d> inlier_pts3d;
  std::vector<Eigen::Vector2d> inlier_pts2d;
  inlier_pts3d.reserve(static_cast<size_t>(n_inliers));
  inlier_pts2d.reserve(static_cast<size_t>(n_inliers));
  for (int i = 0; i < num_pts; ++i) {
    if (!inlier_mask[static_cast<size_t>(i)])
      continue;
    inlier_pts3d.push_back(Eigen::Vector3d(static_cast<double>(pts_pnp[static_cast<size_t>(i)].x),
                                           static_cast<double>(pts_pnp[static_cast<size_t>(i)].y),
                                           static_cast<double>(pts_pnp[static_cast<size_t>(i)].z)));
    inlier_pts2d.push_back(Eigen::Vector2d(static_cast<double>(pts_pnp[static_cast<size_t>(i)].u),
                                           static_cast<double>(pts_pnp[static_cast<size_t>(i)].v)));
  }

  Eigen::Matrix3d R_refined = R_eig;
  Eigen::Vector3d t_refined = t_eig;
  double rmse = 0.0;
  pose_refine_gn(inlier_pts3d, inlier_pts2d, fx, fy, cx, cy, R_eig, t_eig, &R_refined, &t_refined,
                 &rmse, 10);
  auto t3 = Clock::now(); // after GN refinement
  VLOG(1) << "[PERF] resection_single_image im=" << image_index << "  pts=" << num_pts
          << "  inliers=" << n_inliers << "  data_prep="
          << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << "ms"
          << "  gpu_ransac="
          << std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count() << "ms"
          << "  gn_refine="
          << std::chrono::duration_cast<std::chrono::milliseconds>(t3 - t2).count() << "ms"
          << "  rmse=" << rmse;
  if (rmse_px_out)
    *rmse_px_out = rmse;
  if (!is_resection_stable(n_inliers, num_pts, rmse,
                           /*min_inlier_ratio=*/min_inlier_ratio,
                           /*max_rmse_px=*/std::max(6.0, 1.5 * ransac_thresh_px))) {
    VLOG(1) << "[PERF] resection_single_image im=" << image_index
            << "  rejected_by_stability: inlier_ratio="
            << (num_pts > 0 ? static_cast<double>(n_inliers) / static_cast<double>(num_pts) : 0.0)
            << "  rmse=" << rmse;
    return false;
  }
  if (inliers_out)
    *inliers_out = n_inliers;
  if (inlier_mask_out) {
    inlier_mask_out->resize(static_cast<size_t>(num_pts));
    for (int i = 0; i < num_pts; ++i)
      (*inlier_mask_out)[static_cast<size_t>(i)] =
          inlier_mask[static_cast<size_t>(i)] ? 1 : 0;
  }
  if (commit_outliers) {
    std::vector<char> mask_char(static_cast<size_t>(num_pts));
    for (int i = 0; i < num_pts; ++i)
      mask_char[static_cast<size_t>(i)] = inlier_mask[static_cast<size_t>(i)] ? 1 : 0;
    mark_pnp_outliers_deleted(store, pnp_obs_ids, mask_char);
  }
  *R_out = R_refined;
  *t_out = t_refined;
  return true;
}

static bool
resection_single_image_impl(const camera::Intrinsics& K, TrackStore& store, int image_index,
                            Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out, int min_inliers,
                            double ransac_thresh_px, int* inliers_out, double* rmse_px_out,
                            double min_inlier_ratio, bool commit_outliers,
                            std::vector<int>* pnp_obs_ids_out, std::vector<char>* inlier_mask_out,
                            const std::vector<int>* allowed_obs_ids, bool camera_aware) {
  if (!K.has_distortion() && !K.is_fisheye() &&
      !K.is_equirectangular()) {
    return resection_single_image(store, image_index, K.fx, K.fy, K.cx, K.cy, R_out, t_out,
                                  min_inliers, ransac_thresh_px, inliers_out, rmse_px_out,
                                  min_inlier_ratio, commit_outliers, pnp_obs_ids_out,
                                  inlier_mask_out, allowed_obs_ids);
  }

  std::vector<int> obs_ids_all;
  const int n = store.get_image_observation_indices(image_index, &obs_ids_all);
  if (n < static_cast<int>(min_inliers))
    return false;
  std::unordered_set<int> allowed_obs;
  if (allowed_obs_ids) {
    allowed_obs.insert(allowed_obs_ids->begin(), allowed_obs_ids->end());
    if (static_cast<int>(allowed_obs.size()) < min_inliers)
      return false;
  }
  if (pnp_obs_ids_out)
    pnp_obs_ids_out->clear();
  if (inlier_mask_out)
    inlier_mask_out->clear();

  std::vector<float> u_raw(static_cast<size_t>(n)), v_raw(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    Observation o;
    store.get_obs(obs_ids_all[static_cast<size_t>(i)], &o);
    u_raw[static_cast<size_t>(i)] = o.u;
    v_raw[static_cast<size_t>(i)] = o.v;
  }

  // Default Brown cameras undistort observations and use the original pinhole solver below.
  // Fisheye, panorama, mixed-camera and calibrated projects keep RANSAC and refinement in
  // the original pixel domain.
  if (K.is_fisheye() || K.is_equirectangular() ||
      (camera_aware && g_resection_backend == ResectionBackend::kPoseLib)) {
    std::vector<int> pnp_obs_ids;
    std::vector<Eigen::Vector3d> pts3d;
    std::vector<Eigen::Vector2d> pts2d;
    pnp_obs_ids.reserve(static_cast<size_t>(n));
    pts3d.reserve(static_cast<size_t>(n));
    pts2d.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
      const int obs_id = obs_ids_all[static_cast<size_t>(i)];
      if (allowed_obs_ids && allowed_obs.find(obs_id) == allowed_obs.end())
        continue;
      const int tid = store.obs_track_id(obs_id);
      if (!store.track_has_triangulated_xyz(tid))
        continue;
      float x, y, z;
      store.get_track_xyz(tid, &x, &y, &z);
      pnp_obs_ids.push_back(obs_id);
      pts3d.emplace_back(static_cast<double>(x), static_cast<double>(y),
                         static_cast<double>(z));
      pts2d.emplace_back(static_cast<double>(u_raw[static_cast<size_t>(i)]),
                         static_cast<double>(v_raw[static_cast<size_t>(i)]));
    }
    if (static_cast<int>(pts3d.size()) < min_inliers)
      return false;
    if (pnp_obs_ids_out)
      *pnp_obs_ids_out = pnp_obs_ids;
    std::vector<char> inlier_full;
    if (!resection_poselib_camera(
            pts3d, pts2d, K, min_inliers, ransac_thresh_px, R_out, t_out,
            inliers_out, rmse_px_out, &inlier_full, min_inlier_ratio))
      return false;
    if (inlier_mask_out)
      *inlier_mask_out = inlier_full;
    if (commit_outliers)
      mark_pnp_outliers_deleted(store, pnp_obs_ids, inlier_full);
    return true;
  }

  std::vector<float> u_und(static_cast<size_t>(n)), v_und(static_cast<size_t>(n));
  camera::undistort_points(K, u_raw.data(), v_raw.data(), u_und.data(), v_und.data(), n);

  std::vector<int> pnp_obs_ids;
  std::vector<Point3D2D> pts_pnp;
  std::vector<double> u_raw_pnp, v_raw_pnp;
  pnp_obs_ids.reserve(static_cast<size_t>(n));
  pts_pnp.reserve(static_cast<size_t>(n));
  u_raw_pnp.reserve(static_cast<size_t>(n));
  v_raw_pnp.reserve(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    const int obs_id = obs_ids_all[static_cast<size_t>(i)];
    if (allowed_obs_ids && allowed_obs.find(obs_id) == allowed_obs.end())
      continue;
    const int tid = store.obs_track_id(obs_id);
    if (!store.track_has_triangulated_xyz(tid))
      continue;
    float x, y, z;
    store.get_track_xyz(tid, &x, &y, &z);
    Point3D2D pt;
    pt.x = x;
    pt.y = y;
    pt.z = z;
    pt.u = u_und[static_cast<size_t>(i)];
    pt.v = v_und[static_cast<size_t>(i)];
    pnp_obs_ids.push_back(obs_id);
    pts_pnp.push_back(pt);
    u_raw_pnp.push_back(static_cast<double>(u_raw[static_cast<size_t>(i)]));
    v_raw_pnp.push_back(static_cast<double>(v_raw[static_cast<size_t>(i)]));
  }
  if (static_cast<int>(pts_pnp.size()) < min_inliers)
    return false;
  if (pnp_obs_ids_out)
    *pnp_obs_ids_out = pnp_obs_ids;
  const int num_pts = static_cast<int>(pts_pnp.size());

  if (g_resection_backend == ResectionBackend::kPoseLib) {
    std::vector<Eigen::Vector3d> pts3d;
    std::vector<Eigen::Vector2d> pts2d;
    pts3d.reserve(pts_pnp.size());
    pts2d.reserve(pts_pnp.size());
    for (const Point3D2D& pt : pts_pnp) {
      pts3d.emplace_back(static_cast<double>(pt.x), static_cast<double>(pt.y),
                         static_cast<double>(pt.z));
      pts2d.emplace_back(static_cast<double>(pt.u), static_cast<double>(pt.v));
    }
    std::vector<char> inlier_full;
    if (!resection_poselib_pinhole(pts3d, pts2d, K.fx, K.fy, K.cx, K.cy, min_inliers,
                                   ransac_thresh_px, R_out, t_out, inliers_out, rmse_px_out,
                                   &inlier_full, min_inlier_ratio, image_index))
      return false;
    if (inlier_mask_out)
      *inlier_mask_out = inlier_full;
    if (commit_outliers)
      mark_pnp_outliers_deleted(store, pnp_obs_ids, inlier_full);
    return true;
  }

  const float fx = static_cast<float>(K.fx), fy = static_cast<float>(K.fy);
  const float cx = static_cast<float>(K.cx), cy = static_cast<float>(K.cy);
  float K_mat[9] = {fx, 0.f, cx, 0.f, fy, cy, 0.f, 0.f, 1.f};
  const float thresh_sq = static_cast<float>(ransac_thresh_px * ransac_thresh_px);
  float R_init[9], t_init[3];
  std::vector<unsigned char> inlier_mask(static_cast<size_t>(num_pts), 0);

  ensure_gpu_geo_init();

  const int n_inliers =
      gpu_ransac_pnp(pts_pnp.data(), num_pts, K_mat, R_init, t_init, thresh_sq, inlier_mask.data());
  if (n_inliers < min_inliers) {
    if (inliers_out)
      *inliers_out = n_inliers >= 0 ? n_inliers : 0;
    return false;
  }

  Eigen::Matrix3d R_eig;
  Eigen::Vector3d t_eig;
  float_rt_to_eigen(R_init, t_init, &R_eig, &t_eig);

  std::vector<Eigen::Vector3d> inlier_pts3d;
  std::vector<Eigen::Vector2d> inlier_pts2d_raw;
  inlier_pts3d.reserve(static_cast<size_t>(n_inliers));
  inlier_pts2d_raw.reserve(static_cast<size_t>(n_inliers));
  for (int i = 0; i < num_pts; ++i) {
    if (!inlier_mask[static_cast<size_t>(i)])
      continue;
    inlier_pts3d.push_back(Eigen::Vector3d(static_cast<double>(pts_pnp[static_cast<size_t>(i)].x),
                                           static_cast<double>(pts_pnp[static_cast<size_t>(i)].y),
                                           static_cast<double>(pts_pnp[static_cast<size_t>(i)].z)));
    // Use original distorted pixel obs for distortion-aware refinement.
    // pts_pnp is built in the same order as pnp_obs_ids / u_raw / v_raw.
    inlier_pts2d_raw.push_back(Eigen::Vector2d(
        u_raw_pnp[static_cast<size_t>(i)],
        v_raw_pnp[static_cast<size_t>(i)]));
  }

  Eigen::Matrix3d R_refined = R_eig;
  Eigen::Vector3d t_refined = t_eig;
  double rmse = 0.0;
  pose_refine_gn(inlier_pts3d, inlier_pts2d_raw, K, R_eig, t_eig, &R_refined, &t_refined,
                 &rmse, 20);
  if (rmse_px_out)
    *rmse_px_out = rmse;
  if (!is_resection_stable(n_inliers, num_pts, rmse,
                           /*min_inlier_ratio=*/min_inlier_ratio,
                           /*max_rmse_px=*/std::max(6.0, 1.5 * ransac_thresh_px)))
    return false;
  if (inliers_out)
    *inliers_out = n_inliers;
  if (inlier_mask_out) {
    inlier_mask_out->resize(static_cast<size_t>(num_pts));
    for (int i = 0; i < num_pts; ++i)
      (*inlier_mask_out)[static_cast<size_t>(i)] =
          inlier_mask[static_cast<size_t>(i)] ? 1 : 0;
  }
  if (commit_outliers) {
    std::vector<char> mask_char(static_cast<size_t>(num_pts));
    for (int i = 0; i < num_pts; ++i)
      mask_char[static_cast<size_t>(i)] = inlier_mask[static_cast<size_t>(i)] ? 1 : 0;
    mark_pnp_outliers_deleted(store, pnp_obs_ids, mask_char);
  }
  *R_out = R_refined;
  *t_out = t_refined;
  return true;
}

bool resection_single_image(const camera::Intrinsics& K, TrackStore& store, int image_index,
                            Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out, int min_inliers,
                            double ransac_thresh_px, int* inliers_out, double* rmse_px_out,
                            double min_inlier_ratio, bool commit_outliers,
                            std::vector<int>* pnp_obs_ids_out, std::vector<char>* inlier_mask_out,
                            const std::vector<int>* allowed_obs_ids) {
  return resection_single_image_impl(
      K, store, image_index, R_out, t_out, min_inliers, ransac_thresh_px, inliers_out, rmse_px_out,
      min_inlier_ratio, commit_outliers, pnp_obs_ids_out, inlier_mask_out, allowed_obs_ids, false);
}

bool resection_single_image_camera_aware(const camera::Intrinsics& K, TrackStore& store,
                                         int image_index, Eigen::Matrix3d* R_out,
                                         Eigen::Vector3d* t_out, int min_inliers,
                                         double ransac_thresh_px, int* inliers_out,
                                         double* rmse_px_out, double min_inlier_ratio,
                                         bool commit_outliers, std::vector<int>* pnp_obs_ids_out,
                                         std::vector<char>* inlier_mask_out,
                                         const std::vector<int>* allowed_obs_ids) {
  return resection_single_image_impl(
      K, store, image_index, R_out, t_out, min_inliers, ransac_thresh_px, inliers_out, rmse_px_out,
      min_inlier_ratio, commit_outliers, pnp_obs_ids_out, inlier_mask_out, allowed_obs_ids, true);
}

bool commit_resection_result(TrackStore& store, const std::vector<int>& pnp_obs_ids,
                             const std::vector<char>& inlier_mask) {
  if (pnp_obs_ids.empty() || pnp_obs_ids.size() != inlier_mask.size())
    return false;
  mark_pnp_outliers_deleted(store, pnp_obs_ids, inlier_mask);
  return true;
}

bool resection_direct_match(const camera::Intrinsics& K, TrackStore& store, int image_index,
                            const std::vector<DirectMatchCorrespondence>& correspondences,
                            Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out, int min_inliers,
                            double ransac_thresh_px, int* inliers_out, double* rmse_px_out,
                            std::vector<int>* pnp_obs_ids_out, std::vector<char>* inlier_mask_out) {
  if (!R_out || !t_out)
    return false;
  if (pnp_obs_ids_out)
    pnp_obs_ids_out->clear();
  if (inlier_mask_out)
    inlier_mask_out->clear();
  if (static_cast<int>(correspondences.size()) < min_inliers)
    return false;

  std::vector<int> pnp_obs_ids;
  std::vector<Eigen::Vector3d> pts3d;
  std::vector<Eigen::Vector2d> pts2d;
  pnp_obs_ids.reserve(correspondences.size());
  pts3d.reserve(correspondences.size());
  pts2d.reserve(correspondences.size());
  for (const auto& c : correspondences) {
    if (c.obs_id < 0 || c.track_id < 0 || !store.is_obs_valid(c.obs_id))
      continue;
    if (static_cast<int>(store.obs_image_index(c.obs_id)) != image_index)
      continue;
    if (!store.is_track_valid(c.track_id) || !store.track_has_triangulated_xyz(c.track_id))
      continue;
    float x, y, z;
    store.get_track_xyz(c.track_id, &x, &y, &z);
    pnp_obs_ids.push_back(c.obs_id);
    pts3d.emplace_back(static_cast<double>(x), static_cast<double>(y), static_cast<double>(z));
    pts2d.emplace_back(static_cast<double>(store.obs_u(c.obs_id)),
                       static_cast<double>(store.obs_v(c.obs_id)));
  }
  if (static_cast<int>(pts3d.size()) < min_inliers)
    return false;
  if (pnp_obs_ids_out)
    *pnp_obs_ids_out = pnp_obs_ids;
  std::vector<char> inlier_full;
  if (!resection_poselib_camera(pts3d, pts2d, K, min_inliers, ransac_thresh_px, R_out, t_out,
                                inliers_out, rmse_px_out, &inlier_full, /*min_inlier_ratio=*/0.0))
    return false;
  if (inlier_mask_out)
    *inlier_mask_out = inlier_full;
  return true;
}

bool resection_fisheye_points(const camera::Intrinsics& K,
                              const std::vector<Eigen::Vector3d>& points3d,
                              const std::vector<Eigen::Vector2d>& pixels, int min_inliers,
                              double ransac_thresh_px, Eigen::Matrix3d* R_out,
                              Eigen::Vector3d* t_out, int* inliers_out, double* rmse_px_out,
                              std::vector<char>* inlier_mask_out) {
  if (static_cast<int>(points3d.size()) < min_inliers)
    return false;
  return resection_poselib_camera(points3d, pixels, K, min_inliers, ransac_thresh_px, R_out, t_out,
                                  inliers_out, rmse_px_out, inlier_mask_out, 0.0);
}

bool attach_direct_match_inliers(TrackStore* store, const std::vector<int>& pnp_obs_ids,
                                 const std::vector<int>& pnp_track_ids,
                                 const std::vector<char>& inlier_mask) {
  if (!store || pnp_obs_ids.size() != inlier_mask.size() ||
      pnp_obs_ids.size() != pnp_track_ids.size())
    return false;
  for (size_t i = 0; i < pnp_obs_ids.size(); ++i) {
    if (!inlier_mask[i])
      continue;
    attach_observation_to_track(store, pnp_obs_ids[i], pnp_track_ids[i]);
  }
  return true;
}

int resection_image_grid_coverage(const TrackStore& store, int image_index, int grid_cols,
                                  int grid_rows) {
  std::vector<int> track_ids;
  std::vector<Observation> obs_list;
  const int n = store.get_image_track_observations(image_index, &track_ids, &obs_list);
  if (n == 0 || grid_cols <= 0 || grid_rows <= 0)
    return 0;
  std::vector<float> uu, vv;
  for (size_t i = 0; i < static_cast<size_t>(n); ++i) {
    if (!store.track_has_triangulated_xyz(track_ids[i]))
      continue;
    uu.push_back(obs_list[i].u);
    vv.push_back(obs_list[i].v);
  }
  if (uu.size() < 2u)
    return uu.empty() ? 0 : 1;
  float umin = uu[0], umax = uu[0], vmin = vv[0], vmax = vv[0];
  for (size_t i = 1; i < uu.size(); ++i) {
    if (uu[i] < umin)
      umin = uu[i];
    if (uu[i] > umax)
      umax = uu[i];
    if (vv[i] < vmin)
      vmin = vv[i];
    if (vv[i] > vmax)
      vmax = vv[i];
  }
  float ur = umax - umin, vr = vmax - vmin;
  if (ur < 1e-6f)
    ur = 1e-6f;
  if (vr < 1e-6f)
    vr = 1e-6f;
  std::vector<std::vector<bool>> cell_used(
      static_cast<size_t>(grid_rows), std::vector<bool>(static_cast<size_t>(grid_cols), false));
  for (size_t i = 0; i < uu.size(); ++i) {
    int c = static_cast<int>((uu[i] - umin) / ur * grid_cols);
    int r = static_cast<int>((vv[i] - vmin) / vr * grid_rows);
    if (c >= grid_cols)
      c = grid_cols - 1;
    if (r >= grid_rows)
      r = grid_rows - 1;
    if (c < 0)
      c = 0;
    if (r < 0)
      r = 0;
    cell_used[static_cast<size_t>(r)][static_cast<size_t>(c)] = true;
  }
  int cells = 0;
  for (int r = 0; r < grid_rows; ++r)
    for (int c = 0; c < grid_cols; ++c)
      if (cell_used[static_cast<size_t>(r)][static_cast<size_t>(c)])
        ++cells;
  return cells;
}

int resection_inlier_grid_coverage(const TrackStore& store,
                                   const std::vector<int>& pnp_obs_ids,
                                   const std::vector<char>& inlier_mask,
                                   int image_width, int image_height,
                                   int grid_cols, int grid_rows) {
  if (pnp_obs_ids.empty() || pnp_obs_ids.size() != inlier_mask.size() || image_width <= 0 ||
      image_height <= 0 || grid_cols <= 0 || grid_rows <= 0)
    return 0;

  std::vector<bool> used(static_cast<size_t>(grid_cols * grid_rows), false);
  for (size_t i = 0; i < pnp_obs_ids.size(); ++i) {
    if (!inlier_mask[i] || pnp_obs_ids[i] < 0 || !store.is_obs_valid(pnp_obs_ids[i]))
      continue;
    Observation obs;
    store.get_obs(pnp_obs_ids[i], &obs);
    if (!std::isfinite(obs.u) || !std::isfinite(obs.v) || obs.u < 0.f || obs.v < 0.f ||
        obs.u >= static_cast<float>(image_width) || obs.v >= static_cast<float>(image_height))
      continue;

    const int col = std::min(grid_cols - 1,
                             static_cast<int>(obs.u / static_cast<float>(image_width) * grid_cols));
    const int row = std::min(grid_rows - 1,
                             static_cast<int>(obs.v / static_cast<float>(image_height) * grid_rows));
    used[static_cast<size_t>(row * grid_cols + col)] = true;
  }
  return static_cast<int>(std::count(used.begin(), used.end(), true));
}

int choose_next_resection_image(const TrackStore& store,
                                const std::vector<bool>& registered_indices,
                                const std::vector<bool>* skip_indices, int min_grid_cells) {
  const int n_images = store.num_images();
  if (n_images == 0 || static_cast<int>(registered_indices.size()) != n_images)
    return -1;
  if (skip_indices && static_cast<int>(skip_indices->size()) != n_images)
    return -1;

  int best_image = -1;
  int best_count = 0;
  for (int im = 0; im < n_images; ++im) {
    if (registered_indices[static_cast<size_t>(im)])
      continue;
    if (skip_indices && (*skip_indices)[static_cast<size_t>(im)])
      continue;
    if (min_grid_cells > 0 && resection_image_grid_coverage(store, im, 4, 4) < min_grid_cells)
      continue;
    std::vector<int> track_ids;
    store.get_image_track_observations(im, &track_ids, nullptr);
    int count = 0;
    for (int tid : track_ids) {
      if (store.track_has_triangulated_xyz(tid))
        ++count;
    }
    if (count > best_count) {
      best_count = count;
      best_image = im;
    }
  }
  return best_image;
}

} // namespace sfm
} // namespace insight
