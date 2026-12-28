/**
 * @file  bundle_adjustment_analytic_test.cpp
 * @brief Unit tests for ReprojectionCostAnalytic, ReprojectionCostAnalyticWeighted,
 * global_bundle_analytic.
 *
 * Tests
 * ──────
 *  1. Zero-noise residual check (distorted camera, exact observations → residual ≈ 0).
 *  2. Jacobian gradient check (analytic vs. numeric-diff via ceres::GradientChecker).
 *  3. Convergence on noisy single-camera data (4 views, 100 points).
 *  4. Multi-camera convergence (2 cameras, 6 views, 200 pts).
 *  5. Zero-noise residual with scale (weighted cost 1/scale).
 *  6. Jacobian gradient check for weighted cost.
 *  7. Two-view one camera (2 images, same intrinsics via image_to_camera).
 *  8. Two-view two cameras (different intrinsics).
 *  9. Fix pose and fix point (constant parameter blocks).
 *
 * Build: test_ba_analytic (see sfm/CMakeLists.txt).
 */

#include "../camera/camera_types.h"
#include "../camera/camera_utils.h"
#include "bundle_adjustment_analytic.h"

#include <glog/logging.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ceres/ceres.h>
#include <ceres/gradient_checker.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <vector>

using insight::camera::Intrinsics;
using namespace insight::sfm;

// ─────────────────────────────────────────────────────────────────────────────
// Projection helper (q²-form R, Bentley distortion) – same model as cost func
// ─────────────────────────────────────────────────────────────────────────────

static bool project(const double* intr, const double* pose, const double* pt, double uv[2]) {
  const double fx = intr[kFx];
  const double sigma = intr[kSigma];
  const double cx = intr[kCx], cy = intr[kCy];
  const double k1 = intr[kK1], k2 = intr[kK2], k3 = intr[kK3];
  const double p1 = intr[kP1], p2 = intr[kP2];
  const double fy = sigma * fx;

  const double qx = pose[0], qy = pose[1], qz = pose[2], qw = pose[3];
  const double xx = qx * qx, yy = qy * qy, zz = qz * qz, ww = qw * qw;
  const double _xy = qx * qy, _xz = qx * qz, _xw = qx * qw;
  const double _yz = qy * qz, _yw = qy * qw, _zw = qz * qw;

  const double R00 = ww + xx - yy - zz, R01 = 2 * (_xy - _zw), R02 = 2 * (_xz + _yw);
  const double R10 = 2 * (_xy + _zw), R11 = ww - xx + yy - zz, R12 = 2 * (_yz - _xw);
  const double R20 = 2 * (_xz - _yw), R21 = 2 * (_yz + _xw), R22 = ww - xx - yy + zz;

  const double Xwx = pt[0] - pose[4], Xwy = pt[1] - pose[5], Xwz = pt[2] - pose[6];
  const double xc = R00 * Xwx + R01 * Xwy + R02 * Xwz;
  const double yc = R10 * Xwx + R11 * Xwy + R12 * Xwz;
  const double zc = R20 * Xwx + R21 * Xwy + R22 * Xwz;
  if (zc < 1e-12)
    return false;

  const double xu = xc / zc, yu = yc / zc;
  const double xu2 = xu * xu, yu2 = yu * yu;
  const double r2 = xu2 + yu2, r4 = r2 * r2, r6 = r4 * r2;
  const double rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
  const double dx = xu * rad + 2.0 * p2 * xu * yu + p1 * (r2 + 2.0 * xu2);
  const double dy = yu * rad + 2.0 * p1 * xu * yu + p2 * (r2 + 2.0 * yu2);
  uv[0] = fx * dx + cx;
  uv[1] = fy * dy + cy;
  return true;
}

// Build (R, t) for a camera at position C looking toward the origin.
static void look_at_origin(const Eigen::Vector3d& C, Eigen::Matrix3d* R_out,
                           Eigen::Vector3d* t_out) {
  const Eigen::Vector3d z = (Eigen::Vector3d::Zero() - C).normalized();
  Eigen::Vector3d up(0, 1, 0);
  if (std::abs(z.dot(up)) > 0.95)
    up = Eigen::Vector3d(0, 0, 1);
  const Eigen::Vector3d x = up.cross(z).normalized();
  const Eigen::Vector3d y = z.cross(x);
  R_out->row(0) = x.transpose();
  R_out->row(1) = y.transpose();
  R_out->row(2) = z.transpose();
  *t_out = -(*R_out) * C;
}

// (R, t) → pose[7] = [qx, qy, qz, qw, Cx, Cy, Cz]
static void Rt_to_pose(const Eigen::Matrix3d& R, const Eigen::Vector3d& t, double pose[7]) {
  const Eigen::Vector3d C = -R.transpose() * t;
  const Eigen::Quaterniond q(R);
  pose[0] = q.x();
  pose[1] = q.y();
  pose[2] = q.z();
  pose[3] = q.w();
  pose[4] = C.x();
  pose[5] = C.y();
  pose[6] = C.z();
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 1 – Zero-noise residual
// ─────────────────────────────────────────────────────────────────────────────

static int test_zero_noise_residual() {
  std::cout << "[Test 1] Zero-noise residual check\n";

  double intr[kAnalyticIntrCount] = {800.0, 1.0, 320.0, 240.0, 0.01, -0.002, 0.0005, 0.001, 0.001};
  double pose[7] = {0, 0, 0, 1, 0, 0, 0}; // identity, centre at origin
  double pt[3] = {0.5, -0.3, 5.0};

  double uv[2];
  if (!project(intr, pose, pt, uv)) {
    std::cerr << "  projection failed\n";
    return 1;
  }

  double res[2];
  const double* params[3] = {intr, pose, pt};
  ReprojectionCostAnalytic cost(uv[0], uv[1]);
  cost.Evaluate(params, res, nullptr);

  if (std::abs(res[0]) > 1e-8 || std::abs(res[1]) > 1e-8) {
    std::cerr << "  FAIL: residuals = (" << res[0] << ", " << res[1] << ")\n";
    return 1;
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 2 – Gradient (Jacobian) check
// ─────────────────────────────────────────────────────────────────────────────

static int test_jacobian_gradient_check() {
  std::cout << "[Test 2] Jacobian gradient check (analytic vs. numeric)\n";

  double intr[kAnalyticIntrCount] = {600.0, 1.02, 400.0, 300.0, 0.05, -0.01, 0.001, 0.002, -0.001};
  const Eigen::AngleAxisd aa(0.26, Eigen::Vector3d(0.3, 1.0, 0.1).normalized());
  const Eigen::Quaterniond q_gt(aa);
  const Eigen::Vector3d C_gt(1.0, -0.5, 0.2);
  double pose[7] = {q_gt.x(), q_gt.y(), q_gt.z(), q_gt.w(), C_gt.x(), C_gt.y(), C_gt.z()};
  double pt[3] = {0.8, 0.4, 6.0};

  double uv[2];
  if (!project(intr, pose, pt, uv)) {
    std::cerr << "  projection failed\n";
    return 1;
  }

  ceres::CostFunction* cost = new ReprojectionCostAnalytic(uv[0], uv[1]);

  ceres::NumericDiffOptions ndiff;
  ceres::GradientChecker checker(cost, nullptr, ndiff);
  std::vector<double*> params_vec = {intr, pose, pt};

  ceres::GradientChecker::ProbeResults probe;
  if (!checker.Probe(params_vec.data(), 1e-4, &probe)) {
    std::cerr << "  FAIL: max relative error = " << probe.maximum_relative_error << "\n";
    std::cerr << "  " << probe.error_log << "\n";
    return 1;
  }
  std::cout << "  PASS: max relative error = " << probe.maximum_relative_error << "\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 3 – Convergence (single camera, 4 views, 100 points)
// ─────────────────────────────────────────────────────────────────────────────

static int test_convergence_single_camera() {
  std::cout << "[Test 3] Single-camera convergence (4 views, 100 pts)\n";

  const double f_gt = 800.0;
  const double sigma_gt = 1.0;
  const double cx_gt = 320.0, cy_gt = 240.0;
  const double k1_gt = 0.02, k2_gt = -0.005, k3_gt = 0.0;
  const double p1_gt = 0.001, p2_gt = -0.001;

  double intr_gt[kAnalyticIntrCount] = {f_gt,  sigma_gt, cx_gt, cy_gt, k1_gt,
                                        k2_gt, k3_gt,    p1_gt, p2_gt};

  const int n_cams = 4, n_pts = 100;
  const Eigen::Vector3d cam_pos[4] = {{0, 0, -10}, {5, 0, -10}, {-3, 2, -10}, {1, -3, -9}};

  std::vector<Eigen::Matrix3d> R_gt(n_cams);
  std::vector<Eigen::Vector3d> t_gt(n_cams);
  for (int i = 0; i < n_cams; ++i)
    look_at_origin(cam_pos[i], &R_gt[i], &t_gt[i]);

  std::mt19937 rng(1234);
  std::uniform_real_distribution<double> dxy(-2.0, 2.0);
  std::uniform_real_distribution<double> dz(2.0, 6.0);
  std::normal_distribution<double> noise(0.0, 0.5);

  std::vector<Eigen::Vector3d> pts_gt(n_pts);
  for (auto& p : pts_gt)
    p = {dxy(rng), dxy(rng), dz(rng)};

  BAInput input;
  input.poses_R = R_gt;
  // Convert t → C: C_i = -R_iᵀ · t_i
  input.poses_C.resize(t_gt.size());
  for (size_t i = 0; i < t_gt.size(); ++i)
    input.poses_C[i] = -R_gt[i].transpose() * t_gt[i];
  input.points3d = pts_gt;
  input.optimize_intrinsics = true;
  input.fix_intrinsics_flags.resize(1);
  input.fix_intrinsics_flags[0] = kFixIntrSigma;

  Intrinsics K;
  K.fx = f_gt;
  K.fy = sigma_gt * f_gt;
  K.cx = cx_gt;
  K.cy = cy_gt;
  K.k1 = k1_gt;
  K.k2 = k2_gt;
  K.k3 = k3_gt;
  K.p1 = p1_gt;
  K.p2 = p2_gt;
  input.cameras.push_back(K);
  input.image_camera_index.assign(n_cams, 0);

  for (int i = 0; i < n_cams; ++i) {
    double pose_d[7];
    Rt_to_pose(R_gt[i], t_gt[i], pose_d);
    for (int j = 0; j < n_pts; ++j) {
      double uv[2], pt[3] = {pts_gt[j].x(), pts_gt[j].y(), pts_gt[j].z()};
      if (!project(intr_gt, pose_d, pt, uv))
        continue;
      uv[0] += noise(rng);
      uv[1] += noise(rng);
      BAObservation obs;
      obs.image_index = i;
      obs.point_index = j;
      obs.u = uv[0];
      obs.v = uv[1];
      input.observations.push_back(obs);
    }
  }

  auto t0 = std::chrono::high_resolution_clock::now();
  BAResult result;
  const bool ok = global_bundle_analytic(input, &result, 100);
  auto t1 = std::chrono::high_resolution_clock::now();
  const double elapsed = std::chrono::duration<double>(t1 - t0).count();

  if (!ok || !result.success) {
    std::cerr << "  FAIL: solver returned false\n";
    return 1;
  }
  std::cout << "  Time: " << elapsed << " s, RMSE: " << result.rmse_px << " px\n";
  if (result.rmse_px > 0.6) {
    std::cerr << "  FAIL: RMSE too high\n";
    return 1;
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 4 – Multi-camera convergence
// ─────────────────────────────────────────────────────────────────────────────

static int test_convergence_multi_camera_timing() {
  std::cout << "[Test 4] Multi-camera convergence + timing (2 cameras, 6 views, 200 pts)\n";

  const int n_cams = 6, n_pts = 200;

  Intrinsics K0, K1;
  K0.fx = 900.0;
  K0.fy = 900.0;
  K0.cx = 400.0;
  K0.cy = 300.0;
  K0.k1 = 0.03;
  K0.k2 = -0.008;
  K0.k3 = 0.0;
  K0.p1 = 0.0015;
  K0.p2 = -0.001;
  K1.fx = 600.0;
  K1.fy = 600.0;
  K1.cx = 320.0;
  K1.cy = 240.0;
  K1.k1 = 0.01;
  K1.k2 = 0.0;
  K1.k3 = 0.0;
  K1.p1 = 0.0;
  K1.p2 = 0.0;

  double intr0[kAnalyticIntrCount] = {K0.fx, 1.0, K0.cx, K0.cy, K0.k1, K0.k2, K0.k3, K0.p1, K0.p2};
  double intr1[kAnalyticIntrCount] = {K1.fx, 1.0, K1.cx, K1.cy, K1.k1, K1.k2, K1.k3, K1.p1, K1.p2};

  std::vector<Eigen::Matrix3d> R_gt(n_cams);
  std::vector<Eigen::Vector3d> t_gt(n_cams);
  for (int i = 0; i < n_cams; ++i) {
    const double angle = i * (2.0 * M_PI / n_cams);
    const Eigen::Vector3d C(8.0 * std::cos(angle), 0.0, 8.0 * std::sin(angle));
    look_at_origin(C, &R_gt[i], &t_gt[i]);
  }

  std::mt19937 rng(42);
  std::uniform_real_distribution<double> dxy(-3.0, 3.0);
  std::uniform_real_distribution<double> dz(2.0, 6.0);
  std::normal_distribution<double> noise(0.0, 0.3);

  std::vector<Eigen::Vector3d> pts_gt(n_pts);
  for (auto& p : pts_gt)
    p = {dxy(rng), dxy(rng), dz(rng)};

  std::vector<int> cam_assign(n_cams);
  for (int i = 0; i < n_cams; ++i)
    cam_assign[i] = (i % 2 == 0) ? 0 : 1;

  BAInput input;
  input.poses_R = R_gt;
  // Convert t → C: C_i = -R_iᵀ · t_i
  input.poses_C.resize(t_gt.size());
  for (size_t i = 0; i < t_gt.size(); ++i)
    input.poses_C[i] = -R_gt[i].transpose() * t_gt[i];
  input.points3d = pts_gt;
  input.cameras.push_back(K0);
  input.cameras.push_back(K1);
  input.image_camera_index = cam_assign;
  input.optimize_intrinsics = false;

  for (int i = 0; i < n_cams; ++i) {
    double pose_d[7];
    Rt_to_pose(R_gt[i], t_gt[i], pose_d);
    const double* intr = (cam_assign[i] == 0) ? intr0 : intr1;
    for (int j = 0; j < n_pts; ++j) {
      double uv[2], pt[3] = {pts_gt[j].x(), pts_gt[j].y(), pts_gt[j].z()};
      if (!project(intr, pose_d, pt, uv))
        continue;
      uv[0] += noise(rng);
      uv[1] += noise(rng);
      BAObservation obs;
      obs.image_index = i;
      obs.point_index = j;
      obs.u = uv[0];
      obs.v = uv[1];
      input.observations.push_back(obs);
    }
  }

  auto ta0 = std::chrono::high_resolution_clock::now();
  BAResult res_a;
  const bool ok_a = global_bundle_analytic(input, &res_a, 100);
  auto ta1 = std::chrono::high_resolution_clock::now();
  const double time_a = std::chrono::duration<double>(ta1 - ta0).count();

  std::cout << "  Analytic BA: ok=" << ok_a << "  RMSE=" << res_a.rmse_px << " px  time=" << time_a
            << " s\n";

  if (!ok_a || !res_a.success) {
    std::cerr << "  FAIL: analytic BA failed\n";
    return 1;
  }
  if (res_a.rmse_px > 0.35) {
    std::cerr << "  FAIL: analytic RMSE too high\n";
    return 1;
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 5 – Zero-noise residual with scale (weighted cost)
// ─────────────────────────────────────────────────────────────────────────────

static int test_zero_noise_residual_with_scale() {
  std::cout << "[Test 5] Zero-noise residual with scale (weighted cost)\n";

  double intr[kAnalyticIntrCount] = {800.0, 1.0, 320.0, 240.0, 0.01, -0.002, 0.0005, 0.001, 0.001};
  double pose[7] = {0, 0, 0, 1, 0, 0, 0};
  double pt[3] = {0.5, -0.3, 5.0};

  double uv[2];
  if (!project(intr, pose, pt, uv)) {
    std::cerr << "  projection failed\n";
    return 1;
  }

  const double scale = 2.0;
  double res[2];
  const double* params[3] = {intr, pose, pt};
  ReprojectionCostAnalyticWeighted cost(uv[0], uv[1], scale);
  cost.Evaluate(params, res, nullptr);

  if (std::abs(res[0]) > 1e-8 || std::abs(res[1]) > 1e-8) {
    std::cerr << "  FAIL: weighted residuals = (" << res[0] << ", " << res[1] << ")\n";
    return 1;
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 6 – Jacobian gradient check (weighted cost)
// ─────────────────────────────────────────────────────────────────────────────

static int test_jacobian_weighted() {
  std::cout << "[Test 6] Jacobian gradient check (weighted cost)\n";

  double intr[kAnalyticIntrCount] = {600.0, 1.02, 400.0, 300.0, 0.05, -0.01, 0.001, 0.002, -0.001};
  const Eigen::AngleAxisd aa(0.26, Eigen::Vector3d(0.3, 1.0, 0.1).normalized());
  const Eigen::Quaterniond q_gt(aa);
  const Eigen::Vector3d C_gt(1.0, -0.5, 0.2);
  double pose[7] = {q_gt.x(), q_gt.y(), q_gt.z(), q_gt.w(), C_gt.x(), C_gt.y(), C_gt.z()};
  double pt[3] = {0.8, 0.4, 6.0};

  double uv[2];
  if (!project(intr, pose, pt, uv)) {
    std::cerr << "  projection failed\n";
    return 1;
  }

  const double scale = 1.5;
  ceres::CostFunction* cost = new ReprojectionCostAnalyticWeighted(uv[0], uv[1], scale);
  ceres::NumericDiffOptions ndiff;
  ceres::GradientChecker checker(cost, nullptr, ndiff);
  std::vector<double*> params_vec = {intr, pose, pt};

  ceres::GradientChecker::ProbeResults probe;
  if (!checker.Probe(params_vec.data(), 1e-4, &probe)) {
    std::cerr << "  FAIL: max relative error = " << probe.maximum_relative_error << "\n";
    std::cerr << "  " << probe.error_log << "\n";
    return 1;
  }
  std::cout << "  PASS: max relative error = " << probe.maximum_relative_error << "\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 7 – OpenCV fisheye residual/Jacobian and staged intrinsics
// ─────────────────────────────────────────────────────────────────────────────

static int test_fisheye_projection_and_ba(uint32_t seed = 17) {
  std::cout << "[Test 7] OpenCV fisheye pixel residual/Jacobian + staged BA\n";

  Intrinsics K_gt;
  K_gt.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K_gt.fx = 700.0;
  K_gt.fy = 705.0;
  K_gt.cx = 320.0;
  K_gt.cy = 240.0;
  K_gt.width = 640;
  K_gt.height = 480;
  K_gt.k1 = -0.08;
  K_gt.k2 = 0.012;
  K_gt.k3 = -0.001;
  K_gt.k4 = 0.0002;
  K_gt.allow_refinement = true;

  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  // Avoid the exact identity quaternion here: at identity, dR/dqw is
  // mathematically zero and finite-difference gradient checking only sees
  // round-off noise in that column.
  look_at_origin(Eigen::Vector3d(0.5, 0.3, -10.0), &R, &t);
  const Eigen::Vector3d point(2.2, -1.1, 5.0);
  Eigen::Vector2d pixel;
  if (!insight::camera::project_camera_point(K_gt, R * point + t, &pixel)) {
    std::cerr << "  FAIL: fisheye projection failed\n";
    return 1;
  }

  double intr[kAnalyticIntrCount] = {K_gt.fx, K_gt.fy / K_gt.fx, K_gt.cx, K_gt.cy, K_gt.k1,
                                     K_gt.k2, K_gt.k3,           0.0,     0.0,     K_gt.k4};
  double pose[7];
  Rt_to_pose(R, t, pose);
  double pt[3] = {point.x(), point.y(), point.z()};
  const double* params[3] = {intr, pose, pt};
  ReprojectionCostAnalytic cost(pixel.x(), pixel.y(),
                                insight::camera::CameraModelType::kOpenCVFisheye);
  double residuals[2];
  if (!cost.Evaluate(params, residuals, nullptr) || std::hypot(residuals[0], residuals[1]) > 1e-8) {
    std::cerr << "  FAIL: fisheye zero residual\n";
    return 1;
  }

  ceres::CostFunction* gradient_cost = new ReprojectionCostAnalytic(
      pixel.x(), pixel.y(), insight::camera::CameraModelType::kOpenCVFisheye);
  ceres::NumericDiffOptions ndiff;
  ceres::GradientChecker checker(gradient_cost, nullptr, ndiff);
  std::vector<double*> params_vec = {intr, pose, pt};
  ceres::GradientChecker::ProbeResults probe;
  if (!checker.Probe(params_vec.data(), 1e-5, &probe)) {
    std::cerr << "  FAIL: fisheye Jacobian: " << probe.error_log << "\n";
    return 1;
  }

  const int n_views = 4;
  const int n_points = 120;
  std::vector<Eigen::Matrix3d> poses_R(n_views);
  std::vector<Eigen::Vector3d> poses_C(n_views);
  const Eigen::Vector3d centers[n_views] = {
      {0.0, 0.0, -10.0}, {2.0, 0.0, -10.0}, {-2.0, 1.0, -10.0}, {0.5, -2.0, -9.5}};
  for (int i = 0; i < n_views; ++i) {
    Eigen::Vector3d ti;
    look_at_origin(centers[i], &poses_R[i], &ti);
    poses_C[i] = centers[i];
  }

  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> dxy(-4.0, 4.0);
  std::uniform_real_distribution<double> dz(2.0, 8.0);
  std::normal_distribution<double> noise(0.0, 0.2);
  std::vector<Eigen::Vector3d> points;
  points.reserve(n_points);
  for (int i = 0; i < n_points; ++i)
    points.emplace_back(dxy(rng), dxy(rng), dz(rng));

  Intrinsics K_init = K_gt;
  K_init.fx = 735.0;
  K_init.fy = 740.0;
  K_init.k1 = -0.03;
  K_init.k2 = -0.002;
  K_init.k3 = 0.0;
  K_init.k4 = 0.0;

  BAInput input;
  input.poses_R = poses_R;
  input.poses_C = poses_C;
  input.points3d = points;
  input.cameras = {K_init};
  input.image_camera_index.assign(n_views, 0);
  input.optimize_intrinsics = true;
  input.fix_pose.assign(n_views, true);
  input.fix_point.assign(n_points, true);
  input.fix_intrinsics_flags = {
      static_cast<uint32_t>(kFixIntrSigma) | static_cast<uint32_t>(kFixIntrCx) |
      static_cast<uint32_t>(kFixIntrCy) | static_cast<uint32_t>(kFixIntrK3) |
      static_cast<uint32_t>(kFixIntrP1) | static_cast<uint32_t>(kFixIntrP2) |
      static_cast<uint32_t>(kFixIntrK4)};

  for (int image = 0; image < n_views; ++image) {
    for (int point_index = 0; point_index < n_points; ++point_index) {
      Eigen::Vector2d observed;
      if (!insight::camera::project_camera_point(
              K_gt, poses_R[image] * (points[point_index] - poses_C[image]), &observed))
        continue;
      BAObservation observation;
      observation.image_index = image;
      observation.point_index = point_index;
      observation.u = observed.x() + noise(rng);
      observation.v = observed.y() + noise(rng);
      input.observations.push_back(observation);
    }
  }

  BAResult result;
  if (!global_bundle_analytic(input, &result, 120) || !result.success || result.cameras.empty()) {
    std::cerr << "  FAIL: fisheye BA did not solve\n";
    return 1;
  }
  if (result.rmse_px > 0.6 || std::abs(result.cameras[0].fx - K_gt.fx) > 45.0 ||
      std::abs(result.cameras[0].k1 - K_gt.k1) > 0.06) {
    std::cerr << "  FAIL: fisheye BA RMSE=" << result.rmse_px << " fx=" << result.cameras[0].fx
              << " k1=" << result.cameras[0].k1 << "\n";
    return 1;
  }
  if (std::abs(result.cameras[0].p1) > 1e-12 || std::abs(result.cameras[0].p2) > 1e-12) {
    std::cerr << "  FAIL: fisheye tangential terms were not fixed\n";
    return 1;
  }
  if (!insight::camera::is_valid_fisheye_domain(result.cameras[0]) ||
      !result.excluded_observation_indices.empty()) {
    std::cerr << "  FAIL: fisheye BA must retain all observations and a valid camera domain\n";
    return 1;
  }
  std::cout << "  PASS: RMSE=" << result.rmse_px << " fx=" << result.cameras[0].fx
            << " k1=" << result.cameras[0].k1 << "\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 8 – User calibration is authoritative unless refinement is enabled
// ─────────────────────────────────────────────────────────────────────────────

static int test_user_intrinsics_are_fixed() {
  std::cout << "[Test 8] User/imported fisheye calibration remains fixed by default\n";

  for (const auto source :
       {insight::camera::IntrinsicsSource::kUser, insight::camera::IntrinsicsSource::kImported}) {
    Intrinsics K;
    K.model = insight::camera::CameraModelType::kOpenCVFisheye;
    K.source = source;
    K.allow_refinement = false;
    K.fx = 640.0;
    K.fy = 645.0;
    K.cx = 320.0;
    K.cy = 240.0;
    K.width = 640;
    K.height = 480;
    K.k1 = -0.06;
    K.k2 = 0.008;
    K.k3 = -0.0008;
    K.k4 = 0.0001;

    BAInput input;
    input.poses_R = {Eigen::Matrix3d::Identity()};
    input.poses_C = {Eigen::Vector3d::Zero()};
    input.points3d = {{-0.5, -0.2, 4.0}, {0.4, -0.3, 5.0}, {0.7, 0.6, 6.0}, {-0.8, 0.5, 4.5}};
    input.cameras = {K};
    input.image_camera_index = {0};
    input.fix_pose = {true};
    input.fix_point.assign(input.points3d.size(), true);
    input.optimize_intrinsics = true;

    for (size_t pi = 0; pi < input.points3d.size(); ++pi) {
      Eigen::Vector2d pixel;
      if (!insight::camera::project_camera_point(K, input.points3d[pi], &pixel)) {
        std::cerr << "  FAIL: test projection failed\n";
        return 1;
      }
      BAObservation obs;
      obs.image_index = 0;
      obs.point_index = static_cast<int>(pi);
      obs.u = pixel.x();
      obs.v = pixel.y();
      input.observations.push_back(obs);
    }

    BAResult result;
    if (!global_bundle_analytic(input, &result, 20) || result.cameras.size() != 1) {
      std::cerr << "  FAIL: fixed-calibration BA failed\n";
      return 1;
    }
    const auto before = K.ba_parameters();
    const auto after = result.cameras[0].ba_parameters();
    for (int i = 0; i < kAnalyticIntrCount; ++i) {
      if (std::abs(before[static_cast<size_t>(i)] - after[static_cast<size_t>(i)]) > 1e-12) {
        std::cerr << "  FAIL: user parameter " << i << " changed\n";
        return 1;
      }
    }
    std::cout << "  PASS\n";
  }
  return 0;
}

static int test_user_intrinsics_can_refine() {
  std::cout << "[Test 8b] User fisheye calibration can refine when allowed\n";

  Intrinsics K_gt;
  K_gt.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K_gt.source = insight::camera::IntrinsicsSource::kUser;
  K_gt.allow_refinement = true;
  K_gt.fx = 640.0;
  K_gt.fy = 645.0;
  K_gt.cx = 320.0;
  K_gt.cy = 240.0;
  K_gt.width = 640;
  K_gt.height = 480;
  K_gt.k1 = -0.06;
  K_gt.k2 = 0.008;
  K_gt.k3 = -0.0008;
  K_gt.k4 = 0.0001;
  K_gt.theta_max = 1.6;

  Intrinsics K_init = K_gt;
  K_init.fx = 680.0;
  K_init.fy = 685.0;

  BAInput input;
  input.poses_R = {Eigen::Matrix3d::Identity(),
                   Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()).toRotationMatrix()};
  input.poses_C = {Eigen::Vector3d::Zero(), Eigen::Vector3d(0.7, 0.0, 0.0)};
  input.cameras = {K_init};
  input.image_camera_index = {0, 0};
  input.fix_pose = {true, true};
  input.optimize_intrinsics = true;
  input.fix_intrinsics_flags = {
      static_cast<uint32_t>(kFixIntrSigma) | static_cast<uint32_t>(kFixIntrCx) |
      static_cast<uint32_t>(kFixIntrCy) | static_cast<uint32_t>(kFixIntrK2) |
      static_cast<uint32_t>(kFixIntrK3) | static_cast<uint32_t>(kFixIntrP1) |
      static_cast<uint32_t>(kFixIntrP2) | static_cast<uint32_t>(kFixIntrK4)};
  for (int i = 0; i < 40; ++i)
    input.points3d.emplace_back(-1.2 + 0.06 * i, 0.4 - 0.02 * i, 4.5 + 0.04 * (i % 6));
  input.fix_point.assign(input.points3d.size(), true);
  for (int image = 0; image < 2; ++image) {
    for (size_t pi = 0; pi < input.points3d.size(); ++pi) {
      Eigen::Vector2d pixel;
      const Eigen::Vector3d xc = input.poses_R[static_cast<size_t>(image)] *
                                 (input.points3d[pi] - input.poses_C[static_cast<size_t>(image)]);
      if (!insight::camera::project_camera_point(K_gt, xc, &pixel))
        continue;
      BAObservation obs;
      obs.image_index = image;
      obs.point_index = static_cast<int>(pi);
      obs.u = pixel.x();
      obs.v = pixel.y();
      input.observations.push_back(obs);
    }
  }

  BAResult result;
  if (!global_bundle_analytic(input, &result, 40) || result.cameras.size() != 1) {
    std::cerr << "  FAIL: refine-calibration BA failed\n";
    return 1;
  }
  if (std::abs(result.cameras[0].fx - K_gt.fx) >= std::abs(K_init.fx - K_gt.fx) - 1.0) {
    std::cerr << "  FAIL: user fisheye fx was not refined, fx=" << result.cameras[0].fx << "\n";
    return 1;
  }
  if (!result.cameras[0].is_fisheye() || std::abs(result.cameras[0].theta_max - 1.6) > 1e-12) {
    std::cerr << "  FAIL: refined camera lost fisheye model or theta_max\n";
    return 1;
  }
  std::cout << "  PASS: fx=" << result.cameras[0].fx << "\n";
  return 0;
}

static int test_fisheye_theta_max_is_used() {
  std::cout << "[Test 9b] Fisheye BA uses the camera theta_max valid domain\n";

  Intrinsics K;
  K.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K.fx = 280.0;
  K.fy = 280.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  K.k1 = -0.02;
  K.theta_max = 1.8;
  if (!insight::camera::is_valid_fisheye_domain(K)) {
    std::cerr << "  FAIL: theta_max fixture is not a valid fisheye domain\n";
    return 1;
  }

  const double theta = 1.70;
  const Eigen::Vector3d point_camera(std::sin(theta) * 4.0, 0.0, std::cos(theta) * 4.0);
  Eigen::Vector2d pixel;
  if (!insight::camera::project_camera_point(K, point_camera, &pixel)) {
    std::cerr << "  FAIL: super-hemisphere projection failed\n";
    return 1;
  }
  Intrinsics default_domain = K;
  default_domain.theta_max = 0.0;
  Eigen::Vector2d rejected;
  if (insight::camera::project_camera_point(default_domain, point_camera, &rejected)) {
    std::cerr << "  FAIL: default hemisphere unexpectedly accepted theta=1.70\n";
    return 1;
  }

  double intr[kAnalyticIntrCount] = {K.fx, 1.0, K.cx, K.cy, K.k1, 0, 0, 0, 0, 0};
  double pose[7] = {0, 0, 0, 1, 0, 0, 0};
  double pt[3] = {point_camera.x(), point_camera.y(), point_camera.z()};
  const double* params[3] = {intr, pose, pt};
  ReprojectionCostAnalytic cost(pixel.x(), pixel.y(), K.model, K.width, K.height, K.theta_max);
  double residuals[2];
  if (!cost.Evaluate(params, residuals, nullptr) || std::hypot(residuals[0], residuals[1]) > 1e-8) {
    std::cerr << "  FAIL: theta_max residual is not evaluable\n";
    return 1;
  }

  BAInput input;
  input.poses_R = {Eigen::Matrix3d::Identity()};
  input.poses_C = {Eigen::Vector3d::Zero()};
  input.points3d = {point_camera, point_camera + Eigen::Vector3d(0.2, 0.1, 0.05),
                    Eigen::Vector3d(0.3, -0.2, 4.0)};
  input.cameras = {K};
  input.image_camera_index = {0};
  input.fix_pose = {true};
  input.fix_point.assign(input.points3d.size(), true);
  input.optimize_intrinsics = false;
  for (size_t i = 0; i < input.points3d.size(); ++i) {
    Eigen::Vector2d uv;
    if (!insight::camera::project_camera_point(K, input.points3d[i], &uv)) {
      std::cerr << "  FAIL: BA observation projection failed\n";
      return 1;
    }
    BAObservation obs;
    obs.image_index = 0;
    obs.point_index = static_cast<int>(i);
    obs.u = uv.x();
    obs.v = uv.y();
    input.observations.push_back(obs);
  }
  BAResult result;
  if (!global_bundle_analytic(input, &result, 10) || !result.success) {
    std::cerr << "  FAIL: BA rejected a valid super-hemisphere observation\n";
    return 1;
  }
  if (std::abs(result.cameras[0].theta_max - 1.8) > 1e-12) {
    std::cerr << "  FAIL: BA dropped theta_max\n";
    return 1;
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 9 – Invalid fisheye solution rolls back Ceres mutations
// ─────────────────────────────────────────────────────────────────────────────

static int test_ba_failure_rolls_back_solution() {
  std::cout << "[Test 9] Invalid fisheye domain rolls back BA state\n";

  Intrinsics K;
  K.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K.fx = 600.0;
  K.fy = 600.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  K.k1 = -0.5; // Forward projection is finite near the optical axis, but the full domain is
               // non-monotonic.
  if (insight::camera::is_valid_fisheye_domain(K)) {
    std::cerr << "  FAIL: invalid-domain fixture unexpectedly valid\n";
    return 1;
  }

  const std::vector<Eigen::Vector3d> ground_truth = {{-0.8, -0.4, 4.0}, {-0.2, 0.7, 4.5},
                                                     {0.5, -0.6, 5.0},  {0.9, 0.3, 5.5},
                                                     {-0.6, 0.8, 6.0},  {0.3, 0.2, 6.5}};
  const std::vector<Eigen::Matrix3d> rotations = {
      Eigen::Matrix3d::Identity(),
      Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitY()).toRotationMatrix()};
  const std::vector<Eigen::Vector3d> centers = {Eigen::Vector3d::Zero(),
                                                Eigen::Vector3d(0.8, 0.0, 0.0)};

  BAInput input;
  input.poses_R = rotations;
  input.poses_C = centers;
  input.points3d = ground_truth;
  for (Eigen::Vector3d& point : input.points3d)
    point += Eigen::Vector3d(0.15, -0.08, 0.1);
  input.cameras = {K};
  input.image_camera_index = {0, 0};
  input.fix_pose = {true, false};
  input.fix_point.assign(input.points3d.size(), false);
  input.optimize_intrinsics = false;

  for (size_t pi = 0; pi < ground_truth.size(); ++pi) {
    for (int image = 0; image < 2; ++image) {
      Eigen::Vector2d pixel;
      const Eigen::Vector3d point_camera = rotations[static_cast<size_t>(image)] *
                                           (ground_truth[pi] - centers[static_cast<size_t>(image)]);
      if (!insight::camera::project_camera_point(K, point_camera, &pixel)) {
        std::cerr << "  FAIL: observation projection failed\n";
        return 1;
      }
      BAObservation obs;
      obs.image_index = image;
      obs.point_index = static_cast<int>(pi);
      obs.u = pixel.x();
      obs.v = pixel.y();
      input.observations.push_back(obs);
    }
  }

  BAResult result;
  if (global_bundle_analytic(input, &result, 40)) {
    std::cerr << "  FAIL: invalid fisheye domain was accepted\n";
    return 1;
  }
  if (result.invalid_observation_indices.empty()) {
    std::cerr << "  FAIL: invalid observation indices were not reported\n";
    return 1;
  }
  for (size_t pi = 0; pi < input.points3d.size(); ++pi) {
    if ((result.points3d[pi] - input.points3d[pi]).norm() > 1e-12) {
      std::cerr << "  FAIL: point " << pi << " changed after failed BA\n";
      return 1;
    }
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 7 – Two-view, one camera (2 images, same intrinsics via image_to_camera)
// ─────────────────────────────────────────────────────────────────────────────

static int test_two_view_one_camera() {
  std::cout << "[Test 7] Two-view one camera (2 images, N points)\n";

  const double f = 700.0, cx = 320.0, cy = 240.0;
  Intrinsics K;
  K.fx = f;
  K.fy = f;
  K.cx = cx;
  K.cy = cy;
  K.k1 = 0.02;
  K.k2 = -0.005;
  K.k3 = 0.0;
  K.p1 = 0.001;
  K.p2 = -0.001;

  Eigen::Matrix3d R0, R1;
  Eigen::Vector3d t0, t1;
  look_at_origin(Eigen::Vector3d(0, 0, -8), &R0, &t0);
  look_at_origin(Eigen::Vector3d(1.5, 0, -8), &R1, &t1);

  const int n_pts = 50;
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> dxy(-2.0, 2.0);
  std::uniform_real_distribution<double> dz(3.0, 6.0);
  std::normal_distribution<double> noise(0.0, 0.4);

  std::vector<Eigen::Vector3d> pts(n_pts);
  for (auto& p : pts)
    p = {dxy(rng), dxy(rng), dz(rng)};

  BAInput input;
  input.poses_R = {R0, R1};
  input.poses_C.resize(2);
  input.poses_C[0] = -R0.transpose() * t0;
  input.poses_C[1] = -R1.transpose() * t1;
  input.points3d = pts;
  input.cameras = {K};
  input.image_camera_index = {0, 0};
  input.optimize_intrinsics = false;

  double intr[kAnalyticIntrCount] = {K.fx, 1.0, K.cx, K.cy, K.k1, K.k2, K.k3, K.p1, K.p2, K.k4};
  double pose0[7], pose1[7];
  Rt_to_pose(R0, t0, pose0);
  Rt_to_pose(R1, t1, pose1);
  for (int j = 0; j < n_pts; ++j) {
    double uv[2], pt[3] = {pts[j].x(), pts[j].y(), pts[j].z()};
    if (!project(intr, pose0, pt, uv))
      continue;
    uv[0] += noise(rng);
    uv[1] += noise(rng);
    BAObservation o;
    o.image_index = 0;
    o.point_index = j;
    o.u = uv[0];
    o.v = uv[1];
    o.std_sigma_obs_px = 1.2;
    input.observations.push_back(o);
    if (!project(intr, pose1, pt, uv))
      continue;
    uv[0] += noise(rng);
    uv[1] += noise(rng);
    o.image_index = 1;
    o.point_index = j;
    o.u = uv[0];
    o.v = uv[1];
    o.std_sigma_obs_px = 1.0;
    input.observations.push_back(o);
  }

  BAResult result;
  if (!global_bundle_analytic(input, &result, 80)) {
    std::cerr << "  FAIL: solver failed\n";
    return 1;
  }
  if (!result.success || result.rmse_px > 0.55) {
    std::cerr << "  FAIL: RMSE = " << result.rmse_px << "\n";
    return 1;
  }
  std::cout << "  PASS: RMSE = " << result.rmse_px << " px\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 8 – Two-view, two cameras (different intrinsics)
// ─────────────────────────────────────────────────────────────────────────────

static int test_two_view_two_cameras() {
  std::cout << "[Test 8] Two-view two cameras (different intrinsics)\n";

  Intrinsics K0, K1;
  K0.fx = 800.0;
  K0.fy = 800.0;
  K0.cx = 400.0;
  K0.cy = 300.0;
  K0.k1 = 0.02;
  K0.k2 = -0.005;
  K0.k3 = 0.0;
  K0.p1 = 0.0;
  K0.p2 = 0.0;
  K1.fx = 500.0;
  K1.fy = 500.0;
  K1.cx = 250.0;
  K1.cy = 200.0;
  K1.k1 = 0.01;
  K1.k2 = 0.0;
  K1.k3 = 0.0;
  K1.p1 = 0.001;
  K1.p2 = -0.001;

  Eigen::Matrix3d R0, R1;
  Eigen::Vector3d t0, t1;
  look_at_origin(Eigen::Vector3d(0, 0, -10), &R0, &t0);
  look_at_origin(Eigen::Vector3d(2, 0, -10), &R1, &t1);

  const int n_pts = 40;
  std::mt19937 rng(8);
  std::uniform_real_distribution<double> dxy(-2.0, 2.0);
  std::uniform_real_distribution<double> dz(4.0, 8.0);
  std::normal_distribution<double> noise(0.0, 0.35);

  std::vector<Eigen::Vector3d> pts(n_pts);
  for (auto& p : pts)
    p = {dxy(rng), dxy(rng), dz(rng)};

  BAInput input;
  input.poses_R = {R0, R1};
  input.poses_C.resize(2);
  input.poses_C[0] = -R0.transpose() * t0;
  input.poses_C[1] = -R1.transpose() * t1;
  input.points3d = pts;
  input.cameras = {K0, K1};
  input.image_camera_index = {0, 1};
  input.optimize_intrinsics = false;

  double intr0[kAnalyticIntrCount] = {K0.fx, 1.0,   K0.cx, K0.cy, K0.k1,
                                      K0.k2, K0.k3, K0.p1, K0.p2, K0.k4};
  double intr1[kAnalyticIntrCount] = {K1.fx, 1.0,   K1.cx, K1.cy, K1.k1,
                                      K1.k2, K1.k3, K1.p1, K1.p2, K1.k4};
  double pose0[7], pose1[7];
  Rt_to_pose(R0, t0, pose0);
  Rt_to_pose(R1, t1, pose1);
  for (int j = 0; j < n_pts; ++j) {
    double uv[2], pt[3] = {pts[j].x(), pts[j].y(), pts[j].z()};
    if (!project(intr0, pose0, pt, uv))
      continue;
    uv[0] += noise(rng);
    uv[1] += noise(rng);
    BAObservation o;
    o.image_index = 0;
    o.point_index = j;
    o.u = uv[0];
    o.v = uv[1];
    o.std_sigma_obs_px = 1.0;
    input.observations.push_back(o);
    if (!project(intr1, pose1, pt, uv))
      continue;
    uv[0] += noise(rng);
    uv[1] += noise(rng);
    o.image_index = 1;
    o.point_index = j;
    o.u = uv[0];
    o.v = uv[1];
    o.std_sigma_obs_px = 1.5;
    input.observations.push_back(o);
  }

  BAResult result;
  if (!global_bundle_analytic(input, &result, 80)) {
    std::cerr << "  FAIL: solver failed\n";
    return 1;
  }
  if (!result.success || result.rmse_px > 0.5) {
    std::cerr << "  FAIL: RMSE = " << result.rmse_px << "\n";
    return 1;
  }
  std::cout << "  PASS: RMSE = " << result.rmse_px << " px\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 9 – Fix pose and fix point (constant blocks)
// ─────────────────────────────────────────────────────────────────────────────

static int test_fix_pose_and_point() {
  std::cout << "[Test 9] Fix pose and fix point\n";

  const double f = 750.0, cx = 320.0, cy = 240.0;
  Intrinsics K;
  K.fx = f;
  K.fy = f;
  K.cx = cx;
  K.cy = cy;
  K.k1 = 0.015;
  K.k2 = -0.003;
  K.k3 = 0.0;
  K.p1 = 0.0;
  K.p2 = 0.0;

  Eigen::Matrix3d R0, R1, R2;
  Eigen::Vector3d t0, t1, t2;
  look_at_origin(Eigen::Vector3d(0, 0, -9), &R0, &t0);
  look_at_origin(Eigen::Vector3d(1.2, 0, -9), &R1, &t1);
  look_at_origin(Eigen::Vector3d(-0.8, 1.0, -9), &R2, &t2);

  const int n_pts = 30;
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> dxy(-1.5, 1.5);
  std::uniform_real_distribution<double> dz(2.0, 5.0);
  std::normal_distribution<double> noise(0.0, 0.3);

  std::vector<Eigen::Vector3d> pts(n_pts);
  for (auto& p : pts)
    p = {dxy(rng), dxy(rng), dz(rng)};

  BAInput input;
  input.poses_R = {R0, R1, R2};
  input.poses_C.resize(3);
  input.poses_C[0] = -R0.transpose() * t0;
  input.poses_C[1] = -R1.transpose() * t1;
  input.poses_C[2] = -R2.transpose() * t2;
  input.points3d = pts;
  input.cameras = {K};
  input.image_camera_index = {0, 0, 0};
  input.optimize_intrinsics = false;

  input.fix_pose.resize(3);
  input.fix_pose[0] = true;
  input.fix_pose[1] = true;
  input.fix_pose[2] = false;

  input.fix_point.resize(static_cast<size_t>(n_pts));
  for (int p = 0; p < n_pts; ++p)
    input.fix_point[static_cast<size_t>(p)] = (p < n_pts / 2);

  double intr[kAnalyticIntrCount] = {K.fx, 1.0, K.cx, K.cy, K.k1, K.k2, K.k3, K.p1, K.p2, K.k4};
  double pose_buf[3][7];
  Rt_to_pose(R0, t0, pose_buf[0]);
  Rt_to_pose(R1, t1, pose_buf[1]);
  Rt_to_pose(R2, t2, pose_buf[2]);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < n_pts; ++j) {
      double uv[2], pt[3] = {pts[j].x(), pts[j].y(), pts[j].z()};
      if (!project(intr, pose_buf[i], pt, uv))
        continue;
      uv[0] += noise(rng);
      uv[1] += noise(rng);
      BAObservation o;
      o.image_index = i;
      o.point_index = j;
      o.u = uv[0];
      o.v = uv[1];
      input.observations.push_back(o);
    }
  }

  BAResult result;
  if (!global_bundle_analytic(input, &result, 60)) {
    std::cerr << "  FAIL: solver failed\n";
    return 1;
  }
  if (!result.success) {
    std::cerr << "  FAIL: no success\n";
    return 1;
  }

  const Eigen::Matrix3d& R1_in = input.poses_R[1];
  const Eigen::Matrix3d& R1_out = result.poses_R[1];
  const Eigen::Vector3d& C1_in = input.poses_C[1];
  const Eigen::Vector3d& C1_out = result.poses_C[1];
  double pose_err = (R1_out - R1_in).norm() + (C1_out - C1_in).norm();
  if (pose_err > 1e-10) {
    std::cerr << "  FAIL: fixed pose[1] changed, diff = " << pose_err << "\n";
    return 1;
  }
  for (int p = 0; p < n_pts / 2; ++p) {
    const auto& pin = input.points3d[static_cast<size_t>(p)];
    const auto& pout = result.points3d[static_cast<size_t>(p)];
    if ((pout - pin).norm() > 1e-10) {
      std::cerr << "  FAIL: fixed point " << p << " changed\n";
      return 1;
    }
  }
  std::cout << "  PASS: fixed pose and points unchanged, RMSE = " << result.rmse_px << " px\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 10 – TikhonovPoseCost: λ=0 → residuals all zero
// ─────────────────────────────────────────────────────────────────────────────

static int test_tikhonov_pose_cost_lambda_zero() {
  std::cout << "[Test 10] TikhonovPoseCost: lambda=0 → residuals all zero\n";

  // Snapshot: arbitrary pose
  double pose0[7] = {0.1, 0.2, 0.3, 0.9274, 1.0, 2.0, 3.0};
  // Current pose differs from snapshot
  double pose[7] = {0.5, -0.1, 0.7, 0.8, 4.0, -1.0, 0.5};

  TikhonovPoseCost cost(pose0, 0.0);

  double residuals[7];
  const double* params[1] = {pose};
  cost.Evaluate(params, residuals, nullptr);

  for (int i = 0; i < 7; ++i) {
    if (std::abs(residuals[i]) > 1e-15) {
      std::cerr << "  FAIL: residuals[" << i << "] = " << residuals[i]
                << " (expected 0 for lambda=0)\n";
      return 1;
    }
  }
  std::cout << "  PASS\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 11 – TikhonovPoseCost: λ>0 → residuals = sqrt(λ) * (x - x0)
// ─────────────────────────────────────────────────────────────────────────────

static int test_tikhonov_pose_cost_residuals() {
  std::cout << "[Test 11] TikhonovPoseCost: lambda>0 → residuals = sqrt(lambda)*(x-x0)\n";

  const double lambda = 1e-4;
  const double sqrt_lambda = std::sqrt(lambda);

  double pose0[7] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0};
  double pose[7] = {0.1, 0.2, 0.3, 0.95, 1.0, 2.0, 3.0};

  TikhonovPoseCost cost(pose0, lambda);

  double residuals[7];
  const double* params[1] = {pose};
  cost.Evaluate(params, residuals, nullptr);

  for (int i = 0; i < 7; ++i) {
    const double expected = sqrt_lambda * (pose[i] - pose0[i]);
    if (std::abs(residuals[i] - expected) > 1e-12) {
      std::cerr << "  FAIL: residuals[" << i << "] = " << residuals[i] << ", expected " << expected
                << "\n";
      return 1;
    }
  }
  std::cout << "  PASS: sqrt(lambda)=" << sqrt_lambda << "\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 12 – TikhonovPoseCost: Jacobian is diagonal with sqrt(λ) on diagonal
// ─────────────────────────────────────────────────────────────────────────────

static int test_tikhonov_pose_cost_jacobian() {
  std::cout << "[Test 12] TikhonovPoseCost: Jacobian is diagonal with sqrt(lambda)\n";

  const double lambda = 1e-2;
  const double sqrt_lambda = std::sqrt(lambda);

  double pose0[7] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0};
  double pose[7] = {0.1, 0.2, 0.3, 0.95, 1.0, 2.0, 3.0};

  TikhonovPoseCost cost(pose0, lambda);

  double residuals[7];
  double jacobian_data[7 * 7];
  double* jacobians[1] = {jacobian_data};
  const double* params[1] = {pose};
  cost.Evaluate(params, residuals, jacobians);

  // Check diagonal entries = sqrt_lambda, off-diagonal = 0
  for (int row = 0; row < 7; ++row) {
    for (int col = 0; col < 7; ++col) {
      const double val = jacobian_data[row * 7 + col];
      if (row == col) {
        if (std::abs(val - sqrt_lambda) > 1e-12) {
          std::cerr << "  FAIL: J[" << row << "][" << col << "] = " << val << ", expected "
                    << sqrt_lambda << " (diagonal)\n";
          return 1;
        }
      } else {
        if (std::abs(val) > 1e-15) {
          std::cerr << "  FAIL: J[" << row << "][" << col << "] = " << val
                    << ", expected 0 (off-diagonal)\n";
          return 1;
        }
      }
    }
  }
  std::cout << "  PASS: 7x7 diagonal Jacobian with sqrt(lambda)=" << sqrt_lambda << "\n";
  return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Spherical residuals must remain local across the seam and for rear points.
static int test_spherical_reprojection() {
  Intrinsics K;
  K.model = insight::camera::CameraModelType::kEquirectangular;
  K.width = 1600;
  K.height = 800;
  K.fx = 1600.0 / (2.0 * std::acos(-1.0));
  K.fy = 800.0 / std::acos(-1.0);
  K.cx = 800.0;
  K.cy = 400.0;
  const Eigen::Vector3d X(-0.02, 0.2, -4.0);
  Eigen::Vector2d pixel;
  if (!insight::camera::project_camera_point(K, X, &pixel))
    return 1;
  const double obs_u = std::fmod(pixel.x() + 1599.0, 1600.0);
  double intr[kAnalyticIntrCount] = {K.fx, 1.0, K.cx, K.cy, 0, 0, 0, 0, 0, 0};
  double pose[7] = {0, 0, 0, 1, 0, 0, 0};
  double point[3] = {X.x(), X.y(), X.z()};
  const double* params[3] = {intr, pose, point};
  ReprojectionCostAnalytic cost(obs_u, pixel.y(), K.model, K.width, K.height);
  double residual[2];
  double jac_point[6];
  double* jacobians[3] = {nullptr, nullptr, jac_point};
  if (!cost.Evaluate(params, residual, jacobians))
    return 1;
  if (std::abs(residual[0] - 1.0) > 1e-8 || std::abs(residual[1]) > 1e-8)
    return 1;
  for (int c = 0; c < 3; ++c) {
    double plus[3] = {point[0], point[1], point[2]};
    double minus[3] = {point[0], point[1], point[2]};
    plus[c] += 1e-6;
    minus[c] -= 1e-6;
    const double* plus_params[3] = {intr, pose, plus};
    const double* minus_params[3] = {intr, pose, minus};
    double rp[2], rm[2];
    if (!cost.Evaluate(plus_params, rp, nullptr) || !cost.Evaluate(minus_params, rm, nullptr))
      return 1;
    for (int r = 0; r < 2; ++r) {
      if (std::abs(jac_point[r * 3 + c] - (rp[r] - rm[r]) / 2e-6) > 1e-4)
        return 1;
    }
  }
  std::cout << "[Spherical BA] rear point, seam residual and Jacobian PASS\n";
  return 0;
}

// main
// ─────────────────────────────────────────────────────────────────────────────

int main() {
  google::InitGoogleLogging("test_ba_analytic");
  FLAGS_logtostderr = 1;
  FLAGS_minloglevel = 2; // suppress INFO/WARNING in test output

  int failures = 0;
  failures += test_zero_noise_residual();
  failures += test_jacobian_gradient_check();
  failures += test_convergence_single_camera();
  failures += test_convergence_multi_camera_timing();
  failures += test_zero_noise_residual_with_scale();
  failures += test_jacobian_weighted();
  failures += test_fisheye_projection_and_ba();
  // Additional samples cover cases where central observations leave k2 weakly constrained.
  for (uint32_t seed : {4u, 37u})
    failures += test_fisheye_projection_and_ba(seed);
  failures += test_spherical_reprojection();
  failures += test_user_intrinsics_are_fixed();
  failures += test_user_intrinsics_can_refine();
  failures += test_fisheye_theta_max_is_used();
  failures += test_ba_failure_rolls_back_solution();
  failures += test_two_view_one_camera();
  failures += test_two_view_two_cameras();
  failures += test_fix_pose_and_point();
  failures += test_tikhonov_pose_cost_lambda_zero();
  failures += test_tikhonov_pose_cost_residuals();
  failures += test_tikhonov_pose_cost_jacobian();

  if (failures == 0) {
    std::cout << "\nAll tests PASSED.\n";
    return 0;
  }
  std::cerr << "\n" << failures << " test(s) FAILED.\n";
  return 1;
}
