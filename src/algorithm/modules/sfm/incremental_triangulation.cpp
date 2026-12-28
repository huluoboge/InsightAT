/**
 * @file  incremental_triangulation.cpp
 * @brief Multiview triangulation for incremental SfM (see incremental_triangulation.h).
 */

#include "track_mode.h"
#include "incremental_triangulation.h"

#include "../camera/camera_utils.h"
#include "../camera/equirectangular_camera.h"
#include "observation_depth.h"
#include "track_store.h"
#include "util/numeric.h"

#include <Eigen/Dense>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <glog/logging.h>
#include <limits>
#include <omp.h>
#include <random>
#include <sstream>
#include <unordered_set>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace insight {
namespace sfm {

namespace {

// #region tri_diag — verbose per-failure triangulation logs for diagnosis. Set true to enable.
static constexpr bool kTriangulationDiagLog = false;

static std::string tri_diag_format_depths(const Eigen::Vector3d& X,
                                          const std::vector<Eigen::Matrix3d>& R_list,
                                          const std::vector<Eigen::Vector3d>& C_list,
                                          const std::vector<int>& reg_inds) {
  std::ostringstream o;
  o << "X_world=(" << X.x() << "," << X.y() << "," << X.z() << ")";
  for (size_t i = 0; i < R_list.size(); ++i) {
    const Eigen::Vector3d Xc = R_list[i] * (X - C_list[i]);
    o << " im" << reg_inds[i] << ":Zc=" << Xc(2);
  }
  return o.str();
}

static const char* tri_diag_angle_reason(double ang_deg, double min_deg, double max_deg) {
  if (ang_deg < min_deg)
    return "too_small";
  if (ang_deg > max_deg)
    return "too_large";
  return "ok";
}

static std::string tri_diag_format_reg_inds(const std::vector<int>& reg_inds) {
  std::ostringstream o;
  for (size_t i = 0; i < reg_inds.size(); ++i) {
    if (i)
      o << ',';
    o << reg_inds[i];
  }
  return o.str();
}

static std::string tri_diag_format_reproj_per_view(const std::vector<double>& e_px,
                                                   const std::vector<int>& reg_inds) {
  std::ostringstream o;
  for (size_t i = 0; i < e_px.size(); ++i) {
    if (i)
      o << ',';
    o << "im" << reg_inds[i] << "=" << e_px[i];
  }
  return o.str();
}

/// When rebuild_registered_arrays fails: explain whether this is "only 1 registered view" (common,
/// not a triangulation formula bug) vs outlier deletion inside triangulate_track_common (pass>0).
static std::string tri_diag_track_registered_obs_summary(TrackStore* store, int track_id,
                                                         int n_images,
                                                         const std::vector<bool>& registered) {
  int n_in_reg = 0;
  std::ostringstream reg_imgs;
  std::ostringstream all_imgs;
  const auto& ids = store->track_all_obs_ids_view(track_id);
  for (int oid : ids) {
    if (!store->is_obs_valid(oid))
      continue;
    const int im = static_cast<int>(store->obs_image_index(oid));
    if (im < 0 || im >= n_images)
      continue;
    if (!all_imgs.str().empty())
      all_imgs << ',';
    all_imgs << im;
    if (registered[static_cast<size_t>(im)]) {
      ++n_in_reg;
      if (!reg_imgs.str().empty())
        reg_imgs << ',';
      reg_imgs << im;
    }
  }
  std::ostringstream out;
  out << "n_valid_obs=" << std::count_if(ids.begin(), ids.end(),
                                          [store](int oid) { return store->is_obs_valid(oid); })
      << " n_in_registered_images=" << n_in_reg << " reg_imgs=["
      << reg_imgs.str() << "] all_imgs=[" << all_imgs.str() << "]";
  return out.str();
}
// #endregion

Eigen::Vector3d triangulate_point_multiview(const std::vector<Eigen::Matrix3d>& R_list,
                                            const std::vector<Eigen::Vector3d>& C_list,
                                            const std::vector<Eigen::Vector2d>& rays_n) {
  const int N = static_cast<int>(R_list.size());
  if (N < 2 || static_cast<int>(C_list.size()) != N || static_cast<int>(rays_n.size()) != N)
    return Eigen::Vector3d(0, 0, 0);
  Eigen::MatrixXd A(2 * N, 4);
  for (int i = 0; i < N; ++i) {
    const Eigen::Matrix3d& R = R_list[i];
    const Eigen::Vector3d t = -R * C_list[i];
    const double nx = rays_n[i](0), ny = rays_n[i](1);
    // DLT constraints from q_x/q_z = nx and q_y/q_z = ny (q = R*X + t):
    //   -(q_x - nx*q_z) = 0  →  (nx*R[2] - R[0])*X + (nx*t2 - t0) = 0
    //   -(q_y - ny*q_z) = 0  →  (ny*R[2] - R[1])*X + (ny*t2 - t1) = 0
    A.row(2 * i) << nx * R.row(2) - R.row(0), nx * t(2) - t(0);
    A.row(2 * i + 1) << ny * R.row(2) - R.row(1), ny * t(2) - t(1);
  }
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
  const Eigen::Vector4d v = svd.matrixV().col(3);
  if (std::fabs(v(3)) < 1e-12)
    return Eigen::Vector3d(0, 0, 0);
  return v.head<3>() / v(3);
}

// OpenMVG-style DLT (HZ 12.2 p.312): projection matrix P = K * [R | t] with undistorted pixel
// coordinates.  rays_n[i] = ((u_undist-cx)/fx, (v_undist-cy)/fy), so undistorted pixels are
// recovered as  u_undist = rays_n[i](0)*fx + cx.  Mathematically equivalent to

bool check_all_depths_positive(const Eigen::Vector3d& X, const std::vector<Eigen::Matrix3d>& R_list,
                               const std::vector<Eigen::Vector3d>& C_list,
                               const std::vector<camera::Intrinsics>& K_list,
                               const std::vector<double>& u_px, const std::vector<double>& v_px) {
  if (R_list.size() != C_list.size() || R_list.size() != K_list.size() ||
      R_list.size() != u_px.size() || R_list.size() != v_px.size())
    return false;
  for (size_t i = 0; i < R_list.size(); ++i) {
    if (!observation_in_front(K_list[i], R_list[i], C_list[i], X, u_px[i], v_px[i]))
      return false;
  }
  return true;
}

double compute_max_ray_angle_deg(const Eigen::Vector3d& X,
                                 const std::vector<Eigen::Vector3d>& C_list) {
  double max_angle = 0.0;
  const int N = static_cast<int>(C_list.size());
  for (int i = 0; i < N; ++i) {
    const Eigen::Vector3d ri = (X - C_list[i]).normalized();
    for (int j = i + 1; j < N; ++j) {
      const Eigen::Vector3d rj = (X - C_list[j]).normalized();
      double d = ri.dot(rj);
      d = d < -1.0 ? -1.0 : (d > 1.0 ? 1.0 : d);
      const double angle_deg = std::acos(d) * (180.0 / M_PI);
      if (angle_deg > max_angle)
        max_angle = angle_deg;
    }
  }
  return max_angle;
}

void world_to_pixel(const Eigen::Matrix3d& R, const Eigen::Vector3d& C, const camera::Intrinsics& K,
                    const Eigen::Vector3d& X, double* u_out, double* v_out) {
  Eigen::Vector3d p = R * (X - C);
  Eigen::Vector2d pixel;
  if (!camera::project_camera_point(K, p, &pixel)) {
    *u_out = *v_out = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  *u_out = pixel.x();
  *v_out = pixel.y();
}

double reproj_error_px(const Eigen::Vector3d& X, const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                       const camera::Intrinsics& K, double u_obs, double v_obs) {
  double up, vp;
  world_to_pixel(R, C, K, X, &up, &vp);
  if (!std::isfinite(up) || !std::isfinite(vp))
    return 1e20;
  const double du = u_obs - up, dv = v_obs - vp;
  const double wrapped_du = K.is_equirectangular()
      ? camera::equirectangular_horizontal_delta(u_obs, up, K.width)
      : du;
  return std::hypot(wrapped_du, dv);
}

Eigen::Vector3d
refine_point_multiview_gn(Eigen::Vector3d X, const std::vector<Eigen::Matrix3d>& R_list,
                          const std::vector<Eigen::Vector3d>& C_list,
                          const std::vector<camera::Intrinsics>& K_list,
                          const std::vector<double>& u_px, const std::vector<double>& v_px,
                          const std::vector<size_t>& view_idx, int max_iter, double tol) {
  const size_t m = view_idx.size();
  if (m < 2)
    return X;
  const double h = 1e-6;
  for (int it = 0; it < max_iter; ++it) {
    Eigen::VectorXd r(2 * static_cast<Eigen::Index>(m));
    int row = 0;
    for (size_t ii = 0; ii < m; ++ii) {
      const size_t i = view_idx[ii];
      double up, vp;
      world_to_pixel(R_list[i], C_list[i], K_list[i], X, &up, &vp);
      r(row++) = u_px[i] - up;
      r(row++) = v_px[i] - vp;
    }
    if (r.norm() < tol * std::sqrt(static_cast<double>(m)))
      break;
    Eigen::MatrixXd J(r.size(), 3);
    for (int k = 0; k < 3; ++k) {
      Eigen::Vector3d Xp = X;
      Xp(k) += h;
      Eigen::VectorXd rp(2 * static_cast<Eigen::Index>(m));
      row = 0;
      for (size_t ii = 0; ii < m; ++ii) {
        const size_t i = view_idx[ii];
        double up, vp;
        world_to_pixel(R_list[i], C_list[i], K_list[i], Xp, &up, &vp);
        rp(row++) = u_px[i] - up;
        rp(row++) = v_px[i] - vp;
      }
      J.col(k) = (rp - r) / h;
    }
    const Eigen::Matrix3d JtJ = J.transpose() * J;
    const Eigen::Vector3d Jtr = J.transpose() * r;
    const Eigen::Vector3d dx = JtJ.ldlt().solve(Jtr);
    if (!dx.allFinite())
      break;
    const Eigen::Vector3d X_new = X - dx; // correct GN descent: X_new = X - (J^T J)^{-1} J^T r
    // Only accept the step if it actually reduces the residual (no line search, so guard against
    // ill-conditioned J^T J producing an overshooting step).
    Eigen::VectorXd r_new(r.size());
    {
      int row2 = 0;
      for (size_t ii = 0; ii < m; ++ii) {
        const size_t i = view_idx[ii];
        double up, vp;
        world_to_pixel(R_list[i], C_list[i], K_list[i], X_new, &up, &vp);
        r_new(row2++) = u_px[i] - up;
        r_new(row2++) = v_px[i] - vp;
      }
    }
    if (r_new.norm() >= r.norm())
      break;
    X = X_new;
    if (dx.norm() < tol)
      break;
  }
  return X;
}

void count_inliers_and_mask(const Eigen::Vector3d& X, const std::vector<Eigen::Matrix3d>& R_list,
                            const std::vector<Eigen::Vector3d>& C_list,
                            const std::vector<camera::Intrinsics>& K_list,
                            const std::vector<double>& u_px, const std::vector<double>& v_px,
                            double inlier_px, std::vector<bool>* inlier_mask, int* inlier_count,
                            double* mean_err) {
  const int N = static_cast<int>(R_list.size());
  inlier_mask->assign(static_cast<size_t>(N), false);
  *inlier_count = 0;
  double sum = 0.0;
  for (int i = 0; i < N; ++i) {
    if (!observation_in_front(K_list[i], R_list[i], C_list[i], X, u_px[i], v_px[i]))
      continue;
    const double e = reproj_error_px(X, R_list[i], C_list[i], K_list[i], u_px[i], v_px[i]);
    if (e <= inlier_px) {
      (*inlier_mask)[static_cast<size_t>(i)] = true;
      ++(*inlier_count);
      sum += e;
    }
  }
  *mean_err = (*inlier_count > 0) ? (sum / static_cast<double>(*inlier_count)) : 1e20;
}

} // namespace

// ─────────────────────────────────────────────────────────────────────────────
// Diagnostic helpers for robust_triangulate_point_multiview counters
// ─────────────────────────────────────────────────────────────────────────────
namespace {
struct RobustTriDiag {
  int n2_total = 0, n2_dlt_fail = 0, n2_depth = 0, n2_angle = 0, n2_reproj = 0, n2_ok = 0;
  int n3p_total = 0, n3p_no_inliers = 0, n3p_ok = 0;
  // N>=3 failure sub-reasons
  int n3p_best_cnt_hist[4] = {}; // [0]=best_cnt<0 (no valid pair), [1]=best_cnt==0,
                                 // [2]=best_cnt==1, [3]=best_cnt>=2 (shouldn't fail)
  // Per-pair pre-check failures (accumulated across all failing tracks)
  int64_t n3p_pair_total = 0;    // total pairs tried in failing tracks
  int64_t n3p_pair_dlt_fail = 0; // DLT not finite
  int64_t n3p_pair_depth = 0;    // negative depth
  int64_t n3p_pair_angle = 0;    // angle out of range
  int64_t n3p_pair_passed = 0;   // passed pre-checks, went to count_inliers
  // Seed-pair reproj error distribution for passed pairs in failing tracks.
  // Values are capped at 1000px before summing to avoid Brown-Conrady blowup
  // (k3*r^6 diverges when DLT yields a point far outside the image FOV).
  // Counters use the raw (uncapped) value so they correctly reflect within-range pairs.
  int64_t n3p_seed_reproj_cnt = 0;
  double n3p_seed_reproj_sum_capped = 0.0; // sum of min(max(ea,eb), 1000) — for meaningful avg
  int n3p_seed_reproj_le16 = 0;            // max(ea,eb) <= 16px  (current RANSAC threshold)
  int n3p_seed_reproj_le20 = 0;            // max(ea,eb) <= 20px
  int n3p_seed_reproj_le30 = 0;            // max(ea,eb) <= 30px
  int n3p_seed_reproj_le40 = 0;            // max(ea,eb) <= 40px
  int n3p_seed_reproj_le50 = 0;            // max(ea,eb) <= 50px
};
static thread_local RobustTriDiag s_rtd;
void reset_robust_tri_diag() { s_rtd = {}; }
void log_robust_tri_diag() {
  VLOG(1) << "[DIAG] robust_tri N=2: total=" << s_rtd.n2_total << " dlt_fail=" << s_rtd.n2_dlt_fail
          << " depth=" << s_rtd.n2_depth << " angle=" << s_rtd.n2_angle
          << " reproj=" << s_rtd.n2_reproj << " ok=" << s_rtd.n2_ok;
  VLOG(1) << "[DIAG] robust_tri N>=3: total=" << s_rtd.n3p_total
          << " no_inliers=" << s_rtd.n3p_no_inliers << " ok=" << s_rtd.n3p_ok;
  VLOG(1) << "[DIAG] N>=3 fail best_cnt hist: <0(no_valid_pair)=" << s_rtd.n3p_best_cnt_hist[0]
          << " 0=" << s_rtd.n3p_best_cnt_hist[1] << " 1=" << s_rtd.n3p_best_cnt_hist[2]
          << " >=2=" << s_rtd.n3p_best_cnt_hist[3];
  VLOG(1) << "[DIAG] N>=3 fail pair pre-checks: total_pairs=" << s_rtd.n3p_pair_total
          << " dlt_fail=" << s_rtd.n3p_pair_dlt_fail << " depth=" << s_rtd.n3p_pair_depth
          << " angle=" << s_rtd.n3p_pair_angle << " passed=" << s_rtd.n3p_pair_passed;
  const double avg_seed_capped =
      s_rtd.n3p_seed_reproj_cnt > 0
          ? s_rtd.n3p_seed_reproj_sum_capped / static_cast<double>(s_rtd.n3p_seed_reproj_cnt)
          : 0.0;
  VLOG(1) << "[DIAG] N>=3 fail seed-pair reproj (cap=1000px for avg): n="
          << s_rtd.n3p_seed_reproj_cnt << " avg_capped=" << avg_seed_capped
          << " <=16px=" << s_rtd.n3p_seed_reproj_le16 << " <=20px=" << s_rtd.n3p_seed_reproj_le20
          << " <=30px=" << s_rtd.n3p_seed_reproj_le30 << " <=40px=" << s_rtd.n3p_seed_reproj_le40
          << " <=50px=" << s_rtd.n3p_seed_reproj_le50;
}

// ─────────────────────────────────────────────────────────────────────────────
// Triangulation backend switch
// ─────────────────────────────────────────────────────────────────────────────
//
// kTriDLTUndistPx = true   → TriangulateDLT(P = K[R|t], x = undistorted pixel)
//                   false  → triangulate_point_dlt_openmvg (rays_n + K)
//
// Both formulas build exactly the same DLT normal equations and are
// mathematically equivalent.  The switch exists to make the choice explicit
// and allows a one-line revert.  Undistorted pixel coords are recovered from
// rays_n as  x = rays_n * (fx, fy) + (cx, cy)  — a lossless linear transform.
constexpr bool kTriDLTUndistPx = true;

/// Dispatch triangulation for a single view-pair.
/// @param ray1 / ray2  Undistorted normalised coordinates (= K⁻¹ × undist_pixel).
/// @param K1 / K2      Per-view intrinsics.
static Eigen::Vector3d triangulate_pair(const Eigen::Matrix3d& R1, const Eigen::Vector3d& C1,
                                        const Eigen::Vector2d& ray1,
                                        const camera::Intrinsics& /*K1*/, const Eigen::Matrix3d& R2,
                                        const Eigen::Vector3d& C2, const Eigen::Vector2d& ray2,
                                        const camera::Intrinsics& /*K2*/) {
  // DLT in normalised coords: P = [R | -R*C], input = undistorted normalised ray.
  return triangulate_point_multiview({R1, R2}, {C1, C2}, {ray1, ray2});
}

} // namespace

bool robust_triangulate_point_multiview(const std::vector<Eigen::Matrix3d>& R_list,
                                        const std::vector<Eigen::Vector3d>& C_list,
                                        const std::vector<Eigen::Vector2d>& rays_n,
                                        const std::vector<camera::Intrinsics>& cameras_per_view,
                                        const std::vector<double>& u_px,
                                        const std::vector<double>& v_px,
                                        const RobustTriangulationOptions& opt,
                                        RobustTriangulationResult* out) {
  if (!out)
    return false;
  out->success = false;
  out->inlier_mask.clear();
  const int N = static_cast<int>(R_list.size());
  if (N < 2 || static_cast<int>(C_list.size()) != N || static_cast<int>(rays_n.size()) != N ||
      static_cast<int>(cameras_per_view.size()) != N || static_cast<int>(u_px.size()) != N ||
      static_cast<int>(v_px.size()) != N) {
    LOG(ERROR) << "Logic error: Invalid input sizes: N=" << N << ", R_list.size()=" << R_list.size()
               << ", C_list.size()=" << C_list.size() << ", rays_n.size()=" << rays_n.size()
               << ", cameras_per_view.size()=" << cameras_per_view.size()
               << ", u_px.size()=" << u_px.size() << ", v_px.size()=" << v_px.size();

    return false;
  }

  // Diagnostic counters accumulated in s_rtd (see RobustTriDiag).
  // Caller must call reset_robust_tri_diag() before a batch and log_robust_tri_diag() after.

  if (N == 2) {
    ++s_rtd.n2_total;
    if (opt.min_inlier_views > 2) {
      return false;
    }

    std::vector<Eigen::Matrix3d> R2 = {R_list[0], R_list[1]};
    std::vector<Eigen::Vector3d> C2 = {C_list[0], C_list[1]};

    Eigen::Vector3d X = triangulate_pair(R_list[0], C_list[0], rays_n[0], cameras_per_view[0],
                                         R_list[1], C_list[1], rays_n[1], cameras_per_view[1]);
    if (!X.allFinite() || X.norm() < 1e-12) {
      ++s_rtd.n2_dlt_fail;
      return false;
    }
    if (!check_all_depths_positive(X, R_list, C_list, cameras_per_view, u_px, v_px)) {
      ++s_rtd.n2_depth;
      return false;
    }
    const double ang_pre = compute_max_ray_angle_deg(X, C2);
    if (ang_pre < opt.min_tri_angle_deg || ang_pre > opt.max_tri_angle_deg) {
      ++s_rtd.n2_angle;
      return false;
    }
    double e0 = reproj_error_px(X, R_list[0], C_list[0], cameras_per_view[0], u_px[0], v_px[0]);
    double e1 = reproj_error_px(X, R_list[1], C_list[1], cameras_per_view[1], u_px[1], v_px[1]);
    if (e0 > opt.ransac_inlier_px || e1 > opt.ransac_inlier_px) {
      ++s_rtd.n2_reproj;
      return false;
    }
    // std::vector<size_t> idx = {0, 1};
    // Eigen::Vector3d X_gn =
    //     refine_point_multiview_gn(X, R_list, C_list, cameras_per_view, u_px, v_px, idx,
    //                               opt.gn_max_iterations, opt.gn_tolerance);
    // // Re-check reproj after GN.
    // const double e0_gn =
    //     reproj_error_px(X_gn, R_list[0], C_list[0], cameras_per_view[0], u_px[0], v_px[0]);
    // const double e1_gn =
    //     reproj_error_px(X_gn, R_list[1], C_list[1], cameras_per_view[1], u_px[1], v_px[1]);
    // // LOG(INFO) << "[dlt_cmp] pre_gn=(" << e0 << "," << e1 << ") post_gn=(" << e0_gn << "," <<
    // // e1_gn << ")";
    // if (e0_gn > opt.ransac_inlier_px || e1_gn > opt.ransac_inlier_px) {
    //   // LOG(INFO) << "post-GN reproj " << e0_gn << " or " << e1_gn << " > " <<
    //   opt.ransac_inlier_px
    //   //           << ", reject";
    //   return false;
    // }
    ++s_rtd.n2_ok;
    out->inlier_mask.resize(2);
    out->inlier_mask[0] = true;
    out->inlier_mask[1] = true;
    out->success = true;
    out->X = X;
    return true;
  }

  ++s_rtd.n3p_total;
  std::vector<std::pair<int, int>> pairs;
  pairs.reserve(static_cast<size_t>(N * (N - 1) / 2));
  for (int a = 0; a < N; ++a)
    for (int b = a + 1; b < N; ++b)
      pairs.push_back({a, b});

  std::mt19937 rng(sfm_random_seed() >= 0 ? static_cast<unsigned>(sfm_random_seed()) : 42u);
  if (static_cast<int>(pairs.size()) > opt.ransac_max_pair_samples) {
    std::shuffle(pairs.begin(), pairs.end(), rng);
    pairs.resize(static_cast<size_t>(opt.ransac_max_pair_samples));
  }

  // Allow at most one outlier view: for N==min_inlier_views the strict threshold
  // would demand 100% agreement, leaving no tolerance. Clamp so there is always room
  // for one bad view; the outer reproj-filtering loop will delete it.
  const int effective_min_inliers = std::max(2, std::min(opt.min_inlier_views, N - 1));
  int best_cnt = -1;
  double best_mean = 1e20;
  Eigen::Vector3d best_X = Eigen::Vector3d::Zero();
  std::vector<bool> best_mask;

  // Track per-pair pre-check failures for diagnostic (only for this call).
  int local_pair_total = 0, local_pair_dlt = 0, local_pair_depth = 0, local_pair_angle = 0;
  int local_pair_passed = 0;
  // Seed-pair reproj stats — accumulated locally, merged into s_rtd only on failure so
  // that the reported distribution reflects FAILING tracks exclusively.
  int64_t local_seed_cnt = 0;
  double local_seed_sum_capped = 0.0;
  int local_seed_le16 = 0, local_seed_le20 = 0, local_seed_le30 = 0;
  int local_seed_le40 = 0, local_seed_le50 = 0;

  for (const auto& ab : pairs) {
    const int a = ab.first, b = ab.second;
    ++local_pair_total;
    const std::vector<Eigen::Vector3d> C2 = {C_list[a], C_list[b]};
    Eigen::Vector3d X = triangulate_pair(R_list[a], C_list[a], rays_n[a], cameras_per_view[a],
                                         R_list[b], C_list[b], rays_n[b], cameras_per_view[b]);
    if (!X.allFinite() || X.norm() < 1e-12) {
      ++local_pair_dlt;
      continue;
    }
    if (!observation_in_front(cameras_per_view[static_cast<size_t>(a)], R_list[a], C_list[a], X,
                              u_px[static_cast<size_t>(a)], v_px[static_cast<size_t>(a)]) ||
        !observation_in_front(cameras_per_view[static_cast<size_t>(b)], R_list[b], C_list[b], X,
                              u_px[static_cast<size_t>(b)], v_px[static_cast<size_t>(b)])) {
      ++local_pair_depth;
      continue;
    }
    // Reject pairs with degenerate triangulation angle — small angles produce points at infinity
    // that artificially inflate the inlier count across views.
    const double pair_angle = compute_max_ray_angle_deg(X, C2);
    if (pair_angle < opt.min_tri_angle_deg || pair_angle > opt.max_tri_angle_deg) {
      ++local_pair_angle;
      continue;
    }
    ++local_pair_passed;
    std::vector<bool> mask;
    int ic = 0;
    double mean_e = 0.0;
    count_inliers_and_mask(X, R_list, C_list, cameras_per_view, u_px, v_px, opt.ransac_inlier_px,
                           &mask, &ic, &mean_e);
    // Track seed-pair reproj stats locally — will be merged into s_rtd only if this track fails.
    {
      const double ea =
          reproj_error_px(X, R_list[a], C_list[a], cameras_per_view[a], u_px[a], v_px[a]);
      const double eb =
          reproj_error_px(X, R_list[b], C_list[b], cameras_per_view[b], u_px[b], v_px[b]);
      const double seed_max = std::max(ea, eb); // raw; may be 1e20/1e31 for garbage DLT points
      ++local_seed_cnt;
      local_seed_sum_capped += std::min(seed_max, 1000.0);
      if (seed_max <= 16.0)
        ++local_seed_le16;
      if (seed_max <= 20.0)
        ++local_seed_le20;
      if (seed_max <= 30.0)
        ++local_seed_le30;
      if (seed_max <= 40.0)
        ++local_seed_le40;
      if (seed_max <= 50.0)
        ++local_seed_le50;
    }
    if (ic > best_cnt || (ic == best_cnt && mean_e < best_mean)) {
      best_cnt = ic;
      best_mean = mean_e;
      best_X = X;
      best_mask = std::move(mask);
    }
  }

  if (best_cnt < effective_min_inliers) {
    ++s_rtd.n3p_no_inliers;
    // Accumulate per-pair pre-check stats for failing tracks.
    s_rtd.n3p_pair_total += local_pair_total;
    s_rtd.n3p_pair_dlt_fail += local_pair_dlt;
    s_rtd.n3p_pair_depth += local_pair_depth;
    s_rtd.n3p_pair_angle += local_pair_angle;
    s_rtd.n3p_pair_passed += local_pair_passed;
    // Merge seed-pair reproj stats (only for failing tracks).
    s_rtd.n3p_seed_reproj_cnt += local_seed_cnt;
    s_rtd.n3p_seed_reproj_sum_capped += local_seed_sum_capped;
    s_rtd.n3p_seed_reproj_le16 += local_seed_le16;
    s_rtd.n3p_seed_reproj_le20 += local_seed_le20;
    s_rtd.n3p_seed_reproj_le30 += local_seed_le30;
    s_rtd.n3p_seed_reproj_le40 += local_seed_le40;
    s_rtd.n3p_seed_reproj_le50 += local_seed_le50;
    // Histogram of best_cnt.
    if (best_cnt < 0)
      ++s_rtd.n3p_best_cnt_hist[0];
    else if (best_cnt == 0)
      ++s_rtd.n3p_best_cnt_hist[1];
    else if (best_cnt == 1)
      ++s_rtd.n3p_best_cnt_hist[2];
    else
      ++s_rtd.n3p_best_cnt_hist[3];
    return false;
  }

  ++s_rtd.n3p_ok;
  out->inlier_mask = std::move(best_mask);
  out->X = best_X;
  out->success = true;
  return true;
}

/// Set on failure (success → 0). Used only for debug stats in run_batch_triangulation.
enum class TriFailCode : int {
  kOk = 0,
  kRobustMultiviewFailed = 1,
  kTwoViewDltDepthOrFinite = 2,
  kTwoViewAngleBeforeGn = 3,
  kTwoViewDepthAfterGn = 4,
  kTwoViewAngleAfterGn = 5,
  kTwoViewReprojReject = 6,
  kTooFewObsAfterOutlierDelete = 7,
  kConsolidateTriangulationFailed = 8,
  kInsufficientRegisteredViews = 9, ///< <2 registered observations (initial pass only)
};

/// Rebuild registered observation arrays from store. reg_obs_ids[i] ∥ reg_inds[i].
/// @param include_deleted_restorable  If false: only alive observations (normal incremental tri).
///   If true: also include logically-deleted observations that carry obs_flags::kRestorable
///   (reproj outliers), so run_retriangulation can re-triangulate after BA clears XYZ when only
///   restorable deleted views would bring nv back to >= 2.
static bool rebuild_registered_arrays_from_track(
    TrackStore* store, int track_id, int n_images, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    std::vector<int>* reg_obs_ids, std::vector<int>* reg_inds, std::vector<Eigen::Vector2d>* rays_n,
    std::vector<double>* u_px, std::vector<double>* v_px,
    std::vector<camera::Intrinsics>* K_per_view, bool include_deleted_restorable = false) {
  reg_obs_ids->clear();
  reg_inds->clear();
  rays_n->clear();
  u_px->clear();
  v_px->clear();
  K_per_view->clear();
  const auto& ids = store->track_all_obs_ids_view(track_id);
  for (int oid : ids) {
    const bool obs_valid = store->is_obs_valid(oid);
    if (!obs_valid) {
      if (!include_deleted_restorable || !store->is_obs_restorable(oid))
        continue;
    }
    const int im = static_cast<int>(store->obs_image_index(oid));
    if (im < 0 || im >= n_images || !registered[static_cast<size_t>(im)])
      continue;
    const double u_raw = static_cast<double>(store->obs_u(oid));
    const double v_raw = static_cast<double>(store->obs_v(oid));
    const camera::Intrinsics& K = cameras[static_cast<size_t>(image_to_camera_index[im])];
    // Undistort for ray computation (DLT needs virtual-pinhole rays).
    // u_px/v_px keep the ORIGINAL distorted pixel coordinates so that
    // reproj_error_px compares apples-to-apples in the pixel domain.
    Eigen::Vector2d ray_n;
    if (K.is_equirectangular()) {
      Eigen::Vector3d bearing;
      if (!camera::pixel_to_bearing(K, Eigen::Vector2d(u_raw, v_raw),
                                    &bearing))
        continue;
      ray_n.setZero();  // spherical triangulation consumes original pixels.
    } else if (K.is_fisheye()) {
      Eigen::Vector3d bearing;
      if (!camera::pixel_to_bearing(K, Eigen::Vector2d(u_raw, v_raw), &bearing))
        continue;
      // Bearing triangulation consumes original pixels. Keep a dummy ray so
      // the Brown DLT arrays stay aligned if a mixed path ever inspects them.
      ray_n.setZero();
    } else if (!camera::pixel_to_virtual_pinhole(
                   K, Eigen::Vector2d(u_raw, v_raw), &ray_n)) {
      continue;
    }
    reg_obs_ids->push_back(oid);
    reg_inds->push_back(im);
    rays_n->push_back(ray_n);
    u_px->push_back(u_raw); // distorted pixel — matches reproj_error_px output
    v_px->push_back(v_raw); // distorted pixel — matches reproj_error_px output
    K_per_view->push_back(K);
  }
  return static_cast<int>(reg_inds->size()) >= 2;
}

static bool robust_triangulate_with_spherical_view(
    const std::vector<Eigen::Matrix3d>& R_list, const std::vector<Eigen::Vector3d>& C_list,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<double>& u_px,
    const std::vector<double>& v_px, const RobustTriangulationOptions& opt,
    RobustTriangulationResult* out, const TrackStore& store, const std::vector<int>& obs_ids) {
  const size_t n = R_list.size();
  if (!out || n < 2)
    return false;
  std::vector<Eigen::Vector3d> directions(n);
  for (size_t i = 0; i < n; ++i) {
    Eigen::Vector3d bearing;
    if (!camera::pixel_to_bearing(cameras[i],
                                  Eigen::Vector2d(u_px[i], v_px[i]),
                                  &bearing))
      return false;
    directions[i] = (R_list[i].transpose() * bearing).normalized();
  }

  int best_count = 0;
  double best_error = std::numeric_limits<double>::infinity();
  Eigen::Vector3d best_X = Eigen::Vector3d::Zero();
  std::vector<bool> best_mask(n, false);
  // Bound pair enumeration even on long tracks. Prefer supported pairs,
  // but allow weak pairs to propose a model with a third confirming view.
  const bool guided = store.has_components() && !store.twoview_neighbors().empty();
  const size_t budget = std::max(0, opt.ransac_max_pair_samples);
  std::vector<std::pair<size_t, size_t>> seeds, fallback;
  for (size_t a = 0; a < n && seeds.size() < budget; ++a) {
    for (size_t b = a + 1; b < n && seeds.size() < budget; ++b) {
      if (fallback.size() >= 3 * budget)
        break;
      const int u = obs_ids[a], v = obs_ids[b];
      if (!guided || store.component(u) == store.component(v) ||
          store.twoview_supported(store.obs_image_index(u), store.obs_image_index(v)))
        seeds.emplace_back(a, b);
      else
        fallback.emplace_back(a, b);
    }
    if (fallback.size() >= 3 * budget)
      break;
  }
  bool best_weak = false;
  const size_t supported = seeds.size();
  for (const auto& pair : fallback) {
    if (seeds.size() >= budget)
      break;
    seeds.push_back(pair);
  }
  for (size_t sample = 0; sample < seeds.size(); ++sample) {
    const auto [a, b] = seeds[sample];
    const double cosine = directions[a].dot(directions[b]);
    const double denom = 1.0 - cosine * cosine;
    if (denom <= 1e-8)
      continue;
    const double angle = std::acos(std::clamp(cosine, -1.0, 1.0)) * (180.0 / M_PI);
    if (angle < opt.min_tri_angle_deg || angle > opt.max_tri_angle_deg)
      continue;
    const Eigen::Vector3d baseline = C_list[b] - C_list[a];
    const double c1 = directions[a].dot(baseline);
    const double c2 = directions[b].dot(baseline);
    const double l1 = (c1 - cosine * c2) / denom;
    const double l2 = (cosine * c1 - c2) / denom;
    if (l1 <= 1e-9 || l2 <= 1e-9)
      continue;
    const Eigen::Vector3d X =
        0.5 * (C_list[a] + l1 * directions[a] + C_list[b] + l2 * directions[b]);
    std::vector<bool> mask(n, false);
    int count = 0;
    double error = 0.0;
    for (size_t i = 0; i < n; ++i) {
      if ((X - C_list[i]).dot(directions[i]) <= 0.0)
        continue;
      const double e = reproj_error_px(X, R_list[i], C_list[i], cameras[i], u_px[i], v_px[i]);
      if (e <= opt.ransac_inlier_px) {
        mask[i] = true;
        ++count;
        error += e;
      }
    }
    if (sample >= supported && count < 3)
      continue;
    if (count > best_count || (count == best_count && error < best_error)) {
      best_weak = sample >= supported;
      best_count = count;
      best_error = error;
      best_X = X;
      best_mask = std::move(mask);
    }
  }
  if (best_count < std::max(2, opt.min_inlier_views))
    return false;

  // Least-squares intersection of all accepted world-space rays.
  Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
  Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    if (!best_mask[i])
      continue;
    const Eigen::Matrix3d projector = Eigen::Matrix3d::Identity() -
                                      directions[i] * directions[i].transpose();
    normal += projector;
    rhs += projector * C_list[i];
  }
  if (normal.fullPivLu().isInvertible()) {
    const Eigen::Vector3d refined = normal.fullPivLu().solve(rhs);
    if (refined.allFinite())
      best_X = refined;
  }
  best_count = 0;
  for (size_t i = 0; i < n; ++i) {
    const bool front = (best_X - C_list[i]).dot(directions[i]) > 0.0;
    best_mask[i] = front && reproj_error_px(
        best_X, R_list[i], C_list[i], cameras[i], u_px[i], v_px[i]) <=
        opt.ransac_inlier_px;
    best_count += best_mask[i];
  }
  if (best_count < std::max(best_weak ? 3 : 2, opt.min_inlier_views))
    return false;
  out->success = true;
  out->X = best_X;
  out->inlier_mask = std::move(best_mask);
  return true;
}

void LogicalTrackRefiner::observe(const TrackStore& store, int image) {
  for (int oid : store.image_all_obs_ids_view(image)) {
    int tid = store.obs_track_id(oid);
    if (store.track_all_obs_ids_view(tid).size() >= 8)
      pending.insert(tid);
  }
}

void LogicalTrackRefiner::refine(TrackStore& store, const std::vector<Eigen::Matrix3d>& rotations,
                                 const std::vector<Eigen::Vector3d>& centers,
                                 const std::vector<bool>& registered,
                                 const std::vector<camera::Intrinsics>& cameras,
                                 const std::vector<int>& camera_ids) {
  if (!store.has_components())
    return;
  auto point = [&](int tid) {
    float x, y, z;
    store.get_track_xyz(tid, &x, &y, &z);
    return Eigen::Vector3d(x, y, z);
  };
  auto error = [&](int id, const Eigen::Vector3d& X) {
    auto i = store.obs_image_index(id);
    const auto& K = cameras[camera_ids[i]];
    if (!observation_in_front(K, rotations[i], centers[i], X, store.obs_u(id), store.obs_v(id)))
      return std::numeric_limits<double>::infinity();
    return reproj_error_px(X, rotations[i], centers[i], K, store.obs_u(id), store.obs_v(id));
  };
  auto median = [](std::vector<double> v) {
    if (v.empty())
      return std::numeric_limits<double>::infinity();
    auto m = v.begin() + v.size() / 2;
    std::nth_element(v.begin(), m, v.end());
    if (v.size() % 2)
      return *m;
    return 0.5 * (*m + *std::max_element(v.begin(), m));
  };
  auto cross = [&](const std::vector<int>& ids, const Eigen::Vector3d& X) {
    std::vector<double> errors;
    for (int id : ids)
      errors.push_back(error(id, X));
    return median(std::move(errors));
  };
  auto fit = [&](std::vector<int> ids, double px, Eigen::Vector3d& X, std::vector<int>& inliers) {
    if (ids.size() < 4)
      return false;
    // Prefer the largest component for bounded seed enumeration. Score against
    // all residual observations, including those in other components.
    std::map<uint16_t, size_t> counts;
    for (int id : ids)
      ++counts[store.component(id)];
    const auto best =
        std::max_element(counts.begin(), counts.end(), [](const auto& a, const auto& b) {
          return a.second < b.second;
        })->first;
    std::stable_partition(ids.begin(), ids.end(),
                          [&](int id) { return store.component(id) == best; });
    std::vector<Eigen::Matrix3d> R;
    std::vector<Eigen::Vector3d> C;
    std::vector<camera::Intrinsics> K;
    std::vector<double> u, v;
    for (int id : ids) {
      auto im = store.obs_image_index(id);
      R.push_back(rotations[im]);
      C.push_back(centers[im]);
      K.push_back(cameras[camera_ids[im]]);
      u.push_back(store.obs_u(id));
      v.push_back(store.obs_v(id));
    }
    RobustTriangulationOptions opt;
    opt.min_inlier_views = 4;
    opt.min_tri_angle_deg = 2;
    opt.ransac_max_pair_samples = 64;
    opt.ransac_inlier_px = px;
    RobustTriangulationResult result;
    if (!robust_triangulate_with_spherical_view(R, C, K, u, v, opt, &result, store, ids))
      return false;
    X = result.X;
    for (size_t i = 0; i < ids.size(); ++i)
      if (result.inlier_mask[i])
        inliers.push_back(ids[i]);
    // Recheck parallax after refitting, on the final inliers.
    for (size_t i = 0; i < inliers.size(); ++i) {
      auto a = (X - centers[store.obs_image_index(inliers[i])]).normalized();
      for (size_t j = i + 1; j < inliers.size(); ++j) {
        auto b = (X - centers[store.obs_image_index(inliers[j])]).normalized();
        if (std::abs(a.dot(b)) <= std::cos(2 * M_PI / 180.0))
          return true;
      }
    }
    return false;
  };
  int splits = 0, merges = 0;
  auto work = std::move(pending);
  pending.clear();
  // A joint fit must explain every live registered observation, not just one side.
  for (auto it = siblings.begin(); it != siblings.end();) {
    const int root = it->first;
    auto& children = it->second;
    auto live = [&](int tid) {
      std::vector<int> ids;
      for (int id : store.track_all_obs_ids_view(tid))
        if (registered[store.obs_image_index(id)] && store.is_obs_valid(id))
          ids.push_back(id);
      return ids;
    };
    for (auto c = children.begin(); c != children.end();) {
      const int child = *c;
      if (!store.is_track_valid(root) || !store.is_track_valid(child) ||
          !store.track_has_triangulated_xyz(root) || !store.track_has_triangulated_xyz(child)) {
        ++c;
        continue;
      }
      auto a = live(root), b = live(child);
      if (a.size() < 2 || b.size() < 2 ||
          !(cross(a, point(child)) <= 2 && cross(b, point(root)) <= 2)) {
        ++c;
        continue;
      }
      a.insert(a.end(), b.begin(), b.end());
      std::vector<int> joint;
      Eigen::Vector3d X;
      if (fit(a, 4, X, joint) && joint.size() == a.size() && store.merge_members(root, child)) {
        store.set_track_xyz(root, X.x(), X.y(), X.z());
        work.erase(child);
        work.erase(root);
        c = children.erase(c);
        ++merges;
      } else
        ++c;
    }
    if (children.empty())
      it = siblings.erase(it);
    else
      ++it;
  }
  for (int tid : work) {
    if (!store.is_track_valid(tid))
      continue;
    std::vector<int> ids, primary, remaining, second;
    for (int id : store.track_all_obs_ids_view(tid))
      if (registered[store.obs_image_index(id)] &&
          (store.is_obs_valid(id) || store.is_obs_restorable(id)))
        ids.push_back(id);
    if (ids.size() < 8)
      continue;
    Eigen::Vector3d X, Y;
    if (store.track_has_triangulated_xyz(tid)) {
      X = point(tid);
      for (int id : ids)
        if (store.is_obs_valid(id) && error(id, X) <= 4)
          primary.push_back(id);
    } else if (!fit(ids, 4, X, primary))
      continue;
    if (primary.size() < 4)
      continue;
    for (int id : ids)
      if (error(id, X) > 4)
        remaining.push_back(id);
    if (remaining.size() < 4 || !fit(remaining, 4, Y, second))
      continue;
    if (!(cross(primary, Y) >= 16 && cross(second, X) >= 16))
      continue;
    std::vector<double> ranges;
    for (int id : primary)
      ranges.push_back((X - centers[store.obs_image_index(id)]).norm());
    // SfM scale is arbitrary. Require separation of at least 2% of median range.
    if ((X - Y).norm() < 0.02 * median(std::move(ranges)))
      continue;
    std::set<uint16_t> exclusive, shared;
    for (int id : primary)
      shared.insert(store.component(id));
    for (int id : second)
      if (!shared.count(store.component(id)))
        exclusive.insert(store.component(id));
    auto moved = second;
    for (int id : store.track_all_obs_ids_view(tid))
      if (!registered[store.obs_image_index(id)] && exclusive.count(store.component(id)))
        moved.push_back(id);
    std::sort(moved.begin(), moved.end());
    const int child = store.split_members(tid, moved);
    if (child < 0)
      continue;
    siblings[store.group_of(tid)].push_back(child);
    for (int id : remaining)
      if (store.obs_track_id(id) == tid && store.is_obs_valid(id))
        store.mark_observation_deleted_restorable(id);
    for (int id : primary)
      if (!store.is_obs_valid(id))
        store.mark_observation_restored(id);
    for (int id : second)
      if (!store.is_obs_valid(id))
        store.mark_observation_restored(id);
    store.set_track_xyz(tid, X.x(), X.y(), X.z());
    store.set_track_xyz(child, Y.x(), Y.y(), Y.z());
    ++splits;
    if (remaining.size() >= second.size() + 4)
      pending.insert(tid);
  }
  LOG(INFO) << "logical tracks: checked=" << work.size() << " split=" << splits
            << " merged=" << merges << " split_groups=" << siblings.size();
}

/**
 * Single entry for incremental triangulation (2 or N views).
 *
 * Flow:
 *  1. Build registered-view arrays from the store.
 *  2. Call robust_triangulate_point_multiview -- it runs RANSAC internally, refines on the inlier
 *     subset, and returns rr.X + rr.inlier_mask. Angle/depth are already checked inside.
 *  3. On success: use rr.inlier_mask to permanently mark outlier observations deleted in the store,
 *     then commit rr.X. No extra GN or outer loop needed.
 *  4. On failure with nv==2: fall back to bare DLT + GN (robust skips nv==2 when
 *     min_inlier_views > 2). Bad observation is deleted so retriangulation can recover later.
 *  5. On failure with nv>=3: report and return.
 */
static bool triangulate_track_common(
    TrackStore* store, int track_id, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, int n_images, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    double min_tri_angle_deg, const RobustTriangulationOptions& robust_opt,
    TriFailCode* fail_out = nullptr, bool include_deleted_restorable_obs = false) {
  auto set_fail = [&](TriFailCode c) {
    if (fail_out)
      *fail_out = c;
    return false;
  };

  RobustTriangulationOptions opt = robust_opt;
  opt.min_tri_angle_deg = min_tri_angle_deg;
  // A loose full-scan recovery threshold would admit weak bridges directly to BA.
  if (store->has_components() && !store->twoview_neighbors().empty())
    opt.ransac_inlier_px = std::min(4.0, opt.ransac_inlier_px);
  const double accept_px = opt.ransac_inlier_px;

  // --- Step 1: build registered arrays ---
  std::vector<int> reg_obs_ids, reg_inds;
  std::vector<Eigen::Vector2d> rays_n;
  std::vector<double> u_px, v_px;
  std::vector<camera::Intrinsics> K_per_view;
  if (!rebuild_registered_arrays_from_track(
          store, track_id, n_images, registered, cameras, image_to_camera_index, &reg_obs_ids,
          &reg_inds, &rays_n, &u_px, &v_px, &K_per_view, include_deleted_restorable_obs))
    return set_fail(TriFailCode::kInsufficientRegisteredViews);
  const int nv = static_cast<int>(reg_inds.size());
  if (nv < 2)
    return set_fail(TriFailCode::kInsufficientRegisteredViews);

  std::vector<Eigen::Matrix3d> R_list;
  std::vector<Eigen::Vector3d> C_list;
  R_list.reserve(static_cast<size_t>(nv));
  C_list.reserve(static_cast<size_t>(nv));
  for (int im : reg_inds) {
    R_list.push_back(poses_R[static_cast<size_t>(im)]);
    C_list.push_back(poses_C[static_cast<size_t>(im)]);
  }

  // --- Step 2: robust triangulation ---
  RobustTriangulationResult rr;
  const bool has_bearing_model = std::any_of(
      K_per_view.begin(), K_per_view.end(), [](const camera::Intrinsics& K) {
        return K.is_equirectangular() || K.is_fisheye();
      });
  const bool robust_ok =
      (has_bearing_model
           ? robust_triangulate_with_spherical_view(R_list, C_list, K_per_view, u_px, v_px, opt,
                                                    &rr, *store, reg_obs_ids)
           : robust_triangulate_point_multiview(R_list, C_list, rays_n, K_per_view, u_px, v_px, opt,
                                                &rr)) &&
      rr.success;

  if (!robust_ok) {
    return set_fail(TriFailCode::kRobustMultiviewFailed);
  }

  // --- Step 3: robust succeeded ---
  // rr.X is GN-refined on the inlier subset; angle and depth already checked inside robust.
  // Mark robust-outlier observations deleted and verify final reproj for each inlier view.
  // (N==2 inlier_mask is set post-GN; N>=3 inlier_mask is from count_inliers_and_mask post-GN.)
  int n_committed = 0;
  for (int i = 0; i < nv; ++i) {
    const bool is_robust_inlier = rr.inlier_mask[static_cast<size_t>(i)];
    if (is_robust_inlier) {
      // Final safety check: verify the actual reproj against rr.X matches what robust promised.
      const double e =
          reproj_error_px(rr.X, R_list[static_cast<size_t>(i)], C_list[static_cast<size_t>(i)],
                          K_per_view[static_cast<size_t>(i)], u_px[static_cast<size_t>(i)],
                          v_px[static_cast<size_t>(i)]);
      CHECK_LE(e, accept_px) << "reproj error " << e << " is less than accept px " << accept_px;
      const int oid_in = reg_obs_ids[static_cast<size_t>(i)];
      if (!store->is_obs_valid(oid_in))
        store->mark_observation_restored(oid_in);
      ++n_committed;
    } else {
      // RANSAC outlier: always mark as kRestorable (soft-delete) regardless of which pass.
      //
      // Earlier logic used permanent deletion for kFullScan on the assumption that it represents
      // a "final verdict", but that reasoning is wrong: poses improve continuously throughout the
      // incremental SfM run.  Permanently deleting registered-image observations in early kFullScan
      // passes (when poses are still rough) causes those observations to be unrecoverable later,
      // leaving tracks with too few registered-camera views to re-triangulate.  This starves
      // late-stage unregistered images of 3D-2D correspondences (they rely on those same tracks
      // being triangulated).  Marking as kRestorable lets retri_restore_deleted_obs_branch_a and
      // subsequent kFullScan passes reconsider the observation once poses have been refined by BA.
      store->mark_observation_deleted_restorable(reg_obs_ids[static_cast<size_t>(i)]);
    }
  }

  CHECK_GE(n_committed, 2) << "n_committed " << n_committed << " is less than 2";

  store->set_track_xyz(track_id, static_cast<float>(rr.X(0)), static_cast<float>(rr.X(1)),
                       static_cast<float>(rr.X(2)));
  if (fail_out)
    *fail_out = TriFailCode::kOk;
  return true;
}

static void reproj_mean_max_for_views(const Eigen::Vector3d& X, const std::vector<int>& reg_inds,
                                      const std::vector<double>& u_px,
                                      const std::vector<double>& v_px,
                                      const std::vector<camera::Intrinsics>& K_per_view,
                                      const std::vector<Eigen::Matrix3d>& poses_R,
                                      const std::vector<Eigen::Vector3d>& poses_C, double* mean_px,
                                      double* max_px) {
  const int nv = static_cast<int>(reg_inds.size());
  double s = 0.0;
  double mx = 0.0;
  for (int i = 0; i < nv; ++i) {
    const int im = reg_inds[i];
    const double e =
        reproj_error_px(X, poses_R[static_cast<size_t>(im)], poses_C[static_cast<size_t>(im)],
                        K_per_view[static_cast<size_t>(i)], u_px[static_cast<size_t>(i)],
                        v_px[static_cast<size_t>(i)]);
    s += e;
    if (e > mx)
      mx = e;
  }
  *mean_px = (nv > 0) ? (s / static_cast<double>(nv)) : 0.0;
  *max_px = mx;
}

static double percentile_on_sorted(const std::vector<double>& sorted, double p01) {
  if (sorted.empty())
    return 0.0;
  const size_t n = sorted.size();
  if (n == 1)
    return sorted[0];
  const double x = p01 * static_cast<double>(n - 1);
  const size_t i = static_cast<size_t>(std::floor(x));
  const size_t j = std::min(i + 1, n - 1);
  const double t = x - static_cast<double>(i);
  return sorted[i] * (1.0 - t) + sorted[j] * t;
}

/// Restore soft-deleted (kRestorable) observations on an already-triangulated track.
/// If only_image_mask is non-null, only observations on images with mask[im]==1 are considered.
/// Each candidate observation is checked against the current 3-D point: if the reprojection error
/// is within restore_strict_reproj_px the observation is marked alive again.
static int retri_restore_deleted_obs_branch_a(
    TrackStore* store, int track_id, int n_images, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    double restore_strict_reproj_px, const std::vector<uint8_t>* only_image_mask) {
  float tx, ty, tz;
  store->get_track_xyz(track_id, &tx, &ty, &tz);
  const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                          static_cast<double>(tz));
  int n_restored_obs = 0;
  const auto& obs_ids = store->track_all_obs_ids_view(track_id);
  for (int oid : obs_ids) {
    const bool alive = store->is_obs_valid(oid);
    const bool guided = store->has_components() && !store->twoview_neighbors().empty();
    if (alive && !(guided && only_image_mask))
      continue;
    if (!alive && guided && !store->is_obs_restorable(oid))
      continue;
    const int im = static_cast<int>(store->obs_image_index(oid));
    if (im < 0 || im >= n_images || !registered[static_cast<size_t>(im)])
      continue;
    if (only_image_mask && !(*only_image_mask)[static_cast<size_t>(im)])
      continue;
    const camera::Intrinsics& K = cameras[static_cast<size_t>(image_to_camera_index[im])];
    const double e =
        reproj_error_px(X, poses_R[static_cast<size_t>(im)], poses_C[static_cast<size_t>(im)], K,
                        static_cast<double>(store->obs_u(oid)),
                        static_cast<double>(store->obs_v(oid)));
    // Newly registered observations outside the PnP subset also reach BA.
    // Validate them in the original pixel domain before they can become residuals.
    if (guided) {
      bool supported = false;
      for (int other : obs_ids) {
        const auto j = store->obs_image_index(other);
        if (j == static_cast<uint32_t>(im) || !registered[j] || !store->is_obs_valid(other))
          continue;
        if (store->component(oid) == store->component(other) || store->twoview_supported(im, j)) {
          supported = true;
          break;
        }
      }
      const double gate = std::min(restore_strict_reproj_px, supported ? 4.0 : 2.0);
      if (!(e <= gate) || !observation_in_front(K, poses_R[im], poses_C[im], X, store->obs_u(oid),
                                                store->obs_v(oid))) {
        if (alive)
          store->mark_observation_deleted_restorable(oid);
        continue;
      }
      if (alive)
        continue;
    }
    if (e <= restore_strict_reproj_px) {
      store->mark_observation_restored(oid);
      ++n_restored_obs;
    }
  }
  return n_restored_obs;
}

int run_batch_triangulation(TrackStore* store, const std::vector<int>& new_registered_image_indices,
                            const std::vector<Eigen::Matrix3d>& poses_R,
                            const std::vector<Eigen::Vector3d>& poses_C,
                            const std::vector<bool>& registered,
                            const std::vector<camera::Intrinsics>& cameras,
                            const std::vector<int>& image_to_camera_index, double min_tri_angle_deg,
                            std::vector<int>* new_track_ids_out, double commit_reproj_px) {
  if (new_track_ids_out)
    new_track_ids_out->clear();
  using Clock = std::chrono::steady_clock;
  if (!store)
    return 0;
  const int n_images = store->num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images)
    return 0;
  RobustTriangulationOptions robust_defaults;
  robust_defaults.min_tri_angle_deg = min_tri_angle_deg;
  robust_defaults.ransac_inlier_px = commit_reproj_px;

  // Build image mask for fast lookup inside restore branch.
  std::vector<uint8_t> new_images_mask(static_cast<size_t>(n_images), 0);
  for (int im : new_registered_image_indices) {
    if (im >= 0 && im < n_images)
      new_images_mask[static_cast<size_t>(im)] = 1;
  }

  // Scan ALL observations (valid + soft-deleted) on each newly registered image so we don't
  // miss tracks whose observation was previously marked kRestorable.
  std::vector<int> candidate_track_ids;     // no-XYZ tracks: need triangulation
  std::vector<int> xyz_candidate_track_ids; // already-XYZ tracks: need obs restore
  {
    const int n_tracks = static_cast<int>(store->num_tracks());
    std::vector<uint8_t> seen_track_kind(static_cast<size_t>(n_tracks), 0);
    // 0: unseen, 1: candidate_track_ids, 2: xyz_candidate_track_ids
    std::vector<int> obs_ids_buf;
    candidate_track_ids.reserve(static_cast<size_t>(n_tracks / 8 + 1));
    xyz_candidate_track_ids.reserve(static_cast<size_t>(n_tracks / 8 + 1));
    for (int new_im : new_registered_image_indices) {
      obs_ids_buf.clear();
      store->get_image_all_obs_ids(new_im, &obs_ids_buf);
      for (int oid : obs_ids_buf) {
        const int tid = store->obs_track_id(oid);
        if (!store->is_track_valid(tid))
          continue;
        const size_t tidx = static_cast<size_t>(tid);
        const bool has_xyz = store->track_has_triangulated_xyz(tid);
        const uint8_t kind = has_xyz ? 2 : 1;
        if (seen_track_kind[tidx] == kind)
          continue;
        seen_track_kind[tidx] = kind;
        if (has_xyz)
          xyz_candidate_track_ids.push_back(tid);
        else
          candidate_track_ids.push_back(tid);
      }
    }
  }
  int updated = 0;
  int tracks_scanned = 0, tracks_skipped_few_views = 0;
  int tracks_skipped_fail = 0;
  std::array<int, 11> fail_by_code{};
  const bool collect_debug_stats = VLOG_IS_ON(1);
  std::vector<double> success_max_px;
  std::vector<double> success_mean_px;
  if (collect_debug_stats) {
    success_max_px.reserve(candidate_track_ids.size());
    success_mean_px.reserve(candidate_track_ids.size());
  }
  std::vector<std::pair<double, int>> worst_tracks;
  if (collect_debug_stats)
    worst_tracks.reserve(16);
  std::vector<int> dbg_roid, dbg_rind;
  std::vector<Eigen::Vector2d> dbg_rn2;
  std::vector<double> dbg_up2, dbg_vp2;
  std::vector<camera::Intrinsics> dbg_Kp2;

  auto t0 = Clock::now();
  for (int track_id : candidate_track_ids) {
    ++tracks_scanned;
    TriFailCode fcode = TriFailCode::kOk;
    if (triangulate_track_common(store, track_id, poses_R, poses_C, n_images, registered, cameras,
                                 image_to_camera_index, min_tri_angle_deg, robust_defaults,
                                 &fcode)) {
      ++updated;
      if (new_track_ids_out)
        new_track_ids_out->push_back(track_id);
      if (collect_debug_stats) {
        float tx, ty, tz;
        store->get_track_xyz(track_id, &tx, &ty, &tz);
        const Eigen::Vector3d Xstore(static_cast<double>(tx), static_cast<double>(ty),
                                     static_cast<double>(tz));
        dbg_roid.clear();
        dbg_rind.clear();
        dbg_rn2.clear();
        dbg_up2.clear();
        dbg_vp2.clear();
        dbg_Kp2.clear();
        rebuild_registered_arrays_from_track(store, track_id, n_images, registered, cameras,
                                             image_to_camera_index, &dbg_roid, &dbg_rind, &dbg_rn2,
                                             &dbg_up2, &dbg_vp2, &dbg_Kp2);
        double mpx = 0.0, mxpx = 0.0;
        reproj_mean_max_for_views(Xstore, dbg_rind, dbg_up2, dbg_vp2, dbg_Kp2, poses_R, poses_C,
                                  &mpx, &mxpx);
        success_mean_px.push_back(mpx);
        success_max_px.push_back(mxpx);
        worst_tracks.push_back({mxpx, track_id});
        std::sort(worst_tracks.begin(), worst_tracks.end(),
                  [](const std::pair<double, int>& a, const std::pair<double, int>& b) {
                    return a.first > b.first;
                  });
        if (worst_tracks.size() > 12)
          worst_tracks.resize(12);
      }
    } else {
      if (fcode == TriFailCode::kInsufficientRegisteredViews)
        ++tracks_skipped_few_views;
      else {
        ++tracks_skipped_fail;
        const int ci = static_cast<int>(fcode);
        if (ci >= 1 && ci < static_cast<int>(fail_by_code.size()))
          ++fail_by_code[static_cast<size_t>(ci)];
      }
    }
  }
  auto t1 = std::chrono::steady_clock::now();
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

  // ── Pass 2: restore soft-deleted observations on already-triangulated tracks ──────────────────
  // When a new image registers, its observations on existing 3-D tracks are already in the store
  // (flagged kRestorable or simply valid but previously excluded because registered[im]=false).
  // retri_restore_deleted_obs_branch_a checks whether the current 3-D point reprojects within
  // commit_reproj_px to the new image and marks the observation alive again.  Valid observations
  // need no action (BA will automatically include them now that registered[im]=true).
  int n_xyz_restored_obs = 0, n_xyz_restored_tracks = 0;
  for (int tid : xyz_candidate_track_ids) {
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;
    const int n = retri_restore_deleted_obs_branch_a(store, tid, n_images, poses_R, poses_C,
                                                     registered, cameras, image_to_camera_index,
                                                     commit_reproj_px, &new_images_mask);
    if (n > 0) {
      n_xyz_restored_obs += n;
      ++n_xyz_restored_tracks;
    }
  }
  // ─────────────────────────────────────────────────────────────────────────────

  VLOG(1) << "[PERF] run_batch_triangulation: " << ms << "ms"
          << "  total_tracks=" << store->num_tracks() << "  candidates=" << candidate_track_ids.size()
          << "  scanned=" << tracks_scanned << "  skip_few_views=" << tracks_skipped_few_views
          << "  fail=" << tracks_skipped_fail << "  newly_tri=" << updated
          << "  xyz_touched=" << xyz_candidate_track_ids.size()
          << "  xyz_restored_tracks=" << n_xyz_restored_tracks
          << "  xyz_restored_obs=" << n_xyz_restored_obs
          << "  commit_reproj_px=" << commit_reproj_px;
  if (collect_debug_stats && !success_max_px.empty()) {
    std::vector<double> sorted_max = success_max_px;
    std::sort(sorted_max.begin(), sorted_max.end());
    double sum_max = 0.0, sum_mean = 0.0;
    for (double x : success_max_px)
      sum_max += x;
    for (double x : success_mean_px)
      sum_mean += x;
    const double avg_max = sum_max / static_cast<double>(success_max_px.size());
    const double avg_mean = sum_mean / static_cast<double>(success_mean_px.size());
    const double p50 = percentile_on_sorted(sorted_max, 0.5);
    const double p90 = percentile_on_sorted(sorted_max, 0.9);
    const double worst = sorted_max.back();
    int n_gt16 = 0, n_gt64 = 0;
    for (double x : success_max_px) {
      if (x > 16.0)
        ++n_gt16;
      if (x > 64.0)
        ++n_gt64;
    }
    LOG(INFO) << "[tri_debug] newly_tri reproj (per track, registered views only): n=" << updated
              << "  mean_of_mean_px=" << avg_mean << "  mean_of_max_px=" << avg_max
              << "  p50_max_px=" << p50 << "  p90_max_px=" << p90 << "  global_max_max_px=" << worst
              << "  n_max_gt_16px=" << n_gt16 << "  n_max_gt_64px=" << n_gt64
              << "  min_tri_angle_deg=" << min_tri_angle_deg;
    LOG(INFO) << "[tri_debug] fail_reasons: robust=" << fail_by_code[1]
              << "  two_dlt_depth=" << fail_by_code[2] << "  ang_before_gn=" << fail_by_code[3]
              << "  depth_after_gn=" << fail_by_code[4] << "  ang_after_gn=" << fail_by_code[5]
              << "  two_reproj=" << fail_by_code[6] << "  few_after_del=" << fail_by_code[7]
              << "  consolidate=" << fail_by_code[8] << "  insufficient_views=" << fail_by_code[9];
    std::ostringstream w;
    w << "  worst_max_reproj_tracks: ";
    for (size_t i = 0; i < worst_tracks.size() && i < 8; ++i)
      w << "tid=" << worst_tracks[i].second << " max=" << worst_tracks[i].first << "px  ";
    LOG(INFO) << "[tri_debug]" << w.str();
  } else if (collect_debug_stats && tracks_skipped_fail > 0) {
    LOG(INFO) << "[tri_debug] fail_reasons: robust=" << fail_by_code[1]
              << "  two_dlt_depth=" << fail_by_code[2] << "  ang_before_gn=" << fail_by_code[3]
              << "  depth_after_gn=" << fail_by_code[4] << "  ang_after_gn=" << fail_by_code[5]
              << "  two_reproj=" << fail_by_code[6] << "  few_after_del=" << fail_by_code[7]
              << "  consolidate=" << fail_by_code[8] << "  insufficient_views=" << fail_by_code[9];
  }

  return updated;
}

namespace {

const char* retri_scope_name(RetriangulationScope s) {
  switch (s) {
  case RetriangulationScope::kPendingOnly:
    return "pending";
  case RetriangulationScope::kNewImages:
    return "new_images";
  case RetriangulationScope::kFullScan:
    return "full_scan";
  default:
    return "?";
  }
}

// retri_restore_deleted_obs_branch_a — defined above run_batch_triangulation (needs it there too).

} // namespace

int run_retriangulation(TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
                        const std::vector<Eigen::Vector3d>& poses_C,
                        const std::vector<bool>& registered,
                        const std::vector<camera::Intrinsics>& cameras,
                        const std::vector<int>& image_to_camera_index,
                        const IncrementalRetriangulationOptions& opts) {
  if (!store)
    return 0;
  const int n_images = store->num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images)
    return 0;
  using Clock = std::chrono::steady_clock;
  auto t0 = Clock::now();

  const RetriangulationScope scope = opts.scope;
  int n_restored_track = 0, n_restored_obs = 0;
  int n_retri = 0, n_retri_fail = 0;
  size_t input_list_size = 0;

  if (scope == RetriangulationScope::kFullScan) {
    // Empty pending queue so flags and queue stay consistent with a full pass over all tracks.
    std::vector<int> drained;
    store->drain_retriangulation_pending(&drained);
    (void)drained;

    RobustTriangulationOptions robust_no_xyz = opts.robust;
    if (opts.full_scan_commit_reproj_px > 0.0)
      robust_no_xyz.ransac_inlier_px = opts.full_scan_commit_reproj_px;

    // Failure-reason histogram for diagnostics (indexed by TriFailCode).
    int fail_hist[10] = {};
    int n_already_tri = 0, n_invalid = 0;
    int n_nv_hist[8] = {}; // nv=0..6,7+
    reset_robust_tri_diag();

    const int n_tracks = static_cast<int>(store->num_tracks());

    // ── Phase 1 (OMP parallel): filter tracks ─────────────────────────────────────────────────
    // Non-tri tracks: fast quick pre-check (count registered views) avoids expensive
    // rebuild+undistort for tracks with < 2 views.  No epoch gate — between full-scans
    // within the same epoch, new image registrations may add observations, making
    // previously-untriangulable tracks viable.  The original serial code retried all
    // non-tri tracks every full-scan; we preserve that semantics.
    //
    // Already-tri tracks: epoch gate skips stable tracks whose poses have not changed
    // since they were last triangulated.
    //
    // Action encoding for the parallel filter:
    //   0 = skip (quick check rejected, or epoch gate for already-tri)
    //   1 = needs triangulate_track_common
    //   2 = needs retri_restore_deleted_obs_branch_a
    //   3 = invalid track (already handled)
    std::vector<int8_t> track_action(static_cast<size_t>(n_tracks), 0);
    {
      int n_threads = omp_get_max_threads();
      std::vector<int> pt_invalid(static_cast<size_t>(n_threads), 0);
      std::vector<int> pt_retri_fail(static_cast<size_t>(n_threads), 0);
      std::vector<int> pt_already_tri(static_cast<size_t>(n_threads), 0);
      std::vector<std::array<int, 8>> pt_nv_hist(static_cast<size_t>(n_threads));

#pragma omp parallel for schedule(dynamic, 4096)
      for (int track_id = 0; track_id < n_tracks; ++track_id) {
        const int th = omp_get_thread_num();
        if (!store->is_track_valid(track_id)) {
          store->set_track_retriangulation_flag(track_id, false);
          ++pt_invalid[static_cast<size_t>(th)];
          track_action[static_cast<size_t>(track_id)] = 3;
          continue;
        }
        if (!store->track_has_triangulated_xyz(track_id)) {
          // Quick pre-check: count valid+restorable registered views.
          // No epoch gate — observations can change between full-scans in the
          // same epoch via new image registrations.
          {
            const auto& obs_ids_check = store->track_all_obs_ids_view(track_id);
            int nv = 0;
            for (int oid : obs_ids_check) {
              if (!store->is_obs_valid(oid) && !store->is_obs_restorable(oid))
                continue;
              const int im = static_cast<int>(store->obs_image_index(oid));
              if (im >= 0 && im < n_images && registered[static_cast<size_t>(im)] &&
                  ++nv >= 2)
                break;
            }
            if (nv < 2) {
              store->set_track_retriangulation_flag(track_id, false);
              ++pt_retri_fail[static_cast<size_t>(th)];
              pt_nv_hist[static_cast<size_t>(th)][std::min(nv, 7)]++;
              continue;
            }
          }
          track_action[static_cast<size_t>(track_id)] = 1;
        } else {
          ++pt_already_tri[static_cast<size_t>(th)];
          // Epoch gate for already-triangulated tracks only: skip stable tracks
          // whose observing poses have not changed since they were last triangulated.
          if (!store->is_track_tri_stale(track_id)) {
            store->set_track_retriangulation_flag(track_id, false);
            continue;
          }
          track_action[static_cast<size_t>(track_id)] = 2;
        }
      }

      // Merge per-thread diagnostic counters.
      for (int th = 0; th < n_threads; ++th) {
        n_invalid += pt_invalid[static_cast<size_t>(th)];
        n_retri_fail += pt_retri_fail[static_cast<size_t>(th)];
        n_already_tri += pt_already_tri[static_cast<size_t>(th)];
        for (int i = 0; i < 8; ++i)
          n_nv_hist[i] += pt_nv_hist[static_cast<size_t>(th)][i];
      }
    }

    // ── Phase 2 (serial): process tracks that need actual triangulation / restore ──────────────
    // These operations modify shared TrackStore state (mark_observation_restored,
    // mark_observation_deleted_restorable, set_track_xyz), so they run serially.
    for (int track_id = 0; track_id < n_tracks; ++track_id) {
      const int8_t action = track_action[static_cast<size_t>(track_id)];
      if (action == 1) {
        TriFailCode fcode = TriFailCode::kOk;
        if (triangulate_track_common(store, track_id, poses_R, poses_C, n_images, registered,
                                     cameras, image_to_camera_index,
                                     robust_no_xyz.min_tri_angle_deg, robust_no_xyz, &fcode,
                                     /*include_deleted_restorable_obs=*/true)) {
          ++n_retri;
        } else {
          ++n_retri_fail;
          fail_hist[std::min(static_cast<int>(fcode), 9)]++;
          if (fcode == TriFailCode::kInsufficientRegisteredViews) {
            const auto& all_obs_ids_buf = store->track_all_obs_ids_view(track_id);
            int nv = 0;
            for (int oid : all_obs_ids_buf) {
              if (!store->is_obs_valid(oid) && !store->is_obs_restorable(oid))
                continue;
              const int im = static_cast<int>(store->obs_image_index(oid));
              if (im >= 0 && im < n_images && registered[static_cast<size_t>(im)])
                ++nv;
            }
            n_nv_hist[std::min(nv, 7)]++;
          }
        }
        store->set_track_retriangulation_flag(track_id, false);
      } else if (action == 2) {
        const int n_obs_rest = retri_restore_deleted_obs_branch_a(
            store, track_id, n_images, poses_R, poses_C, registered, cameras, image_to_camera_index,
            opts.restore_strict_reproj_px, /*only_image_mask=*/nullptr);
        if (n_obs_rest > 0) {
          n_restored_obs += n_obs_rest;
          ++n_restored_track;
        }
        store->set_track_retriangulation_flag(track_id, false);
      }
      // action == 0 (skip) or 3 (invalid): already handled in Phase 1.
    }

    auto t1 = Clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
    LOG(INFO) << "[PERF] run_retriangulation: " << ms << "ms"
              << "  scope=" << retri_scope_name(scope) << "  retri_ok=" << n_retri
              << "  retri_fail=" << n_retri_fail << "  already_tri=" << n_already_tri
              << "  invalid=" << n_invalid << "  restored_tracks=" << n_restored_track
              << "  restored_obs=" << n_restored_obs;
    LOG(INFO) << "[DIAG] fail reasons:"
              << " InsufficientViews="
              << fail_hist[static_cast<int>(TriFailCode::kInsufficientRegisteredViews)]
              << " RobustFailed="
              << fail_hist[static_cast<int>(TriFailCode::kRobustMultiviewFailed)]
              << " DltDepth=" << fail_hist[static_cast<int>(TriFailCode::kTwoViewDltDepthOrFinite)]
              << " PreGnAngle=" << fail_hist[static_cast<int>(TriFailCode::kTwoViewAngleBeforeGn)]
              << " PostGnDepth=" << fail_hist[static_cast<int>(TriFailCode::kTwoViewDepthAfterGn)]
              << " PostGnAngle=" << fail_hist[static_cast<int>(TriFailCode::kTwoViewAngleAfterGn)]
              << " ReprojReject=" << fail_hist[static_cast<int>(TriFailCode::kTwoViewReprojReject)];
    log_robust_tri_diag();
    LOG(INFO) << "[DIAG] InsufficientViews nv distribution: nv0=" << n_nv_hist[0]
              << " nv1=" << n_nv_hist[1] << " nv2+=" << n_nv_hist[2];
    return n_retri + n_restored_track;
  }

  // kFullScan is fully handled above and has already returned.
  // Only kPendingOnly and kNewImages reach here.
  if (scope != RetriangulationScope::kPendingOnly && scope != RetriangulationScope::kNewImages) {
    LOG(ERROR) << "run_retriangulation: unhandled scope " << static_cast<int>(scope);
    return 0;
  }

  std::vector<int> retri_track_ids;
  std::vector<uint8_t> restrict_mask;
  const std::vector<uint8_t>* restrict_ptr = nullptr;
  const int n_tracks = static_cast<int>(store->num_tracks());
  std::vector<uint8_t> track_seen(static_cast<size_t>(n_tracks), 0);

  if (scope == RetriangulationScope::kPendingOnly) {
    store->drain_retriangulation_pending(&retri_track_ids);
    std::vector<int> uniq;
    uniq.reserve(retri_track_ids.size());
    for (int tid : retri_track_ids) {
      if (tid < 0 || tid >= n_tracks)
        continue;
      const size_t tidx = static_cast<size_t>(tid);
      if (track_seen[tidx])
        continue;
      track_seen[tidx] = 1;
      uniq.push_back(tid);
    }
    retri_track_ids.swap(uniq);
    input_list_size = retri_track_ids.size();
  } else {
    // kNewImages
    restrict_mask.assign(static_cast<size_t>(n_images), 0);
    int n_restrict_images = 0;
    for (int im : opts.restrict_image_indices) {
      if (im < 0 || im >= n_images)
        continue;
      if (!restrict_mask[static_cast<size_t>(im)]) {
        restrict_mask[static_cast<size_t>(im)] = 1;
        ++n_restrict_images;
      }
    }
    restrict_ptr = &restrict_mask;
    if (n_restrict_images == 0) {
      LOG(WARNING) << "run_retriangulation: scope=new_images but restrict_image_indices is empty";
      return 0;
    }
    // Build candidate tracks from per-image observation index for restricted images.
    // Equivalent semantics to "tracks that touch restrict images", but avoids scanning all tracks.
    std::vector<int> obs_ids;
    retri_track_ids.reserve(static_cast<size_t>(n_restrict_images * 1024));
    for (int im : opts.restrict_image_indices) {
      if (im < 0 || im >= n_images)
        continue;
      obs_ids.clear();
      store->get_image_all_obs_ids(im, &obs_ids);
      for (int oid : obs_ids) {
        const int tid = store->obs_track_id(oid);
        if (tid < 0 || !store->is_track_valid(tid))
          continue;
        const size_t tidx = static_cast<size_t>(tid);
        if (track_seen[tidx])
          continue;
        track_seen[tidx] = 1;
        retri_track_ids.push_back(tid);
      }
    }
    input_list_size = retri_track_ids.size();
  }

  for (int track_id : retri_track_ids) {
    if (!store->is_track_valid(track_id)) {
      store->set_track_retriangulation_flag(track_id, false);
      continue;
    }
    if (store->track_has_triangulated_xyz(track_id)) {
      const int n_obs_rest = retri_restore_deleted_obs_branch_a(
          store, track_id, n_images, poses_R, poses_C, registered, cameras, image_to_camera_index,
          opts.restore_strict_reproj_px, restrict_ptr);
      if (n_obs_rest > 0) {
        n_restored_obs += n_obs_rest;
        ++n_restored_track;
      }
    } else {
      TriFailCode fcode = TriFailCode::kOk;
      if (triangulate_track_common(store, track_id, poses_R, poses_C, n_images, registered, cameras,
                                   image_to_camera_index, opts.robust.min_tri_angle_deg,
                                   opts.robust, &fcode,
                                   /*include_deleted_restorable_obs=*/true)) {
        ++n_retri;
      } else {
        ++n_retri_fail;
      }
    }
    store->set_track_retriangulation_flag(track_id, false);
  }

  auto t1 = Clock::now();
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
  LOG(INFO) << "[PERF] run_retriangulation: " << ms << "ms"
            << "  scope=" << retri_scope_name(scope) << "  input_tracks=" << input_list_size
            << "  retri_ok=" << n_retri << "  retri_fail=" << n_retri_fail
            << "  restored_tracks=" << n_restored_track << "  restored_obs=" << n_restored_obs;
  return n_retri + n_restored_track;
}

int run_full_scan_triangulation(TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
                                const std::vector<Eigen::Vector3d>& poses_C,
                                const std::vector<bool>& registered,
                                const std::vector<camera::Intrinsics>& cameras,
                                const std::vector<int>& image_to_camera_index,
                                double min_tri_angle_deg, double commit_reproj_px) {
  IncrementalRetriangulationOptions o;
  o.scope = RetriangulationScope::kFullScan;
  o.robust.min_tri_angle_deg = min_tri_angle_deg;
  o.robust.ransac_inlier_px = 16.0;
  o.full_scan_commit_reproj_px = 16.0; // use a looser reproj threshold for tracks that had no XYZ
                                       // (see robust_no_xyz in run_retriangulation)
  o.restore_strict_reproj_px = commit_reproj_px;
  return run_retriangulation(store, poses_R, poses_C, registered, cameras, image_to_camera_index,
                             o);
}

int restore_observations_from_cameras(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    const std::unordered_set<int>& changed_cam_model_indices, double strict_reproj_px) {
  if (!store)
    return 0;
  const int n_images = store->num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images)
    return 0;

  const bool all_cameras = changed_cam_model_indices.empty();
  int restored = 0;

  // Build list of images that belong to changed camera models.
  // Using the pre-built per-image obs index (image_obs_ids_) avoids scanning all observations.
  std::vector<int> obs_ids;
  for (int im = 0; im < n_images; ++im) {
    if (!registered[static_cast<size_t>(im)])
      continue;
    const int cam_idx = image_to_camera_index[static_cast<size_t>(im)];
    if (!all_cameras && changed_cam_model_indices.find(cam_idx) == changed_cam_model_indices.end())
      continue;

    obs_ids.clear();
    store->get_image_all_obs_ids(im, &obs_ids);
    // get_image_all_obs_ids returns ALL obs for the image (alive + deleted).
    for (int oid : obs_ids) {
      if (!store->is_obs_restorable(oid))
        continue; // alive, or deleted for a non-reproj reason (depth, angle, PnP)

      const int tid = store->obs_track_id(oid);
      if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
        continue; // degenerate track — handled by pending-queue run_retriangulation

      float tx, ty, tz;
      store->get_track_xyz(tid, &tx, &ty, &tz);
      const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                              static_cast<double>(tz));

      Observation obs;
      store->get_obs(oid, &obs);
      const camera::Intrinsics& K =
          cameras[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
      const double e =
          reproj_error_px(X, poses_R[static_cast<size_t>(im)], poses_C[static_cast<size_t>(im)], K,
                          static_cast<double>(obs.u), static_cast<double>(obs.v));
      if (e <= strict_reproj_px) {
        store->mark_observation_restored(oid);
        ++restored;
      }
    }
  }

  VLOG(1) << "[restore_obs] restored=" << restored
          << "  changed_cams=" << changed_cam_model_indices.size()
          << "  strict_px=" << strict_reproj_px;
  return restored;
}

} // namespace sfm
} // namespace insight
