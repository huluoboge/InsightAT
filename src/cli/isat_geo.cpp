/**
 * isat_geo.cpp
 * InsightAT Two-View Geometry Estimation Tool
 *
 * Reads .isat_match files produced by isat_match, runs GPU RANSAC for
 * Fundamental matrix (always), Essential matrix (if -k intrinsics are given),
 * and optionally Homography (--estimate-h), then writes .isat_geo files.
 *
 * Pipeline (CPU–GPU async, same Stage/chain pattern as isat_match):
 *   Stage 1  [multi-thread I/O]  Read .isat_match → coords_pixel
 *   Stage 2  [main thread]      GPU RANSAC F [E] [H] — CUDA when built with
 *                               INSIGHTAT_HAS_CUDA_GEO and --backend gpu;
 *                               otherwise EGL + OpenGL 4.3 compute (--backend gpu-gl).
 *   Stage 3  [multi-thread I/O]  Write .isat_geo
 *
 * Output .isat_geo (IDC format):
 *   JSON metadata    : schema, algorithm, pair IDs, per-model inlier stats
 *   F_matrix         : float32[9]   always present
 *   F_inliers        : uint8[n]     per-match inlier mask
 *   E_matrix         : float32[9]   when -k provided
 *   E_inliers        : uint8[n]     when -k provided
 *   H_matrix         : float32[9]   when --estimate-h
 *   H_inliers        : uint8[n]     when --estimate-h
 *
 * Adjacency matrix visualization (--vis):
 *   match_graph_F.png  inlier heatmap for Fundamental matrix (always)
 *   match_graph_E.png  inlier heatmap for Essential matrix  (if -k given)
 *   match_graph_H.png  inlier heatmap for Homography        (if --estimate-h)
 *
 * Usage:
 *   isat_geo -i pairs.json -m match_dir/ -o geo_dir/
 *   isat_geo -i pairs.json -m match_dir/ -o geo_dir/ -k camera.json
 *   isat_geo -i pairs.json -m match_dir/ -o geo_dir/ --estimate-h
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <PoseLib/robust.h>
#include "../algorithm/modules/sfm/poselib_camera.h"
#include <PoseLib/robust/ransac.h>
#include <PoseLib/robust/utils.h>

#include <glog/logging.h>
#include <iostream>
#include <nlohmann/json.hpp>

#include "algorithm/io/geopack_index.h"
#include "algorithm/io/idc_reader.h"
#include "algorithm/io/idc_writer.h"
#include "cli_logging.h"
#include "cmdLine/cmdLine.h"
#include "task_queue/task_queue.hpp"

#include "algorithm/modules/camera/camera_types.h"
#include "algorithm/modules/camera/camera_utils.h"
#include "algorithm/modules/geometry/gpu_geo_ransac.h"
#ifdef INSIGHTAT_HAS_CUDA_GEO
#include "algorithm/modules/geometry/cuda_geo_ransac.h"
#endif
#include "algorithm/modules/sfm/calibrated_fisheye_geometry.h"
#include "algorithm/modules/sfm/calibrated_pinhole_geometry.h"
#include "algorithm/modules/sfm/gpu_twoview_sfm.h"
#include "algorithm/modules/sfm/two_view_reconstruction.h"
#include "algorithm/modules/sfm/view_graph.h"
#include "pair_json_utils.h"
#include "project_loader.h"
#include <atomic>

namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace insight::io;
using namespace insight::sfm;

static constexpr const char* kEventPrefix = "ISAT_EVENT ";

enum class FundamentalBackend {
  kGpu,
  kPoseLib,
};

enum class EssentialBackend {
  kGpu,
  kPoseLib,
};

enum class HomographyBackend {
  kGpu,
  kPoseLib,
};

enum class GeoOutputFormat {
  kGeo,
  kGeopack,
  kBoth,
};

static const char* fundamental_backend_name(FundamentalBackend backend) {
  switch (backend) {
  case FundamentalBackend::kGpu:
    return "gpu";
  case FundamentalBackend::kPoseLib:
    return "poselib";
  }
  return "unknown";
}

static const char* essential_backend_name(EssentialBackend backend) {
  switch (backend) {
  case EssentialBackend::kGpu:
    return "gpu";
  case EssentialBackend::kPoseLib:
    return "poselib";
  }
  return "unknown";
}

static const char* homography_backend_name(HomographyBackend backend) {
  switch (backend) {
  case HomographyBackend::kGpu:
    return "gpu";
  case HomographyBackend::kPoseLib:
    return "poselib";
  }
  return "unknown";
}

static void print_event(const json& j) {
  std::cout << kEventPrefix << j.dump() << "\n";
  std::cout.flush();
}

// ─────────────────────────────────────────────────────────────────────────────
// Per-pair task
// ─────────────────────────────────────────────────────────────────────────────

struct GeoTask {
  uint32_t image1_index = 0;
  uint32_t image2_index = 0;
  std::string match_file;
  int index = 0;

  // Stage 1 output ─────────────────────────────────────────────────────────
  // Flat [x1,y1,x2,y2] per match (coords_pixel blob)
  std::vector<float> coords; // size = num_matches * 4
  int num_matches = 0;
  std::vector<uint16_t> feature_indices;

  // Stage 2 output ─────────────────────────────────────────────────────────
  float F[9] = {};
  float pixel_F[9] = {};
  bool has_pixel_F = false;
  float E[9] = {};
  float H[9] = {};
  int F_inliers = 0;
  int E_inliers = 0;
  int H_inliers = 0;
  std::vector<uint8_t> F_mask; // per-match: 1=inlier
  std::vector<uint8_t> E_mask;
  std::vector<uint8_t> H_mask;
  bool F_ok = false;
  bool E_ok = false;
  bool H_ok = false;

  // A radial-F estimate is still stored in F_matrix for backwards
  // compatibility, but its inlier mask is evaluated in the centered
  // distortion domain.  These fields make that distinction explicit to
  // downstream consumers instead of silently treating it as an ordinary
  // pixel-domain fundamental matrix.
  bool F_radial = false;
  bool F_calibrated = false;
  GeometryType geometry_type = GeometryType::kUnknown;
  double radial_cx1 = 0.0;
  double radial_cy1 = 0.0;
  double radial_cx2 = 0.0;
  double radial_cy2 = 0.0;
  double radial_scale1 = 1.0;
  double radial_scale2 = 1.0;
  double radial_k1 = 0.0;
  double radial_k2 = 0.0;
  double radial_conditioning_scale = 1.0;

  // Two-view pipeline (--twoview): degeneracy, E→R,t, triangulation, stability
  DegeneracyResult degeneracy;
  float R[9] = {};
  float t[3] = {};
  std::vector<float> points3d; // float[3*n] for valid points
  int num_valid_points = 0;
  StabilityMetrics stability;
  bool twoview_ok = false;
  // Scoring fields (preliminary score computed after F/E/H)
  double score_prelim = 0.0;
  double median_pixel_disp = 0.0; // median of sqrt((x2-x1)^2+(y2-y1)^2)
  double inlier_ratio = 0.0;
};

/// Minimum inlier count to still write inlier mask to IDC for track building (degenerate pairs keep
/// inlier data)
static constexpr int kMinInliersForTrack = 4;

static bool task_has_any_geometry(const GeoTask& task) {
  return task.F_ok || task.E_ok || task.H_ok;
}

static std::string make_pair_blob_prefix(const GeoTask& task) {
  uint32_t lo = std::min(task.image1_index, task.image2_index);
  uint32_t hi = std::max(task.image1_index, task.image2_index);
  return "pair/" + std::to_string(lo) + "_" + std::to_string(hi);
}

static std::string geopack_file_name(int block_index) {
  std::ostringstream oss;
  oss << "geo_block_" << std::setfill('0') << std::setw(6) << block_index << ".isat_geopack";
  return oss.str();
}

static GeoOutputFormat parse_output_format(const std::string& s) {
  if (s == "geo")
    return GeoOutputFormat::kGeo;
  if (s == "geopack")
    return GeoOutputFormat::kGeopack;
  if (s == "both")
    return GeoOutputFormat::kBoth;
  return GeoOutputFormat::kGeo;
}

// ─────────────────────────────────────────────────────────────────────────────
// Pairs loading (reuses same JSON schema as isat_match / isat_retrieve)
// ─────────────────────────────────────────────────────────────────────────────

static std::vector<GeoTask> load_pairs(const std::string& json_path, const std::string& match_dir) {
  std::ifstream file(json_path);
  if (!file.is_open()) {
    LOG(FATAL) << "Cannot open pairs file: " << json_path;
  }
  json j;
  file >> j;

  std::vector<GeoTask> tasks;
  int idx = 0;
  for (const auto& pair : j["pairs"]) {
    GeoTask t;
    t.image1_index = insight::tools::get_image_index_from_pair(pair, "image1_index");
    t.image2_index = insight::tools::get_image_index_from_pair(pair, "image2_index");
    t.match_file = match_dir + "/" + std::to_string(t.image1_index) + "_" +
                   std::to_string(t.image2_index) + ".isat_match";
    t.index = idx++;
    tasks.push_back(std::move(t));
  }
  LOG(INFO) << "Loaded " << tasks.size() << " pairs from " << json_path;
  return tasks;
}

// ─────────────────────────────────────────────────────────────────────────────
// Stage 1 helper – read coords_pixel from .isat_match
// ─────────────────────────────────────────────────────────────────────────────

static void read_match_coords(GeoTask& task, bool calibrated_pinhole = false) {
  IDCReader reader(task.match_file);
  if (!reader.is_valid()) {
    LOG(WARNING) << "Invalid .isat_match file: " << task.match_file;
    return;
  }

  // coords_pixel blob: float32[N, 4]  →  [x1, y1, x2, y2] per row
  task.coords = reader.read_blob<float>("coords_pixel");
  if (task.coords.empty()) {
    LOG(WARNING) << "Empty coords_pixel in: " << task.match_file;
    return;
  }
  task.num_matches = static_cast<int>(task.coords.size() / 4);
  if (calibrated_pinhole && reader.has_blob("indices"))
    task.feature_indices = reader.read_blob<uint16_t>("indices");
  VLOG(1) << "Read " << task.num_matches << " matches from " << task.match_file;
}

// ─────────────────────────────────────────────────────────────────────────────
// CPU inlier mask helpers  (applied after GPU returns best matrix)
// ─────────────────────────────────────────────────────────────────────────────

// Squared Sampson distance for F/E:  x2ᵀ F x1 = 0
static float sampson_sq(const float F[9], float x1, float y1, float x2, float y2) {
  // Fx1
  float fx = F[0] * x1 + F[1] * y1 + F[2];
  float fy = F[3] * x1 + F[4] * y1 + F[5];
  // Fᵀx2
  float ftx = F[0] * x2 + F[3] * y2 + F[6];
  float fty = F[1] * x2 + F[4] * y2 + F[7];

  float num = F[6] * x1 * x2 + F[7] * y1 * x2 + F[8] * x2 + F[3] * x1 * y2 + F[4] * y1 * y2 +
              F[5] * y2 + F[0] * x1 + F[1] * y1 + F[2];
  // Use direct formulation: num = (x2, y2, 1) · F · (x1, y1, 1)
  float r = (F[0] * x1 + F[1] * y1 + F[2]) * x2 + (F[3] * x1 + F[4] * y1 + F[5]) * y2 +
            (F[6] * x1 + F[7] * y1 + F[8]);
  float den = fx * fx + fy * fy + ftx * ftx + fty * fty;
  (void)num;
  return (den < 1e-18f) ? 1e9f : (r * r) / den;
}

static poselib::Camera poselib_camera_from_intrinsics(const insight::camera::Intrinsics& K) {
  return insight::sfm::to_poselib_camera(K);
}

struct [[maybe_unused]] RadialFModel {
  Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
  poselib::Camera camera1;
  poselib::Camera camera2;
  double cx1 = 0.0;
  double cy1 = 0.0;
  double cx2 = 0.0;
  double cy2 = 0.0;
  double scale1 = 1.0;
  double scale2 = 1.0;
  // Additional isotropic conditioning scale used internally by PoseLib.
  // The camera and F stored in this model live in that conditioned domain.
  double radial_conditioning_scale = 1.0;
};

// PoseLib's radial-F estimator uses the one-parameter division model.  This
// is deliberately an initialization/verification model, not the final
// OpenCV-fisheye projection model used by BA.  The residual is evaluated with
// the tangent Sampson approximation in the same centered coordinate domain
// and then compared with a pixel-equivalent threshold.
[[maybe_unused]] static std::vector<uint8_t> compute_radial_f_mask(const RadialFModel& model,
                                                                   const std::vector<float>& coords,
                                                                   int n, float threshold_px) {
  std::vector<uint8_t> mask(static_cast<size_t>(std::max(0, n)), 0);

  for (int i = 0; i < n; ++i) {
    const double u1 = coords[static_cast<size_t>(i) * 4 + 0];
    const double v1 = coords[static_cast<size_t>(i) * 4 + 1];
    const double u2 = coords[static_cast<size_t>(i) * 4 + 2];
    const double v2 = coords[static_cast<size_t>(i) * 4 + 3];
    const Eigen::Vector2d p1((u1 - model.cx1) / model.scale1, (v1 - model.cy1) / model.scale1);
    const Eigen::Vector2d p2((u2 - model.cx2) / model.scale2, (v2 - model.cy2) / model.scale2);
    const Eigen::Vector2d q1 = p1 / model.radial_conditioning_scale;
    const Eigen::Vector2d q2 = p2 / model.radial_conditioning_scale;
    Eigen::Vector3d b1, b2;
    Eigen::Matrix<double, 3, 2> J1, J2;
    model.camera1.unproject_with_jac(q1, &b1, &J1);
    model.camera2.unproject_with_jac(q2, &b2, &J2);
    if (!b1.allFinite() || !b2.allFinite() || b1.norm() <= 1e-12 || b2.norm() <= 1e-12 ||
        !J1.allFinite() || !J2.allFinite())
      continue;

    const double residual = b2.dot(model.F * b1);
    if (!std::isfinite(residual))
      continue;

    // PoseLib's tangent-Sampson denominator is expressed in the centered
    // coordinate domain.  Convert both image Jacobians back to pixels before
    // comparing against the user-facing pixel threshold.
    J1 /= model.scale1 * model.radial_conditioning_scale;
    J2 /= model.scale2 * model.radial_conditioning_scale;
    const double denom = (J2.transpose() * model.F * b1).squaredNorm() +
                         (J1.transpose() * model.F.transpose() * b2).squaredNorm();
    const double error_sq = (denom > 1e-18) ? residual * residual / denom : 1e30;
    mask[static_cast<size_t>(i)] =
        std::isfinite(error_sq) &&
        error_sq <= static_cast<double>(threshold_px) * static_cast<double>(threshold_px);
  }
  return mask;
}

// Squared forward-transfer error for H:  H·x1 ≈ x2
static float transfer_sq(const float H[9], float x1, float y1, float x2, float y2) {
  float hz = H[6] * x1 + H[7] * y1 + H[8];
  if (fabsf(hz) < 1e-9f)
    return 1e9f;
  float hx = (H[0] * x1 + H[1] * y1 + H[2]) / hz;
  float hy = (H[3] * x1 + H[4] * y1 + H[5]) / hz;
  float dx = hx - x2, dy = hy - y2;
  return dx * dx + dy * dy;
}

static std::vector<uint8_t> compute_f_mask(const float F[9], const std::vector<float>& coords,
                                           int n, float thresh_sq) {
  std::vector<uint8_t> mask(n, 0);
  for (int i = 0; i < n; i++) {
    float x1 = coords[i * 4 + 0], y1 = coords[i * 4 + 1];
    float x2 = coords[i * 4 + 2], y2 = coords[i * 4 + 3];
    mask[i] = (sampson_sq(F, x1, y1, x2, y2) < thresh_sq) ? 1 : 0;
  }
  return mask;
}

static void matrix3d_to_float9(const Eigen::Matrix3d& M, float out[9]);
static int count_inliers(const std::vector<uint8_t>& mask);

/// Re-score a fundamental matrix whose coordinates are calibrated virtual
/// pinhole coordinates.  The residual is differentiated with respect to the
/// original pixels, so the acceptance threshold remains in px rather than in
/// an arbitrary normalized/bearing unit.
static std::vector<uint8_t> compute_virtual_f_mask(const float F[9],
                                                   const std::vector<float>& coords, int n,
                                                   const insight::camera::Intrinsics& K1,
                                                   const insight::camera::Intrinsics& K2,
                                                   float threshold_px) {
  std::vector<uint8_t> mask(static_cast<size_t>(std::max(0, n)), 0);
  Eigen::Matrix3d F_matrix;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      F_matrix(r, c) = F[r * 3 + c];

  auto residual_at = [&](double u1, double v1, double u2, double v2) {
    Eigen::Vector2d q1, q2;
    if (!insight::camera::pixel_to_virtual_pinhole(K1, Eigen::Vector2d(u1, v1), &q1) ||
        !insight::camera::pixel_to_virtual_pinhole(K2, Eigen::Vector2d(u2, v2), &q2))
      return std::numeric_limits<double>::quiet_NaN();
    const Eigen::Vector3d x1(q1.x(), q1.y(), 1.0);
    const Eigen::Vector3d x2(q2.x(), q2.y(), 1.0);
    return x2.dot(F_matrix * x1);
  };

  constexpr double h_px = 0.25;
  for (int i = 0; i < n; ++i) {
    const size_t b = static_cast<size_t>(i) * 4u;
    const double u1 = coords[b + 0], v1 = coords[b + 1];
    const double u2 = coords[b + 2], v2 = coords[b + 3];
    const double residual = residual_at(u1, v1, u2, v2);
    if (!std::isfinite(residual))
      continue;
    const double g1x =
        (residual_at(u1 + h_px, v1, u2, v2) - residual_at(u1 - h_px, v1, u2, v2)) / (2.0 * h_px);
    const double g1y =
        (residual_at(u1, v1 + h_px, u2, v2) - residual_at(u1, v1 - h_px, u2, v2)) / (2.0 * h_px);
    const double g2x =
        (residual_at(u1, v1, u2 + h_px, v2) - residual_at(u1, v1, u2 - h_px, v2)) / (2.0 * h_px);
    const double g2y =
        (residual_at(u1, v1, u2, v2 + h_px) - residual_at(u1, v1, u2, v2 - h_px)) / (2.0 * h_px);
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

static bool estimate_calibrated_fundamental_poselib(
    const std::vector<float>& coords, int num_matches, const insight::camera::Intrinsics& K1,
    const insight::camera::Intrinsics& K2, float thresh_px, int ransac_iter, float F_out[9],
    std::vector<uint8_t>* mask_out, int* inliers_out) {
  if (!F_out || !mask_out || !inliers_out || num_matches < 8 ||
      static_cast<int>(coords.size()) < num_matches * 4 || !K1.is_valid() || !K2.is_valid())
    return false;

  std::vector<poselib::Point2D> x1;
  std::vector<poselib::Point2D> x2;
  x1.reserve(static_cast<size_t>(num_matches));
  x2.reserve(static_cast<size_t>(num_matches));
  for (int i = 0; i < num_matches; ++i) {
    const size_t b = static_cast<size_t>(i) * 4u;
    Eigen::Vector2d q1, q2;
    if (!insight::camera::pixel_to_virtual_pinhole(K1, Eigen::Vector2d(coords[b], coords[b + 1]),
                                                   &q1) ||
        !insight::camera::pixel_to_virtual_pinhole(
            K2, Eigen::Vector2d(coords[b + 2], coords[b + 3]), &q2))
      return false;
    x1.emplace_back(q1.x(), q1.y());
    x2.emplace_back(q2.x(), q2.y());
  }

  const double f_scale = std::max(1.0, std::sqrt(std::max(1.0, K1.fx * K1.fy)));
  poselib::RelativePoseOptions opt;
  opt.max_error = std::max(0.0005, static_cast<double>(thresh_px) / f_scale);
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, ransac_iter));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, ransac_iter / 4), std::max(100, ransac_iter)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(0.001, opt.max_error);

  Eigen::Matrix3d F = Eigen::Matrix3d::Zero();
  std::vector<char> poselib_inliers;
  const poselib::RansacStats stats =
      poselib::estimate_fundamental(x1, x2, opt, &F, &poselib_inliers);
  (void)stats;
  if (!F.allFinite())
    return false;
  matrix3d_to_float9(F, F_out);
  *mask_out = compute_virtual_f_mask(F_out, coords, num_matches, K1, K2, thresh_px);
  *inliers_out = count_inliers(*mask_out);
  return *inliers_out > 0;
}

static std::vector<uint8_t> compute_h_mask(const float H[9], const std::vector<float>& coords,
                                           int n, float thresh_sq) {
  std::vector<uint8_t> mask(n, 0);
  for (int i = 0; i < n; i++) {
    float x1 = coords[i * 4 + 0], y1 = coords[i * 4 + 1];
    float x2 = coords[i * 4 + 2], y2 = coords[i * 4 + 3];
    mask[i] = (transfer_sq(H, x1, y1, x2, y2) < thresh_sq) ? 1 : 0;
  }
  return mask;
}

// Original pinhole verification: Sampson distance in K-normalized coordinates.
static std::vector<uint8_t> compute_legacy_e_mask(const float E[9],
                                                  const std::vector<float>& coords, int n,
                                                  const insight::camera::Intrinsics& K1,
                                                  const insight::camera::Intrinsics& K2,
                                                  float threshold_px) {
  const double f_avg = std::sqrt(K1.fx * K1.fy * K2.fx * K2.fy);
  const float thresh_e_norm = static_cast<float>(threshold_px / std::sqrt(f_avg));
  const float thresh_sq_norm = thresh_e_norm * thresh_e_norm;
  std::vector<uint8_t> mask(n, 0);
  for (int i = 0; i < n; i++) {
    float x1 = static_cast<float>((coords[i * 4 + 0] - K1.cx) / K1.fx);
    float y1 = static_cast<float>((coords[i * 4 + 1] - K1.cy) / K1.fy);
    float x2 = static_cast<float>((coords[i * 4 + 2] - K2.cx) / K2.fx);
    float y2 = static_cast<float>((coords[i * 4 + 3] - K2.cy) / K2.fy);
    mask[i] = (sampson_sq(E, x1, y1, x2, y2) < thresh_sq_norm) ? 1 : 0;
  }
  return mask;
}

static bool is_brown_pair(const insight::camera::Intrinsics& K1,
                          const insight::camera::Intrinsics& K2) {
  return !K1.is_fisheye() && !K2.is_fisheye() && !K1.is_equirectangular() &&
         !K2.is_equirectangular();
}

// For E: evaluate the epipolar residual after camera unprojection, but
// differentiate it with respect to the original pixels.  The resulting
// Sampson distance is therefore in px², rather than in a bearing/normalised
// coordinate unit whose weight would vary with focal length and field angle.
// This remains a geometric gate; final SfM acceptance still uses full pixel
// reprojection error.
static std::vector<uint8_t> compute_e_mask(const float E[9], const std::vector<float>& coords,
                                           int n, const insight::camera::Intrinsics& K1,
                                           const insight::camera::Intrinsics& K2,
                                           float threshold_px, bool use_calibrated = false) {
  if (is_brown_pair(K1, K2) && !use_calibrated)
    return compute_legacy_e_mask(E, coords, n, K1, K2, threshold_px);
  std::vector<uint8_t> mask(n, 0);
  constexpr double h = 0.25;
  Eigen::Matrix3d E_matrix;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      E_matrix(r, c) = E[r * 3 + c];
  for (int i = 0; i < n; i++) {
    const double u1 = coords[i * 4 + 0], v1 = coords[i * 4 + 1];
    const double u2 = coords[i * 4 + 2], v2 = coords[i * 4 + 3];
    auto residual_at = [&](double q1, double r1, double q2, double r2) {
      if (K1.is_equirectangular())
        q1 = std::fmod(std::fmod(q1, K1.width) + K1.width, K1.width);
      if (K2.is_equirectangular())
        q2 = std::fmod(std::fmod(q2, K2.width) + K2.width, K2.width);
      Eigen::Vector3d b1, b2;
      if (!insight::camera::pixel_to_bearing(K1, Eigen::Vector2d(q1, r1), &b1) ||
          !insight::camera::pixel_to_bearing(K2, Eigen::Vector2d(q2, r2), &b2))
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
      mask[i] = std::isfinite(error_sq) &&
                error_sq <= static_cast<double>(threshold_px) * static_cast<double>(threshold_px);
    }
  }
  return mask;
}

static int count_inliers(const std::vector<uint8_t>& mask) {
  return static_cast<int>(std::accumulate(mask.begin(), mask.end(), 0));
}

static void matrix3d_to_float9(const Eigen::Matrix3d& M, float out[9]) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      out[r * 3 + c] = static_cast<float>(M(r, c));
}

static Eigen::Matrix3d skew_symmetric(const Eigen::Vector3d& t) {
  Eigen::Matrix3d tx;
  tx << 0.0, -t.z(), t.y(), t.z(), 0.0, -t.x(), -t.y(), t.x(), 0.0;
  return tx;
}

static bool estimate_fundamental_poselib(const std::vector<float>& coords, int num_matches,
                                         float thresh_px, int ransac_iter, float F_out[9],
                                         std::vector<uint8_t>* mask_out, int* inliers_out) {
  if (!F_out || !mask_out || !inliers_out || num_matches < 8 ||
      static_cast<int>(coords.size()) < num_matches * 4) {
    return false;
  }

  std::vector<poselib::Point2D> x1;
  std::vector<poselib::Point2D> x2;
  x1.reserve(static_cast<size_t>(num_matches));
  x2.reserve(static_cast<size_t>(num_matches));
  for (int i = 0; i < num_matches; ++i) {
    x1.emplace_back(static_cast<double>(coords[static_cast<size_t>(i) * 4 + 0]),
                    static_cast<double>(coords[static_cast<size_t>(i) * 4 + 1]));
    x2.emplace_back(static_cast<double>(coords[static_cast<size_t>(i) * 4 + 2]),
                    static_cast<double>(coords[static_cast<size_t>(i) * 4 + 3]));
  }

  poselib::RelativePoseOptions opt;
  opt.max_error = std::max(0.25f, thresh_px);
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, ransac_iter));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, ransac_iter / 4), std::max(100, ransac_iter)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0f, thresh_px);

  Eigen::Matrix3d F = Eigen::Matrix3d::Zero();
  std::vector<char> poselib_inliers;
  const poselib::RansacStats stats =
      poselib::estimate_fundamental(x1, x2, opt, &F, &poselib_inliers);
  (void)stats;

  if (!F.allFinite())
    return false;

  matrix3d_to_float9(F, F_out);
  *mask_out = compute_f_mask(F_out, coords, num_matches, thresh_px * thresh_px);
  *inliers_out = count_inliers(*mask_out);
  return *inliers_out > 0;
}

[[maybe_unused]] static bool estimate_radial_fundamental_poselib(
    const std::vector<float>& coords, int num_matches, float thresh_px, int ransac_iter,
    const insight::camera::Intrinsics* K1, const insight::camera::Intrinsics* K2, float F_out[9],
    std::vector<uint8_t>* mask_out, int* inliers_out, RadialFModel* model_out) {
  if (!F_out || !mask_out || !inliers_out || !model_out || num_matches < 10 ||
      static_cast<int>(coords.size()) < num_matches * 4)
    return false;

  RadialFModel model;
  auto extent = [&](int coordinate) {
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < num_matches; ++i) {
      const double a = coords[static_cast<size_t>(i) * 4 + coordinate];
      const double b = coords[static_cast<size_t>(i) * 4 + coordinate + 2];
      lo = std::min(lo, std::min(a, b));
      hi = std::max(hi, std::max(a, b));
    }
    return std::pair<double, double>(lo, hi);
  };
  const auto x_extent = extent(0);
  const auto y_extent = extent(1);
  const double inferred_cx = (x_extent.first + x_extent.second) * 0.5;
  const double inferred_cy = (y_extent.first + y_extent.second) * 0.5;
  const double inferred_scale =
      std::max({x_extent.second - x_extent.first, y_extent.second - y_extent.first, 1.0});

  model.cx1 = K1 && K1->fx > 0.0 ? K1->cx : inferred_cx;
  model.cy1 = K1 && K1->fy > 0.0 ? K1->cy : inferred_cy;
  model.cx2 = K2 && K2->fx > 0.0 ? K2->cx : inferred_cx;
  model.cy2 = K2 && K2->fy > 0.0 ? K2->cy : inferred_cy;
  model.scale1 = K1 && K1->fx > 0.0 && K1->fy > 0.0 ? std::sqrt(K1->fx * K1->fy) : inferred_scale;
  model.scale2 = K2 && K2->fx > 0.0 && K2->fy > 0.0 ? std::sqrt(K2->fx * K2->fy) : inferred_scale;

  std::vector<poselib::Point2D> x1, x2;
  x1.reserve(static_cast<size_t>(num_matches));
  x2.reserve(static_cast<size_t>(num_matches));
  for (int i = 0; i < num_matches; ++i) {
    const size_t base = static_cast<size_t>(i) * 4;
    x1.emplace_back((coords[base + 0] - model.cx1) / model.scale1,
                    (coords[base + 1] - model.cy1) / model.scale1);
    x2.emplace_back((coords[base + 2] - model.cx2) / model.scale2,
                    (coords[base + 3] - model.cy2) / model.scale2);
  }

  poselib::RelativePoseOptions opt;
  const double score_scale = 0.5 * (model.scale1 + model.scale2);
  // This threshold is in the centered normalized coordinate domain.  A
  // fixed 0.25 floor would turn a 2 px threshold into a hundreds-of-pixels
  // gate for normal image resolutions, so only use a numerical floor here.
  opt.max_error = std::max(1e-5, thresh_px / std::max(score_scale, 1e-12));
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, ransac_iter));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, ransac_iter / 4), std::max(100, ransac_iter)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1e-5, opt.max_error);

  std::vector<char> poselib_inliers;
  poselib::ProjectiveImagePair radial_pair;
  // The public convenience wrapper performs a nonlinear division-model
  // refinement after RANSAC.  That refinement can overfit a single division
  // coefficient to the center of an OpenCV-fisheye image and discard valid
  // edge matches.  Run the same normalized RANSAC stage directly and keep
  // its robust model; the final OpenCV-fisheye BA remains responsible for
  // the exact pixel-domain model.
  Eigen::Matrix3d T1, T2;
  std::vector<poselib::Point2D> x1_norm = x1;
  std::vector<poselib::Point2D> x2_norm = x2;
  const double normalization_scale =
      poselib::normalize_points(x1_norm, x2_norm, T1, T2, true, false, true);
  poselib::RelativePoseOptions opt_scaled = opt;
  opt_scaled.max_error /= normalization_scale;
  opt_scaled.bundle.loss_scale /= normalization_scale;
  const double min_limit = -2.0 * normalization_scale * normalization_scale;
  const double max_limit = 0.5 * normalization_scale * normalization_scale;
  std::vector<double> ks;
  const poselib::RansacStats stats = poselib::ransac_shared_rd_fundamental(
      x1_norm, x2_norm, ks, min_limit, max_limit, opt_scaled, &radial_pair, &poselib_inliers);
  (void)stats;
  model.F = radial_pair.F;
  model.camera1 = radial_pair.camera1;
  model.camera2 = radial_pair.camera2;
  model.radial_conditioning_scale = normalization_scale;
  if (!model.F.allFinite() || model.camera1.params.size() < 5 || model.camera2.params.size() < 5)
    return false;

  Eigen::Matrix3d pixel_T1 = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d pixel_T2 = Eigen::Matrix3d::Identity();
  pixel_T1(0, 0) = 1.0 / (model.scale1 * model.radial_conditioning_scale);
  pixel_T1(1, 1) = 1.0 / (model.scale1 * model.radial_conditioning_scale);
  pixel_T1(0, 2) = -model.cx1 / (model.scale1 * model.radial_conditioning_scale);
  pixel_T1(1, 2) = -model.cy1 / (model.scale1 * model.radial_conditioning_scale);
  pixel_T2(0, 0) = 1.0 / (model.scale2 * model.radial_conditioning_scale);
  pixel_T2(1, 1) = 1.0 / (model.scale2 * model.radial_conditioning_scale);
  pixel_T2(0, 2) = -model.cx2 / (model.scale2 * model.radial_conditioning_scale);
  pixel_T2(1, 2) = -model.cy2 / (model.scale2 * model.radial_conditioning_scale);
  matrix3d_to_float9(pixel_T2.transpose() * model.F * pixel_T1, F_out);
  *mask_out = compute_radial_f_mask(model, coords, num_matches, thresh_px);
  *inliers_out = count_inliers(*mask_out);
  *model_out = model;
  return *inliers_out > 0;
}

static bool estimate_essential_poselib(const std::vector<float>& coords, int num_matches,
                                       const insight::camera::Intrinsics& K1,
                                       const insight::camera::Intrinsics& K2, float thresh_px,
                                       int ransac_iter, float E_out[9],
                                       std::vector<uint8_t>* mask_out, int* inliers_out,
                                       bool use_calibrated = false) {
  if (!E_out || !mask_out || !inliers_out || num_matches < 5 ||
      static_cast<int>(coords.size()) < num_matches * 4) {
    return false;
  }

  std::vector<poselib::Point2D> x1;
  std::vector<poselib::Point2D> x2;
  x1.reserve(static_cast<size_t>(num_matches));
  x2.reserve(static_cast<size_t>(num_matches));
  for (int i = 0; i < num_matches; ++i) {
    x1.emplace_back(static_cast<double>(coords[static_cast<size_t>(i) * 4 + 0]) +
                        (K1.is_equirectangular() ? 0.5 : 0.0),
                    static_cast<double>(coords[static_cast<size_t>(i) * 4 + 1]) +
                        (K1.is_equirectangular() ? 0.5 : 0.0));
    x2.emplace_back(static_cast<double>(coords[static_cast<size_t>(i) * 4 + 2]) +
                        (K2.is_equirectangular() ? 0.5 : 0.0),
                    static_cast<double>(coords[static_cast<size_t>(i) * 4 + 3]) +
                        (K2.is_equirectangular() ? 0.5 : 0.0));
  }

  poselib::RelativePoseOptions opt;
  opt.max_error = std::max(0.25f, thresh_px);
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, ransac_iter));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, ransac_iter / 4), std::max(100, ransac_iter)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0f, thresh_px);

  const bool legacy_brown = is_brown_pair(K1, K2) && !use_calibrated;
  poselib::Camera camera1 =
      legacy_brown ? poselib::Camera(poselib::CameraModelId::PINHOLE, {K1.fx, K1.fy, K1.cx, K1.cy})
                   : poselib_camera_from_intrinsics(K1);
  poselib::Camera camera2 =
      legacy_brown ? poselib::Camera(poselib::CameraModelId::PINHOLE, {K2.fx, K2.fy, K2.cx, K2.cy})
                   : poselib_camera_from_intrinsics(K2);
  poselib::CameraPose pose;
  std::vector<char> poselib_inliers;
  const bool spherical = K1.is_equirectangular() || K2.is_equirectangular();
  // PoseLib's high-level relative-pose wrapper rescales cameras using a
  // pinhole focal. SPHERICAL has no focal parameter, so use its camera-aware
  // bearing RANSAC directly in original pixel units.
  const poselib::RansacStats stats =
      spherical
          ? poselib::ransac_relpose(x1, x2, camera1, camera2, opt, &pose, &poselib_inliers)
          : poselib::estimate_relative_pose(x1, x2, camera1, camera2, opt, &pose, &poselib_inliers);
  (void)stats;

  const Eigen::Matrix3d E = skew_symmetric(pose.t) * pose.R();
  if (!E.allFinite())
    return false;

  matrix3d_to_float9(E, E_out);
  *mask_out = compute_e_mask(E_out, coords, num_matches, K1, K2, thresh_px, use_calibrated);
  *inliers_out = count_inliers(*mask_out);
  return *inliers_out > 0;
}

static bool estimate_homography_poselib(const std::vector<float>& coords, int num_matches,
                                        float thresh_px, int ransac_iter, float H_out[9],
                                        std::vector<uint8_t>* mask_out, int* inliers_out) {
  if (!H_out || !mask_out || !inliers_out || num_matches < 4 ||
      static_cast<int>(coords.size()) < num_matches * 4) {
    return false;
  }

  std::vector<poselib::Point2D> x1;
  std::vector<poselib::Point2D> x2;
  x1.reserve(static_cast<size_t>(num_matches));
  x2.reserve(static_cast<size_t>(num_matches));
  for (int i = 0; i < num_matches; ++i) {
    x1.emplace_back(static_cast<double>(coords[static_cast<size_t>(i) * 4 + 0]),
                    static_cast<double>(coords[static_cast<size_t>(i) * 4 + 1]));
    x2.emplace_back(static_cast<double>(coords[static_cast<size_t>(i) * 4 + 2]),
                    static_cast<double>(coords[static_cast<size_t>(i) * 4 + 3]));
  }

  poselib::HomographyOptions opt;
  opt.max_error = std::max(0.25f, thresh_px);
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, ransac_iter));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, ransac_iter / 4), std::max(100, ransac_iter)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0f, thresh_px);

  Eigen::Matrix3d H = Eigen::Matrix3d::Identity();
  std::vector<char> poselib_inliers;
  const poselib::RansacStats stats =
      poselib::estimate_homography(x1, x2, opt, &H, &poselib_inliers);
  (void)stats;

  if (!H.allFinite())
    return false;

  matrix3d_to_float9(H, H_out);
  *mask_out = compute_h_mask(H_out, coords, num_matches, thresh_px * thresh_px);
  *inliers_out = count_inliers(*mask_out);
  return *inliers_out > 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Stage 3 helper – write .isat_geo
// ─────────────────────────────────────────────────────────────────────────────

static json build_geo_metadata(const GeoTask& task, int ransac_iter, FundamentalBackend f_backend,
                               EssentialBackend e_backend, HomographyBackend h_backend) {
  json meta;
  meta["schema_version"] = "1.0";
  meta["task_type"] = "two_view_geometry";
  meta["algorithm"]["name"] = "isat_geo";
  meta["algorithm"]["solver"] = "Cholesky_IPI";
  meta["algorithm"]["fundamental_backend"] = fundamental_backend_name(f_backend);
  meta["algorithm"]["essential_backend"] = essential_backend_name(e_backend);
  meta["algorithm"]["homography_backend"] = homography_backend_name(h_backend);
  meta["algorithm"]["iterations"] = ransac_iter;
  meta["image_pair"]["image1_index"] = task.image1_index;
  meta["image_pair"]["image2_index"] = task.image2_index;
  meta["num_matches_input"] = task.num_matches;

  auto& gm = meta["geometry"];
  gm["F"]["estimated"] = task.F_ok;
  gm["F"]["num_inliers"] = task.F_inliers;
  gm["F"]["inlier_ratio"] =
      (task.num_matches > 0) ? static_cast<float>(task.F_inliers) / task.num_matches : 0.0f;
  gm["F"]["radial"] = task.F_radial;
  gm["F"]["calibrated"] = task.F_calibrated;
  gm["F"]["geometry_type"] = geometry_type_name(task.geometry_type);
  gm["F"]["residual_domain"] = task.F_radial
                                   ? "radial_tangent_pixel_equivalent"
                                   : (task.F_calibrated ? "virtual_pinhole_normalized" : "pixel");
  gm["F"]["camera_model"] =
      task.F_radial ? "shared_division_initialization"
                    : (task.F_calibrated ? "calibrated_virtual_pinhole" : "fundamental");
  if (task.F_radial) {
    // Keep "radial" as the backwards-compatible boolean flag.  Parameters
    // live in a separate object so a JSON scalar is never indexed as one.
    gm["F"]["radial_parameters"]["cx1"] = task.radial_cx1;
    gm["F"]["radial_parameters"]["cy1"] = task.radial_cy1;
    gm["F"]["radial_parameters"]["cx2"] = task.radial_cx2;
    gm["F"]["radial_parameters"]["cy2"] = task.radial_cy2;
    gm["F"]["radial_parameters"]["scale1"] = task.radial_scale1;
    gm["F"]["radial_parameters"]["scale2"] = task.radial_scale2;
    gm["F"]["radial_parameters"]["k1"] = task.radial_k1;
    gm["F"]["radial_parameters"]["k2"] = task.radial_k2;
    gm["F"]["radial_parameters"]["conditioning_scale"] = task.radial_conditioning_scale;
  }

  gm["E"]["estimated"] = task.E_ok;
  gm["E"]["num_inliers"] = task.E_inliers;
  gm["E"]["inlier_ratio"] =
      (task.num_matches > 0) ? static_cast<float>(task.E_inliers) / task.num_matches : 0.0f;
  if (task.geometry_type == GeometryType::kCalibratedFisheyeEssential ||
      task.geometry_type == GeometryType::kCalibratedMixedEssential ||
      task.geometry_type == GeometryType::kSphericalEssential) {
    gm["E"]["geometry_type"] = geometry_type_name(task.geometry_type);
    gm["E"]["residual_domain"] = "original_pixel";
  }

  gm["H"]["estimated"] = task.H_ok;
  gm["H"]["num_inliers"] = task.H_inliers;
  gm["H"]["inlier_ratio"] =
      (task.num_matches > 0) ? static_cast<float>(task.H_inliers) / task.num_matches : 0.0f;

  gm["degeneracy"]["is_degenerate"] = task.degeneracy.is_degenerate;
  gm["degeneracy"]["model_preferred"] = task.degeneracy.model_preferred;
  gm["degeneracy"]["h_over_f_ratio"] = task.degeneracy.h_over_f_ratio;

  gm["score_prelim"] = task.score_prelim;
  gm["median_pixel_disp"] = task.median_pixel_disp;

  if (task.twoview_ok) {
    auto& tv = meta["twoview"];
    tv["stable"] = task.stability.is_stable;
    tv["num_valid_points"] = task.num_valid_points;
    tv["median_parallax_deg"] = task.stability.median_parallax_deg;
    tv["median_depth_baseline"] = task.stability.median_depth_baseline;
  }

  return meta;
}

static void write_geo(const GeoTask& task, const std::string& output_dir, int ransac_iter,
                      FundamentalBackend f_backend, EssentialBackend e_backend,
                      HomographyBackend h_backend) {
  std::string out = output_dir + "/" + std::to_string(task.image1_index) + "_" +
                    std::to_string(task.image2_index) + ".isat_geo";

  json meta = build_geo_metadata(task, ransac_iter, f_backend, e_backend, h_backend);

  IDCWriter writer(out);
  writer.set_metadata(meta);

  if (task.F_ok)
    writer.add_blob("F_matrix", task.F, 9 * sizeof(float), "float32", {3, 3});
  if (task.F_ok && task.F_calibrated && task.has_pixel_F)
    writer.add_blob("F_pixel_matrix", task.pixel_F, 9 * sizeof(float), "float32", {3, 3});
  if (static_cast<int>(task.F_mask.size()) == task.num_matches)
    writer.add_blob("F_inliers", task.F_mask.data(), task.num_matches, "uint8", {task.num_matches});
  if (task.E_ok)
    writer.add_blob("E_matrix", task.E, 9 * sizeof(float), "float32", {3, 3});
  if (static_cast<int>(task.E_mask.size()) == task.num_matches)
    writer.add_blob("E_inliers", task.E_mask.data(), task.num_matches, "uint8", {task.num_matches});
  if (task.H_ok)
    writer.add_blob("H_matrix", task.H, 9 * sizeof(float), "float32", {3, 3});
  if (static_cast<int>(task.H_mask.size()) == task.num_matches)
    writer.add_blob("H_inliers", task.H_mask.data(), task.num_matches, "uint8", {task.num_matches});
  if (task.twoview_ok) {
    writer.add_blob("R_matrix", task.R, 9 * sizeof(float), "float32", {3, 3});
    writer.add_blob("t_vector", task.t, 3 * sizeof(float), "float32", {3});
    writer.add_blob("points3d", task.points3d.data(), task.points3d.size() * sizeof(float),
                    "float32", {task.num_valid_points, 3});
  }

  if (!writer.write()) {
    LOG(ERROR) << "Failed to write: " << out;
  } else {
    VLOG(1) << "Wrote " << out;
  }
}

// NOTE: mutates tasks — frees per-task large buffers (masks, points3d, coords) as each
// pair's blobs are copied into IDCWriter, to keep peak RAM at O(block_size) rather than O(N).
static std::string write_geopack_blocks(std::vector<GeoTask>& tasks, const std::string& output_dir,
                                        int block_size, int ransac_iter,
                                        FundamentalBackend f_backend, EssentialBackend e_backend,
                                        HomographyBackend h_backend) {
  const int safe_block_size = std::max(1, block_size);
  std::vector<GeoTask*> valid_tasks;
  valid_tasks.reserve(tasks.size());
  for (auto& task : tasks) {
    if (task_has_any_geometry(task))
      valid_tasks.push_back(&task);
  }

  std::vector<insight::io::GeoPackIndexRecordV1> records;
  records.reserve(valid_tasks.size());

  int block_idx = 0;
  for (size_t begin = 0; begin < valid_tasks.size();
       begin += static_cast<size_t>(safe_block_size)) {
    const size_t end = std::min(begin + static_cast<size_t>(safe_block_size), valid_tasks.size());
    const std::string pack_name = geopack_file_name(block_idx);
    const std::string pack_path = (fs::path(output_dir) / pack_name).string();

    json pack_meta;
    pack_meta["schema_version"] = "1.0";
    pack_meta["task_type"] = "two_view_geometry_pack";
    pack_meta["algorithm"]["name"] = "isat_geo";
    pack_meta["algorithm"]["iterations"] = ransac_iter;
    pack_meta["pack"]["block_index"] = block_idx;
    pack_meta["pack"]["pair_count"] = static_cast<int>(end - begin);

    IDCWriter writer(pack_path);
    writer.set_metadata(pack_meta);
    for (size_t i = begin; i < end; ++i) {
      GeoTask& task = *valid_tasks[i];
      const std::string prefix = make_pair_blob_prefix(task);

      json pair_meta = build_geo_metadata(task, ransac_iter, f_backend, e_backend, h_backend);

      const std::string pair_meta_str = pair_meta.dump();
      writer.add_blob(prefix + "/meta_json", pair_meta_str.data(), pair_meta_str.size(), "char",
                      {static_cast<int>(pair_meta_str.size())});

      if (task.F_ok)
        writer.add_blob(prefix + "/F_matrix", task.F, 9 * sizeof(float), "float32", {3, 3});
      if (task.F_ok && task.F_calibrated && task.has_pixel_F)
        writer.add_blob(prefix + "/F_pixel_matrix", task.pixel_F, 9 * sizeof(float), "float32",
                        {3, 3});
      if (static_cast<int>(task.F_mask.size()) == task.num_matches)
        writer.add_blob(prefix + "/F_inliers", task.F_mask.data(), task.num_matches, "uint8",
                        {task.num_matches});
      if (task.E_ok)
        writer.add_blob(prefix + "/E_matrix", task.E, 9 * sizeof(float), "float32", {3, 3});
      if (static_cast<int>(task.E_mask.size()) == task.num_matches)
        writer.add_blob(prefix + "/E_inliers", task.E_mask.data(), task.num_matches, "uint8",
                        {task.num_matches});
      if (task.H_ok)
        writer.add_blob(prefix + "/H_matrix", task.H, 9 * sizeof(float), "float32", {3, 3});
      if (static_cast<int>(task.H_mask.size()) == task.num_matches)
        writer.add_blob(prefix + "/H_inliers", task.H_mask.data(), task.num_matches, "uint8",
                        {task.num_matches});
      if (task.twoview_ok) {
        writer.add_blob(prefix + "/R_matrix", task.R, 9 * sizeof(float), "float32", {3, 3});
        writer.add_blob(prefix + "/t_vector", task.t, 3 * sizeof(float), "float32", {3});
        writer.add_blob(prefix + "/points3d", task.points3d.data(),
                        task.points3d.size() * sizeof(float), "float32",
                        {task.num_valid_points, 3});
      }

      insight::io::GeoPackIndexRecordV1 rec{};
      rec.image1_index = std::min(task.image1_index, task.image2_index);
      rec.image2_index = std::max(task.image1_index, task.image2_index);
      rec.block_index = static_cast<uint32_t>(block_idx);
      rec.flags = 0;
      if (task.F_ok)
        rec.flags |= (1u << 0);
      if (task.H_ok)
        rec.flags |= (1u << 1);
      if (task.degeneracy.is_degenerate)
        rec.flags |= (1u << 2);
      if (task.E_ok)
        rec.flags |= (1u << 3);
      if (task.twoview_ok)
        rec.flags |= (1u << 4);
      if (task.stability.is_stable)
        rec.flags |= (1u << 5);
      if (task.F_radial)
        rec.flags |= (1u << 6);
      if (task.F_calibrated)
        rec.flags |= (1u << 7);
      rec.F_inliers = task.F_inliers;
      rec.F_inlier_ratio =
          (task.num_matches > 0) ? static_cast<float>(task.F_inliers) / task.num_matches : 0.0f;
      rec.H_inliers = task.H_inliers;
      rec.E_inliers = task.E_inliers;
      rec.num_valid_points = task.num_valid_points;
      rec.median_pixel_disp = static_cast<float>(task.median_pixel_disp);
      rec.score_prelim = static_cast<float>(task.score_prelim);
      rec.median_parallax_deg = static_cast<float>(task.stability.median_parallax_deg);
      rec.median_depth_baseline = static_cast<float>(task.stability.median_depth_baseline);
      records.push_back(rec);

      // IDCWriter::add_blob copies data — free per-task large buffers now to reduce peak RAM.
      // Scalar fields (F_ok, F_inliers, etc.) are kept for summary/vis after this function.
      task.F_mask.clear();
      task.F_mask.shrink_to_fit();
      task.E_mask.clear();
      task.E_mask.shrink_to_fit();
      task.H_mask.clear();
      task.H_mask.shrink_to_fit();
      task.points3d.clear();
      task.points3d.shrink_to_fit();
      task.coords.clear();
      task.coords.shrink_to_fit();
    }

    if (!writer.write())
      LOG(ERROR) << "Failed to write geopack: " << pack_path;

    ++block_idx;
  }

  if (!insight::io::GeoPackIndex::write_binary_index(output_dir, records, safe_block_size))
    return "";

  const std::string index_path =
      (fs::path(output_dir) / insight::io::GeoPackIndex::kBinaryIndexFileName).string();
  LOG(INFO) << "GeoPack binary index written: " << index_path << " pairs=" << records.size()
            << " blocks=" << block_idx;
  return index_path;
}

// ─────────────────────────────────────────────────────────────────────────────
// Visualization: match connectivity graph as a heatmap image
// ─────────────────────────────────────────────────────────────────────────────

// inlier_fn(task) → {ok, inlier_count}
using InlierFn = std::function<std::pair<bool, int>(const GeoTask&)>;

static void write_match_matrix(const std::vector<GeoTask>& tasks, const std::string& output_path,
                               const std::string& model_label, InlierFn inlier_fn) {
  // Collect all unique image IDs
  std::set<uint32_t> id_set;
  for (const auto& t : tasks) {
    id_set.insert(t.image1_index);
    id_set.insert(t.image2_index);
  }
  std::vector<uint32_t> ids(id_set.begin(), id_set.end());
  std::sort(ids.begin(), ids.end());

  const int N = static_cast<int>(ids.size());
  if (N == 0)
    return;

  std::unordered_map<uint32_t, int> id_idx;
  for (int i = 0; i < N; i++)
    id_idx[ids[static_cast<size_t>(i)]] = i;

  // Build symmetric inlier-count matrix using the provided extractor
  cv::Mat mat(N, N, CV_32F, cv::Scalar(0.0f));
  int max_inliers = 0;
  int pairs_ok = 0;
  for (const auto& t : tasks) {
    auto [ok, count] = inlier_fn(t);
    if (!ok)
      continue;
    int i = id_idx.at(t.image1_index);
    int j = id_idx.at(t.image2_index);
    float val = static_cast<float>(count);
    mat.at<float>(i, j) = val;
    mat.at<float>(j, i) = val;
    if (count > max_inliers)
      max_inliers = count;
    pairs_ok++;
  }

  if (pairs_ok == 0) {
    LOG(WARNING) << "No valid " << model_label << " pairs to visualise, skipping " << output_path;
    return;
  }

  // Normalise to [0, 255], then apply VIRIDIS colormap
  cv::Mat norm8;
  mat.convertTo(norm8, CV_8U, max_inliers > 0 ? 255.0 / max_inliers : 0.0);

  cv::Mat colored;
  cv::applyColorMap(norm8, colored, cv::COLORMAP_VIRIDIS);

  // Force zero-inlier cells to black (distinguishable from low counts)
  colored.setTo(cv::Scalar(0, 0, 0), (norm8 == 0));

  // Scale up so each cell is visible (target ~1000 px wide)
  const int cell = std::max(1, std::min(16, 1000 / N));
  cv::Mat big;
  cv::resize(colored, big, cv::Size(N * cell, N * cell), 0, 0, cv::INTER_NEAREST);

  // Draw a simple colorbar + label strip on the right side
  const int cb_w = 40;
  const int cb_h = big.rows;
  cv::Mat colorbar(cb_h, cb_w, CV_8UC3);
  for (int row = 0; row < cb_h; row++) {
    uint8_t v = static_cast<uint8_t>(255 - row * 255 / cb_h);
    cv::Mat strip = colorbar.row(row);
    strip.setTo(cv::Scalar(v, v, v));
  }
  cv::applyColorMap(colorbar, colorbar, cv::COLORMAP_VIRIDIS);
  cv::Mat legend(cb_h, cb_w + 60, CV_8UC3, cv::Scalar(30, 30, 30));
  colorbar.copyTo(legend(cv::Rect(0, 0, cb_w, cb_h)));
  cv::putText(legend, std::to_string(max_inliers), {cb_w + 4, 14}, cv::FONT_HERSHEY_SIMPLEX, 0.4,
              cv::Scalar(200, 200, 200), 1);
  cv::putText(legend, "0", {cb_w + 4, cb_h - 4}, cv::FONT_HERSHEY_SIMPLEX, 0.4,
              cv::Scalar(200, 200, 200), 1);
  // Model label at top
  cv::putText(legend, model_label, {cb_w + 4, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.4,
              cv::Scalar(180, 255, 180), 1);

  cv::Mat canvas;
  cv::hconcat(big, legend, canvas);

  if (!cv::imwrite(output_path, canvas)) {
    LOG(ERROR) << "Failed to write match matrix image: " << output_path;
  } else {
    LOG(WARNING) << "Match graph [" << model_label << "] saved: " << output_path << "  (" << N
                 << "x" << N << " images"
                 << ", pairs=" << pairs_ok << ", max_inliers=" << max_inliers << ")";
  }
}

// Derive output path: replace/append model suffix before extension
static std::string make_vis_path(const std::string& base_path, const std::string& suffix) {
  fs::path p(base_path);
  std::string stem = p.stem().string();     // e.g. "match_graph"
  std::string ext = p.extension().string(); // e.g. ".png"
  return (p.parent_path() / (stem + "_" + suffix + ext)).string();
}

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char* argv[]) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = 1;
  FLAGS_colorlogtostderr = 1;

  // ── Command-line options ─────────────────────────────────────────────────
  CmdLine cmd("InsightAT Two-View Geometry Estimation\n"
              "  Brown pairs estimate F, and E when intrinsics are given.\n"
              "  Calibrated OpenCV fisheye pairs estimate camera-aware E.\n"
              "  Input .isat_match files are read from -m dir; output .isat_geo\n"
              "  files are written to -o dir.");

  std::string pairs_json;
  std::string match_dir;
  std::string output_dir;
  std::string intrinsics_json;
  std::string image_list_json;
  std::string camera_model_str = "auto";
  float thresh_f = 2.0f;
  float thresh_h = 2.25f;
  int min_inliers = 20;
  int min_points_twoview = 50;
  int ransac_iter = 2000;
  int num_threads = 4;
  int cuda_device = 0;
  std::string backend_str = "poselib";
  std::string output_format_str = "geopack";
  int geopack_block_size = 100000;

  cmd.add(make_option('i', pairs_json, "input")
              .doc("Input pairs JSON (same format as isat_retrieve / isat_match output)"));
  cmd.add(make_option('m', match_dir, "match-dir")
              .doc("Directory containing .isat_match files from isat_match.\n"
                   "  File names are derived as {dir}/{id1}_{id2}.isat_match"));
  cmd.add(make_option('o', output_dir, "output").doc("Output directory for .isat_geo files"));
  cmd.add(
      make_option('k', intrinsics_json, "intrinsics")
          .doc("Camera intrinsics JSON. Supports two formats:\n"
               "  Single : {\"fx\":f, \"fy\":f, \"cx\":cx, \"cy\":cy}\n"
               "  Multi  : {\"schema\":\"multi_camera_v1\",\"cameras\":{\"1\":{...},\"2\":{...}}}\n"
               "  When provided (together with -l), E matrix is estimated per pair.\n"
               "  See: isat_project intrinsics [-a] for export."));
  cmd.add(make_option('l', image_list_json, "image-list")
              .doc("Image list JSON from isat_project extract (must have 'cameras' and "
                   "images[].camera_index).\n"
                   "  Used to resolve per-pair K by image index for E estimation."));
  cmd.add(make_option(0, camera_model_str, "camera-model")
              .doc("Geometry camera model: auto|brown|opencv_fisheye. "
                   "auto reads each image model from --image-list and "
                   "routes Brown/Brown, fisheye/fisheye and Brown/fisheye "
                   "edges separately. Fisheye-involving edges use "
                   "camera-aware E in original pixels and do not fall "
                   "back to pixel F or radial-F."));
  cmd.add(make_option('t', thresh_f, "thresh-f")
              .doc("Inlier threshold for F (squared Sampson, pixels). Default: 2.0"));
  cmd.add(make_option('T', thresh_h, "thresh-h")
              .doc("Inlier threshold for H (forward transfer, pixels). Default: 2.25.\n"
                   "  Only used when --estimate-h is set."));
  cmd.add(make_option(0, min_inliers, "min-inliers")
              .doc("Minimum inlier count required to write a result. Default: 20"));
  cmd.add(make_option('n', ransac_iter, "iterations")
              .doc("RANSAC iterations per pair (GPU). Default: 2000"));
  cmd.add(make_option('j', num_threads, "threads")
              .doc("CPU I/O threads for read/write stages. Default: 4"));
  cmd.add(make_option(0, backend_str, "backend")
              .doc("Geometry backend for F/E/H together:\n"
                   "  gpu       — CUDA RANSAC when built with CUDA; else OpenGL compute.\n"
                   "  gpu-gl    — Force OpenGL 4.3 + EGL (legacy shader path).\n"
                   "  poselib|cpu — CPU PoseLib. Default: poselib."));
  cmd.add(make_option(0, output_format_str, "output-format")
              .doc("Output geometry format: geo|geopack|both. Default: geopack.\n"
                   "  geo     -> per-pair .isat_geo files (legacy).\n"
                   "  geopack -> block .isat_geopack + geopack_index.isat_gpkx.\n"
                   "  both    -> write both formats."));
  cmd.add(
      make_option(0, geopack_block_size, "geopack-block-size")
          .doc(
              "Pairs per .isat_geopack block when output-format is geopack/both. Default: 100000"));
  cmd.add(make_option(0, cuda_device, "cuda-device")
              .doc("CUDA device id for --backend gpu (CUDA build only). Default: 0"));
  cmd.add(make_switch(0, "calibrated-pinhole")
              .doc("Use trusted pinhole/Brown intrinsics and distortion from --image-list; "
                   "admit pairs by calibrated E"));
  cmd.add(make_switch(0, "calibrated-mixed")
              .doc("Verify all calibrated pinhole/Brown, fisheye and mixed pairs by calibrated E; "
                   "never fall back to F"));
  cmd.add(make_switch(0, "undistorted-fundamental")
              .doc("Estimate fundamental and essential matrices using supplied Brown distortion; "
                   "fall back to pixel-domain fundamental matrix if estimation fails"));
  cmd.add(make_switch(0, "estimate-h")
              .doc("Also estimate Homography H (disabled by default).\n"
                   "  Useful for planar scenes or pure-rotation image pairs."));
  cmd.add(
      make_switch(0, "twoview")
          .doc("Run two-view reconstruction: degeneracy check, E→R,t, triangulation, stability.\n"
               "  With --backend gpu (CUDA): linear triangulation on CPU (no OpenGL twoview).\n"
               "  With --backend gpu-gl: GPU triangulation (EGL). Requires -k/-l.\n"
               "  Implies --estimate-h for degeneracy. Outputs R,t,points3d when stable."));
  cmd.add(make_switch(0, "spherical-forward-low-parallax")
              .doc("For spherical --twoview pairs, keep the estimated relative pose when E\n"
                   "  inliers are strong and the only stability failure is median parallax\n"
                   "  below 2 degrees, provided enough points still have parallax >= 2 degrees.\n"
                   "  Depth/baseline and the default 2 degree gate stay in place otherwise."));
  cmd.add(make_option(0, min_points_twoview, "min-points")
              .doc("Min valid 3D points for --twoview to store. Default: 50"));
  std::string log_level;
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_switch('v', "verbose").doc("Verbose logging (INFO level)"));
  cmd.add(make_switch('q', "quiet").doc("Quiet mode (ERROR level only)"));
  cmd.add(make_switch(0, "vis").doc(
      "Generate adjacency matrix heatmap images (PNG) per model.\n"
      "  Outputs: match_graph_F.png [match_graph_E.png] [match_graph_H.png]"));
  std::string vis_output;
  cmd.add(make_option(0, vis_output, "vis-output")
              .doc("Base path for adjacency matrix images.\n"
                   "  Default: <output_dir>/match_graph.png\n"
                   "  Actual files: <stem>_F.png, <stem>_E.png, <stem>_H.png"));
  cmd.add(make_switch('h', "help").doc("Show this help message"));

  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (cmd.checkHelp(argv[0]))
    return 0;

  cmd.print(std::cerr);
  // ── Validate required arguments ──────────────────────────────────────────
  if (pairs_json.empty() || match_dir.empty() || output_dir.empty()) {
    std::cerr << "Error: -i/--input, -m/--match-dir and -o/--output are required\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (!intrinsics_json.empty() && image_list_json.empty()) {
    std::cerr << "Error: -l/--image-list is required when -k/--intrinsics is provided\n"
                 "  (needed to map each image_id to its camera_id).\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }

  bool estimate_H = cmd.used("estimate-h");
  const bool run_twoview = cmd.used("twoview");
  const bool spherical_forward_low_parallax = cmd.used("spherical-forward-low-parallax");
  FundamentalBackend f_backend = FundamentalBackend::kGpu;
  EssentialBackend e_backend = EssentialBackend::kGpu;
  HomographyBackend h_backend = HomographyBackend::kGpu;
  if (backend_str == "gpu" || backend_str == "gpu-gl") {
    f_backend = FundamentalBackend::kGpu;
    e_backend = EssentialBackend::kGpu;
    h_backend = HomographyBackend::kGpu;
  } else if (backend_str == "poselib" || backend_str == "cpu") {
    f_backend = FundamentalBackend::kPoseLib;
    e_backend = EssentialBackend::kPoseLib;
    h_backend = HomographyBackend::kPoseLib;
  } else {
    std::cerr << "Error: --backend must be gpu, gpu-gl, poselib, or cpu\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }

  if (output_format_str != "geo" && output_format_str != "geopack" && output_format_str != "both") {
    std::cerr << "Error: --output-format must be geo, geopack, or both\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (geopack_block_size <= 0) {
    std::cerr << "Error: --geopack-block-size must be > 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  const GeoOutputFormat output_format = parse_output_format(output_format_str);
  const bool write_geo_files = (output_format != GeoOutputFormat::kGeopack);
  const bool write_geopack_files = (output_format != GeoOutputFormat::kGeo);

  if (camera_model_str != "auto" && camera_model_str != "brown" &&
      camera_model_str != "opencv_fisheye" && camera_model_str != "fisheye" &&
      camera_model_str != "equirectangular") {
    std::cerr
        << "Error: --camera-model must be auto, brown, opencv_fisheye, or equirectangular\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }

#ifdef INSIGHTAT_HAS_CUDA_GEO
  bool use_cuda_geo_ransac = (backend_str == "gpu");
#else
  bool use_cuda_geo_ransac = false;
#endif
  bool use_gl_geo_ransac =
      !use_cuda_geo_ransac && (backend_str == "gpu" || backend_str == "gpu-gl");
  if (run_twoview) {
    estimate_H = true; // need H for degeneracy detection
    if (image_list_json.empty()) {
      std::cerr
          << "Error: --twoview requires -l (image list; list may include cameras or use -k)\n\n";
      cmd.printHelp(std::cerr, argv[0]);
      return 1;
    }
  }

  // ── Logging level ────────────────────────────────────────────────────────
  insight::tools::apply_log_level(cmd.used('v'), cmd.used('q'), log_level);

  // ── Load intrinsics by image index (project/image-list JSON: cameras + images[].camera_index) ─
  std::vector<insight::camera::Intrinsics> image_index_intrinsics;
  if (!image_list_json.empty()) {
    insight::tools::ProjectData proj;
    if (insight::tools::load_project_data(image_list_json, &proj) && proj.num_images() > 0) {
      image_index_intrinsics.resize(static_cast<size_t>(proj.num_images()));
      for (int i = 0; i < proj.num_images(); ++i) {
        int c = proj.image_to_camera_index[static_cast<size_t>(i)];
        if (c >= 0 && c < proj.num_cameras())
          image_index_intrinsics[static_cast<size_t>(i)] = proj.cameras[static_cast<size_t>(c)];
      }
    }
  }
  const bool calibrated_mixed = cmd.used("calibrated-mixed");
  const bool undistorted_fundamental = cmd.used("undistorted-fundamental");
  const bool calibrated_pinhole = cmd.used("calibrated-pinhole") || calibrated_mixed;
  if (cmd.used("calibrated-pinhole") && calibrated_mixed) {
    LOG(ERROR) << "--calibrated-mixed and --calibrated-pinhole are mutually exclusive";
    return 1;
  }
  if (calibrated_pinhole) {
    std::string reason;
    const bool has_fish =
        std::any_of(image_index_intrinsics.begin(), image_index_intrinsics.end(),
                    [](const insight::camera::Intrinsics& K) { return K.is_fisheye(); });
    const bool has_brown =
        std::any_of(image_index_intrinsics.begin(), image_index_intrinsics.end(),
                    [](const insight::camera::Intrinsics& K) {
                      return K.model == insight::camera::CameraModelType::kBrownConrady;
                    });
    bool ready = false;
    if (calibrated_mixed || (has_fish && has_brown)) {
      const std::string flag = calibrated_mixed ? "--calibrated-mixed" : "--calibrated-pinhole";
      ready = !image_index_intrinsics.empty();
      if (!ready)
        reason = flag + " requires an image list with camera intrinsics";
      for (size_t i = 0; ready && i < image_index_intrinsics.size(); ++i) {
        const auto& K = image_index_intrinsics[i];
        std::string why;
        if (K.is_equirectangular()) {
          reason = flag + " does not support equirectangular panoramas";
          ready = false;
        } else if (!K.is_valid() || !insight::sfm::model_geometry_camera_ready(K, &why)) {
          reason = flag + " requires valid calibrated pinhole/Brown or fisheye intrinsics; image " +
                   std::to_string(i) + (why.empty() ? " is invalid" : ": " + why);
          ready = false;
        }
      }
    } else {
      ready = insight::sfm::calibrated_pinhole_cameras_ready(image_index_intrinsics, &reason);
    }
    if (!ready) {
      LOG(ERROR) << reason;
      return 1;
    }
  }
  insight::sfm::CalibratedFeatureCache calibrated_cache;
  std::atomic<int> calibrated_recovered{0};
  auto cached_pair = [&](const GeoTask& task) {
    return calibrated_cache.pair(
        task.image1_index, task.image2_index, task.coords, task.num_matches, task.feature_indices,
        image_index_intrinsics[task.image1_index], image_index_intrinsics[task.image2_index]);
  };

  bool any_fisheye = false;
  bool any_brown = false;
  bool any_equirect = false;
  for (const auto& K : image_index_intrinsics) {
    any_fisheye = any_fisheye || K.is_fisheye();
    any_brown = any_brown || (!K.is_fisheye() && !K.is_equirectangular());
    any_equirect = any_equirect || K.is_equirectangular();
  }
  const bool fisheye_flag = camera_model_str == "opencv_fisheye" || camera_model_str == "fisheye";
  const bool any_center = any_fisheye || any_brown;
  const bool mixed_brown_fisheye = any_fisheye && any_brown;
  const bool all_fisheye = any_fisheye && !any_brown && !any_equirect;
  if (any_equirect && any_center) {
    std::cerr << "Error: panorama and center cameras cannot share one geometry run\n";
    return 1;
  }
  if (fisheye_flag) {
    if (image_list_json.empty()) {
      std::cerr << "Error: calibrated fisheye geometry requires --image-list "
                   "with user initials\n";
      return 1;
    }
    if (any_brown || any_equirect) {
      std::cerr << "Error: --camera-model opencv_fisheye is all-fisheye only; "
                   "mixed Brown+fisheye projects must use --camera-model auto\n";
      return 1;
    }
    if (!any_fisheye) {
      std::cerr << "Error: --camera-model opencv_fisheye requires OpenCV "
                   "fisheye cameras in --image-list\n";
      return 1;
    }
  }
  if ((fisheye_flag || all_fisheye) && any_fisheye) {
    if (image_list_json.empty()) {
      std::cerr << "Error: calibrated fisheye geometry requires --image-list "
                   "with user initials\n";
      return 1;
    }
    for (size_t i = 0; i < image_index_intrinsics.size(); ++i) {
      std::string reason;
      if (!insight::sfm::fisheye_user_intrinsics_ready(image_index_intrinsics[i], &reason)) {
        std::cerr << "Error: fisheye image " << i << " is missing usable user initials: " << reason
                  << "\n";
        return 1;
      }
    }
  }
  if (mixed_brown_fisheye && image_list_json.empty()) {
    std::cerr << "Error: mixed Brown+fisheye geometry requires --image-list\n";
    return 1;
  }
  // All-fisheye runs leave the GPU pixel-F kernels.  Mixed projects keep GPU
  // F/H for Brown/Brown edges; fisheye-involving edges skip those kernels.
  if ((all_fisheye || fisheye_flag) && f_backend == FundamentalBackend::kGpu) {
    LOG(INFO) << "Fisheye geometry selected: using PoseLib instead of ordinary GPU F";
    f_backend = FundamentalBackend::kPoseLib;
  }
  if ((all_fisheye || fisheye_flag) && e_backend == EssentialBackend::kGpu) {
    LOG(INFO) << "Fisheye E requires the full OpenCV model; using PoseLib "
                 "camera-aware relative pose";
    e_backend = EssentialBackend::kPoseLib;
  }
  if ((all_fisheye || fisheye_flag) && h_backend == HomographyBackend::kGpu) {
    h_backend = HomographyBackend::kPoseLib;
  }
  if (all_fisheye || fisheye_flag) {
    use_cuda_geo_ransac = false;
    use_gl_geo_ransac = false;
  }
  bool has_valid_intrinsics = false;
  bool needs_camera_aware_E = false;
  for (const auto& K : image_index_intrinsics) {
    if (!K.is_valid())
      continue;
    has_valid_intrinsics = true;
    needs_camera_aware_E =
        needs_camera_aware_E || K.is_equirectangular() ||
        (undistorted_fundamental && !K.is_fisheye() && K.has_distortion());
  }
  if (needs_camera_aware_E && e_backend == EssentialBackend::kGpu) {
    LOG(INFO) << "Distorted camera model selected: using PoseLib camera-aware "
                 "relative pose instead of normalized GPU E";
    e_backend = EssentialBackend::kPoseLib;
  }
  // Brown F remains available without calibration.  Calibrated fisheye
  // edges always estimate model-aware E and never start from radial-F.
  const bool estimate_E =
      (!any_fisheye && !any_equirect && !calibrated_pinhole)
          ? !image_index_intrinsics.empty()
          : (has_valid_intrinsics || any_fisheye);

  const auto pair_has_spherical = [&](const GeoTask& task) {
    const size_t i1 = static_cast<size_t>(task.image1_index);
    const size_t i2 = static_cast<size_t>(task.image2_index);
    return (i1 < image_index_intrinsics.size() &&
            image_index_intrinsics[i1].is_equirectangular()) ||
           (i2 < image_index_intrinsics.size() && image_index_intrinsics[i2].is_equirectangular());
  };
  const auto pair_involves_fisheye = [&](const GeoTask& task) {
    const size_t i1 = static_cast<size_t>(task.image1_index);
    const size_t i2 = static_cast<size_t>(task.image2_index);
    return (i1 < image_index_intrinsics.size() && image_index_intrinsics[i1].is_fisheye()) ||
           (i2 < image_index_intrinsics.size() && image_index_intrinsics[i2].is_fisheye());
  };
  const auto pair_has_calibrated_fisheye = [&](const GeoTask& task) {
    const size_t i1 = static_cast<size_t>(task.image1_index);
    const size_t i2 = static_cast<size_t>(task.image2_index);
    return i1 < image_index_intrinsics.size() && i2 < image_index_intrinsics.size() &&
           image_index_intrinsics[i1].is_fisheye() && image_index_intrinsics[i2].is_fisheye();
  };
  const auto pair_is_mixed_brown_fisheye = [&](const GeoTask& task) {
    return pair_involves_fisheye(task) && !pair_has_calibrated_fisheye(task) &&
           !pair_has_spherical(task);
  };
  const auto pair_uses_model_geometry = [&](const GeoTask& task) {
    return calibrated_pinhole || pair_has_spherical(task) || pair_involves_fisheye(task);
  };

  LOG(INFO) << "=== isat_geo configuration ===";
  LOG(INFO) << "  Pairs JSON   : " << pairs_json;
  LOG(INFO) << "  Match dir    : " << match_dir;
  LOG(INFO) << "  Output dir   : " << output_dir;
  LOG(INFO) << "  RANSAC iter  : " << ransac_iter;
  LOG(INFO) << "  Threshold F  : " << thresh_f << " px";
  LOG(INFO) << "  Camera model : "
            << (all_fisheye ? "opencv_fisheye/calibrated-E"
                            : (mixed_brown_fisheye ? "mixed/per-edge" : "brown/F"));
  LOG(INFO) << "  Estimate E   : " << (estimate_E ? "yes" : "no")
            << (estimate_E
                    ? " (" + std::to_string(image_index_intrinsics.size()) + " images by index)"
                    : "; use -l with export JSON (cameras + camera_index)");
  if (estimate_E)
    LOG(INFO) << "  Image list   : " << image_list_json;
  LOG(INFO) << "  Estimate H   : " << (estimate_H ? "yes (--estimate-h)" : "no");
  if (estimate_H)
    LOG(INFO) << "    Threshold H: " << thresh_h << " px";
  LOG(INFO) << "  F backend    : " << fundamental_backend_name(f_backend);
  LOG(INFO) << "  E backend    : " << essential_backend_name(e_backend);
  LOG(INFO) << "  H backend    : " << homography_backend_name(h_backend);
  LOG(INFO) << "  Min inliers  : " << min_inliers;
  LOG(INFO) << "  CPU threads  : " << num_threads;
  LOG(INFO) << "  Output format: " << output_format_str;
  if (write_geopack_files)
    LOG(INFO) << "  Geopack blk  : " << geopack_block_size;
  if (use_cuda_geo_ransac) {
    LOG(INFO) << "  GPU RANSAC   : CUDA (device " << cuda_device << ")";
  } else if (use_gl_geo_ransac) {
    LOG(INFO) << "  GPU RANSAC   : OpenGL 4.3 compute (EGL)";
  }

  // ── Validate paths ───────────────────────────────────────────────────────
  if (!fs::is_directory(match_dir)) {
    LOG(ERROR) << "Match directory not found: " << match_dir;
    return 1;
  }
  fs::create_directories(output_dir);

  std::vector<GeoTask> tasks = load_pairs(pairs_json, match_dir);
  const int total = static_cast<int>(tasks.size());
  if (total == 0) {
    LOG(ERROR) << "No pairs to process";
    return 1;
  }

  if (std::all_of(tasks.begin(), tasks.end(), pair_has_spherical)) {
    // A full-sphere pair uses calibrated E only.
    f_backend = FundamentalBackend::kPoseLib;
    h_backend = HomographyBackend::kPoseLib;
  }

  const bool need_gpu_geo = (f_backend == FundamentalBackend::kGpu) ||
                            (estimate_E && e_backend == EssentialBackend::kGpu) ||
                            (estimate_H && h_backend == HomographyBackend::kGpu);

  // ── Initialise GPU RANSAC (CUDA or EGL+OpenGL) ───────────────────────────
  if (need_gpu_geo) {
    GeoRansacConfig cfg;
    cfg.num_iterations = ransac_iter;
    cfg.local_size_x = 32;
    if (use_cuda_geo_ransac) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
      cuda_geo_set_device(cuda_device);
      if (cuda_geo_init(&cfg) != 0) {
        LOG(FATAL) << "Failed to initialise CUDA geometry RANSAC (cuda_geo_init)";
        return 1;
      }
      cuda_geo_set_solver(1);
#endif
    } else {
      if (gpu_geo_init(&cfg) != 0) {
        LOG(FATAL) << "Failed to initialise GPU RANSAC (EGL + OpenGL 4.3 required)";
        return 1;
      }
      gpu_geo_set_solver(1);
    }
  }

  const float thresh_f_sq = thresh_f * thresh_f;
  const float thresh_h_sq = thresh_h * thresh_h;
  // thresh_e_sq is computed per-pair based on K1/K2

  // ── Stage 1: read match coords (multi-thread I/O) ────────────────────────
  const int IO_Q = 12;
  const int GPU_Q = 4;

  Stage loadStage("LoadMatches", num_threads, IO_Q, [&tasks, calibrated_pinhole](int i) {
    auto t0 = std::chrono::high_resolution_clock::now();
    read_match_coords(tasks[i], calibrated_pinhole);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::high_resolution_clock::now() - t0)
                  .count();
    VLOG(2) << "  [load] pair " << i << " → " << tasks[i].num_matches << " matches  " << ms << "ms";
  });

  // ── Stage 3: write .isat_geo (multi-thread I/O) ──────────────────────────
  Stage writeStage("WriteGeo", num_threads, IO_Q, [&](int i) {
    const GeoTask& task = tasks[i];

    if (!task.F_ok && !task.E_ok && !task.H_ok) {
      VLOG(1) << "Pair [" << i << "] no valid geometry, skip write";
      return;
    }

    auto t0 = std::chrono::high_resolution_clock::now();
    write_geo(task, output_dir, ransac_iter, f_backend, e_backend, h_backend);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::high_resolution_clock::now() - t0)
                  .count();
    VLOG(2) << "  [write] pair " << i << "  " << ms << "ms";

    // Free large per-task buffers after write.
    // In kBoth mode (write_geopack_files=true), write_geopack_blocks owns freeing
    // (it runs after writeStage completes and needs the data to still be valid).
    if (!write_geopack_files) {
      GeoTask& mt = tasks[static_cast<size_t>(i)];
      mt.F_mask.clear();
      mt.F_mask.shrink_to_fit();
      mt.E_mask.clear();
      mt.E_mask.shrink_to_fit();
      mt.H_mask.clear();
      mt.H_mask.shrink_to_fit();
      mt.points3d.clear();
      mt.points3d.shrink_to_fit();
      mt.coords.clear();
      mt.coords.shrink_to_fit();
    }
  });

#ifdef INSIGHTAT_HAS_CUDA_GEO
  std::vector<int> cuda_f_batch_idx;
  std::vector<std::vector<Match2D>> cuda_f_batch_pts;
#endif

  auto run_post_f_tail = [&](int ti, std::chrono::high_resolution_clock::time_point t0) {
    GeoTask& task = tasks[static_cast<size_t>(ti)];

    if (pair_uses_model_geometry(task)) {
      if (calibrated_pinhole && !pair_involves_fisheye(task))
        task.geometry_type = GeometryType::kCalibratedVirtualPinholeFundamental;
      else if (pair_has_spherical(task))
        task.geometry_type = GeometryType::kSphericalEssential;
      else if (pair_is_mixed_brown_fisheye(task))
        task.geometry_type = GeometryType::kCalibratedMixedEssential;
      else
        task.geometry_type = GeometryType::kCalibratedFisheyeEssential;
      // Image-plane H/F cannot diagnose a model-geometry pair. Leave planar
      // or pure-rotation rejection to bearing parallax/cheirality checks.
      task.degeneracy = insight::sfm::detect_degeneracy(task.E_inliers, 0, task.num_matches);
    } else {
      if (task.geometry_type == GeometryType::kUnknown) {
        task.geometry_type =
            task.F_radial ? GeometryType::kDivisionRadialFundamental
                          : (task.F_calibrated ? GeometryType::kCalibratedVirtualPinholeFundamental
                                               : GeometryType::kBrownFundamental);
      }
      task.degeneracy = insight::sfm::detect_degeneracy(
          task.F_inliers, task.H_ok ? task.H_inliers : 0, task.num_matches);
    }

    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::high_resolution_clock::now() - t0)
                  .count();

    VLOG(1) << "Geo [" << ti << "/" << total << "] " << task.image1_index << "–"
            << task.image2_index << "  n=" << task.num_matches << "  F=" << task.F_inliers
            << (estimate_E ? ("  E=" + std::to_string(task.E_inliers)) : "")
            << (estimate_H ? ("  H=" + std::to_string(task.H_inliers)) : "")
            << (task.degeneracy.is_degenerate ? "  [DEG]" : "") << "  " << ms << "ms";

    {
      std::vector<float> disps;
      disps.reserve(static_cast<size_t>(task.num_matches));
      for (int k = 0; k < task.num_matches; ++k) {
        float x1 = task.coords[k * 4 + 0], y1 = task.coords[k * 4 + 1];
        float x2 = task.coords[k * 4 + 2], y2 = task.coords[k * 4 + 3];
        float dx = x2 - x1, dy = y2 - y1;
        disps.push_back(std::sqrt(dx * dx + dy * dy));
      }
      if (!disps.empty()) {
        std::nth_element(disps.begin(), disps.begin() + disps.size() / 2, disps.end());
        task.median_pixel_disp = disps[disps.size() / 2];
      } else {
        task.median_pixel_disp = 0.0;
      }

      int best_inliers = pair_uses_model_geometry(task) ? task.E_inliers : task.F_inliers;
      if (estimate_E && task.E_inliers > best_inliers)
        best_inliers = task.E_inliers;
      task.inlier_ratio = static_cast<double>(best_inliers) / static_cast<double>(task.num_matches);

      const double w_f = 1.0, w_e = 1.0, w_tv = 2.0, w_st = 1.0, w_pt = 0.5, w_par = 2.0,
                   w_ir = 1.0;
      double tin = std::log(1.0 + static_cast<double>(std::max(0, best_inliers)));
      double tpt = std::log(1.0 + static_cast<double>(task.num_valid_points));
      double tpar = std::tanh(task.median_pixel_disp / 50.0);
      double tir = std::min(1.0, task.inlier_ratio * 3.0);
      double flag_bonus = (task.E_ok ? 1.0 : 0.0) + (task.H_ok ? 0.5 : 0.0);
      task.score_prelim = w_f * tin + w_e * (task.E_ok ? 1.0 : 0.0) +
                          w_tv * (task.twoview_ok ? 1.0 : 0.0) +
                          w_st * (task.stability.is_stable ? 1.0 : 0.0) + w_pt * tpt +
                          w_par * tpar + w_ir * tir + 0.5 * flag_bonus;
    }

    if (!run_twoview) {
      task.coords.clear();
      task.coords.shrink_to_fit();
    }
  };

  auto estimate_eh_for_task = [&](int ti, bool skip_cuda_gpu_eh) {
    GeoTask& task = tasks[static_cast<size_t>(ti)];
    std::vector<Match2D> pts(static_cast<size_t>(task.num_matches));
    for (int k = 0; k < task.num_matches; k++) {
      pts[static_cast<size_t>(k)].x1 = task.coords[static_cast<size_t>(k) * 4 + 0];
      pts[static_cast<size_t>(k)].y1 = task.coords[static_cast<size_t>(k) * 4 + 1];
      pts[static_cast<size_t>(k)].x2 = task.coords[static_cast<size_t>(k) * 4 + 2];
      pts[static_cast<size_t>(k)].y2 = task.coords[static_cast<size_t>(k) * 4 + 3];
    }

    if (estimate_E) {
      const int i1 = static_cast<int>(task.image1_index);
      const int i2 = static_cast<int>(task.image2_index);
      const insight::camera::Intrinsics* pK1 = nullptr;
      const insight::camera::Intrinsics* pK2 = nullptr;
      auto intrinsic_valid = [](const insight::camera::Intrinsics& K) { return K.is_valid(); };
      if (i1 >= 0 && i1 < (int)image_index_intrinsics.size() && i2 >= 0 &&
          i2 < (int)image_index_intrinsics.size() &&
          intrinsic_valid(image_index_intrinsics[static_cast<size_t>(i1)]) &&
          intrinsic_valid(image_index_intrinsics[static_cast<size_t>(i2)])) {
        pK1 = &image_index_intrinsics[static_cast<size_t>(i1)];
        pK2 = &image_index_intrinsics[static_cast<size_t>(i2)];
      }

      if (!pK1 || !pK2) {
        LOG(WARNING) << "Pair [" << ti << "] " << task.image1_index << "–" << task.image2_index
                     << ": cannot find K, skipping E";
      } else {
        const insight::camera::Intrinsics& K1 = *pK1;
        const insight::camera::Intrinsics& K2 = *pK2;

        std::vector<Match2D> pts_norm(static_cast<size_t>(task.num_matches));
        for (int k = 0; k < task.num_matches; k++) {
          pts_norm[static_cast<size_t>(k)].x1 =
              static_cast<float>((pts[static_cast<size_t>(k)].x1 - K1.cx) / K1.fx);
          pts_norm[static_cast<size_t>(k)].y1 =
              static_cast<float>((pts[static_cast<size_t>(k)].y1 - K1.cy) / K1.fy);
          pts_norm[static_cast<size_t>(k)].x2 =
              static_cast<float>((pts[static_cast<size_t>(k)].x2 - K2.cx) / K2.fx);
          pts_norm[static_cast<size_t>(k)].y2 =
              static_cast<float>((pts[static_cast<size_t>(k)].y2 - K2.cy) / K2.fy);
        }

        const double f_avg = std::sqrt(K1.fx * K1.fy * K2.fx * K2.fy);
        const float thresh_e_norm = static_cast<float>(thresh_f / std::sqrt(f_avg));
        const float thresh_e_sq = thresh_e_norm * thresh_e_norm;

        if (calibrated_pinhole) {
          const auto rays = cached_pair(task);
          insight::sfm::CalibratedFisheyeRelativePose pose;
          insight::sfm::estimate_cached_calibrated_pose(rays, thresh_f, ransac_iter, &pose);
          if ((!pose.ok || pose.num_inliers < min_inliers) && !calibrated_mixed &&
              !K1.is_fisheye() && !K2.is_fisheye()) {
            insight::sfm::CalibratedFisheyeRelativePose recovered;
            if (insight::sfm::recover_calibrated_pose_from_fundamental(rays, K1, K2, thresh_f,
                                                                       ransac_iter, &recovered) &&
                recovered.num_inliers >= min_inliers) {
              pose = std::move(recovered);
              ++calibrated_recovered;
            }
          }
          task.E_ok = pose.ok && pose.num_inliers >= min_inliers;
          task.E_inliers = task.E_ok ? pose.num_inliers : 0;
          task.E_mask.clear();
          if (task.E_ok) {
            insight::sfm::calibrated_matrix_to_array(pose.E, task.E);
            task.E_mask = std::move(pose.inlier_mask);
          }
        } else if (pair_involves_fisheye(task)) {
          insight::sfm::CalibratedFisheyeRelativePose pose;
          if (insight::sfm::estimate_calibrated_model_relative_pose(
                  task.coords, task.num_matches, K1, K2, thresh_f, ransac_iter, &pose)) {
            insight::sfm::matrix3d_to_float_array(pose.E, task.E);
            task.E_mask = std::move(pose.inlier_mask);
            task.E_inliers = pose.num_inliers;
            task.E_ok = (task.E_inliers >= min_inliers);
            if (!task.E_ok && task.E_inliers < kMinInliersForTrack)
              task.E_mask.clear();
          } else {
            task.E_ok = false;
            task.E_inliers = 0;
            task.E_mask.clear();
          }
        } else if (e_backend == EssentialBackend::kGpu) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
          if (use_cuda_geo_ransac) {
            if (!skip_cuda_gpu_eh) {
              task.E_inliers =
                  cuda_ransac_E(pts_norm.data(), task.num_matches, task.E, thresh_e_sq);
              task.E_ok = (task.E_inliers >= min_inliers);
              if (task.E_ok || task.E_inliers >= kMinInliersForTrack)
                task.E_mask =
                    compute_e_mask(task.E, task.coords, task.num_matches, K1, K2, thresh_f,
                    undistorted_fundamental);
            }
          } else {
            task.E_inliers = gpu_ransac_E(pts_norm.data(), task.num_matches, task.E, thresh_e_sq);
            task.E_ok = (task.E_inliers >= min_inliers);
            if (task.E_ok || task.E_inliers >= kMinInliersForTrack)
              task.E_mask = compute_e_mask(task.E, task.coords, task.num_matches, K1, K2, thresh_f,
                    undistorted_fundamental);
          }
#else
          task.E_inliers = gpu_ransac_E(pts_norm.data(), task.num_matches, task.E, thresh_e_sq);
          task.E_ok = (task.E_inliers >= min_inliers);
          if (task.E_ok || task.E_inliers >= kMinInliersForTrack)
            task.E_mask = compute_e_mask(task.E, task.coords, task.num_matches, K1, K2, thresh_f,
                    undistorted_fundamental);
#endif
        } else {
          if (estimate_essential_poselib(task.coords, task.num_matches, K1, K2, thresh_f,
                                         ransac_iter, task.E, &task.E_mask, &task.E_inliers,
                                         undistorted_fundamental)) {
            task.E_ok = (task.E_inliers >= min_inliers);
            if (!task.E_ok && task.E_inliers < kMinInliersForTrack)
              task.E_mask.clear();
          }
        }
      }
    }

    if (estimate_H &&
        (!pair_uses_model_geometry(task) || (calibrated_pinhole && !pair_involves_fisheye(task)))) {
      if (h_backend == HomographyBackend::kGpu) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
        if (use_cuda_geo_ransac) {
          if (!skip_cuda_gpu_eh) {
            task.H_inliers = cuda_ransac_H(pts.data(), task.num_matches, task.H, thresh_h_sq);
            task.H_ok = (task.H_inliers >= min_inliers);
            if (task.H_ok || task.H_inliers >= kMinInliersForTrack)
              task.H_mask = compute_h_mask(task.H, task.coords, task.num_matches, thresh_h_sq);
          }
        } else {
          task.H_inliers = gpu_ransac_H(pts.data(), task.num_matches, task.H, thresh_h_sq);
          task.H_ok = (task.H_inliers >= min_inliers);
          if (task.H_ok || task.H_inliers >= kMinInliersForTrack)
            task.H_mask = compute_h_mask(task.H, task.coords, task.num_matches, thresh_h_sq);
        }
#else
        task.H_inliers = gpu_ransac_H(pts.data(), task.num_matches, task.H, thresh_h_sq);
        task.H_ok = (task.H_inliers >= min_inliers);
        if (task.H_ok || task.H_inliers >= kMinInliersForTrack)
          task.H_mask = compute_h_mask(task.H, task.coords, task.num_matches, thresh_h_sq);
#endif
      } else {
        if (estimate_homography_poselib(task.coords, task.num_matches, thresh_h, ransac_iter,
                                        task.H, &task.H_mask, &task.H_inliers)) {
          task.H_ok = (task.H_inliers >= min_inliers);
          if (!task.H_ok && task.H_inliers < kMinInliersForTrack)
            task.H_mask.clear();
        }
      }
    }
  };

  auto run_post_f_for_task = [&](int ti) {
    auto t0 = std::chrono::high_resolution_clock::now();
    estimate_eh_for_task(ti, false);
    run_post_f_tail(ti, t0);
  };

#ifdef INSIGHTAT_HAS_CUDA_GEO
  auto cuda_geo_eh_batch_for_tasks = [&](const std::vector<int>& tis) {
    if (!use_cuda_geo_ransac)
      return;

    auto intrinsic_valid = [](const insight::camera::Intrinsics& K) { return K.is_valid(); };

    if (estimate_E && e_backend == EssentialBackend::kGpu) {
      std::vector<int> e_tis;
      std::vector<std::vector<Match2D>> e_norm;
      std::vector<float> e_thresh_sq;
      std::vector<CudaGeoBatchItem> e_items;
      e_tis.reserve(tis.size());
      e_norm.reserve(tis.size());
      e_thresh_sq.reserve(tis.size());
      e_items.reserve(tis.size());

      for (int ti : tis) {
        GeoTask& task = tasks[static_cast<size_t>(ti)];
        const int i1 = static_cast<int>(task.image1_index);
        const int i2 = static_cast<int>(task.image2_index);
        const insight::camera::Intrinsics* pK1 = nullptr;
        const insight::camera::Intrinsics* pK2 = nullptr;
        if (i1 >= 0 && i1 < (int)image_index_intrinsics.size() && i2 >= 0 &&
            i2 < (int)image_index_intrinsics.size() &&
            intrinsic_valid(image_index_intrinsics[static_cast<size_t>(i1)]) &&
            intrinsic_valid(image_index_intrinsics[static_cast<size_t>(i2)])) {
          pK1 = &image_index_intrinsics[static_cast<size_t>(i1)];
          pK2 = &image_index_intrinsics[static_cast<size_t>(i2)];
        }
        if (!pK1 || !pK2 || calibrated_pinhole)
          continue;

        const insight::camera::Intrinsics& K1 = *pK1;
        const insight::camera::Intrinsics& K2 = *pK2;
        std::vector<Match2D> pts(static_cast<size_t>(task.num_matches));
        for (int k = 0; k < task.num_matches; k++) {
          pts[static_cast<size_t>(k)].x1 = task.coords[static_cast<size_t>(k) * 4 + 0];
          pts[static_cast<size_t>(k)].y1 = task.coords[static_cast<size_t>(k) * 4 + 1];
          pts[static_cast<size_t>(k)].x2 = task.coords[static_cast<size_t>(k) * 4 + 2];
          pts[static_cast<size_t>(k)].y2 = task.coords[static_cast<size_t>(k) * 4 + 3];
        }
        std::vector<Match2D> pts_norm(static_cast<size_t>(task.num_matches));
        for (int k = 0; k < task.num_matches; k++) {
          pts_norm[static_cast<size_t>(k)].x1 =
              static_cast<float>((pts[static_cast<size_t>(k)].x1 - K1.cx) / K1.fx);
          pts_norm[static_cast<size_t>(k)].y1 =
              static_cast<float>((pts[static_cast<size_t>(k)].y1 - K1.cy) / K1.fy);
          pts_norm[static_cast<size_t>(k)].x2 =
              static_cast<float>((pts[static_cast<size_t>(k)].x2 - K2.cx) / K2.fx);
          pts_norm[static_cast<size_t>(k)].y2 =
              static_cast<float>((pts[static_cast<size_t>(k)].y2 - K2.cy) / K2.fy);
        }
        const double f_avg = std::sqrt(K1.fx * K1.fy * K2.fx * K2.fy);
        const float thresh_e_norm = static_cast<float>(thresh_f / std::sqrt(f_avg));
        const float thresh_e_sq = thresh_e_norm * thresh_e_norm;

        e_tis.push_back(ti);
        e_norm.push_back(std::move(pts_norm));
        e_thresh_sq.push_back(thresh_e_sq);
        CudaGeoBatchItem it{};
        it.matches = e_norm.back().data();
        it.n = task.num_matches;
        it.thresh_sq = e_thresh_sq.back();
        e_items.push_back(it);
      }

      if (!e_items.empty()) {
        const int Pe = static_cast<int>(e_items.size());
        std::vector<float> e_mats(static_cast<size_t>(Pe) * 9u);
        std::vector<int> e_inls(static_cast<size_t>(Pe));
        if (cuda_ransac_E_batch(e_items.data(), Pe, e_mats.data(), e_inls.data()) != 0)
          LOG(FATAL) << "cuda_ransac_E_batch failed";
        for (int j = 0; j < Pe; ++j) {
          const int tti = e_tis[static_cast<size_t>(j)];
          GeoTask& tt = tasks[static_cast<size_t>(tti)];
          for (int c = 0; c < 9; ++c)
            tt.E[c] = e_mats[static_cast<size_t>(j) * 9u + static_cast<size_t>(c)];
          tt.E_inliers = e_inls[static_cast<size_t>(j)];
          tt.E_ok = (tt.E_inliers >= min_inliers);
          const int i1 = static_cast<int>(tt.image1_index);
          const int i2 = static_cast<int>(tt.image2_index);
          const insight::camera::Intrinsics& K1 = image_index_intrinsics[static_cast<size_t>(i1)];
          const insight::camera::Intrinsics& K2 = image_index_intrinsics[static_cast<size_t>(i2)];
          if (tt.E_ok || tt.E_inliers >= kMinInliersForTrack)
            tt.E_mask = compute_e_mask(tt.E, tt.coords, tt.num_matches, K1, K2, thresh_f,
                    undistorted_fundamental);
        }
      }
    }

    if (estimate_H && h_backend == HomographyBackend::kGpu) {
      std::vector<std::vector<Match2D>> h_pts;
      std::vector<CudaGeoBatchItem> h_items;
      h_pts.reserve(tis.size());
      h_items.reserve(tis.size());
      for (int ti : tis) {
        GeoTask& task = tasks[static_cast<size_t>(ti)];
        std::vector<Match2D> pts(static_cast<size_t>(task.num_matches));
        for (int k = 0; k < task.num_matches; k++) {
          pts[static_cast<size_t>(k)].x1 = task.coords[static_cast<size_t>(k) * 4 + 0];
          pts[static_cast<size_t>(k)].y1 = task.coords[static_cast<size_t>(k) * 4 + 1];
          pts[static_cast<size_t>(k)].x2 = task.coords[static_cast<size_t>(k) * 4 + 2];
          pts[static_cast<size_t>(k)].y2 = task.coords[static_cast<size_t>(k) * 4 + 3];
        }
        h_pts.push_back(std::move(pts));
        CudaGeoBatchItem it{};
        it.matches = h_pts.back().data();
        it.n = task.num_matches;
        it.thresh_sq = thresh_h_sq;
        h_items.push_back(it);
      }
      if (!h_items.empty()) {
        const int Ph = static_cast<int>(h_items.size());
        std::vector<float> h_mats(static_cast<size_t>(Ph) * 9u);
        std::vector<int> h_inls(static_cast<size_t>(Ph));
        if (cuda_ransac_H_batch(h_items.data(), Ph, h_mats.data(), h_inls.data()) != 0)
          LOG(FATAL) << "cuda_ransac_H_batch failed";
        for (int j = 0; j < Ph; ++j) {
          const int tti = tis[static_cast<size_t>(j)];
          GeoTask& tt = tasks[static_cast<size_t>(tti)];
          for (int c = 0; c < 9; ++c)
            tt.H[c] = h_mats[static_cast<size_t>(j) * 9u + static_cast<size_t>(c)];
          tt.H_inliers = h_inls[static_cast<size_t>(j)];
          tt.H_ok = (tt.H_inliers >= min_inliers);
          if (tt.H_ok || tt.H_inliers >= kMinInliersForTrack)
            tt.H_mask = compute_h_mask(tt.H, tt.coords, tt.num_matches, thresh_h_sq);
        }
      }
    }
  };

  auto flush_cuda_f_batch = [&]() {
    if (cuda_f_batch_idx.empty())
      return;
    const int B = static_cast<int>(cuda_f_batch_idx.size());
    std::vector<CudaGeoBatchItem> items(static_cast<size_t>(B));
    std::vector<float> mats(static_cast<size_t>(B) * 9u);
    std::vector<int> inls(static_cast<size_t>(B));
    for (int j = 0; j < B; ++j) {
      items[static_cast<size_t>(j)].matches = cuda_f_batch_pts[static_cast<size_t>(j)].data();
      items[static_cast<size_t>(j)].n =
          static_cast<int>(cuda_f_batch_pts[static_cast<size_t>(j)].size());
      items[static_cast<size_t>(j)].thresh_sq = thresh_f_sq;
    }
    if (cuda_ransac_F_batch(items.data(), B, mats.data(), inls.data()) != 0)
      LOG(FATAL) << "cuda_ransac_F_batch failed";

    std::vector<int> order = cuda_f_batch_idx;
    cuda_f_batch_idx.clear();
    cuda_f_batch_pts.clear();

    for (int j = 0; j < B; ++j) {
      const int ti = order[static_cast<size_t>(j)];
      GeoTask& tt = tasks[static_cast<size_t>(ti)];
      for (int c = 0; c < 9; ++c)
        tt.F[c] = mats[static_cast<size_t>(j) * 9u + static_cast<size_t>(c)];
      tt.F_inliers = inls[static_cast<size_t>(j)];
      tt.F_ok = (tt.F_inliers >= min_inliers);
      if (tt.F_ok || tt.F_inliers >= kMinInliersForTrack)
        tt.F_mask = compute_f_mask(tt.F, tt.coords, tt.num_matches, thresh_f_sq);
    }

    cuda_geo_eh_batch_for_tasks(order);

    for (int j = 0; j < B; ++j) {
      const int ti = order[static_cast<size_t>(j)];
      auto t0 = std::chrono::high_resolution_clock::now();
      estimate_eh_for_task(ti, true);
      run_post_f_tail(ti, t0);
    }
  };
#endif

  // ── Stage 2: GPU RANSAC (single thread = main thread, EGL / CUDA) ─────────
  auto estimate_function = [&](int i) {
    GeoTask& task = tasks[static_cast<size_t>(i)];

    if (task.num_matches < 8) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
      if (use_cuda_geo_ransac && f_backend == FundamentalBackend::kGpu && i == total - 1)
        flush_cuda_f_batch();
#endif
      task.coords.clear();
      return;
    }

    std::vector<Match2D> pts(static_cast<size_t>(task.num_matches));
    for (int k = 0; k < task.num_matches; k++) {
      pts[static_cast<size_t>(k)].x1 = task.coords[static_cast<size_t>(k) * 4 + 0];
      pts[static_cast<size_t>(k)].y1 = task.coords[static_cast<size_t>(k) * 4 + 1];
      pts[static_cast<size_t>(k)].x2 = task.coords[static_cast<size_t>(k) * 4 + 2];
      pts[static_cast<size_t>(k)].y2 = task.coords[static_cast<size_t>(k) * 4 + 3];
    }

    auto t0 = std::chrono::high_resolution_clock::now();

    // ── Estimate F ───────────────────────────────────────────────────
    // A complete user/project camera model defines a virtual pinhole
    // coordinate domain.  Estimate an ordinary F there, while retaining
    // original pixels for the final symmetric inlier gate.  This path is
    // deliberately separate from the uncalibrated division radial-F path.
    const int image1_for_f = static_cast<int>(task.image1_index);
    const int image2_for_f = static_cast<int>(task.image2_index);
    const insight::camera::Intrinsics* K1_for_f = nullptr;
    const insight::camera::Intrinsics* K2_for_f = nullptr;
    if (image1_for_f >= 0 && image1_for_f < static_cast<int>(image_index_intrinsics.size()))
      K1_for_f = &image_index_intrinsics[static_cast<size_t>(image1_for_f)];
    if (image2_for_f >= 0 && image2_for_f < static_cast<int>(image_index_intrinsics.size()))
      K2_for_f = &image_index_intrinsics[static_cast<size_t>(image2_for_f)];
    if (pair_uses_model_geometry(task)) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
      if (use_cuda_geo_ransac && f_backend == FundamentalBackend::kGpu)
        flush_cuda_f_batch();
#endif
      run_post_f_for_task(i);
      return;
    }
    const bool calibrated_f_available = undistorted_fundamental && K1_for_f && K2_for_f &&
                                        K1_for_f->is_valid() && K2_for_f->is_valid() &&
                                        !K1_for_f->is_fisheye() &&
                                        !K2_for_f->is_fisheye() &&
                                        (K1_for_f->has_distortion() || K2_for_f->has_distortion());
    if (calibrated_f_available) {
      if (estimate_calibrated_fundamental_poselib(task.coords, task.num_matches, *K1_for_f,
                                                  *K2_for_f, thresh_f, ransac_iter, task.F,
                                                  &task.F_mask, &task.F_inliers)) {
        task.F_calibrated = true;
        task.F_radial = false;
        task.F_ok = (task.F_inliers >= min_inliers);
        if (!task.F_ok && task.F_inliers < kMinInliersForTrack)
          task.F_mask.clear();
        std::vector<uint8_t> pixel_mask;
        int pixel_inliers = 0;
        task.has_pixel_F = estimate_fundamental_poselib(
            task.coords, task.num_matches, thresh_f, ransac_iter, task.pixel_F, &pixel_mask,
            &pixel_inliers);
#ifdef INSIGHTAT_HAS_CUDA_GEO
        if (use_cuda_geo_ransac && f_backend == FundamentalBackend::kGpu)
          flush_cuda_f_batch();
#endif
        run_post_f_for_task(i);
        (void)t0;
        return;
      }
      task.F_mask.clear();
      task.F_inliers = 0;
      VLOG(1) << "Undistorted fundamental estimation failed; using pixel-domain fundamental matrix";
    }

    if (f_backend == FundamentalBackend::kGpu) {
      if (use_cuda_geo_ransac) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
        cuda_f_batch_idx.push_back(i);
        cuda_f_batch_pts.push_back(std::move(pts));
        const bool flush_f =
            (static_cast<int>(cuda_f_batch_idx.size()) >= INSIGHTAT_CUDA_GEO_BATCH_MAX_PAIRS) ||
            (i == total - 1);
        if (!flush_f)
          return;

        flush_cuda_f_batch();
        (void)t0;
        return;
#else
        task.F_inliers = gpu_ransac_F(pts.data(), task.num_matches, task.F, thresh_f_sq);
        task.F_ok = (task.F_inliers >= min_inliers);
        if (task.F_ok || task.F_inliers >= kMinInliersForTrack)
          task.F_mask = compute_f_mask(task.F, task.coords, task.num_matches, thresh_f_sq);
        run_post_f_for_task(i);
        return;
#endif
      } else {
        task.F_inliers = gpu_ransac_F(pts.data(), task.num_matches, task.F, thresh_f_sq);
        task.F_ok = (task.F_inliers >= min_inliers);
        if (task.F_ok || task.F_inliers >= kMinInliersForTrack)
          task.F_mask = compute_f_mask(task.F, task.coords, task.num_matches, thresh_f_sq);
        run_post_f_for_task(i);
        return;
      }
    } else {
      if (estimate_fundamental_poselib(task.coords, task.num_matches, thresh_f, ransac_iter, task.F,
                                       &task.F_mask, &task.F_inliers)) {
        task.F_ok = (task.F_inliers >= min_inliers);
        if (!task.F_ok && task.F_inliers < kMinInliersForTrack)
          task.F_mask.clear();
      }
    }

    run_post_f_for_task(i);
    (void)t0;
  };

  StageCurrent* geoStage;
  Stage* cpuGeoStage;
  if (use_cuda_geo_ransac || use_gl_geo_ransac) {
    geoStage = new StageCurrent("GeoEstimate", 1, GPU_Q, estimate_function);
    // ── Chain and run ────────────────────────────────────────────────────────
    chain(loadStage, *geoStage);
    geoStage->setTaskCount(total);
  } else {
    cpuGeoStage = new Stage("GeoEstimateCPU", num_threads, GPU_Q * 2, estimate_function);
    // ── Chain and run ────────────────────────────────────────────────────────
    chain(loadStage, *cpuGeoStage);
    cpuGeoStage->setTaskCount(total);
  }
  loadStage.setTaskCount(total);
  writeStage.setTaskCount(write_geo_files ? total : 0);

  auto t_start = std::chrono::high_resolution_clock::now();

  // Push tasks from background thread; GPU runs on main thread (EGL context)
  std::thread push_thread([&]() {
    for (int i = 0; i < total; ++i)
      loadStage.push(i);
  });

  if (use_cuda_geo_ransac || use_gl_geo_ransac) {
    geoStage->run(); // blocks until all GPU work done (CUDA or EGL context on main thread)
  }

  push_thread.join();
  loadStage.wait();
  if (use_cuda_geo_ransac || use_gl_geo_ransac) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
    if (use_cuda_geo_ransac && f_backend == FundamentalBackend::kGpu)
      flush_cuda_f_batch();
#endif
  } else {
    cpuGeoStage->wait();
  }

  // Push all pairs to write stage only after geometry stage has fully completed.
  // This avoids a race in CUDA batched-F mode where pre-flush tasks can reach
  // WriteStage before F/E/H fields are populated.
  if (!run_twoview && write_geo_files) {
    for (int i = 0; i < total; ++i)
      writeStage.push(i);
  }

  // ── Two-view batch (when --twoview): E→R,t, triangulate, stability ─────────
  if (run_twoview) {
    const bool cpu_twoview =
        use_cuda_geo_ransac || std::any_of(tasks.begin(), tasks.end(), [&](const GeoTask& task) {
          return pair_uses_model_geometry(task);
        });
    if (use_cuda_geo_ransac) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
      cuda_geo_shutdown();
#endif
      LOG(INFO) << "Running two-view reconstruction for " << total
                << " pairs (CPU linear triangulation, no OpenGL twoview) ...";
    } else if (!cpu_twoview) {
      if (need_gpu_geo && use_gl_geo_ransac)
        gpu_geo_shutdown();
      LOG(INFO) << "Running two-view reconstruction for " << total
                << " pairs (GPU triangulation) ...";
      if (gpu_twoview_init() != 0) {
        LOG(ERROR) << "gpu_twoview_init failed, skipping two-view reconstruction";
        return 1;
      }
    }

    auto process_twoview_one = [&](int i, bool use_cpu_tri) {
      GeoTask& task = tasks[static_cast<size_t>(i)];
      const bool use_calibrated_twoview =
          pair_uses_model_geometry(task) || undistorted_fundamental;
      if ((!pair_uses_model_geometry(task) && !task.F_ok) ||
          (use_calibrated_twoview && !task.E_ok) || task.degeneracy.is_degenerate ||
          task.num_matches < 8)
        return;

      int i1 = static_cast<int>(task.image1_index), i2 = static_cast<int>(task.image2_index);
      const insight::camera::Intrinsics* pK1 = nullptr;
      const insight::camera::Intrinsics* pK2 = nullptr;
      auto intrinsic_valid = [](const insight::camera::Intrinsics& K) { return K.is_valid(); };
      if (i1 >= 0 && i1 < (int)image_index_intrinsics.size() && i2 >= 0 &&
          i2 < (int)image_index_intrinsics.size() &&
          intrinsic_valid(image_index_intrinsics[static_cast<size_t>(i1)]) &&
          intrinsic_valid(image_index_intrinsics[static_cast<size_t>(i2)])) {
        pK1 = &image_index_intrinsics[static_cast<size_t>(i1)];
        pK2 = &image_index_intrinsics[static_cast<size_t>(i2)];
      }
      if (!pK1 || !pK2) {
        LOG(WARNING) << "Pair [" << i << "] " << task.image1_index << "-" << task.image2_index
                     << ": cannot find K, skipping two-view reconstruction";
        return;
      }

      const insight::camera::Intrinsics& K1 = *pK1;
      const insight::camera::Intrinsics& K2 = *pK2;

      Eigen::Matrix3d E_mat;
      if (use_calibrated_twoview) {
        E_mat = insight::sfm::float_array_to_matrix3d(task.E);
      } else {
        Eigen::Matrix3d K1m, K2m;
        const Eigen::Matrix3d F_mat = insight::sfm::float_array_to_matrix3d(task.F);
        K1m << K1.fx, 0, K1.cx, 0, K1.fy, K1.cy, 0, 0, 1;
        K2m << K2.fx, 0, K2.cx, 0, K2.fy, K2.cy, 0, 0, 1;
        E_mat = K2m.transpose() * F_mat * K1m;
      }
      E_mat = insight::sfm::enforce_essential(E_mat);

      if (pair_uses_model_geometry(task)) {
        std::vector<Eigen::Vector3d> bearings1, bearings2;
        bearings1.reserve(static_cast<size_t>(task.E_inliers));
        bearings2.reserve(static_cast<size_t>(task.E_inliers));
        const insight::sfm::CalibratedPairRays cached =
            calibrated_pinhole ? cached_pair(task) : insight::sfm::CalibratedPairRays{};
        for (int k = 0; k < task.num_matches; ++k) {
          if (static_cast<size_t>(k) >= task.E_mask.size() ||
              task.E_mask[static_cast<size_t>(k)] == 0)
            continue;
          if (calibrated_pinhole) {
            const size_t m = static_cast<size_t>(k);
            if (m < cached.first.size() && cached.first[m].valid && cached.second[m].valid) {
              bearings1.push_back(cached.first[m].bearing);
              bearings2.push_back(cached.second[m].bearing);
            }
            continue;
          }
          Eigen::Vector3d b1, b2;
          if (!insight::camera::pixel_to_bearing(
                  K1, Eigen::Vector2d(task.coords[4 * k], task.coords[4 * k + 1]), &b1) ||
              !insight::camera::pixel_to_bearing(
                  K2, Eigen::Vector2d(task.coords[4 * k + 2], task.coords[4 * k + 3]), &b2))
            continue;
          bearings1.push_back(b1);
          bearings2.push_back(b2);
        }
        if (bearings1.size() < 8)
          return;
        Eigen::Matrix3d R_sphere;
        Eigen::Vector3d t_sphere;
        if (insight::sfm::decompose_essential_bearings(E_mat, bearings1, bearings2, R_sphere,
                                                       t_sphere) < 8)
          return;
        std::vector<Eigen::Vector3d> points;
        points.reserve(bearings1.size());
        for (size_t k = 0; k < bearings1.size(); ++k) {
          Eigen::Vector3d X;
          if (insight::sfm::triangulate_bearings(bearings1[k], bearings2[k], R_sphere, t_sphere,
                                                 &X))
            points.push_back(X);
        }
        task.stability =
            insight::sfm::compute_spherical_stability_metrics(points, R_sphere, t_sphere);
        bool accept_twoview =
            task.stability.is_stable && static_cast<int>(points.size()) >= min_points_twoview;
        if (!accept_twoview && spherical_forward_low_parallax && pair_has_spherical(task) &&
            static_cast<int>(points.size()) >= min_points_twoview) {
          const auto support =
              insight::sfm::measure_spherical_high_parallax(points, R_sphere, t_sphere);
          if (insight::sfm::accept_spherical_forward_low_parallax(
                  task.stability, support, static_cast<int>(points.size()), min_points_twoview,
                  task.E_inliers)) {
            // Store the high-parallax subset median so later init checks that
            // skip pairs below 2 degrees still admit this accepted pose.
            task.stability.is_stable = true;
            task.stability.median_parallax_deg = support.high_median_deg;
            accept_twoview = true;
          }
        }
        if (!accept_twoview)
          return;
        task.twoview_ok = true;
        task.num_valid_points = static_cast<int>(points.size());
        insight::sfm::matrix3d_to_float_array(R_sphere, task.R);
        task.t[0] = static_cast<float>(t_sphere.x());
        task.t[1] = static_cast<float>(t_sphere.y());
        task.t[2] = static_cast<float>(t_sphere.z());
        task.points3d.resize(points.size() * 3u);
        for (size_t k = 0; k < points.size(); ++k) {
          task.points3d[3 * k] = static_cast<float>(points[k].x());
          task.points3d[3 * k + 1] = static_cast<float>(points[k].y());
          task.points3d[3 * k + 2] = static_cast<float>(points[k].z());
        }
        return;
      }

      const std::vector<uint8_t>& inl_mask = task.F_mask;
      std::vector<Eigen::Vector2d> pts1_n, pts2_n;
      for (int k = 0; k < task.num_matches; k++) {
        if (inl_mask[static_cast<size_t>(k)] == 0)
          continue;
        if (!undistorted_fundamental) {
          pts1_n.emplace_back((task.coords[static_cast<size_t>(k) * 4 + 0] - K1.cx) / K1.fx,
                              (task.coords[static_cast<size_t>(k) * 4 + 1] - K1.cy) / K1.fy);
          pts2_n.emplace_back((task.coords[static_cast<size_t>(k) * 4 + 2] - K2.cx) / K2.fx,
                              (task.coords[static_cast<size_t>(k) * 4 + 3] - K2.cy) / K2.fy);
          continue;
        }
        Eigen::Vector3d b1, b2;
        if (!insight::camera::pixel_to_bearing(
                K1,
                Eigen::Vector2d(task.coords[static_cast<size_t>(k) * 4 + 0],
                                task.coords[static_cast<size_t>(k) * 4 + 1]),
                &b1) ||
            !insight::camera::pixel_to_bearing(
                K2,
                Eigen::Vector2d(task.coords[static_cast<size_t>(k) * 4 + 2],
                                task.coords[static_cast<size_t>(k) * 4 + 3]),
                &b2))
          continue;
        pts1_n.emplace_back(b1.x() / b1.z(), b1.y() / b1.z());
        pts2_n.emplace_back(b2.x() / b2.z(), b2.y() / b2.z());
      }
      if ((int)pts1_n.size() < 8)
        return;

      Eigen::Matrix3d R_mat;
      Eigen::Vector3d t_vec;
      int cheir = insight::sfm::decompose_essential(E_mat, pts1_n, pts2_n, R_mat, t_vec);
      if (cheir < 8)
        return;

      const int n_pts = static_cast<int>(pts1_n.size());
      std::vector<Eigen::Vector3d> points3d_eigen;
      std::vector<Eigen::Vector2d> pts1_valid, pts2_valid;

      if (use_cpu_tri) {
        const std::vector<Eigen::Vector3d> X_all =
            insight::sfm::triangulate_points(pts1_n, pts2_n, R_mat, t_vec);
        for (int k = 0; k < n_pts; k++) {
          const Eigen::Vector3d& X = X_all[static_cast<size_t>(k)];
          if (!X.allFinite() || X.z() <= 1e-9)
            continue;
          points3d_eigen.push_back(X);
          pts1_valid.push_back(pts1_n[static_cast<size_t>(k)]);
          pts2_valid.push_back(pts2_n[static_cast<size_t>(k)]);
        }
      } else {
        std::vector<float> pts_n_flat(static_cast<size_t>(n_pts) * 4u);
        for (int k = 0; k < n_pts; k++) {
          pts_n_flat[static_cast<size_t>(k) * 4u + 0] =
              static_cast<float>(pts1_n[static_cast<size_t>(k)].x());
          pts_n_flat[static_cast<size_t>(k) * 4u + 1] =
              static_cast<float>(pts1_n[static_cast<size_t>(k)].y());
          pts_n_flat[static_cast<size_t>(k) * 4u + 2] =
              static_cast<float>(pts2_n[static_cast<size_t>(k)].x());
          pts_n_flat[static_cast<size_t>(k) * 4u + 3] =
              static_cast<float>(pts2_n[static_cast<size_t>(k)].y());
        }
        std::vector<float> X_out(static_cast<size_t>(n_pts) * 3u);
        float Rf[9], tf[3];
        for (int r = 0; r < 3; r++)
          for (int c = 0; c < 3; c++)
            Rf[r * 3 + c] = static_cast<float>(R_mat(r, c));
        tf[0] = static_cast<float>(t_vec.x());
        tf[1] = static_cast<float>(t_vec.y());
        tf[2] = static_cast<float>(t_vec.z());
        gpu_triangulate(pts_n_flat.data(), n_pts, Rf, tf, X_out.data());
        for (int k = 0; k < n_pts; k++) {
          float x = X_out[static_cast<size_t>(k) * 3u + 0];
          float y = X_out[static_cast<size_t>(k) * 3u + 1];
          float z = X_out[static_cast<size_t>(k) * 3u + 2];
          if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z <= 1e-9f)
            continue;
          points3d_eigen.emplace_back(x, y, z);
          pts1_valid.push_back(pts1_n[static_cast<size_t>(k)]);
          pts2_valid.push_back(pts2_n[static_cast<size_t>(k)]);
        }
      }

      const int n_valid = static_cast<int>(points3d_eigen.size());
      if (n_valid < 10)
        return;

      task.stability = insight::sfm::compute_stability_metrics(points3d_eigen, pts1_valid,
                                                               pts2_valid, R_mat, t_vec);

      if (task.stability.is_stable && n_valid >= min_points_twoview) {
        task.twoview_ok = true;
        task.num_valid_points = n_valid;
        insight::sfm::matrix3d_to_float_array(R_mat, task.R);
        task.t[0] = static_cast<float>(t_vec.x());
        task.t[1] = static_cast<float>(t_vec.y());
        task.t[2] = static_cast<float>(t_vec.z());
        task.points3d.resize(static_cast<size_t>(n_valid) * 3u);
        for (int k = 0; k < n_valid; k++) {
          task.points3d[static_cast<size_t>(k) * 3u + 0] =
              static_cast<float>(points3d_eigen[static_cast<size_t>(k)].x());
          task.points3d[static_cast<size_t>(k) * 3u + 1] =
              static_cast<float>(points3d_eigen[static_cast<size_t>(k)].y());
          task.points3d[static_cast<size_t>(k) * 3u + 2] =
              static_cast<float>(points3d_eigen[static_cast<size_t>(k)].z());
        }
        LOG(INFO) << "TwoView [" << i << "] " << task.image1_index << "–" << task.image2_index
                  << "  pts=" << n_valid << "  parallax=" << task.stability.median_parallax_deg
                  << "°"
                  << "  d/b=" << task.stability.median_depth_baseline;
      }
    };

    for (int i = 0; i < total; ++i) {
      process_twoview_one(i, cpu_twoview);
      // coords no longer needed after triangulation — free immediately to reduce peak RAM
      tasks[static_cast<size_t>(i)].coords.clear();
      tasks[static_cast<size_t>(i)].coords.shrink_to_fit();
    }

    if (!cpu_twoview)
      gpu_twoview_shutdown();

    // Push all to write stage
    if (write_geo_files) {
      for (int i = 0; i < total; ++i)
        writeStage.push(i);
    }
  }

  writeStage.wait();

  std::string geopack_index_path;
  if (write_geopack_files) {
    geopack_index_path = write_geopack_blocks(tasks, output_dir, geopack_block_size, ransac_iter,
                                              f_backend, e_backend, h_backend);
  }

  auto t_end = std::chrono::high_resolution_clock::now();
  auto total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count();

  // ── Summary ──────────────────────────────────────────────────────────────
  int pairs_F = 0, pairs_E = 0, pairs_H = 0;
  int sum_F = 0, sum_E = 0, sum_H = 0;
  for (const auto& t : tasks) {
    if (t.F_ok) {
      pairs_F++;
      sum_F += t.F_inliers;
    }
    if (t.E_ok) {
      pairs_E++;
      sum_E += t.E_inliers;
    }
    if (t.H_ok) {
      pairs_H++;
      sum_H += t.H_inliers;
    }
  }

  int pairs_tv = 0;
  if (run_twoview) {
    for (const auto& t : tasks)
      if (t.twoview_ok)
        pairs_tv++;

    // Recompute score_prelim now that two-view fields (twoview_ok, stability, num_valid_points)
    // are populated. The first computation in estimate_function runs before the two-view batch,
    // so those terms are always 0 there.
    const double w_f = 1.0, w_e = 1.0, w_tv = 2.0, w_st = 1.0, w_pt = 0.5, w_par = 2.0, w_ir = 1.0;
    for (auto& t : tasks) {
      int best_inliers = pair_uses_model_geometry(t) ? t.E_inliers : t.F_inliers;
      if (t.E_ok && t.E_inliers > best_inliers)
        best_inliers = t.E_inliers;
      double tin = std::log(1.0 + static_cast<double>(std::max(0, best_inliers)));
      double tpt = std::log(1.0 + static_cast<double>(t.num_valid_points));
      // Use median_parallax_deg (true triangulation angle) when twoview succeeded.
      // median_pixel_disp is a poor proxy for forward-motion pairs: adjacent nadir frames
      // can have large pixel displacement (~500px) yet tiny parallax angle (~2°).
      // Reference angle 5° → tanh(1)=0.76 at 5°; tanh(2)=0.96 at 10°; saturates near 20°.
      double tpar = (t.twoview_ok && t.stability.median_parallax_deg > 0.0)
                        ? std::tanh(t.stability.median_parallax_deg / 5.0)
                        : std::tanh(t.median_pixel_disp / 200.0);
      double tir = std::min(1.0, t.inlier_ratio * 3.0);
      double flag_bonus = (t.E_ok ? 1.0 : 0.0) + (t.H_ok ? 0.5 : 0.0);
      t.score_prelim = w_f * tin + w_e * (t.E_ok ? 1.0 : 0.0) + w_tv * (t.twoview_ok ? 1.0 : 0.0) +
                       w_st * (t.stability.is_stable ? 1.0 : 0.0) + w_pt * tpt + w_par * tpar +
                       w_ir * tir + 0.5 * flag_bonus;
    }
  }

  // ── Output adjacency summary JSON and geometry-filtered pairs.json ───────
  json summary_pairs = json::array();
  json filtered_pairs = json::array();
  for (const auto& t : tasks) {
    summary_pairs.push_back({{"image1_index", t.image1_index},
                             {"image2_index", t.image2_index},
                             {"F_inliers", t.F_inliers},
                             {"E_inliers", t.E_inliers},
                             {"H_inliers", t.H_inliers},
                             {"F_radial", t.F_radial},
                             {"F_calibrated", t.F_calibrated},
                             {"geometry_type", geometry_type_name(t.geometry_type)},
                             {"degenerate", t.degeneracy.is_degenerate},
                             {"median_pixel_disp", t.median_pixel_disp},
                             {"inlier_ratio", t.inlier_ratio},
                             {"score_prelim", t.score_prelim}});
    if (pair_uses_model_geometry(t) ? t.E_ok : t.F_ok) {
      filtered_pairs.push_back(
          {{"image1_index", t.image1_index}, {"image2_index", t.image2_index}});
    }
  }
  json summary_json = {{"pairs", summary_pairs}};
  std::string adjacency_path = output_dir + "/adjacency.json";
  std::ofstream adj_out(adjacency_path);
  if (adj_out)
    adj_out << summary_json.dump(2) << "\n";
  else
    LOG(WARNING) << "Failed to write " << adjacency_path;

  json pairs_out_json = {{"pairs", filtered_pairs}};
  std::string pairs_path = output_dir + "/pairs.json";
  std::ofstream pairs_out(pairs_path);
  if (pairs_out)
    pairs_out << pairs_out_json.dump(2) << "\n";
  else
    LOG(WARNING) << "Failed to write " << pairs_path;

  json data = {{"total_pairs", total},      {"pairs_with_F", pairs_F},
               {"total_time_ms", total_ms}, {"total_time_s", total_ms / 1000.0},
               {"output_dir", output_dir},  {"output_format", output_format_str}};
  if (estimate_E)
    data["pairs_with_E"] = pairs_E;
  if (estimate_H)
    data["pairs_with_H"] = pairs_H;
  if (run_twoview)
    data["pairs_twoview_ok"] = pairs_tv;
  if (calibrated_pinhole) {
    const auto cache_stats = calibrated_cache.stats();
    data[calibrated_mixed ? "calibrated_mixed" : "calibrated_pinhole"] = true;
    data["pairs_recovered_from_F"] = calibrated_recovered.load();
    data["ray_cache_hits"] = cache_stats.hits;
    data["ray_cache_misses"] = cache_stats.misses;
    data["ray_cache_invalidations"] = cache_stats.invalidations;
  }
  data["adjacency_json"] = adjacency_path;
  data["pairs_json"] = pairs_path;
  if (!geopack_index_path.empty())
    data["geopack_index_file"] = geopack_index_path;
  if (!geopack_index_path.empty())
    data["geopack_index_json"] = geopack_index_path;
  print_event({{"type", "geo.complete"}, {"ok", true}, {"data", data}});

  // ── Optional: match-graph matrix visualization ───────────────────────────
  if (cmd.used("vis")) {
    const std::string vis_base =
        vis_output.empty() ? (output_dir + "/match_graph.png") : vis_output;

    // F – always estimated
    write_match_matrix(tasks, make_vis_path(vis_base, "F"), "F",
                       [](const GeoTask& t) -> std::pair<bool, int> {
                         return {t.F_ok, t.F_inliers};
                       });

    // E – only when intrinsics were provided
    if (estimate_E) {
      write_match_matrix(tasks, make_vis_path(vis_base, "E"), "E",
                         [](const GeoTask& t) -> std::pair<bool, int> {
                           return {t.E_ok, t.E_inliers};
                         });
    }

    // H – only when --estimate-h was set
    if (estimate_H) {
      write_match_matrix(tasks, make_vis_path(vis_base, "H"), "H",
                         [](const GeoTask& t) -> std::pair<bool, int> {
                           return {t.H_ok, t.H_inliers};
                         });
    }
  }

  if (!run_twoview && need_gpu_geo) {
    if (use_cuda_geo_ransac) {
#ifdef INSIGHTAT_HAS_CUDA_GEO
      cuda_geo_shutdown();
#endif
    } else {
      gpu_geo_shutdown();
    }
  }
  return 0;
}
