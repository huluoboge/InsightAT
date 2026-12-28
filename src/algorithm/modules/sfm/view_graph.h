/**
 * @file  view_graph.h
 * @brief View graph for incremental SfM: pair geometry info and initial pair selection.
 *
 * F matrix is the uncalibrated fallback. When calibrated E is available, it
 * is the primary graph geometry because a raw pixel-domain F can be a poor
 * model for strongly distorted fisheye observations.
 * No IDC dependency; loaders fill PairGeoInfo from .isat_geo elsewhere.
 */

#pragma once

#include "two_view_reconstruction.h"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace insight {
namespace sfm {

/// Coordinate domain of the primary pair geometry.  The matrix itself is
/// retained for compatibility, so consumers must inspect this value before
/// interpreting its coordinates.
enum class GeometryType : uint8_t {
  kUnknown = 0,
  kBrownFundamental = 1,
  kCalibratedVirtualPinholeFundamental = 2,
  kDivisionRadialFundamental = 3,
  kSphericalEssential = 4,
  kCalibratedFisheyeEssential = 5,
  kCalibratedMixedEssential = 6,
};

inline const char* geometry_type_name(GeometryType type) {
  switch (type) {
  case GeometryType::kBrownFundamental:
    return "brown_f";
  case GeometryType::kCalibratedVirtualPinholeFundamental:
    return "calibrated_virtual_pinhole_f";
  case GeometryType::kDivisionRadialFundamental:
    return "division_radial_f";
  case GeometryType::kSphericalEssential:
    return "spherical_e";
  case GeometryType::kCalibratedFisheyeEssential:
    return "calibrated_fisheye_e";
  case GeometryType::kCalibratedMixedEssential:
    return "calibrated_mixed_e";
  case GeometryType::kUnknown:
  default:
    return "unknown";
  }
}

inline bool geometry_type_from_name(const std::string& name, GeometryType* type) {
  if (!type)
    return false;
  if (name == "brown_f" || name == "fundamental") {
    *type = GeometryType::kBrownFundamental;
    return true;
  }
  if (name == "calibrated_virtual_pinhole_f") {
    *type = GeometryType::kCalibratedVirtualPinholeFundamental;
    return true;
  }
  if (name == "division_radial_f" || name == "radial_f") {
    *type = GeometryType::kDivisionRadialFundamental;
    return true;
  }
  if (name == "spherical_e") {
    *type = GeometryType::kSphericalEssential;
    return true;
  }
  if (name == "calibrated_fisheye_e") {
    *type = GeometryType::kCalibratedFisheyeEssential;
    return true;
  }
  if (name == "calibrated_mixed_e") {
    *type = GeometryType::kCalibratedMixedEssential;
    return true;
  }
  if (name == "unknown") {
    *type = GeometryType::kUnknown;
    return true;
  }
  return false;
}

/// Per-pair geometry summary from isat_geo (or equivalent). Index-only (0..n_images-1).
/// F is the uncalibrated fallback; E is the primary quality signal whenever
/// calibrated geometry is available.
struct PairGeoInfo {
  uint32_t image1_index = 0;
  uint32_t image2_index = 0;

  // ── F (Fundamental) — primary, always computed ────────────────────────────
  bool F_ok = false;          ///< F RANSAC succeeded
  int F_inliers = 0;          ///< Number of F inliers (uncalibrated fallback)
  float F_inlier_ratio = 0.f; ///< F inlier ratio
  /// True when F was estimated with PoseLib's radial-distortion
  /// initialization. F_matrix remains a compatibility artifact; consumers
  /// must not derive E from it without a camera-aware stage.
  bool F_radial = false;
  /// True when F is expressed in a calibrated virtual-pinhole coordinate
  /// domain obtained by inverting the supplied camera model.
  bool F_calibrated = false;
  GeometryType geometry_type = GeometryType::kUnknown;

  // ── H (Homography) — degeneracy signal ───────────────────────────────────
  bool H_ok = false;
  int H_inliers = 0;

  // ── Degeneracy ────────────────────────────────────────────────────────────
  bool is_degenerate = false; ///< Scene degenerate (pure rotation / planar)

  // ── E (Essential) — supplementary, requires known K ──────────────────────
  bool E_ok = false;
  int E_inliers = 0;

  // ── Two-view reconstruction — supplementary, requires --twoview ──────────
  bool twoview_ok = false;
  bool stable = false;
  int num_valid_points = 0;

  // Preliminary score and metrics produced by isat_geo early pass
  double score_prelim = 0.0;      ///< preliminary geometric score (log/inlier based)
  double median_pixel_disp = 0.0; ///< median pixel displacement of inliers (px)

  // Full stability metrics computed after two-view triangulation
  StabilityMetrics stability;
};

// ─────────────────────────────────────────────────────────────────────────────
// Second-image candidate (Phase 2 of initial pair selection)
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Scored candidate for the second image in initial-pair selection.
 * Produced by ViewGraph::get_second_image_candidates_sorted().
 *
 * score = w_g  * log1p(primary_geometry_inliers)
 *       + w_e  * (E_ok       ? 1 : 0)
 *       + w_tv * (twoview_ok ? 1 : 0)
 *       + w_st * (stable     ? 1 : 0)
 *       + w_pt * log1p(num_valid_points)
 *
 * Default weights: w_f=1.0, w_e=0.5, w_tv=1.0, w_st=0.8, w_pt=1.2
 */
struct SecondImageCandidate {
  size_t pair_index = 0;    ///< index into ViewGraph pairs
  uint32_t image_index = 0; ///< candidate second image
  // ── score components (for diagnostics) ───────────────────────────────────
  bool E_ok = false;
  bool twoview_ok = false;
  bool stable = false;
  int F_inliers = 0;
  int num_valid_points = 0;
  double score_prelim = 0.0;
  double median_pixel_disp = 0.0;
  double median_parallax_deg = 0.0;
};

/**
 * View graph: list of pairs with geometry, used to score and choose initial pair.
 * Connectivity is derived from how many pairs each image appears in.
 *
 * Two-phase initial pair selection:
 *   Phase 1 — First image: ranked by TrackStore correspondence count (caller's
 *             responsibility; ViewGraph provides get_F_inliers for info only).
 *   Phase 2 — Second image: ranked by composite quality score from ViewGraph.
 *             Hard filters: E_ok, or F_ok && !is_degenerate, and not registered.
 *             Soft score rewards E_ok, twoview_ok, stable, num_valid_points.
 */
class ViewGraph {
public:
  ViewGraph() = default;

  void add_pair(const PairGeoInfo& info);
  /// Enable essential-matrix scoring for calibrated, fisheye or mixed projects.
  void set_prefer_essential(bool enabled) { prefer_essential_ = enabled; }
  bool prefer_essential() const { return prefer_essential_; }
  void reserve(size_t n_pairs);
  void clear();

  size_t num_pairs() const { return pairs_.size(); }
  const PairGeoInfo& pair_at(size_t i) const { return pairs_.at(i); }

  /// Score for pair: log(1 + primary geometry inliers) + connectivity bonus.
  /// Degeneracy applies a penalty. twoview stable adds a bonus when available.
  /// Weights: w_f_inliers=1.0, w_connect=0.3, w_stable=0.5 (tunable).
  double get_pair_score(size_t pair_index, double w_f_inliers = 1.0, double w_connect = 0.3,
                        double w_stable = 0.5, double w_prelim = 0.5, double w_par = 0.1) const;

  // ─────────────────────────────────────────────────────────────────────────
  // Phase 2: Second image selection (given first image)
  // ─────────────────────────────────────────────────────────────────────────

  /**
   * Given \p first_image, returns second-image candidates sorted by composite score DESC.
   *
   * Hard filters applied: E_ok, or F_ok && !is_degenerate, and other image not
   * in \p registered.
   *
   * score = w_g  * log1p(primary_geometry_inliers)
   *       + w_e  * (E_ok       ? 1 : 0)
   *       + w_tv * (twoview_ok ? 1 : 0)
   *       + w_st * (stable     ? 1 : 0)
   *       + w_pt * log1p(num_valid_points)
   *
   * w_pt > w_tv: actual triangulated point count is the strongest reconstruction signal.
   */
  std::vector<SecondImageCandidate>
  get_second_image_candidates_sorted(uint32_t first_image,
                                     const std::set<uint32_t>& registered) const;

  // ─────────────────────────────────────────────────────────────────────────
  // Legacy helpers
  // ─────────────────────────────────────────────────────────────────────────

  /// Best initial pair: both images not in \p registered and usable calibrated
  /// E or non-degenerate F, max score.
  /// Returns (image1_index, image2_index) or nullopt if none.
  std::optional<std::pair<uint32_t, uint32_t>>
  choose_initial_pair(const std::set<uint32_t>& registered) const;

  /// Candidate pair indices (usable E or non-degenerate F, both not in
  /// registered), sorted by score descending.
  /// Use for the initial-pair loop: try each in order until one succeeds.
  std::vector<size_t> get_candidate_pair_indices_sorted(const std::set<uint32_t>& registered) const;

  /// F inlier count for the pair (im_a, im_b). Returns -1 if not found.
  int get_F_inliers(uint32_t im_a, uint32_t im_b) const;

private:
  std::vector<PairGeoInfo> pairs_;
  bool prefer_essential_ = false;
  /// Per-image degree (number of pairs containing this image). Rebuilt when needed.
  mutable std::vector<int> image_degree_;
  mutable bool degree_dirty_ = true;

  void ensure_degree_computed() const;
};

} // namespace sfm
} // namespace insight
