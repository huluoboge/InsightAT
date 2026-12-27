/**
 * @file  view_graph.cpp
 * @brief ViewGraph implementation: pair scoring and initial pair selection.
 */

#include "view_graph.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace insight {
namespace sfm {

namespace {

bool requires_model_geometry(const PairGeoInfo& p) {
  return p.geometry_type == GeometryType::kSphericalEssential ||
         p.geometry_type == GeometryType::kCalibratedFisheyeEssential ||
         p.geometry_type == GeometryType::kCalibratedMixedEssential;
}

bool uses_essential_geometry(const PairGeoInfo& p, bool prefer_essential) {
  return prefer_essential || requires_model_geometry(p) ||
         (p.geometry_type == GeometryType::kCalibratedVirtualPinholeFundamental && !p.F_ok);
}

int primary_geometry_inliers(const PairGeoInfo& p, bool prefer_essential) {
  // A calibrated pair may have a valid E even when the pixel-domain F is a
  // poor model for a strongly distorted fisheye image.  In that case the
  // E-supported graph is the geometry actually consumed by initialization.
  if (!uses_essential_geometry(p, prefer_essential))
    return std::max(0, p.F_inliers);
  if (p.E_ok)
    return std::max(0, p.E_inliers);
  if (requires_model_geometry(p))
    return 0;
  return std::max(0, p.F_inliers);
}

bool has_usable_geometry(const PairGeoInfo& p, bool prefer_essential) {
  // F/H degeneracy is computed in the uncalibrated pixel domain.  It must not
  // gate a calibrated E-only edge: the subsequent two-view reconstruction
  // performs the cheirality and parallax checks in the selected camera model.
  // Fisheye / spherical edges never admit a pixel-F fallback.
  if (requires_model_geometry(p))
    return p.E_ok;
  if (prefer_essential || uses_essential_geometry(p, prefer_essential)) {
    if (p.E_ok)
      return true;
  }
  return p.F_ok && !p.is_degenerate;
}

double second_image_rank_score(const SecondImageCandidate& c) {
  // Angle is intentionally given a high weight to prefer wide-baseline seeds
  // while still balancing inlier support and reconstructed point count.
  const double s_prelim = std::log1p(std::max(0.0, c.score_prelim));
  const double s_f = std::log1p(static_cast<double>(std::max(0, c.F_inliers)));
  const double s_pts = std::log1p(static_cast<double>(std::max(0, c.num_valid_points)));
  const double s_angle = std::log1p(std::max(0.0, c.median_parallax_deg));

  constexpr double kWPrelim = 1.0;
  constexpr double kWF = 1.2;
  constexpr double kWPoints = 1.4;
  constexpr double kWAngle = 2.2;
  return kWPrelim * s_prelim + kWF * s_f + kWPoints * s_pts + kWAngle * s_angle;
}

} // namespace

void ViewGraph::add_pair(const PairGeoInfo& info) {
  pairs_.push_back(info);
  degree_dirty_ = true;
}

void ViewGraph::reserve(size_t n_pairs) { pairs_.reserve(n_pairs); }

void ViewGraph::clear() {
  pairs_.clear();
  image_degree_.clear();
  degree_dirty_ = true;
}

void ViewGraph::ensure_degree_computed() const {
  if (!degree_dirty_)
    return;
  std::unordered_map<uint32_t, int> deg;
  for (const auto& p : pairs_) {
    deg[p.image1_index]++;
    deg[p.image2_index]++;
  }
  if (deg.empty()) {
    image_degree_.clear();
    degree_dirty_ = false;
    return;
  }
  uint32_t max_id = 0;
  for (const auto& kv : deg)
    if (kv.first > max_id)
      max_id = kv.first;
  image_degree_.assign(static_cast<size_t>(max_id) + 1, 0);
  for (const auto& kv : deg)
    image_degree_[static_cast<size_t>(kv.first)] = kv.second;
  degree_dirty_ = false;
}

double ViewGraph::get_pair_score(size_t pair_index, double w_f_inliers, double w_connect,
                                 double w_stable, double w_prelim, double w_par) const {
  if (pair_index >= pairs_.size())
    return -1e9;
  ensure_degree_computed();
  const auto& p = pairs_[pair_index];
  double s = 0.0;
  // Primary geometry inliers (E when available, otherwise F), in log scale
  // to avoid one high-overlap edge dominating the graph.
  s += w_f_inliers *
       std::log(1.0 + static_cast<double>(primary_geometry_inliers(p, prefer_essential_)));
  // Preliminary geometric score (from isat_geo) as soft signal
  if (p.score_prelim > 0.0)
    s += w_prelim * std::log(1.0 + p.score_prelim);
  // Connectivity bonus
  int d1 = 0, d2 = 0;
  if (static_cast<size_t>(p.image1_index) < image_degree_.size())
    d1 = image_degree_[static_cast<size_t>(p.image1_index)];
  if (static_cast<size_t>(p.image2_index) < image_degree_.size())
    d2 = image_degree_[static_cast<size_t>(p.image2_index)];
  s += w_connect * static_cast<double>(d1 + d2);
  // Supplementary bonus if twoview result is stable
  if (p.twoview_ok && p.stable)
    s += w_stable;
  // Stability-derived parallax contribution (degrees) and median pixel displacement
  if (p.median_pixel_disp > 0.0)
    s += w_par * std::log(1.0 + p.median_pixel_disp);
  if (p.stability.is_stable && p.stability.median_parallax_deg > 0.0)
    s += w_par * std::log(1.0 + p.stability.median_parallax_deg);
  // Degeneracy penalty
  if (p.is_degenerate && !(uses_essential_geometry(p, prefer_essential_) && p.E_ok))
    s -= 5.0;
  return s;
}

std::optional<std::pair<uint32_t, uint32_t>>
ViewGraph::choose_initial_pair(const std::set<uint32_t>& registered) const {
  if (pairs_.empty())
    return std::nullopt;
  ensure_degree_computed();
  size_t best = pairs_.size();
  double best_score = -1e9;
  for (size_t i = 0; i < pairs_.size(); ++i) {
    const auto& p = pairs_[i];
    if (!has_usable_geometry(p, prefer_essential_))
      continue;
    if (registered.count(p.image1_index) || registered.count(p.image2_index))
      continue;
    const double sc = get_pair_score(i);
    if (sc > best_score) {
      best_score = sc;
      best = i;
    }
  }
  if (best >= pairs_.size())
    return std::nullopt;
  return std::make_pair(pairs_[best].image1_index, pairs_[best].image2_index);
}

std::vector<size_t>
ViewGraph::get_candidate_pair_indices_sorted(const std::set<uint32_t>& registered) const {
  std::vector<size_t> indices;
  for (size_t i = 0; i < pairs_.size(); ++i) {
    const auto& p = pairs_[i];
    // Use calibrated E when available.  Otherwise require a non-degenerate F.
    if (!has_usable_geometry(p, prefer_essential_))
      continue;
    if (registered.count(p.image1_index) || registered.count(p.image2_index))
      continue;
    indices.push_back(i);
  }
  std::sort(indices.begin(), indices.end(),
            [this](size_t a, size_t b) { return get_pair_score(a) > get_pair_score(b); });
  return indices;
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 2: Second image selection
// ─────────────────────────────────────────────────────────────────────────────

std::vector<SecondImageCandidate>
ViewGraph::get_second_image_candidates_sorted(uint32_t first_image,
                                              const std::set<uint32_t>& registered) const {
  std::vector<SecondImageCandidate> result;
  for (size_t i = 0; i < pairs_.size(); ++i) {
    const PairGeoInfo& p = pairs_[i];

    // ── Hard filters ─────────────────────────────────────────────────────────
    // A calibrated E-only edge is valid for fisheye projects even when the
    // raw pixel-domain F is unavailable or its F/H heuristic is degenerate.
    // Without E, retain the uncalibrated F gate.
    const bool essential = uses_essential_geometry(p, prefer_essential_);
    if (essential) {
      if (!has_usable_geometry(p, prefer_essential_))
        continue;
    } else if (!p.F_ok || !p.E_ok || !p.twoview_ok || !p.stable || p.is_degenerate) {
      continue;
    }

    // Determine which endpoint is "other"
    uint32_t other = 0;
    if (p.image1_index == first_image)
      other = p.image2_index;
    else if (p.image2_index == first_image)
      other = p.image1_index;
    else
      continue;

    if (registered.count(other))
      continue;
    SecondImageCandidate sc;
    sc.pair_index = i;
    sc.image_index = other;
    sc.E_ok = p.E_ok;
    sc.twoview_ok = p.twoview_ok;
    sc.stable = p.stable;
    // Keep the legacy field name for API compatibility; it contains the
    // inlier count of the geometry selected for this candidate.
    sc.F_inliers = essential ? primary_geometry_inliers(p, prefer_essential_) : p.F_inliers;
    sc.num_valid_points = p.num_valid_points;
    sc.score_prelim = p.score_prelim;
    sc.median_pixel_disp = p.median_pixel_disp;
    sc.median_parallax_deg = p.stability.median_parallax_deg;
    if (essential ? (sc.twoview_ok && sc.median_parallax_deg > 0.0 &&
                     sc.median_parallax_deg < 2.0)
                  : sc.median_parallax_deg < 2.0) {
      // Parallax <2° is often too low for stable reconstruction, so we skip these pairs in
      // second-image selection.
      continue;
    }
    result.push_back(sc);
  }

  std::stable_sort(result.begin(), result.end(),
                   [](const SecondImageCandidate& a, const SecondImageCandidate& b) {
                     const double sa = second_image_rank_score(a);
                     const double sb = second_image_rank_score(b);
                     if (sa != sb)
                       return sa > sb;
                     if (a.median_parallax_deg != b.median_parallax_deg)
                       return a.median_parallax_deg > b.median_parallax_deg;
                     if (a.num_valid_points != b.num_valid_points)
                       return a.num_valid_points > b.num_valid_points;
                     return a.F_inliers > b.F_inliers;
                   });
  return result;
}

int ViewGraph::get_F_inliers(uint32_t im_a, uint32_t im_b) const {
  const uint32_t lo = std::min(im_a, im_b);
  const uint32_t hi = std::max(im_a, im_b);
  for (const auto& p : pairs_) {
    if (p.image1_index == lo && p.image2_index == hi)
      return p.F_inliers;
  }
  return -1;
}

} // namespace sfm
} // namespace insight
