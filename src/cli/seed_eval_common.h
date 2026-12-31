#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace insight {
namespace tools {

struct SeedStrategyProfile {
  std::string id;
  std::string name;
  int init_min_inliers = 100;
  double init_max_forward_motion = 0.95;
  double init_min_angle_deg = 2.0;
  double init_min_median_angle_deg = 30.0;
  int resection_min_inliers = 30; ///< PnP RANSAC inliers threshold for incremental registration
};

struct SeedEvalMetrics {
  int registered_images = 0;
  int triangulated_points = 0;
  int remaining_expandable_images = 0;
  double runtime_sec = 0.0;
  double points_per_image = 0.0;
  double score = 0.0;
};

struct SeedEvalPassStats {
  bool ok = false;
  int registered_images = 0;
  int remaining_expandable_images = 0;
};

inline std::vector<SeedStrategyProfile> default_seed_profiles() {
  return {
      {"00_balanced", "balanced", 100, 0.95, 2.0, 20.0, 30},
      {"01_wide_baseline", "wide_baseline", 110, 0.80, 3.0, 30.0, 30},
      {"02_support_first", "support_first", 80, 0.95, 1.5, 10.0, 30},
      {"03_conservative", "conservative", 120, 0.75, 2.5, 15.0, 30},
  };
}

inline double compute_seed_eval_score(int registered_images, int triangulated_points,
                                      int remaining_expandable_images = 0) {
  // Score prioritizes registered image count, then whether unregistered images can still
  // grow from the current model, then triangulated points as a final tiebreaker.
  if (registered_images == 0)
    return 0.0;
  const double reg_term = 100.0 * static_cast<double>(registered_images);
  const double grow_term = 10.0 * static_cast<double>(std::max(0, remaining_expandable_images));
  const double tri_term = 5.0 * std::log1p(std::max(0, triangulated_points));
  return reg_term + grow_term + tri_term;
}

/// Initial seed-evaluation window. Small scenes start here and only expand when the
/// short pass cannot show that every successful strategy can keep growing.
inline int seed_eval_short_window_cap(int max_eval_images, int num_images) {
  if (num_images > 0)
    return std::min(max_eval_images, num_images);
  return max_eval_images;
}

/// Full reconstruction cap used after a short window hides a dead-end or stalled seed.
inline int seed_eval_full_followup_cap(int max_eval_images, int num_images) {
  if (num_images > 0)
    return std::max(max_eval_images, num_images);
  return max_eval_images;
}

/// Small scenes used to reconstruct every image for every strategy. Keep that full
/// follow-up only when the short window is inconclusive.
inline bool seed_eval_needs_full_followup(int max_eval_images, int num_images,
                                          const std::vector<SeedEvalPassStats>& stats,
                                          int full_eval_max_images = 60) {
  if (num_images <= 0 || num_images > full_eval_max_images)
    return false;
  const int window = seed_eval_short_window_cap(max_eval_images, num_images);
  if (window >= num_images)
    return false;
  for (const auto& s : stats) {
    if (!s.ok)
      continue;
    if (s.registered_images < window)
      return true;
    if (s.registered_images < num_images && s.remaining_expandable_images <= 0)
      return true;
  }
  return false;
}

/// Registration cap for a single-pass evaluation. Prefer the two-phase helpers above
/// for the seed-eval driver. This keeps the previous small-scene / large-scene split
/// for callers that still want one cap.
inline int seed_eval_registration_cap(int max_eval_images, int num_images,
                                      int full_eval_max_images = 60) {
  if (num_images > 0 && num_images <= full_eval_max_images)
    return seed_eval_full_followup_cap(max_eval_images, num_images);
  return seed_eval_short_window_cap(max_eval_images, num_images);
}

} // namespace tools
} // namespace insight
