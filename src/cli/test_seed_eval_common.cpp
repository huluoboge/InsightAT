#include "seed_eval_common.h"

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using insight::tools::SeedEvalPassStats;
using insight::tools::SeedStrategyProfile;

namespace {

int fail(const std::string& msg) {
  std::cerr << "FAIL: " << msg << "\n";
  return 1;
}

int test_default_profiles() {
  const auto profiles = insight::tools::default_seed_profiles();
  if (profiles.size() != 4)
    return fail("default profiles must contain 4 strategies");

  const SeedStrategyProfile& balanced = profiles[0];
  if (balanced.name != "balanced")
    return fail("first profile must be balanced");
  if (balanced.init_min_inliers <= 0)
    return fail("balanced min_inliers must be positive");

  const SeedStrategyProfile& conservative = profiles[3];
  if (conservative.init_max_forward_motion >= balanced.init_max_forward_motion)
    return fail("conservative should have stricter forward-motion gate than balanced");

  return 0;
}

int test_scoring_monotonicity() {
  const double s_low = insight::tools::compute_seed_eval_score(4, 500);
  const double s_high_reg = insight::tools::compute_seed_eval_score(6, 500);
  const double s_high_pts = insight::tools::compute_seed_eval_score(4, 1500);

  if (!(s_high_reg > s_low))
    return fail("score must increase with registered images");
  if (!(s_high_pts > s_low))
    return fail("score must increase with triangulated points");

  const double s_dead_end = insight::tools::compute_seed_eval_score(6, 1814, 0);
  const double s_expandable = insight::tools::compute_seed_eval_score(6, 1445, 8);
  if (!(s_expandable > s_dead_end))
    return fail("equal registration must prefer a seed that can still grow");
  if (!(insight::tools::compute_seed_eval_score(7, 100, 0) > s_expandable))
    return fail("registered image count must still dominate growability");
  if (insight::tools::seed_eval_registration_cap(6, 26) != 26)
    return fail("small scenes must still allow a full follow-up cap");
  if (insight::tools::seed_eval_registration_cap(6, 120) != 6)
    return fail("large scenes must keep the short evaluation window");
  if (insight::tools::seed_eval_short_window_cap(6, 38) != 6)
    return fail("small scenes must start from the short window");
  if (insight::tools::seed_eval_short_window_cap(6, 4) != 4)
    return fail("tiny scenes cannot evaluate more images than they have");

  return 0;
}

int test_full_followup_policy() {
  const std::vector<SeedEvalPassStats> healthy = {
      {true, 6, 31},
      {true, 6, 30},
      {true, 6, 32},
      {true, 6, 31},
  };
  if (insight::tools::seed_eval_needs_full_followup(6, 38, healthy))
    return fail("healthy short windows must skip full reconstruction");

  const std::vector<SeedEvalPassStats> dead_end = {
      {true, 6, 20},
      {true, 6, 0},
      {true, 6, 18},
      {true, 6, 19},
  };
  if (!insight::tools::seed_eval_needs_full_followup(6, 26, dead_end))
    return fail("a dead-end short window must trigger full follow-up");

  const std::vector<SeedEvalPassStats> stalled = {
      {true, 6, 12},
      {true, 4, 8},
      {true, 6, 11},
      {false, 0, 0},
  };
  if (!insight::tools::seed_eval_needs_full_followup(6, 26, stalled))
    return fail("a strategy that cannot fill the short window must trigger full follow-up");

  const std::vector<SeedEvalPassStats> large_scene = {
      {true, 6, 0},
      {true, 6, 0},
  };
  if (insight::tools::seed_eval_needs_full_followup(6, 120, large_scene))
    return fail("large scenes must keep the short window even if growth stalls");

  const std::vector<SeedEvalPassStats> already_complete = {
      {true, 6, 0},
      {true, 6, 0},
  };
  if (insight::tools::seed_eval_needs_full_followup(6, 6, already_complete))
    return fail("scenes that already fit in the short window do not need follow-up");

  return 0;
}

} // namespace

int main() {
  if (int rc = test_default_profiles(); rc != 0)
    return rc;
  if (int rc = test_scoring_monotonicity(); rc != 0)
    return rc;
  if (int rc = test_full_followup_policy(); rc != 0)
    return rc;

  std::cout << "PASS: test_seed_eval_common\n";
  return 0;
}
