/**
 * Synthetic spherical two-view checks for forward low-parallax acceptance.
 *
 * A forward baseline plus far structure can leave the all-point median
 * parallax below 2 degrees even when a nearer subset still triangulates.
 */
#include "two_view_reconstruction.h"

#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <vector>

using insight::sfm::accept_spherical_forward_low_parallax;
using insight::sfm::compute_spherical_stability_metrics;
using insight::sfm::measure_spherical_high_parallax;
using insight::sfm::StabilityMetrics;

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::fprintf(stderr, "FAIL: %s\n", msg);                                                     \
      ++g_fail;                                                                                    \
    }                                                                                              \
  } while (0)

static std::vector<Eigen::Vector3d> make_forward_points(int far_count, int near_count,
                                                        double baseline) {
  std::vector<Eigen::Vector3d> points;
  points.reserve(static_cast<size_t>(far_count + near_count));
  for (int i = 0; i < far_count; ++i) {
    const double x = 0.02 * static_cast<double>((i % 9) - 4);
    const double y = 0.02 * static_cast<double>(((i / 9) % 9) - 4);
    points.emplace_back(x, y, 80.0 * baseline);
  }
  for (int i = 0; i < near_count; ++i) {
    const double x = 1.2 * baseline + 0.02 * static_cast<double>(i % 5);
    const double y = 0.02 * static_cast<double>((i % 7) - 3);
    points.emplace_back(x, y, 4.0 * baseline);
  }
  return points;
}

int main() {
  const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t(0.0, 0.0, -1.0);

  const auto mixed = make_forward_points(80, 60, 1.0);
  const StabilityMetrics mixed_stability = compute_spherical_stability_metrics(mixed, R, t);
  const auto mixed_support = measure_spherical_high_parallax(mixed, R, t);
  CHECK(!mixed_stability.is_stable, "mixed forward pair should fail the 2 deg median gate");
  CHECK(mixed_stability.median_parallax_deg < 2.0, "mixed median parallax should stay below 2 deg");
  CHECK(mixed_stability.median_depth_baseline >= 2.0 &&
            mixed_stability.median_depth_baseline <= 500.0,
        "mixed depth/baseline should stay in range");
  CHECK(mixed_support.num_high >= 50, "mixed pair should keep a high-parallax subset");
  CHECK(accept_spherical_forward_low_parallax(mixed_stability, mixed_support,
                                              static_cast<int>(mixed.size()), 50, 400),
        "strong E and high-parallax support should keep the estimated pose");
  CHECK(!accept_spherical_forward_low_parallax(mixed_stability, mixed_support,
                                               static_cast<int>(mixed.size()), 50, 40),
        "weak E inliers must not use the forward exception");

  const auto far_only = make_forward_points(80, 0, 1.0);
  const StabilityMetrics far_stability = compute_spherical_stability_metrics(far_only, R, t);
  const auto far_support = measure_spherical_high_parallax(far_only, R, t);
  CHECK(!far_stability.is_stable, "far-only pair should fail the median gate");
  CHECK(far_support.num_high < 50, "far-only pair should not have enough high-parallax points");
  CHECK(!accept_spherical_forward_low_parallax(far_stability, far_support,
                                               static_cast<int>(far_only.size()), 50, 400),
        "pairs without real translational parallax must stay rejected");

  StabilityMetrics bad_depth = mixed_stability;
  bad_depth.median_depth_baseline = 800.0;
  CHECK(!accept_spherical_forward_low_parallax(bad_depth, mixed_support,
                                               static_cast<int>(mixed.size()), 50, 400),
        "bad depth/baseline must stay rejected");

  if (g_fail) {
    std::fprintf(stderr, "%d checks failed\n", g_fail);
    return 1;
  }
  std::printf("spherical forward parallax checks passed\n");
  return 0;
}
