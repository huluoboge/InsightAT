#include "track_mode.h"
#include "intrinsics_bootstrap.h"

#include "../camera/camera_utils.h"
#include "track_store.h"
#include "two_view_reconstruction.h"
#include "view_graph.h"

#include <PoseLib/robust.h>

#include <Eigen/Core>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>

namespace insight {
namespace sfm {
namespace {

using camera::Intrinsics;

constexpr double kEpsilon = 1e-12;

bool can_update_intrinsics(const Intrinsics& camera) {
  return camera.source != camera::IntrinsicsSource::kUser || camera.allow_refinement;
}

bool can_update_imported_defaults(const Intrinsics& camera) {
  // Imported calibration is a measurement, not an "unset" default.  It can
  // still be refined when the caller explicitly opted in.
  return can_update_intrinsics(camera) &&
         (camera.source != camera::IntrinsicsSource::kImported || camera.allow_refinement);
}

double median(std::vector<double> values) {
  if (values.empty())
    return std::numeric_limits<double>::quiet_NaN();
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  if (values.size() % 2 != 0)
    return *middle;
  const auto left = std::max_element(values.begin(), middle);
  return 0.5 * (*left + *middle);
}

struct MatchExtent {
  double min_u = std::numeric_limits<double>::infinity();
  double max_u = -std::numeric_limits<double>::infinity();
  double min_v = std::numeric_limits<double>::infinity();
  double max_v = -std::numeric_limits<double>::infinity();

  bool valid() const {
    return std::isfinite(min_u) && std::isfinite(max_u) &&
           std::isfinite(min_v) && std::isfinite(max_v) &&
           max_u > min_u && max_v > min_v;
  }

  double width() const { return max_u - min_u; }
  double height() const { return max_v - min_v; }
  double max_dim() const { return std::max(width(), height()); }
  double center_u() const { return 0.5 * (min_u + max_u); }
  double center_v() const { return 0.5 * (min_v + max_v); }
};

MatchExtent extent_for(const std::vector<BootstrapMatch>& matches, bool first) {
  MatchExtent extent;
  for (const auto& match : matches) {
    const double u = first ? match.u1 : match.u2;
    const double v = first ? match.v1 : match.v2;
    if (!std::isfinite(u) || !std::isfinite(v))
      continue;
    extent.min_u = std::min(extent.min_u, u);
    extent.max_u = std::max(extent.max_u, u);
    extent.min_v = std::min(extent.min_v, v);
    extent.max_v = std::max(extent.max_v, v);
  }
  return extent;
}

void resolve_principal_point(Intrinsics* camera, const MatchExtent& extent) {
  if (!camera)
    return;
  if (!can_update_intrinsics(*camera))
    return;
  if (camera->has_image_size()) {
    if (std::abs(camera->cx) <= kEpsilon && std::abs(camera->cy) <= kEpsilon) {
      camera->cx = 0.5 * static_cast<double>(camera->width);
      camera->cy = 0.5 * static_cast<double>(camera->height);
    }
    return;
  }
  if (std::abs(camera->cx) <= kEpsilon && std::abs(camera->cy) <= kEpsilon &&
      extent.valid()) {
    camera->cx = extent.center_u();
    camera->cy = extent.center_v();
  }
}

double camera_scale(const Intrinsics& camera, const MatchExtent& extent) {
  if (camera.has_image_size())
    return static_cast<double>(std::max(camera.width, camera.height));
  if (extent.valid())
    return extent.max_dim();
  return 0.0;
}

bool finite_match(const BootstrapMatch& match) {
  return std::isfinite(match.u1) && std::isfinite(match.v1) &&
         std::isfinite(match.u2) && std::isfinite(match.v2);
}

double median_displacement(const std::vector<BootstrapMatch>& matches) {
  std::vector<double> displacement;
  displacement.reserve(matches.size());
  for (const auto& match : matches) {
    if (!finite_match(match))
      continue;
    displacement.push_back(std::hypot(match.u2 - match.u1, match.v2 - match.v1));
  }
  return median(std::move(displacement));
}

poselib::RelativePoseOptions make_relative_options(
    const IntrinsicsBootstrapOptions& options, double pixel_scale) {
  poselib::RelativePoseOptions pose_options;
  const size_t max_iterations =
      static_cast<size_t>(std::max(100, options.ransac_iterations));
  pose_options.ransac.max_iterations = max_iterations;
  pose_options.ransac.min_iterations = std::min<size_t>(100, max_iterations);
  pose_options.ransac.seed =
      sfm_random_seed() >= 0 ? static_cast<unsigned long>(sfm_random_seed()) : 0;
  pose_options.max_error = std::max(1.5, 0.004 * std::max(1.0, pixel_scale));
  pose_options.bundle.max_iterations = 50;
  pose_options.bundle.loss_scale = pose_options.max_error;
  return pose_options;
}

void assign_focal_if_missing(Intrinsics* camera, double focal) {
  if (!camera || !(focal > 0.0) || !std::isfinite(focal))
    return;
  if (!(camera->fx > 0.0))
    camera->fx = focal;
  if (!(camera->fy > 0.0))
    camera->fy = camera->fx;
}

bool focal_is_missing(const Intrinsics& camera) {
  return !(camera.fx > 0.0) || !(camera.fy > 0.0);
}

void set_failure(IntrinsicsBootstrapResult* result, const char* reason) {
  if (!result)
    return;
  result->ok = false;
  result->observable = false;
  result->failure_reason = reason ? reason : "unknown bootstrap failure";
}

struct RadialPairEstimate {
  int camera1 = -1;
  int camera2 = -1;
  Eigen::Matrix3d F = Eigen::Matrix3d::Zero();
  double lambda1 = std::numeric_limits<double>::quiet_NaN();
  double lambda2 = std::numeric_limits<double>::quiet_NaN();
  int inliers = 0;
  double inlier_ratio = 0.0;
};

double essential_focal_residual(const Eigen::Matrix3d& F, double fx1,
                                double fy1, double fx2, double fy2) {
  if (!F.allFinite() || !(fx1 > 0.0) || !(fy1 > 0.0) ||
      !(fx2 > 0.0) || !(fy2 > 0.0))
    return std::numeric_limits<double>::infinity();
  Eigen::Matrix3d K1 = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d K2 = Eigen::Matrix3d::Zero();
  K1(0, 0) = fx1;
  K1(1, 1) = fy1;
  K1(2, 2) = 1.0;
  K2(0, 0) = fx2;
  K2(1, 1) = fy2;
  K2(2, 2) = 1.0;
  const Eigen::Matrix3d E = K2.transpose() * F * K1;
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(E);
  const auto s = svd.singularValues();
  const double denom = s[0] + s[1];
  if (!std::isfinite(denom) || denom < 1e-15)
    return std::numeric_limits<double>::infinity();
  return std::abs(s[0] - s[1]) / denom;
}

double signed_essential_focal_residual(const Eigen::Matrix3d& F, double fx1,
                                       double fy1, double fx2, double fy2) {
  if (!F.allFinite() || !(fx1 > 0.0) || !(fy1 > 0.0) ||
      !(fx2 > 0.0) || !(fy2 > 0.0))
    return std::numeric_limits<double>::infinity();
  Eigen::Matrix3d K1 = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d K2 = Eigen::Matrix3d::Zero();
  K1(0, 0) = fx1;
  K1(1, 1) = fy1;
  K1(2, 2) = 1.0;
  K2(0, 0) = fx2;
  K2(1, 1) = fy2;
  K2(2, 2) = 1.0;
  const Eigen::Matrix3d E = K2.transpose() * F * K1;
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(E);
  const auto s = svd.singularValues();
  const double denom = s[0] + s[1];
  if (!std::isfinite(denom) || denom < 1e-15)
    return std::numeric_limits<double>::infinity();
  return (s[0] - s[1]) / denom;
}

double weighted_median_finite(std::vector<std::pair<double, double>> values) {
  values.erase(std::remove_if(values.begin(), values.end(), [](const auto& value) {
                 return !std::isfinite(value.first) || !std::isfinite(value.second) ||
                        value.second <= 0.0;
               }),
               values.end());
  if (values.empty())
    return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(), values.end(), [](const auto& a, const auto& b) {
    return a.first < b.first;
  });
  double total_weight = 0.0;
  for (const auto& value : values)
    total_weight += value.second;
  double accumulated = 0.0;
  for (const auto& value : values) {
    accumulated += value.second;
    if (accumulated >= 0.5 * total_weight)
      return value.first;
  }
  return values.back().first;
}

double valid_fisheye_k1_seed(const Intrinsics& camera, double estimate,
                             double max_abs) {
  const double candidate = std::clamp(estimate, -max_abs, max_abs);
  Intrinsics probe = camera;
  if (!probe.has_distortion()) {
    probe.k2 = probe.k3 = probe.k4 = 0.0;
  }
  probe.k1 = candidate;
  if (camera::is_valid_fisheye_domain(probe))
    return candidate;

  // Keep the estimated sign while shrinking the magnitude until the theta
  // mapping is monotonic over the camera's supported forward hemisphere.
  double lo = 0.0, hi = 1.0;
  for (int i = 0; i < 48; ++i) {
    const double mid = 0.5 * (lo + hi);
    probe.k1 = candidate * mid;
    if (camera::is_valid_fisheye_domain(probe))
      lo = mid;
    else
      hi = mid;
  }
  return candidate * lo;
}

double focal_graph_cost(const std::vector<RadialPairEstimate>& edges,
                        const std::vector<Intrinsics>& cameras) {
  double cost = 0.0;
  double weight_sum = 0.0;
  for (const auto& edge : edges) {
    const auto& c1 = cameras[static_cast<size_t>(edge.camera1)];
    const auto& c2 = cameras[static_cast<size_t>(edge.camera2)];
    const double r = essential_focal_residual(edge.F, c1.fx, c1.fy, c2.fx, c2.fy);
    if (!std::isfinite(r))
      return std::numeric_limits<double>::infinity();
    const double weight = std::max(1, edge.inliers);
    cost += weight * r * r;
    weight_sum += weight;
  }
  return weight_sum > 0.0 ? cost / weight_sum
                          : std::numeric_limits<double>::infinity();
}

void minimize_camera_focal(int camera_index,
                           const std::vector<RadialPairEstimate>& edges,
                           std::vector<Intrinsics>* cameras,
                           double min_focal, double max_focal) {
  if (!cameras || camera_index < 0 ||
      camera_index >= static_cast<int>(cameras->size()))
    return;
  double lo = std::log(min_focal);
  double hi = std::log(max_focal);
  constexpr double phi = 0.6180339887498948482;
  auto cost_at = [&](double log_focal) {
    Intrinsics& c = (*cameras)[static_cast<size_t>(camera_index)];
    const double ratio = c.fx > 0.0 && c.fy > 0.0 ? c.fy / c.fx : 1.0;
    c.fx = std::exp(log_focal);
    c.fy = c.fx * ratio;
    double cost = 0.0;
    double weight_sum = 0.0;
    for (const auto& edge : edges) {
      if (edge.camera1 != camera_index && edge.camera2 != camera_index)
        continue;
      const auto& c1 = (*cameras)[static_cast<size_t>(edge.camera1)];
      const auto& c2 = (*cameras)[static_cast<size_t>(edge.camera2)];
      const double r = essential_focal_residual(edge.F, c1.fx, c1.fy, c2.fx, c2.fy);
      if (!std::isfinite(r))
        return std::numeric_limits<double>::infinity();
      const double weight = std::max(1, edge.inliers);
      cost += weight * r * r;
      weight_sum += weight;
    }
    return weight_sum > 0.0 ? cost / weight_sum
                            : std::numeric_limits<double>::infinity();
  };
  double x1 = hi - phi * (hi - lo);
  double x2 = lo + phi * (hi - lo);
  double f1 = cost_at(x1);
  double f2 = cost_at(x2);
  for (int i = 0; i < 48; ++i) {
    if (f1 <= f2) {
      hi = x2;
      x2 = x1;
      f2 = f1;
      x1 = hi - phi * (hi - lo);
      f1 = cost_at(x1);
    } else {
      lo = x1;
      x1 = x2;
      f1 = f2;
      x2 = lo + phi * (hi - lo);
      f2 = cost_at(x2);
    }
  }
  const double best = (lo + hi) * 0.5;
  (void)cost_at(best);
}

}  // namespace

std::vector<IntrinsicsBootstrapPair> collect_fisheye_bootstrap_pairs(
    const ViewGraph& view_graph, const TrackStore& track_store,
    const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& image_to_camera_index, size_t max_pairs) {
  struct CandidatePair {
    int image1 = -1;
    int image2 = -1;
    int camera1 = -1;
    int camera2 = -1;
    size_t track_support = 0;
  };

  if (image_to_camera_index.size() != static_cast<size_t>(track_store.num_images()) ||
      max_pairs == 0)
    return {};

  std::vector<CandidatePair> candidates;
  candidates.reserve(view_graph.num_pairs());
  for (size_t pi = 0; pi < view_graph.num_pairs(); ++pi) {
    const PairGeoInfo& pair = view_graph.pair_at(pi);
    if (pair.image1_index >= static_cast<uint32_t>(track_store.num_images()) ||
        pair.image2_index >= static_cast<uint32_t>(track_store.num_images()))
      continue;
    const int c1 = image_to_camera_index[pair.image1_index];
    const int c2 = image_to_camera_index[pair.image2_index];
    if (c1 < 0 || c2 < 0 || c1 >= static_cast<int>(cameras.size()) ||
        c2 >= static_cast<int>(cameras.size()) ||
        !cameras[static_cast<size_t>(c1)].is_fisheye() ||
        !cameras[static_cast<size_t>(c2)].is_fisheye())
      continue;
    candidates.push_back({static_cast<int>(pair.image1_index),
                          static_cast<int>(pair.image2_index), c1, c2, 0});
  }

  std::map<std::pair<int, int>, size_t> pair_lookup;
  for (size_t i = 0; i < candidates.size(); ++i) {
    pair_lookup[{std::min(candidates[i].image1, candidates[i].image2),
                 std::max(candidates[i].image1, candidates[i].image2)}] = i;
  }

  for (size_t ti = 0; ti < track_store.num_tracks(); ++ti) {
    const int track_id = static_cast<int>(ti);
    if (!track_store.is_track_valid(track_id))
      continue;
    std::vector<std::pair<int, Eigen::Vector2d>> observations;
    for (int obs_id : track_store.track_all_obs_ids_view(track_id)) {
      if (!track_store.is_obs_valid(obs_id))
        continue;
      observations.push_back(
          {static_cast<int>(track_store.obs_image_index(obs_id)),
           Eigen::Vector2d(track_store.obs_u(obs_id), track_store.obs_v(obs_id))});
    }
    for (size_t a = 0; a < observations.size(); ++a) {
      for (size_t b = a + 1; b < observations.size(); ++b) {
        const auto key = std::make_pair(
            std::min(observations[a].first, observations[b].first),
            std::max(observations[a].first, observations[b].first));
        const auto found = pair_lookup.find(key);
        if (found != pair_lookup.end())
          ++candidates[found->second].track_support;
      }
    }
  }

  candidates.erase(std::remove_if(candidates.begin(), candidates.end(),
                                  [](const CandidatePair& pair) {
                                    return pair.track_support == 0;
                                  }),
                   candidates.end());
  std::sort(candidates.begin(), candidates.end(),
            [](const CandidatePair& a, const CandidatePair& b) {
              return a.track_support > b.track_support;
            });
  if (candidates.size() > max_pairs)
    candidates.resize(max_pairs);

  std::vector<IntrinsicsBootstrapPair> result(candidates.size());
  pair_lookup.clear();
  for (size_t i = 0; i < candidates.size(); ++i) {
    result[i].camera1_index = candidates[i].camera1;
    result[i].camera2_index = candidates[i].camera2;
    pair_lookup[{std::min(candidates[i].image1, candidates[i].image2),
                 std::max(candidates[i].image1, candidates[i].image2)}] = i;
  }

  for (size_t ti = 0; ti < track_store.num_tracks(); ++ti) {
    const int track_id = static_cast<int>(ti);
    if (!track_store.is_track_valid(track_id))
      continue;
    std::vector<std::pair<int, Eigen::Vector2d>> observations;
    for (int obs_id : track_store.track_all_obs_ids_view(track_id)) {
      if (!track_store.is_obs_valid(obs_id))
        continue;
      observations.push_back(
          {static_cast<int>(track_store.obs_image_index(obs_id)),
           Eigen::Vector2d(track_store.obs_u(obs_id), track_store.obs_v(obs_id))});
    }
    for (size_t a = 0; a < observations.size(); ++a) {
      for (size_t b = a + 1; b < observations.size(); ++b) {
        const int image_a = observations[a].first;
        const int image_b = observations[b].first;
        const auto key = std::make_pair(std::min(image_a, image_b),
                                        std::max(image_a, image_b));
        const auto found = pair_lookup.find(key);
        if (found == pair_lookup.end())
          continue;
        const CandidatePair& pair = candidates[found->second];
        const auto& p1 = image_a == pair.image1 ? observations[a].second
                                                : observations[b].second;
        const auto& p2 = image_a == pair.image1 ? observations[b].second
                                                : observations[a].second;
        result[found->second].matches.push_back({p1.x(), p1.y(), p2.x(), p2.y()});
      }
    }
  }
  return result;
}

IntrinsicsBootstrapResult bootstrap_pair_intrinsics(
    const std::vector<BootstrapMatch>& matches,
    const camera::Intrinsics& initial_camera1,
    const camera::Intrinsics& initial_camera2,
    const IntrinsicsBootstrapOptions& options) {
  IntrinsicsBootstrapResult result;
  result.camera1 = initial_camera1;
  result.camera2 = initial_camera2;

  if (matches.size() < static_cast<size_t>(std::max(8, options.min_matches))) {
    set_failure(&result, "not enough finite pair matches");
    return result;
  }

  std::vector<BootstrapMatch> finite_matches;
  finite_matches.reserve(matches.size());
  for (const auto& match : matches) {
    if (finite_match(match))
      finite_matches.push_back(match);
  }
  if (finite_matches.size() < static_cast<size_t>(std::max(8, options.min_matches))) {
    set_failure(&result, "not enough finite pair matches");
    return result;
  }

  result.median_displacement_px = median_displacement(finite_matches);
  if (!(result.median_displacement_px >= options.min_pixel_displacement)) {
    set_failure(&result, "pair has insufficient image displacement");
    return result;
  }

  const MatchExtent extent1 = extent_for(finite_matches, true);
  const MatchExtent extent2 = extent_for(finite_matches, false);
  if (!extent1.valid() || !extent2.valid()) {
    set_failure(&result, "match coverage is degenerate");
    return result;
  }

  resolve_principal_point(&result.camera1, extent1);
  resolve_principal_point(&result.camera2, extent2);
  const double scale1 = camera_scale(result.camera1, extent1);
  const double scale2 = camera_scale(result.camera2, extent2);
  const double scale = std::max(scale1, scale2);
  if (!(scale > 1.0) || !std::isfinite(scale)) {
    set_failure(&result, "image scale is unavailable");
    return result;
  }

  const bool fisheye = result.camera1.is_fisheye() || result.camera2.is_fisheye();
  if (result.camera1.is_fisheye() != result.camera2.is_fisheye()) {
    set_failure(&result, "mixed Brown/fisheye pair is not supported by bootstrap");
    return result;
  }

  std::vector<poselib::Point2D> points1;
  std::vector<poselib::Point2D> points2;
  points1.reserve(finite_matches.size());
  points2.reserve(finite_matches.size());
  for (const auto& match : finite_matches) {
    points1.emplace_back(match.u1, match.v1);
    points2.emplace_back(match.u2, match.v2);
  }

  const poselib::RelativePoseOptions pose_options =
      make_relative_options(options, scale);

  if (!fisheye) {
    Eigen::Matrix3d fundamental = Eigen::Matrix3d::Zero();
    std::vector<char> inliers;
    const poselib::RansacStats stats =
        poselib::estimate_fundamental(points1, points2, pose_options, &fundamental, &inliers);
    result.inliers = static_cast<int>(stats.num_inliers);
    result.inlier_ratio =
        static_cast<double>(stats.num_inliers) / static_cast<double>(finite_matches.size());
    if (result.inliers < options.min_matches ||
        result.inlier_ratio < options.min_inlier_ratio) {
      set_failure(&result, "ordinary fundamental matrix is not sufficiently supported");
      return result;
    }

    const bool camera1_focal_missing = focal_is_missing(result.camera1);
    const bool camera2_focal_missing = focal_is_missing(result.camera2);
    const bool camera1_can_update = can_update_intrinsics(result.camera1);
    const bool camera2_can_update = can_update_intrinsics(result.camera2);
    if ((camera1_focal_missing && !camera1_can_update) ||
        (camera2_focal_missing && !camera2_can_update)) {
      set_failure(&result, "user-fixed camera has no valid focal length");
      return result;
    }

    double focal = 0.0;
    if (!camera1_focal_missing)
      focal = 0.5 * (result.camera1.fx + result.camera1.fy);
    if (!camera2_focal_missing) {
      const double focal2 = 0.5 * (result.camera2.fx + result.camera2.fy);
      focal = focal > 0.0 ? 0.5 * (focal + focal2) : focal2;
    }

    const double focal_scale = std::max(
        1.0, std::max(camera_scale(result.camera1, extent1),
                      camera_scale(result.camera2, extent2)));
    const double f_min = options.focal_min_ratio * focal_scale;
    const double f_max = options.focal_max_ratio * focal_scale;
    if (camera1_focal_missing || camera2_focal_missing) {
      if (!(focal > 0.0)) {
        focal = focal_from_fundamental(
            fundamental, 0.5 * (result.camera1.cx + result.camera2.cx),
            0.5 * (result.camera1.cy + result.camera2.cy), f_min, f_max);
        if (!(focal > 0.0) || !std::isfinite(focal)) {
          set_failure(&result, "focal length is not observable from this F");
          return result;
        }
      }
      if (camera1_focal_missing)
        assign_focal_if_missing(&result.camera1, focal);
      if (camera2_focal_missing)
        assign_focal_if_missing(&result.camera2, focal);
    }

    result.ok = result.camera1.is_valid() && result.camera2.is_valid();
    result.observable = result.ok;
    if (!result.ok)
      set_failure(&result, "Brown bootstrap produced invalid intrinsics");
    return result;
  }

  // PoseLib's radial-F uses a division camera centred at (0, 0).  Subtract
  // the current/provisional principal point before estimation.  This remains
  // an uncalibrated geometric initializer; it is not used as the final
  // fisheye reprojection model.
  std::vector<poselib::Point2D> centred1;
  std::vector<poselib::Point2D> centred2;
  centred1.reserve(points1.size());
  centred2.reserve(points2.size());
  for (size_t i = 0; i < points1.size(); ++i) {
    centred1.emplace_back(points1[i].x() - result.camera1.cx,
                          points1[i].y() - result.camera1.cy);
    centred2.emplace_back(points2[i].x() - result.camera2.cx,
                          points2[i].y() - result.camera2.cy);
  }

  std::vector<double> radial_initial;
  poselib::ProjectiveImagePair radial_model;
  std::vector<char> inliers;
  const poselib::RansacStats stats = poselib::estimate_shared_rd_fundamental(
      centred1, centred2, radial_initial, pose_options, &radial_model, &inliers);
  result.used_radial_f = true;
  result.inliers = static_cast<int>(stats.num_inliers);
  result.inlier_ratio =
      static_cast<double>(stats.num_inliers) / static_cast<double>(finite_matches.size());
  if (result.inliers < options.min_matches ||
      result.inlier_ratio < options.min_inlier_ratio) {
    set_failure(&result, "shared radial-F is not sufficiently supported");
    return result;
  }

  const bool camera1_can_update = can_update_imported_defaults(result.camera1);
  const bool camera2_can_update = can_update_imported_defaults(result.camera2);
  const bool camera1_focal_missing = focal_is_missing(result.camera1);
  const bool camera2_focal_missing = focal_is_missing(result.camera2);
  const bool focal_was_missing = camera1_focal_missing || camera2_focal_missing;
  if ((camera1_focal_missing && !camera1_can_update) ||
      (camera2_focal_missing && !camera2_can_update)) {
    set_failure(&result, "user-fixed fisheye camera has no valid focal length");
    return result;
  }

  // A single radial-F constraint cannot independently observe fisheye focal
  // length and k1.  We still create a deliberately conservative provisional
  // seed (the small-angle k1=0 gauge), but mark it non-observable so a strict
  // SfM caller can reject it rather than silently claiming calibration.
  double focal = 0.0;
  if (!camera1_focal_missing)
    focal = 0.5 * (result.camera1.fx + result.camera1.fy);
  if (!camera2_focal_missing) {
    const double focal2 = 0.5 * (result.camera2.fx + result.camera2.fy);
    focal = focal > 0.0 ? 0.5 * (focal + focal2) : focal2;
  }
  if (!(focal > 0.0)) {
    const double prior_scale = std::max(
        1.0, std::max(camera_scale(result.camera1, extent1),
                      camera_scale(result.camera2, extent2)));
    focal = 0.7 * prior_scale;
  }

  if (camera1_focal_missing)
    assign_focal_if_missing(&result.camera1, focal);
  if (camera2_focal_missing)
    assign_focal_if_missing(&result.camera2, focal);

  const double radial_px = radial_model.camera1.params.size() > 4
                               ? radial_model.camera1.params[4]
                               : std::numeric_limits<double>::quiet_NaN();
  const double f_for_conversion =
      std::max(1.0, 0.5 * (result.camera1.fx + result.camera2.fx));
  if (std::isfinite(radial_px) && std::abs(radial_px) > kEpsilon &&
      camera1_can_update && camera2_can_update) {
    // PoseLib's division model projects r_u to r_d ~= r_u + lambda*r_u^3.
    // OpenCV fisheye gives r_d ~= r_u + (k1 - 1/3)*r_u^3, so
    // k1 ~= 1/3 + lambda*f^2. Higher-order terms remain for pixel-domain BA.
    const double lambda_normalized = radial_px * f_for_conversion * f_for_conversion;
    const double k1 = valid_fisheye_k1_seed(
        result.camera1, 1.0 / 3.0 + lambda_normalized,
        options.max_fisheye_k1);
    if (can_update_intrinsics(result.camera1)) {
      result.camera1.k1 = k1;
    }
    if (can_update_intrinsics(result.camera2)) {
      result.camera2.k1 = valid_fisheye_k1_seed(
          result.camera2, 1.0 / 3.0 + lambda_normalized,
          options.max_fisheye_k1);
    }
  }

  result.ok = result.camera1.is_valid() && result.camera2.is_valid();
  result.observable = result.ok && !focal_was_missing;
  if (result.ok) {
    if (!result.observable) {
      result.failure_reason =
          "provisional fisheye focal/k1 seed: focal and k1 are jointly unobservable from one radial-F";
    }
  } else {
    set_failure(&result, "fisheye radial-F produced invalid intrinsics");
  }
  return result;
}

MultiCameraIntrinsicsBootstrapResult bootstrap_fisheye_intrinsics_graph(
    const std::vector<IntrinsicsBootstrapPair>& pairs,
    const std::vector<camera::Intrinsics>& initial_cameras,
    const IntrinsicsBootstrapOptions& options) {
  MultiCameraIntrinsicsBootstrapResult result;
  result.cameras = initial_cameras;
  result.camera_pair_support.assign(initial_cameras.size(), 0);
  if (initial_cameras.empty()) {
    result.failure_reason = "camera list is empty";
    return result;
  }

  std::vector<camera::Intrinsics> cameras = initial_cameras;
  std::vector<MatchExtent> extents(cameras.size());
  for (size_t i = 0; i < cameras.size(); ++i) {
    if (!cameras[i].is_fisheye())
      continue;
    // Image dimensions, when present, define a stable optical-centre prior.
    if (can_update_intrinsics(cameras[i]) && cameras[i].has_image_size() &&
        std::abs(cameras[i].cx) <= kEpsilon && std::abs(cameras[i].cy) <= kEpsilon) {
      cameras[i].cx = 0.5 * cameras[i].width;
      cameras[i].cy = 0.5 * cameras[i].height;
    }
  }

  // Infer missing optical centres from the union of all pair observations
  // belonging to each camera, before estimating any edge radial model.
  for (const auto& pair : pairs) {
    if (pair.camera1_index < 0 || pair.camera2_index < 0 ||
        pair.camera1_index >= static_cast<int>(cameras.size()) ||
        pair.camera2_index >= static_cast<int>(cameras.size()))
      continue;
    for (const auto& match : pair.matches) {
      if (!finite_match(match))
        continue;
      auto& e1 = extents[static_cast<size_t>(pair.camera1_index)];
      e1.min_u = std::min(e1.min_u, match.u1);
      e1.max_u = std::max(e1.max_u, match.u1);
      e1.min_v = std::min(e1.min_v, match.v1);
      e1.max_v = std::max(e1.max_v, match.v1);
      auto& e2 = extents[static_cast<size_t>(pair.camera2_index)];
      e2.min_u = std::min(e2.min_u, match.u2);
      e2.max_u = std::max(e2.max_u, match.u2);
      e2.min_v = std::min(e2.min_v, match.v2);
      e2.max_v = std::max(e2.max_v, match.v2);
    }
  }
  for (size_t i = 0; i < cameras.size(); ++i) {
    if (cameras[i].is_fisheye())
      resolve_principal_point(&cameras[i], extents[i]);
  }

  std::vector<RadialPairEstimate> edge_estimates;
  const size_t pair_limit = static_cast<size_t>(std::max(1, options.max_network_pairs));
  for (const auto& pair : pairs) {
    if (edge_estimates.size() >= pair_limit)
      break;
    if (pair.camera1_index < 0 || pair.camera2_index < 0 ||
        pair.camera1_index >= static_cast<int>(cameras.size()) ||
        pair.camera2_index >= static_cast<int>(cameras.size()))
      continue;
    const auto& K1 = cameras[static_cast<size_t>(pair.camera1_index)];
    const auto& K2 = cameras[static_cast<size_t>(pair.camera2_index)];
    if (!K1.is_fisheye() || !K2.is_fisheye())
      continue;
    if (pair.matches.size() < static_cast<size_t>(std::max(10, options.min_matches)))
      continue;

    std::vector<BootstrapMatch> matches;
    matches.reserve(pair.matches.size());
    for (const auto& m : pair.matches) {
      if (finite_match(m))
        matches.push_back(m);
    }
    if (matches.size() < static_cast<size_t>(std::max(10, options.min_matches)))
      continue;
    const MatchExtent extent1 = extent_for(matches, true);
    const MatchExtent extent2 = extent_for(matches, false);
    if (!extent1.valid() || !extent2.valid())
      continue;

    const double scale1 = camera_scale(K1, extent1);
    const double scale2 = camera_scale(K2, extent2);
    const double scale = std::max(scale1, scale2);
    if (!(scale > 1.0) || !std::isfinite(scale))
      continue;

    std::vector<poselib::Point2D> x1, x2;
    x1.reserve(matches.size());
    x2.reserve(matches.size());
    for (const auto& m : matches) {
      x1.emplace_back(m.u1 - K1.cx, m.v1 - K1.cy);
      x2.emplace_back(m.u2 - K2.cx, m.v2 - K2.cy);
    }
    const auto pose_options = make_relative_options(options, scale);
    std::vector<double> initial_radial;
    poselib::ProjectiveImagePair radial_model;
    std::vector<char> inlier_mask;
    const poselib::RansacStats stats = poselib::estimate_rd_fundamental(
        x1, x2, initial_radial, pose_options, &radial_model, &inlier_mask);
    const int n_inliers = static_cast<int>(stats.num_inliers);
    const double inlier_ratio = static_cast<double>(n_inliers) /
                                static_cast<double>(matches.size());
    if (n_inliers < options.min_matches || inlier_ratio < options.min_inlier_ratio ||
        !radial_model.F.allFinite() || radial_model.camera1.params.size() <= 4 ||
        radial_model.camera2.params.size() <= 4)
      continue;

    RadialPairEstimate estimate;
    estimate.camera1 = pair.camera1_index;
    estimate.camera2 = pair.camera2_index;
    estimate.F = radial_model.F;
    estimate.lambda1 = radial_model.camera1.params[4];
    estimate.lambda2 = radial_model.camera2.params[4];
    estimate.inliers = n_inliers;
    estimate.inlier_ratio = inlier_ratio;
    if (!std::isfinite(estimate.lambda1) || !std::isfinite(estimate.lambda2))
      continue;
    edge_estimates.push_back(estimate);
    ++result.camera_pair_support[static_cast<size_t>(estimate.camera1)];
    if (estimate.camera2 != estimate.camera1)
      ++result.camera_pair_support[static_cast<size_t>(estimate.camera2)];
  }

  result.accepted_pairs = static_cast<int>(edge_estimates.size());
  if (edge_estimates.empty()) {
    result.failure_reason = "no valid per-pair radial fundamental matrices";
    return result;
  }

  // A focal constraint contributes one scalar equation per edge.  Reject
  // underconstrained components before optimizing instead of returning a
  // plausible-looking focal value from a boundary or arbitrary seed.
  const int n_cameras = static_cast<int>(cameras.size());
  std::vector<int> parent(static_cast<size_t>(n_cameras));
  std::iota(parent.begin(), parent.end(), 0);
  auto root = [&](int n) {
    int r = n;
    while (parent[static_cast<size_t>(r)] != r)
      r = parent[static_cast<size_t>(r)];
    while (parent[static_cast<size_t>(n)] != n) {
      const int next = parent[static_cast<size_t>(n)];
      parent[static_cast<size_t>(n)] = r;
      n = next;
    }
    return r;
  };
  for (const auto& edge : edge_estimates) {
    const int r1 = root(edge.camera1);
    const int r2 = root(edge.camera2);
    parent[static_cast<size_t>(r1)] = r2;
  }
  std::vector<int> component_unknowns(static_cast<size_t>(n_cameras), 0);
  std::vector<int> component_edges(static_cast<size_t>(n_cameras), 0);
  std::vector<bool> focal_missing(cameras.size(), false);
  for (int i = 0; i < n_cameras; ++i) {
    auto& camera = cameras[static_cast<size_t>(i)];
    if (!camera.is_fisheye())
      continue;
    if (camera.fx > 0.0 && !(camera.fy > 0.0))
      camera.fy = camera.fx;
    else if (camera.fy > 0.0 && !(camera.fx > 0.0))
      camera.fx = camera.fy;
    const int r = root(i);
    focal_missing[static_cast<size_t>(i)] = focal_is_missing(camera);
    if (focal_missing[static_cast<size_t>(i)]) {
      ++component_unknowns[static_cast<size_t>(r)];
      if (!can_update_imported_defaults(cameras[static_cast<size_t>(i)])) {
        result.failure_reason = "a user-fixed fisheye camera has no focal length";
        return result;
      }
    }
  }
  for (const auto& edge : edge_estimates)
    ++component_edges[static_cast<size_t>(root(edge.camera1))];
  for (int i = 0; i < n_cameras; ++i) {
    if (component_unknowns[static_cast<size_t>(i)] == 0)
      continue;
    const int required_edges = component_unknowns[static_cast<size_t>(i)];
    if (component_edges[static_cast<size_t>(i)] < required_edges) {
      result.failure_reason =
          "fisheye focal graph is underconstrained; add overlapping image pairs or a focal prior";
      return result;
    }
  }

  auto focal_scale_for = [&](size_t i) {
    if (cameras[i].has_image_size())
      return static_cast<double>(std::max(cameras[i].width, cameras[i].height));
    if (extents[i].valid())
      return extents[i].max_dim();
    return std::max(1.0, std::max(std::abs(cameras[i].cx),
                                  std::abs(cameras[i].cy)) * 2.0);
  };

  // Initialize unresolved focals at a conservative field-of-view prior.
  for (size_t i = 0; i < cameras.size(); ++i) {
    if (!cameras[i].is_fisheye() || !focal_missing[i])
      continue;
    const double scale = focal_scale_for(i);
    cameras[i].fx = 0.7 * scale;
    cameras[i].fy = cameras[i].fx;
  }

  // Coordinate descent in log focal space minimizes the essential singular
  // value condition over all pairwise F matrices at once.  Camera parameters
  // are shared by every incident edge, unlike independent pair bootstraps.
  for (int iter = 0; iter < 12; ++iter) {
    for (size_t i = 0; i < cameras.size(); ++i) {
      if (!cameras[i].is_fisheye() || !focal_missing[i])
        continue;
      const double scale = focal_scale_for(i);
      minimize_camera_focal(static_cast<int>(i), edge_estimates, &cameras,
                            options.focal_min_ratio * scale,
                            options.focal_max_ratio * scale);
    }
  }

  std::vector<int> unknown_focal_indices;
  for (size_t i = 0; i < cameras.size(); ++i) {
    if (cameras[i].is_fisheye() && focal_missing[i])
      unknown_focal_indices.push_back(static_cast<int>(i));
  }
  if (!unknown_focal_indices.empty()) {
    if (edge_estimates.size() < unknown_focal_indices.size()) {
      result.failure_reason = "fisheye focal graph has too few independent constraints";
      return result;
    }
    Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(
        static_cast<Eigen::Index>(edge_estimates.size()),
        static_cast<Eigen::Index>(unknown_focal_indices.size()));
    constexpr double kLogFocalStep = 1e-4;
    for (size_t col = 0; col < unknown_focal_indices.size(); ++col) {
      const int camera_index = unknown_focal_indices[col];
      auto& K = cameras[static_cast<size_t>(camera_index)];
      const double original_fx = K.fx;
      const double original_fy = K.fy;
      const double ratio = original_fy / original_fx;
      K.fx = original_fx * std::exp(kLogFocalStep);
      K.fy = K.fx * ratio;
      std::vector<double> residual_plus(edge_estimates.size(), 0.0);
      for (size_t row = 0; row < edge_estimates.size(); ++row) {
        const auto& edge = edge_estimates[row];
        if (edge.camera1 != camera_index && edge.camera2 != camera_index)
          continue;
        const auto& c1 = cameras[static_cast<size_t>(edge.camera1)];
        const auto& c2 = cameras[static_cast<size_t>(edge.camera2)];
        residual_plus[row] = signed_essential_focal_residual(
            edge.F, c1.fx, c1.fy, c2.fx, c2.fy);
      }
      K.fx = original_fx * std::exp(-kLogFocalStep);
      K.fy = K.fx * ratio;
      for (size_t row = 0; row < edge_estimates.size(); ++row) {
        const auto& edge = edge_estimates[row];
        if (edge.camera1 != camera_index && edge.camera2 != camera_index)
          continue;
        const auto& c1 = cameras[static_cast<size_t>(edge.camera1)];
        const auto& c2 = cameras[static_cast<size_t>(edge.camera2)];
        const double residual_minus = signed_essential_focal_residual(
            edge.F, c1.fx, c1.fy, c2.fx, c2.fy);
        jacobian(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
            (residual_plus[row] - residual_minus) / (2.0 * kLogFocalStep);
      }
      K.fx = original_fx;
      K.fy = original_fy;
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian);
    const auto singular_values = svd.singularValues();
    if (singular_values.size() < static_cast<Eigen::Index>(unknown_focal_indices.size()) ||
        !singular_values.allFinite() || singular_values[0] <= 1e-12 ||
        singular_values[singular_values.size() - 1] <= singular_values[0] * 1e-6) {
      result.failure_reason =
          "fisheye focal constraints are rank deficient; add viewpoint diversity or focal priors";
      return result;
    }
  }

  const double graph_cost = focal_graph_cost(edge_estimates, cameras);
  const double focal_residual = std::sqrt(graph_cost);
  if (!std::isfinite(focal_residual) ||
      focal_residual > options.max_network_focal_residual) {
    result.failure_reason = "joint fisheye focal estimate has a high essential-matrix residual";
    return result;
  }
  for (size_t i = 0; i < cameras.size(); ++i) {
    if (!cameras[i].is_fisheye() || !focal_missing[i])
      continue;
    const double scale = focal_scale_for(i);
    if (cameras[i].fx <= options.focal_min_ratio * scale * 1.02 ||
        cameras[i].fx >= options.focal_max_ratio * scale * 0.98) {
      result.failure_reason = "joint fisheye focal estimate reached its search boundary";
      return result;
    }
  }

  // Each edge estimates a separate division coefficient for each endpoint.
  // Pool the measurements by physical camera, then convert the robust median
  // to an OpenCV fisheye k1 seed at that camera's recovered focal length.
  std::vector<std::vector<std::pair<double, double>>> lambdas(cameras.size());
  for (const auto& edge : edge_estimates) {
    const double weight = static_cast<double>(std::max(1, edge.inliers));
    lambdas[static_cast<size_t>(edge.camera1)].push_back({edge.lambda1, weight});
    lambdas[static_cast<size_t>(edge.camera2)].push_back({edge.lambda2, weight});
  }
  for (size_t i = 0; i < cameras.size(); ++i) {
    auto& K = cameras[i];
    if (!K.is_fisheye())
      continue;
    const bool may_seed_distortion = can_update_imported_defaults(K);
    if (may_seed_distortion && !K.has_distortion() && lambdas[i].size() >= 1) {
      const double lambda_px = weighted_median_finite(lambdas[i]);
      // Match the third-order radial terms after pixel/focal scaling:
      // division r_d ~= r_u + lambda*r_u^3, fisheye
      // r_d ~= r_u + (k1 - 1/3)*r_u^3.
      const double lambda_normalized = lambda_px * K.fx * K.fx;
      if (std::isfinite(lambda_normalized)) {
        K.k1 = valid_fisheye_k1_seed(
            K, 1.0 / 3.0 + lambda_normalized,
            options.max_fisheye_k1);
        K.k2 = 0.0;
        K.k3 = 0.0;
        K.k4 = 0.0;
        K.source = camera::IntrinsicsSource::kEstimated;
      }
    }
    if (focal_missing[i])
      K.source = camera::IntrinsicsSource::kEstimated;
    if (!K.is_valid() || !camera::is_valid_fisheye_domain(K)) {
      result.failure_reason = "joint fisheye bootstrap produced invalid camera intrinsics";
      return result;
    }
  }

  result.cameras = std::move(cameras);
  result.ok = true;
  result.observable = true;
  return result;
}

}  // namespace sfm
}  // namespace insight
