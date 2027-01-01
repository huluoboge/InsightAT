/**
 * @file  incremental_sfm_pipeline.cpp
 * @brief Initial pair loop and (later) full incremental SfM pipeline.
 */

#include "incremental_sfm_pipeline.h"
#include "fisheye_final_refinement.h"
#include <bitset>
#include <filesystem>
#include "ba_snapshot.h"

#include "../../io/geopack_index.h"
#include "../../io/idc_reader.h"
#include "../../io/track_store_idc.h"
#include "../camera/camera_utils.h"
#include "../camera/equirectangular_camera.h"
#include "../geometry/gpu_geo_ransac.h"
#include "bundle_adjustment_analytic.h"
#include "calibrated_fisheye_geometry.h"
#include "cuda/ba_outlier_filter.h"
#include "intrinsics_bootstrap.h"
#include "observation_depth.h"
#include "direct_match_support.h"
#include "resection.h"
#include "scene_normalization.h"
#include "verified_matches.h"
#include "sfm_ba_input.h"
#include "sfm_cpu_postprocess.h"
#include "track_mode.h"
#include "incremental_track_strategy.h"
#include "prebuilt_track_strategy.h"
#include "track_store.h"
#include "track_strategy.h"
#include "two_view_reconstruction.h"
#include "view_graph.h"
#include "view_graph_loader.h"
#include "visibility_pyramid.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/QR>
#include "poselib_camera.h"
#include <PoseLib/robust.h>
#include <PoseLib/robust/ransac.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <glog/logging.h>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <numeric>
#include <omp.h>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace insight {
namespace sfm {

// ─────────────────────────────────────────────────────────────────────────────
// IntrinsicsSchedule implementation
// ─────────────────────────────────────────────────────────────────────────────

uint32_t IntrinsicsSchedule::fix_mask_for(int n_registered) const {
  using M = FixIntrinsicsMask;
  // Phase 0: too few images — freeze everything
  if (n_registered < phase1_min_images)
    return static_cast<uint32_t>(M::kFixIntrAll);
  // Phase 1 [phase1_min, phase2_min): fx + k1; fix sigma, principal point, k2+, tangential
  if (n_registered < phase2_min_images)
    return static_cast<uint32_t>(M::kFixIntrSigma | M::kFixIntrCx | M::kFixIntrCy | M::kFixIntrK2 |
                                 M::kFixIntrK3 | M::kFixIntrP1 | M::kFixIntrP2 | M::kFixIntrK4);
  // Phase 2 [phase2_min, phase3_min): fx + k1 + k2
  if (n_registered < phase3_min_images)
    return static_cast<uint32_t>(M::kFixIntrSigma | M::kFixIntrCx | M::kFixIntrCy | M::kFixIntrK3 |
                                 M::kFixIntrP1 | M::kFixIntrP2 | M::kFixIntrK4);
  // Phase 3 [phase3_min, phase4_min): unlock only the third radial term.
  // k4 is the weakest fisheye coefficient and is intentionally delayed until
  // the camera has broad multi-view/edge support.
  if (n_registered < phase4_min_images)
    return static_cast<uint32_t>(M::kFixIntrSigma | M::kFixIntrCx | M::kFixIntrCy | M::kFixIntrP1 |
                                 M::kFixIntrP2 | M::kFixIntrK4);
  // Phase 4: all model-active intrinsics are eligible; BA adds the inactive
  // model mask and user-fixed mask internally.
  return 0u;
}

std::vector<uint32_t>
IntrinsicsSchedule::fix_masks_per_camera(const std::vector<bool>& registered,
                                         const std::vector<int>& image_to_camera_index,
                                         int n_cameras) const {
  if (n_cameras <= 0)
    return {};
  std::vector<uint32_t> masks(static_cast<size_t>(n_cameras));
  std::vector<int> cam_registered_count(static_cast<size_t>(n_cameras), 0);
  for (int i = 0; i < static_cast<int>(registered.size()); ++i) {
    if (registered[i]) {
      int cam_idx = image_to_camera_index[i];
      if (cam_idx >= 0 && cam_idx < n_cameras) {
        cam_registered_count[static_cast<size_t>(cam_idx)]++;
      }
    }
  }
  for (int c = 0; c < n_cameras; ++c) {
    masks[static_cast<size_t>(c)] = fix_mask_for(cam_registered_count[static_cast<size_t>(c)]);
  }
  return masks;
}

namespace {

constexpr int kObsMinTrain = 20;
constexpr int kObsMinHoldout = 8;
constexpr double kObsHoldoutRmseCx = 4.0;
constexpr double kObsHoldoutRmseHigh = 3.0;
constexpr double kObsEdgeFraction = 0.12;
constexpr double kObsMaxCorr = 0.92;

struct ObsSample {
  int image = 0;
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  double u = 0.0;
  double v = 0.0;
  double radius = 0.0;
  double theta = 0.0;
};

bool project_sample(const camera::Intrinsics& K, const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                    const Eigen::Vector3d& X, Eigen::Vector2d* uv) {
  return camera::project_camera_point(K, R * (X - C), uv) && uv->allFinite();
}

camera::Intrinsics perturb_intrinsics(const camera::Intrinsics& K, int index, double delta) {
  camera::Intrinsics out = K;
  switch (index) {
  case camera::kFx:
    out.fx += delta;
    out.fy = K.fy / std::max(K.fx, 1e-12) * out.fx;
    break;
  case camera::kSigma: {
    const double sigma = K.fx != 0.0 ? K.fy / K.fx : 1.0;
    out.fy = (sigma + delta) * out.fx;
    break;
  }
  case camera::kCx:
    out.cx += delta;
    break;
  case camera::kCy:
    out.cy += delta;
    break;
  case camera::kK1:
    out.k1 += delta;
    break;
  case camera::kK2:
    out.k2 += delta;
    break;
  case camera::kK3:
    out.k3 += delta;
    break;
  case camera::kK4:
    out.k4 += delta;
    break;
  default:
    break;
  }
  return out;
}

double fd_step(int index) {
  if (index == camera::kFx || index == camera::kCx || index == camera::kCy)
    return 0.5;
  if (index == camera::kSigma)
    return 1e-3;
  if (index == camera::kK4)
    return 1e-4;
  return 1e-3;
}

bool sample_jacobian(const camera::Intrinsics& K, const Eigen::Matrix3d& R,
                     const Eigen::Vector3d& C, const ObsSample& sample, int index,
                     Eigen::Vector2d* jac) {
  Eigen::Vector2d uv0, uvp, uvm;
  if (!project_sample(K, R, C, sample.xyz, &uv0))
    return false;
  const double step = fd_step(index);
  if (!project_sample(perturb_intrinsics(K, index, step), R, C, sample.xyz, &uvp) ||
      !project_sample(perturb_intrinsics(K, index, -step), R, C, sample.xyz, &uvm))
    return false;
  *jac = (uvp - uvm) / (2.0 * step);
  return jac->allFinite();
}

double column_corr(const std::vector<Eigen::Vector2d>& a, const std::vector<Eigen::Vector2d>& b) {
  if (a.size() != b.size() || a.empty())
    return 1.0;
  double dot = 0.0, na = 0.0, nb = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    dot += a[i].dot(b[i]);
    na += a[i].squaredNorm();
    nb += b[i].squaredNorm();
  }
  if (na < 1e-16 || nb < 1e-16)
    return 1.0;
  return std::abs(dot) / std::sqrt(na * nb);
}

double residual_information(const std::vector<Eigen::Vector2d>& j_param,
                            const std::vector<Eigen::Vector2d>* jfx,
                            const std::vector<Eigen::Vector2d>* jk1,
                            const std::vector<Eigen::Vector2d>* jk2) {
  const int n = static_cast<int>(j_param.size());
  if (n <= 0)
    return 0.0;
  Eigen::VectorXd col(2 * n);
  for (int i = 0; i < n; ++i) {
    col(2 * i) = j_param[static_cast<size_t>(i)].x();
    col(2 * i + 1) = j_param[static_cast<size_t>(i)].y();
  }
  if (jfx && jk1 && jk2 && jfx->size() == j_param.size() && jk1->size() == j_param.size() &&
      jk2->size() == j_param.size()) {
    Eigen::MatrixXd basis(2 * n, 3);
    for (int i = 0; i < n; ++i) {
      basis(2 * i, 0) = (*jfx)[static_cast<size_t>(i)].x();
      basis(2 * i + 1, 0) = (*jfx)[static_cast<size_t>(i)].y();
      basis(2 * i, 1) = (*jk1)[static_cast<size_t>(i)].x();
      basis(2 * i + 1, 1) = (*jk1)[static_cast<size_t>(i)].y();
      basis(2 * i, 2) = (*jk2)[static_cast<size_t>(i)].x();
      basis(2 * i + 1, 2) = (*jk2)[static_cast<size_t>(i)].y();
    }
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(basis);
    col -= basis * qr.solve(col);
  }
  return col.squaredNorm() / static_cast<double>(n);
}

double info_threshold(int index) {
  if (index == camera::kCx || index == camera::kCy)
    return 0.02;
  if (index == camera::kSigma)
    return 0.5;
  if (index == camera::kK3)
    return 5.0;
  return 20.0;
}

uint32_t mask_bit(int index) { return 1u << static_cast<uint32_t>(index); }

bool parameter_observable(int index, const camera::Intrinsics& K,
                          const std::vector<ObsSample>& train,
                          const std::vector<ObsSample>& holdout,
                          const std::vector<Eigen::Matrix3d>& poses_R,
                          const std::vector<Eigen::Vector3d>& poses_C, double holdout_rmse,
                          double edge_fraction) {
  if (static_cast<int>(train.size()) < kObsMinTrain ||
      static_cast<int>(holdout.size()) < kObsMinHoldout)
    return false;
  const double rmse_limit =
      (index == camera::kK3 || index == camera::kK4) ? kObsHoldoutRmseHigh : kObsHoldoutRmseCx;
  if (!(holdout_rmse <= rmse_limit))
    return false;
  if ((index == camera::kK3 || index == camera::kK4) && edge_fraction < kObsEdgeFraction)
    return false;

  auto collect = [&](const std::vector<ObsSample>& samples, std::vector<Eigen::Vector2d>* jp,
                     std::vector<Eigen::Vector2d>* jfx, std::vector<Eigen::Vector2d>* jk1,
                     std::vector<Eigen::Vector2d>* jk2) {
    jp->clear();
    if (jfx) {
      jfx->clear();
      jk1->clear();
      jk2->clear();
    }
    for (const ObsSample& sample : samples) {
      if (sample.image < 0 || sample.image >= static_cast<int>(poses_R.size()))
        continue;
      Eigen::Vector2d jac;
      if (!sample_jacobian(K, poses_R[static_cast<size_t>(sample.image)],
                           poses_C[static_cast<size_t>(sample.image)], sample, index, &jac))
        continue;
      jp->push_back(jac);
      if (jfx) {
        Eigen::Vector2d fx, k1, k2;
        if (sample_jacobian(K, poses_R[static_cast<size_t>(sample.image)],
                            poses_C[static_cast<size_t>(sample.image)], sample, camera::kFx, &fx) &&
            sample_jacobian(K, poses_R[static_cast<size_t>(sample.image)],
                            poses_C[static_cast<size_t>(sample.image)], sample, camera::kK1, &k1) &&
            sample_jacobian(K, poses_R[static_cast<size_t>(sample.image)],
                            poses_C[static_cast<size_t>(sample.image)], sample, camera::kK2, &k2)) {
          jfx->push_back(fx);
          jk1->push_back(k1);
          jk2->push_back(k2);
        }
      }
    }
  };

  std::vector<Eigen::Vector2d> train_j, train_fx, train_k1, train_k2, hold_j, hold_fx, hold_k1,
      hold_k2;
  collect(train, &train_j, &train_fx, &train_k1, &train_k2);
  collect(holdout, &hold_j, &hold_fx, &hold_k1, &hold_k2);
  if (static_cast<int>(train_j.size()) < kObsMinTrain ||
      static_cast<int>(hold_j.size()) < kObsMinHoldout)
    return false;
  if (residual_information(train_j, &train_fx, &train_k1, &train_k2) < info_threshold(index) ||
      residual_information(hold_j, &hold_fx, &hold_k1, &hold_k2) < 0.25 * info_threshold(index))
    return false;
  if (train_fx.size() == train_j.size() && (column_corr(train_j, train_fx) > kObsMaxCorr ||
                                            column_corr(train_j, train_k1) > kObsMaxCorr ||
                                            column_corr(train_j, train_k2) > kObsMaxCorr))
    return false;
  return true;
}

uint32_t apply_observability_gate(uint32_t candidate, const camera::Intrinsics& K, int cam_idx,
                                  const std::vector<bool>& registered,
                                  const std::vector<int>& image_to_camera_index,
                                  const TrackStore& store,
                                  const std::vector<Eigen::Matrix3d>& poses_R,
                                  const std::vector<Eigen::Vector3d>& poses_C) {
  const int gated[] = {camera::kSigma, camera::kCx, camera::kCy, camera::kK3, camera::kK4};
  bool any_candidate = false;
  for (int index : gated) {
    if ((candidate & mask_bit(index)) == 0)
      any_candidate = true;
  }
  if (!any_candidate)
    return candidate;

  std::vector<ObsSample> samples;
  const int n_tracks = static_cast<int>(store.num_tracks());
  for (int track_id = 0; track_id < n_tracks; ++track_id) {
    if (!store.is_track_valid(track_id) || !store.track_has_triangulated_xyz(track_id))
      continue;
    float x = 0.f, y = 0.f, z = 0.f;
    store.get_track_xyz(track_id, &x, &y, &z);
    const Eigen::Vector3d xyz(x, y, z);
    const auto& obs_ids = store.track_all_obs_ids_view(track_id);
    for (int obs_id : obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int image = static_cast<int>(store.obs_image_index(obs_id));
      if (image < 0 || image >= static_cast<int>(registered.size()) || !registered[image])
        continue;
      if (image >= static_cast<int>(image_to_camera_index.size()) ||
          image_to_camera_index[static_cast<size_t>(image)] != cam_idx)
        continue;
      if (image >= static_cast<int>(poses_R.size()) || image >= static_cast<int>(poses_C.size()))
        continue;
      ObsSample sample;
      sample.image = image;
      sample.xyz = xyz;
      sample.u = store.obs_u(obs_id);
      sample.v = store.obs_v(obs_id);
      sample.radius = std::hypot(sample.u - K.cx, sample.v - K.cy);
      const Eigen::Vector3d pc =
          poses_R[static_cast<size_t>(image)] * (xyz - poses_C[static_cast<size_t>(image)]);
      sample.theta = std::atan2(std::hypot(pc.x(), pc.y()), pc.z());
      samples.push_back(sample);
    }
  }

  std::vector<ObsSample> train, holdout;
  for (size_t i = 0; i < samples.size(); ++i) {
    if ((i % 2u) == 0u)
      train.push_back(samples[i]);
    else
      holdout.push_back(samples[i]);
  }

  double holdout_sse = 0.0;
  int holdout_n = 0;
  for (const ObsSample& sample : holdout) {
    Eigen::Vector2d uv;
    if (!project_sample(K, poses_R[static_cast<size_t>(sample.image)],
                        poses_C[static_cast<size_t>(sample.image)], sample.xyz, &uv))
      continue;
    holdout_sse +=
        (uv.x() - sample.u) * (uv.x() - sample.u) + (uv.y() - sample.v) * (uv.y() - sample.v);
    ++holdout_n;
  }
  const double holdout_rmse = holdout_n > 0
                                  ? std::sqrt(holdout_sse / static_cast<double>(holdout_n))
                                  : std::numeric_limits<double>::infinity();

  double max_radius = 1.0;
  for (const ObsSample& sample : samples)
    max_radius = std::max(max_radius, sample.radius);
  int edge_n = 0;
  for (const ObsSample& sample : samples) {
    const double theta_max = camera::fisheye_effective_theta_max(K);
    const bool edge =
        K.is_fisheye() ? sample.theta >= 0.6 * theta_max : sample.radius >= 0.55 * max_radius;
    if (edge)
      ++edge_n;
  }
  const double edge_fraction =
      samples.empty() ? 0.0 : static_cast<double>(edge_n) / static_cast<double>(samples.size());

  uint32_t mask = candidate;
  for (int index : gated) {
    if ((candidate & mask_bit(index)) != 0)
      continue;
    if (!parameter_observable(index, K, train, holdout, poses_R, poses_C, holdout_rmse,
                              edge_fraction))
      mask |= mask_bit(index);
  }
  return mask;
}

} // namespace

std::vector<uint32_t> IntrinsicsSchedule::fix_masks_per_camera(
    const std::vector<bool>& registered, const std::vector<int>& image_to_camera_index,
    int n_cameras, const TrackStore& store, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C) const {
  std::vector<uint32_t> masks = fix_masks_per_camera(registered, image_to_camera_index, n_cameras);
  if (n_cameras <= 0 || cameras.size() < static_cast<size_t>(n_cameras))
    return masks;
  for (int c = 0; c < n_cameras; ++c) {
    masks[static_cast<size_t>(c)] =
        apply_observability_gate(masks[static_cast<size_t>(c)], cameras[static_cast<size_t>(c)], c,
                                 registered, image_to_camera_index, store, poses_R, poses_C);
  }
  return masks;
}

namespace {

// Measure calibration changes in pixels on fixed rays, including near the edge
// of the image. Focal length and distortion coefficients can compensate for
// each other, so separate coefficient thresholds can be misleading.
double max_intrinsics_projection_shift(const camera::Intrinsics& before,
                                       const camera::Intrinsics& after) {
  if (!(before.fx > 0.0 && before.fy > 0.0 && after.fx > 0.0 && after.fy > 0.0))
    return std::numeric_limits<double>::infinity();
  const double edge_x = 0.45 * (before.width > 0 ? before.width : 2 * before.cx) / before.fx;
  const double edge_y = 0.45 * (before.height > 0 ? before.height : 2 * before.cy) / before.fy;
  double max_shift = 0.0;
  for (double y : {-edge_y, 0.0, edge_y}) {
    for (double x : {-edge_x, 0.0, edge_x}) {
      double ax, ay, bx, by;
      camera::apply_distortion(x, y, before, &ax, &ay);
      camera::apply_distortion(x, y, after, &bx, &by);
      const double shift = std::hypot(after.fx * bx + after.cx - (before.fx * ax + before.cx),
                                      after.fy * by + after.cy - (before.fy * ay + before.cy));
      if (!std::isfinite(shift))
        return std::numeric_limits<double>::infinity();
      max_shift = std::max(max_shift, shift);
    }
  }
  return max_shift;
}

class AdaptiveGlobalBASchedule {
public:
  AdaptiveGlobalBASchedule(const std::vector<camera::Intrinsics>& cameras,
                           const std::vector<uint32_t>& masks)
      : previous_cameras_(cameras), previous_masks_(masks), groups_(cameras.size()),
        group_votes_(cameras.size()), seen_on_track_(cameras.size()) {}

  void observe_registration(int n, int image, const TrackStore& store,
                            const std::vector<bool>& registered,
                            const std::vector<int>& image_to_camera,
                            const std::vector<int>& pnp_obs_ids,
                            const std::vector<char>& inlier_mask) {
    const int own_group = image_to_camera[image];
    if (groups_.size() == 1) {
      ++groups_.front().registrations;
      return;
    }

    // Sample the winning PnP correspondences only. Use each surviving track
    // once and count at most one vote per observing group for that track.
    constexpr size_t kMaxSamples = 1024;
    const size_t num_inliers = std::count(inlier_mask.begin(), inlier_mask.end(), 1);
    const size_t stride = std::max<size_t>(1, (num_inliers + kMaxSamples - 1) / kMaxSamples);
    track_ids_.clear();
    size_t accepted = 0;
    for (size_t i = 0; i < pnp_obs_ids.size(); ++i) {
      const int oid = pnp_obs_ids[i];
      if (inlier_mask[i] && store.is_obs_valid(oid) && (accepted++ % stride == 0))
        track_ids_.push_back(store.obs_track_id(oid));
    }
    std::sort(track_ids_.begin(), track_ids_.end());
    track_ids_.erase(std::unique(track_ids_.begin(), track_ids_.end()), track_ids_.end());
    std::fill(group_votes_.begin(), group_votes_.end(), 0);
    std::fill(seen_on_track_.begin(), seen_on_track_.end(), -1);
    int supported_tracks = 0;
    for (size_t t = 0; t < track_ids_.size(); ++t) {
      bool has_support = false;
      for (int oid : store.track_all_obs_ids_view(track_ids_[t])) {
        const auto other_image = store.obs_image_index(oid);
        if (other_image == static_cast<uint32_t>(image) || !registered[other_image] ||
            !store.is_obs_valid(oid))
          continue;
        const int group = image_to_camera[other_image];
        if (seen_on_track_[group] != static_cast<int>(t)) {
          seen_on_track_[group] = static_cast<int>(t);
          ++group_votes_[group];
        }
        has_support = true;
      }
      supported_tracks += has_support;
    }

    const int min_votes = std::max(12, (supported_tracks + 9) / 10);
    bool cross_group = false;
    std::ostringstream votes;
    for (size_t g = 0; g < groups_.size(); ++g) {
      if (group_votes_[g] > 0)
        votes << ' ' << g << ':' << group_votes_[g];
      if (static_cast<int>(g) != own_group && group_votes_[g] >= min_votes) {
        cross_group = true;
        ++groups_[g].registrations;
        groups_[g].has_cross_group_support = true;
      }
    }
    ++groups_[own_group].registrations;
    groups_[own_group].has_cross_group_support |= cross_group;
    has_cross_group_support_ |= cross_group;
    LOG(INFO) << "[ba_group_support] n=" << n << " image=" << image << " own_group=" << own_group
              << " sampled_tracks=" << track_ids_.size() << " supported_tracks=" << supported_tracks
              << " cross_group=" << cross_group << " min_votes=" << min_votes
              << " votes=" << votes.str();
  }

  int unsettled_group() const {
    for (size_t g = 0; g < groups_.size(); ++g) {
      const auto& group = groups_[g];
      if (group.stable_checks < kRequiredStableChecks &&
          group.registrations >= (group.has_cross_group_support ? 4 : 8))
        return static_cast<int>(g);
    }
    return -1;
  }

  bool has_cross_group_support() const { return has_cross_group_support_; }

  void record_global_ba(int n, const std::vector<camera::Intrinsics>& cameras,
                        const std::vector<uint32_t>& masks) {
    constexpr double kStableProjectionShiftPx = 0.75;
    const auto fixed = static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll);
    for (size_t g = 0; g < groups_.size(); ++g) {
      auto& group = groups_[g];
      const bool phase_changed = previous_masks_[g] != masks[g];
      const double shift = max_intrinsics_projection_shift(previous_cameras_[g], cameras[g]);
      if (masks[g] == fixed) {
        group.stable_checks = kRequiredStableChecks;
      } else if (phase_changed || shift >= kStableProjectionShiftPx) {
        group.stable_checks = 0;
      } else if (group.registrations > 0) {
        group.stable_checks = std::min(kRequiredStableChecks, group.stable_checks + 1);
      }
      LOG(INFO) << "[ba_group_calibration] n=" << n << " group=" << g
                << " phase_changed=" << phase_changed << " projection_shift_px=" << shift
                << " stable_checks=" << group.stable_checks
                << " supported_registrations=" << group.registrations;
      group.registrations = 0;
      group.has_cross_group_support = false;
    }
    previous_cameras_ = cameras;
    previous_masks_ = masks;
    has_cross_group_support_ = false;
  }

private:
  static constexpr int kRequiredStableChecks = 2;
  struct GroupState {
    int registrations = 0;
    int stable_checks = 0;
    bool has_cross_group_support = false;
  };

  std::vector<camera::Intrinsics> previous_cameras_;
  std::vector<uint32_t> previous_masks_;
  std::vector<GroupState> groups_;
  std::vector<int> group_votes_;
  std::vector<int> seen_on_track_;
  std::vector<int> track_ids_;
  bool has_cross_group_support_ = false;
};

struct BAPhaseTimings {
  using Clock = std::chrono::steady_clock;
  const Clock::time_point start = Clock::now();
  double stability = 0.0, subset = 0.0, input_build = 0.0, input_cache = 0.0;
  double solve_call = 0.0, writeback = 0.0, collect = 0.0, statistics = 0.0;
  double reject_reproj = 0.0, reject_angle = 0.0, reject_depth = 0.0, skipped = 0.0;
  int ba_calls = 0;

  static double elapsed_ms(Clock::time_point since) {
    return std::chrono::duration<double, std::milli>(Clock::now() - since).count();
  }

  ~BAPhaseTimings() {
    const double wall = elapsed_ms(start);
    const double accounted = stability + subset + input_build + input_cache + solve_call +
                             writeback + collect + statistics + reject_reproj + reject_angle +
                             reject_depth + skipped;
    LOG(INFO) << "[ba_outlier][detail_ms] wall=" << wall << " stability=" << stability
              << " subset=" << subset << " input_build=" << input_build
              << " input_cache=" << input_cache << " solve_call=" << solve_call
              << " writeback=" << writeback << " collect_reproj=" << collect
              << " statistics=" << statistics << " reject_reproj=" << reject_reproj
              << " reject_angle=" << reject_angle << " reject_depth=" << reject_depth
              << " skipped_tracks=" << skipped << " other=" << std::max(0.0, wall - accounted)
              << " ba_calls=" << ba_calls;
  }
};

enum class GeoLoadStatus { kOk, kFileNotFound, kNoTwoview, kBadBlobs };

void capture_ba_snapshot_after_solve(BASnapshotSession* session, const BAInput& input,
                                     const BAResult* result, bool solve_ok,
                                     BASnapshotMetadata metadata) {
  if (!session || !session->enabled() || (!solve_ok && !session->capture_failures))
    return;
  if (!solve_ok)
    metadata.tags["solve"] = "failed";
  const auto directory = session->allocate(&metadata);
  if (directory.empty())
    return;
  if (!write_ba_snapshot(directory, input, solve_ok ? result : nullptr, metadata))
    LOG(WARNING) << "BA snapshot write failed: " << directory.string();
}

static poselib::Camera poselib_camera_from_intrinsics(const camera::Intrinsics& K) {
  return to_poselib_camera(K);
}

struct PipelineCameraMode {
  bool camera_aware = false;
  BAFocalPriorMode focal_prior_mode = BAFocalPriorMode::kPixels;
};
thread_local const PipelineCameraMode* g_pipeline_camera_mode = nullptr;

class PipelineCameraModeScope {
public:
  PipelineCameraModeScope(const IncrementalSfMOptions& opts,
                          const std::vector<camera::Intrinsics>& cameras)
      : previous_(g_pipeline_camera_mode) {
    mode_.camera_aware =
        opts.calibrated_tracks || opts.pinhole_direct_match ||
        std::any_of(cameras.begin(), cameras.end(), [](const camera::Intrinsics& K) {
          return K.is_fisheye() || K.is_equirectangular();
        });
    mode_.focal_prior_mode = opts.intrinsics.focal_prior_mode;
    g_pipeline_camera_mode = &mode_;
  }
  ~PipelineCameraModeScope() { g_pipeline_camera_mode = previous_; }
  PipelineCameraModeScope(const PipelineCameraModeScope&) = delete;
  PipelineCameraModeScope& operator=(const PipelineCameraModeScope&) = delete;

private:
  PipelineCameraMode mode_;
  const PipelineCameraMode* previous_;
};

void configure_pipeline_ba(BAInput* input, const BASolverOverrides* overrides = nullptr) {
  if (g_pipeline_camera_mode) {
    input->result_mode =
        g_pipeline_camera_mode->camera_aware ? BAResultMode::kCameraAware : BAResultMode::kLegacy;
    input->focal_prior_mode = g_pipeline_camera_mode->focal_prior_mode;
  } else {
    input->result_mode = ba_uses_camera_aware_result(BAResultMode::kAuto, input->cameras)
                             ? BAResultMode::kCameraAware
                             : BAResultMode::kLegacy;
    input->focal_prior_mode = BAFocalPriorMode::kPixels;
  }
  if (overrides) {
    if (overrides->result_mode)
      input->result_mode = *overrides->result_mode;
    if (overrides->focal_prior_mode)
      input->focal_prior_mode = *overrides->focal_prior_mode;
  }
}

struct StoredRelativePose {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

class StoredRelativePoseIndex {
public:
  bool load(const std::string& geo_dir);
  bool empty() const { return poses_.empty(); }
  size_t size() const { return poses_.size(); }
  bool has_pair(int image_a, int image_b) const;
  bool relative_pose(int image_from, int image_to, InitialPoses* pose_out) const;
  std::vector<int> neighbors(int image) const;

private:
  bool insert_canonical(int image_a, int image_b, const Eigen::Matrix3d& R,
                        const Eigen::Vector3d& t);

  std::unordered_map<uint64_t, StoredRelativePose> poses_;
};

const StoredRelativePoseIndex* g_stored_relative_poses = nullptr;

class StoredRelativePoseScope {
public:
  explicit StoredRelativePoseScope(const StoredRelativePoseIndex* index)
      : previous_(g_stored_relative_poses) {
    g_stored_relative_poses = index;
  }
  ~StoredRelativePoseScope() { g_stored_relative_poses = previous_; }

private:
  const StoredRelativePoseIndex* previous_ = nullptr;
};

bool read_pose_blobs(io::IDCReader* reader, const std::string& r_name, const std::string& t_name,
                     Eigen::Matrix3d* R, Eigen::Vector3d* t) {
  if (!reader || !R || !t || !reader->is_valid() || !reader->has_blob(r_name) ||
      !reader->has_blob(t_name))
    return false;
  const auto R_blob = reader->read_blob<float>(r_name);
  const auto t_blob = reader->read_blob<float>(t_name);
  if (R_blob.size() != 9u || t_blob.size() != 3u)
    return false;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      (*R)(i, j) = static_cast<double>(R_blob[static_cast<size_t>(i * 3 + j)]);
  *t = Eigen::Vector3d(static_cast<double>(t_blob[0]), static_cast<double>(t_blob[1]),
                       static_cast<double>(t_blob[2]));
  return R->allFinite() && t->allFinite() && t->norm() > 1e-12;
}

bool StoredRelativePoseIndex::insert_canonical(int image_a, int image_b, const Eigen::Matrix3d& R,
                                               const Eigen::Vector3d& t) {
  if (image_a < 0 || image_b < 0 || image_a == image_b)
    return false;
  const int lo = std::min(image_a, image_b);
  const int hi = std::max(image_a, image_b);
  StoredRelativePose pose;
  if (image_a == lo) {
    pose.R = R;
    pose.t = t.normalized();
  } else {
    pose.R = R.transpose();
    pose.t = (-R.transpose() * t).normalized();
  }
  if (!pose.R.allFinite() || !pose.t.allFinite())
    return false;
  poses_[io::GeoPackIndex::pair_key(static_cast<uint32_t>(lo), static_cast<uint32_t>(hi))] = pose;
  return true;
}

bool StoredRelativePoseIndex::load(const std::string& geo_dir) {
  poses_.clear();
  if (geo_dir.empty())
    return false;
  io::GeoPackIndex index;
  if (index.load_from_dir(geo_dir)) {
    std::unordered_map<std::string, std::unique_ptr<io::IDCReader>> readers;
    for (const auto& item : index.entries()) {
      const io::GeoPackPairEntry& entry = item.second;
      if (!entry.twoview_ok)
        continue;
      auto& reader = readers[entry.pack_path];
      if (!reader)
        reader = std::make_unique<io::IDCReader>(entry.pack_path);
      const std::string prefix = "pair/" + std::to_string(entry.image1_index) + "_" +
                                 std::to_string(entry.image2_index);
      Eigen::Matrix3d R;
      Eigen::Vector3d t;
      if (!read_pose_blobs(reader.get(), prefix + "/R_matrix", prefix + "/t_vector", &R, &t))
        continue;
      insert_canonical(static_cast<int>(entry.image1_index), static_cast<int>(entry.image2_index), R,
                       t);
    }
  }
  if (poses_.empty()) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (fs::is_directory(geo_dir, ec)) {
      for (const auto& item : fs::directory_iterator(geo_dir, ec)) {
        if (ec || !item.is_regular_file())
          continue;
        const std::string name = item.path().filename().string();
        if (name.size() < 10 || name.substr(name.size() - 9) != ".isat_geo")
          continue;
        io::IDCReader reader(item.path().string());
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        if (!read_pose_blobs(&reader, "R_matrix", "t_vector", &R, &t))
          continue;
        const auto& meta = reader.get_metadata();
        if (!meta.contains("image1_index") || !meta.contains("image2_index"))
          continue;
        insert_canonical(meta["image1_index"].get<int>(), meta["image2_index"].get<int>(), R, t);
      }
    }
  }
  return !poses_.empty();
}

bool StoredRelativePoseIndex::has_pair(int image_a, int image_b) const {
  if (image_a < 0 || image_b < 0 || image_a == image_b)
    return false;
  return poses_.count(io::GeoPackIndex::pair_key(static_cast<uint32_t>(image_a),
                                                 static_cast<uint32_t>(image_b))) != 0;
}

bool StoredRelativePoseIndex::relative_pose(int image_from, int image_to,
                                            InitialPoses* pose_out) const {
  if (!pose_out || !has_pair(image_from, image_to))
    return false;
  const int lo = std::min(image_from, image_to);
  const int hi = std::max(image_from, image_to);
  const StoredRelativePose& stored =
      poses_.at(io::GeoPackIndex::pair_key(static_cast<uint32_t>(lo), static_cast<uint32_t>(hi)));
  Eigen::Matrix3d R = stored.R;
  Eigen::Vector3d t = stored.t;
  if (image_from != lo) {
    R = stored.R.transpose();
    t = -stored.R.transpose() * stored.t;
  }
  pose_out->image0 = image_from;
  pose_out->image1 = image_to;
  pose_out->R1 = R;
  pose_out->C1 = -R.transpose() * t;
  return pose_out->R1.allFinite() && pose_out->C1.allFinite();
}

std::vector<int> StoredRelativePoseIndex::neighbors(int image) const {
  std::vector<int> out;
  if (image < 0)
    return out;
  for (const auto& item : poses_) {
    const uint32_t lo = static_cast<uint32_t>(item.first >> 32);
    const uint32_t hi = static_cast<uint32_t>(item.first & 0xffffffffu);
    if (static_cast<int>(lo) == image)
      out.push_back(static_cast<int>(hi));
    else if (static_cast<int>(hi) == image)
      out.push_back(static_cast<int>(lo));
  }
  std::sort(out.begin(), out.end());
  return out;
}

bool fill_stored_initial_pose(int image0, int image1, InitialPoses* pose_out) {
  return g_stored_relative_poses && g_stored_relative_poses->relative_pose(image0, image1, pose_out);
}

bool has_registered_stored_neighbor(int image, const std::vector<bool>& registered) {
  if (!g_stored_relative_poses)
    return false;
  for (int neighbor : g_stored_relative_poses->neighbors(image)) {
    if (neighbor >= 0 && static_cast<size_t>(neighbor) < registered.size() &&
        registered[static_cast<size_t>(neighbor)])
      return true;
  }
  return false;
}

double median_positive(std::vector<double>* values) {
  if (!values || values->empty())
    return 0.0;
  const size_t mid = values->size() / 2;
  std::nth_element(values->begin(), values->begin() + static_cast<std::ptrdiff_t>(mid),
                   values->end());
  return (*values)[mid];
}

double provisional_registered_baseline(const std::vector<Eigen::Vector3d>& poses_C,
                                       const std::vector<bool>& registered) {
  std::vector<double> baselines;
  int prev = -1;
  for (int i = 0; i < static_cast<int>(registered.size()); ++i) {
    if (!registered[static_cast<size_t>(i)] || static_cast<size_t>(i) >= poses_C.size())
      continue;
    if (prev >= 0) {
      const double dist = (poses_C[static_cast<size_t>(i)] - poses_C[static_cast<size_t>(prev)])
                              .norm();
      if (dist > 1e-9)
        baselines.push_back(dist);
    }
    prev = i;
  }
  const double median = median_positive(&baselines);
  return median > 1e-9 ? median : 1.0;
}

bool solve_fixed_rotation_scale(const Eigen::Vector3d& point, const Eigen::Vector3d& C_ref,
                                const Eigen::Vector3d& direction, const Eigen::Vector3d& ray_world,
                                double* scale, double* depth) {
  if (!scale || !depth)
    return false;
  Eigen::Matrix<double, 3, 2> A;
  A.col(0) = direction;
  A.col(1) = ray_world;
  const Eigen::Vector2d solution = A.colPivHouseholderQr().solve(point - C_ref);
  *scale = solution(0);
  *depth = solution(1);
  return std::isfinite(*scale) && std::isfinite(*depth);
}

int count_pose_inliers(const TrackStore& store, int image, const camera::Intrinsics& K,
                       const Eigen::Matrix3d& R, const Eigen::Vector3d& C, double thresh_px,
                       const std::vector<int>& obs_ids, std::vector<char>* inlier_mask,
                       double* rmse_px) {
  if (inlier_mask)
    inlier_mask->assign(obs_ids.size(), 0);
  const double thresh_sq = thresh_px * thresh_px;
  int inliers = 0;
  double sse = 0.0;
  for (size_t i = 0; i < obs_ids.size(); ++i) {
    const int obs_id = obs_ids[i];
    if (!store.is_obs_valid(obs_id))
      continue;
    const int track_id = store.obs_track_id(obs_id);
    if (!store.is_track_valid(track_id) || !store.track_has_triangulated_xyz(track_id))
      continue;
    float x = 0.f, y = 0.f, z = 0.f;
    store.get_track_xyz(track_id, &x, &y, &z);
    const Eigen::Vector3d X(x, y, z);
    Eigen::Vector2d predicted;
    if (!camera::project_camera_point(K, R * (X - C), &predicted))
      continue;
    const Eigen::Vector2d observed(store.obs_u(obs_id), store.obs_v(obs_id));
    const double err_sq = (predicted - observed).squaredNorm();
    if (err_sq > thresh_sq)
      continue;
    if (inlier_mask)
      (*inlier_mask)[i] = 1;
    ++inliers;
    sse += err_sq;
  }
  if (rmse_px)
    *rmse_px = inliers > 0 ? std::sqrt(sse / static_cast<double>(inliers)) : 1e9;
  return inliers;
}

bool estimate_stored_growth_scale(const TrackStore& store, int image, const camera::Intrinsics& K,
                                  const Eigen::Matrix3d& R_new, const Eigen::Vector3d& C_ref,
                                  const Eigen::Vector3d& direction, double thresh_px,
                                  const std::vector<int>& obs_ids, double* scale_out,
                                  int* support_out) {
  (void)image;
  if (!scale_out)
    return false;
  std::vector<double> scales;
  scales.reserve(obs_ids.size());
  for (int obs_id : obs_ids) {
    if (!store.is_obs_valid(obs_id))
      continue;
    const int track_id = store.obs_track_id(obs_id);
    if (!store.is_track_valid(track_id) || !store.track_has_triangulated_xyz(track_id))
      continue;
    float x = 0.f, y = 0.f, z = 0.f;
    store.get_track_xyz(track_id, &x, &y, &z);
    const Eigen::Vector3d X(x, y, z);
    Eigen::Vector3d bearing;
    if (!camera::pixel_to_bearing(K, Eigen::Vector2d(store.obs_u(obs_id), store.obs_v(obs_id)),
                                  &bearing))
      continue;
    const Eigen::Vector3d ray_world = R_new.transpose() * bearing.normalized();
    double scale = 0.0;
    double depth = 0.0;
    if (!solve_fixed_rotation_scale(X, C_ref, direction, ray_world, &scale, &depth))
      continue;
    if (!(scale > 1e-8) || !(depth > 1e-8))
      continue;
    const Eigen::Vector3d C_try = C_ref + scale * direction;
    Eigen::Vector2d predicted;
    if (!camera::project_camera_point(K, R_new * (X - C_try), &predicted))
      continue;
    const Eigen::Vector2d observed(store.obs_u(obs_id), store.obs_v(obs_id));
    if ((predicted - observed).norm() > thresh_px)
      continue;
    scales.push_back(scale);
  }
  if (support_out)
    *support_out = static_cast<int>(scales.size());
  if (scales.size() < 8)
    return false;
  *scale_out = median_positive(&scales);
  return *scale_out > 1e-8;
}

struct StoredGrowthPlacement {
  bool solved = false;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  Eigen::Vector3d C = Eigen::Vector3d::Zero();
  int inliers = 0;
  double rmse_px = 1e9;
  int n_3d2d = 0;
  int neighbor = -1;
  double scale = 0.0;
  std::vector<int> obs_ids;
  std::vector<int> track_ids;
  std::vector<char> inlier_mask;
};

bool try_stored_relative_growth(const TrackStore& store, int image, const camera::Intrinsics& K,
                                const std::vector<Eigen::Matrix3d>& poses_R,
                                const std::vector<Eigen::Vector3d>& poses_C,
                                const std::vector<bool>& registered, int min_inliers,
                                double thresh_px,
                                const std::vector<DirectMatchCorrespondence>* correspondences,
                                StoredGrowthPlacement* out) {
  if (!out || !g_stored_relative_poses || image < 0)
    return false;
  *out = StoredGrowthPlacement();
  std::vector<int> obs_ids;
  std::vector<int> track_ids;
  if (correspondences) {
    obs_ids.reserve(correspondences->size());
    track_ids.reserve(correspondences->size());
    for (const auto& corr : *correspondences) {
      obs_ids.push_back(corr.obs_id);
      track_ids.push_back(corr.track_id);
    }
  } else {
    store.get_image_observation_indices(image, &obs_ids);
    track_ids.assign(obs_ids.size(), -1);
    for (size_t i = 0; i < obs_ids.size(); ++i)
      track_ids[i] = store.obs_track_id(obs_ids[i]);
  }
  out->obs_ids = obs_ids;
  out->track_ids = track_ids;
  for (size_t i = 0; i < obs_ids.size(); ++i) {
    const int track_id = track_ids[i] >= 0 ? track_ids[i] : store.obs_track_id(obs_ids[i]);
    if (store.is_track_valid(track_id) && store.track_has_triangulated_xyz(track_id))
      ++out->n_3d2d;
  }

  std::vector<int> neighbors = g_stored_relative_poses->neighbors(image);
  std::sort(neighbors.begin(), neighbors.end(), [image](int a, int b) {
    const int da = std::abs(a - image);
    const int db = std::abs(b - image);
    return da < db || (da == db && a < b);
  });

  StoredGrowthPlacement best;
  for (int neighbor : neighbors) {
    if (neighbor < 0 || static_cast<size_t>(neighbor) >= registered.size() ||
        !registered[static_cast<size_t>(neighbor)] ||
        static_cast<size_t>(neighbor) >= poses_R.size() ||
        static_cast<size_t>(neighbor) >= poses_C.size())
      continue;
    InitialPoses relative;
    if (!g_stored_relative_poses->relative_pose(neighbor, image, &relative))
      continue;
    const Eigen::Matrix3d R_new = relative.R1 * poses_R[static_cast<size_t>(neighbor)];
    const Eigen::Vector3d direction = relative.C1.normalized();
    const Eigen::Vector3d world_direction =
        poses_R[static_cast<size_t>(neighbor)].transpose() * direction;
    if (!R_new.allFinite() || world_direction.norm() < 1e-12)
      continue;
    const Eigen::Vector3d unit_direction = world_direction.normalized();
    double scale = 0.0;
    int support = 0;
    if (!estimate_stored_growth_scale(store, image, K, R_new,
                                      poses_C[static_cast<size_t>(neighbor)], unit_direction,
                                      thresh_px, obs_ids, &scale, &support))
      continue;
    StoredGrowthPlacement trial;
    trial.R = R_new;
    trial.C = poses_C[static_cast<size_t>(neighbor)] + scale * unit_direction;
    trial.t = -trial.R * trial.C;
    trial.obs_ids = obs_ids;
    trial.track_ids = track_ids;
    trial.n_3d2d = out->n_3d2d;
    trial.neighbor = neighbor;
    trial.scale = scale;
    trial.inliers = count_pose_inliers(store, image, K, trial.R, trial.C, thresh_px, obs_ids,
                                       &trial.inlier_mask, &trial.rmse_px);
    if (trial.inliers < min_inliers)
      continue;
    trial.solved = true;
    if (!best.solved || trial.inliers > best.inliers ||
        (trial.inliers == best.inliers && trial.rmse_px < best.rmse_px))
      best = std::move(trial);
  }
  if (!best.solved)
    return false;
  *out = std::move(best);
  return true;
}

GeoLoadStatus load_pair_geo_ex(const std::string& geo_path, Eigen::Matrix3d* R,
                               Eigen::Vector3d* t) {
  if (!R || !t)
    return GeoLoadStatus::kFileNotFound;
  io::IDCReader reader(geo_path);
  if (!reader.is_valid())
    return GeoLoadStatus::kFileNotFound;
  const auto& meta = reader.get_metadata();
  if (!meta.contains("twoview"))
    return GeoLoadStatus::kNoTwoview;
  auto R_blob = reader.read_blob<float>("R_matrix");
  auto t_blob = reader.read_blob<float>("t_vector");
  if (R_blob.size() != 9u || t_blob.size() != 3u)
    return GeoLoadStatus::kBadBlobs;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      (*R)(i, j) = static_cast<double>(R_blob[static_cast<size_t>(i * 3 + j)]);
  (*t)(0) = static_cast<double>(t_blob[0]);
  (*t)(1) = static_cast<double>(t_blob[1]);
  (*t)(2) = static_cast<double>(t_blob[2]);
  return GeoLoadStatus::kOk;
}

bool load_pair_geo(const std::string& geo_path, Eigen::Matrix3d* R, Eigen::Vector3d* t) {
  return load_pair_geo_ex(geo_path, R, t) == GeoLoadStatus::kOk;
}

// NOTE: triangulate_two_view_tracks removed — replaced by local triangulation in
// try_initial_pair_candidate() which avoids mutating the TrackStore during trials.

int reject_outliers_two_view(TrackStore* store, const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                             int im0, int im1, const std::vector<camera::Intrinsics>& cameras,
                             const std::vector<int>& image_to_camera_index, double threshold_px) {
  if (!store)
    return 0;
  const camera::Intrinsics& K0 = cameras[static_cast<size_t>(image_to_camera_index[im0])];
  const camera::Intrinsics& K1 = cameras[static_cast<size_t>(image_to_camera_index[im1])];
  const uint32_t uim0 = static_cast<uint32_t>(im0), uim1 = static_cast<uint32_t>(im1);
  const double thresh_sq = threshold_px * threshold_px;
  int marked = 0;
  for (size_t i = 0; i < store->num_observations(); ++i) {
    const int obs_id = static_cast<int>(i);
    if (!store->is_obs_valid(obs_id))
      continue;
    Observation obs;
    store->get_obs(obs_id, &obs);
    if (obs.image_index != uim0 && obs.image_index != uim1)
      continue;
    const camera::Intrinsics& K = (obs.image_index == uim0) ? K0 : K1;
    const int tid = store->obs_track_id(obs_id);
    float tx, ty, tz;
    store->get_track_xyz(tid, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    double u_pred, v_pred;
    if (obs.image_index == uim0) {
      Eigen::Vector2d predicted;
      if (!camera::project_camera_point(K, X, &predicted)) {
        store->mark_observation_deleted(obs_id);
        ++marked;
        continue;
      }
      u_pred = predicted.x();
      v_pred = predicted.y();
    } else {
      Eigen::Vector3d p = R * (X - C);
      Eigen::Vector2d predicted;
      if (!camera::project_camera_point(K, p, &predicted)) {
        store->mark_observation_deleted(obs_id);
        ++marked;
        continue;
      }
      u_pred = predicted.x();
      v_pred = predicted.y();
    }
    const double u_obs = static_cast<double>(obs.u);
    const double v_obs = static_cast<double>(obs.v);
    if ((u_obs - u_pred) * (u_obs - u_pred) + (v_obs - v_pred) * (v_obs - v_pred) > thresh_sq) {
      store->mark_observation_deleted(obs_id);
      ++marked;
    }
  }
  return marked;
}

} // namespace

bool ReprojectionEvaluationCache::matches(const TrackStore& store,
                                          const std::vector<Eigen::Matrix3d>& R,
                                          const std::vector<Eigen::Vector3d>& C,
                                          const std::vector<bool>& reg,
                                          const std::vector<camera::Intrinsics>& intrinsics,
                                          const std::vector<int>& camera_index) const {
  if (!valid || source != &store || obs_epoch != store.obs_epoch() ||
      xyz_epoch != store.xyz_epoch() || registration_epoch != store.registration_epoch() ||
      tri_status_epoch != store.tri_status_epoch() || poses_R != R || poses_C != C ||
      registered != reg || image_to_camera_index != camera_index ||
      cameras.size() != intrinsics.size() ||
      squared_errors.size() != static_cast<size_t>(store.num_images()))
    return false;
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& a = cameras[i];
    const auto& b = intrinsics[i];
    if (std::tie(a.fx, a.fy, a.cx, a.cy, a.k1, a.k2, a.k3, a.p1, a.p2, a.width, a.height) !=
        std::tie(b.fx, b.fy, b.cx, b.cy, b.k1, b.k2, b.k3, b.p1, b.p2, b.width, b.height))
      return false;
  }
  for (int image = 0; image < store.num_images(); ++image)
    if (reg[static_cast<size_t>(image)] && squared_errors[static_cast<size_t>(image)].size() !=
                                               store.image_all_obs_ids_view(image).size())
      return false;
  return true;
}

#ifdef HAVE_CUDA
namespace {
thread_local std::vector<cuda::BAFilterDeletion>* ba_filter_reference = nullptr;

cuda::BAFilterImage make_ba_filter_image(const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                                         const camera::Intrinsics& K) {
  cuda::BAFilterImage image{};
  for (int row = 0; row < 3; ++row) {
    image.center[row] = C[row];
    for (int col = 0; col < 3; ++col)
      image.rotation[3 * row + col] = R(row, col);
  }
  image.fx = K.fx;
  image.fy = K.fy;
  image.cx = K.cx;
  image.cy = K.cy;
  image.k1 = K.k1;
  image.k2 = K.k2;
  image.k3 = K.k3;
  image.p1 = K.p1;
  image.p2 = K.p2;
  image.registered = true;
  image.distorted = K.has_distortion();
  return image;
}

bool project_scene_on_gpu(cuda::BAOutlierFilter& filter, const TrackStore& store,
                          const std::vector<Eigen::Matrix3d>& poses_R,
                          const std::vector<Eigen::Vector3d>& poses_C,
                          const std::vector<bool>& registered,
                          const std::vector<int>& image_to_camera_index,
                          const std::vector<camera::Intrinsics>& cameras,
                          std::vector<cuda::BAFilterImage>* images,
                          cuda::BAFilterStatistics* stats) {
  images->resize(registered.size());
  for (size_t i = 0; i < registered.size(); ++i) {
    auto& image = (*images)[i];
    image.registered = registered[i];
    if (!image.registered)
      continue;
    const int ci = image_to_camera_index[i];
    if (ci < 0 || ci >= static_cast<int>(cameras.size()))
      return false;
    image = make_ba_filter_image(poses_R[i], poses_C[i], cameras[ci]);
  }
  return filter.project(store, *images, stats);
}

void record_ba_filter_deletion(int observation, bool restorable) {
  if (ba_filter_reference)
    ba_filter_reference->push_back({observation, restorable});
}

// Depth clears a point only when it loses support across all images. Reprojection
// and angle use the registered images. Keep these TrackStore changes on the host.
int apply_ba_filter_deletions(TrackStore& store, const std::vector<bool>& registered,
                              std::vector<cuda::BAFilterDeletion>* deletions, bool depth) {
  const auto& images = store.obs_image_id_view();
  std::sort(deletions->begin(), deletions->end(), [&](const auto& a, const auto& b) {
    return std::tie(images[a.observation], a.observation) <
           std::tie(images[b.observation], b.observation);
  });
  std::unordered_set<int> dirty;
  for (const auto& d : *deletions) {
    dirty.insert(store.obs_track_id(d.observation));
    if (d.restorable)
      store.mark_observation_deleted_restorable(d.observation);
    else
      store.mark_observation_deleted(d.observation);
  }
  for (int tid : dirty) {
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    int support = 0;
    for (int oid : store.track_all_obs_ids_view(tid)) {
      if (store.is_obs_valid(oid) && (depth || registered[images[oid]]) && ++support == 2)
        break;
    }
    if (support < 2)
      store.clear_track_xyz(tid);
  }
  return static_cast<int>(deletions->size());
}

template <typename CPUFilter>
int apply_scene_filter(TrackStore& store, const std::vector<bool>& registered, const char* stage,
                       bool gpu_ok, bool verify, bool depth,
                       std::vector<cuda::BAFilterDeletion>* gpu_deletions,
                       std::vector<cuda::BAFilterDeletion>* cpu_deletions,
                       const CPUFilter& cpu_filter) {
  if (!gpu_ok)
    return cpu_filter();
  if (!verify)
    return apply_ba_filter_deletions(store, registered, gpu_deletions, depth);

  cpu_deletions->clear();
  struct ReferenceScope {
    explicit ReferenceScope(std::vector<cuda::BAFilterDeletion>* out)
        : previous(ba_filter_reference) {
      ba_filter_reference = out;
    }
    ~ReferenceScope() { ba_filter_reference = previous; }
    std::vector<cuda::BAFilterDeletion>* previous;
  } reference(cpu_deletions);
  const int rejected = cpu_filter();
  const auto by_id = [](const auto& a, const auto& b) {
    return std::tie(a.observation, a.restorable) < std::tie(b.observation, b.restorable);
  };
  std::sort(cpu_deletions->begin(), cpu_deletions->end(), by_id);
  std::sort(gpu_deletions->begin(), gpu_deletions->end(), by_id);
  const bool match =
      std::equal(cpu_deletions->begin(), cpu_deletions->end(), gpu_deletions->begin(),
                 gpu_deletions->end(), [](const auto& a, const auto& b) {
                   return a.observation == b.observation && a.restorable == b.restorable;
                 });
  LOG(INFO) << "[gpu_ba_filter] verify " << stage << " match=" << match
            << " cpu=" << cpu_deletions->size() << " gpu=" << gpu_deletions->size();
  return rejected;
}
} // namespace
#endif

/// Multi-view: mark observations with reprojection error > threshold_px.
/// Image-indexed traversal (only registered images) + parallel collect / serial apply.
int reject_outliers_multiview(TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
                              const std::vector<Eigen::Vector3d>& poses_C,
                              const std::vector<bool>& registered,
                              const std::vector<camera::Intrinsics>& cameras,
                              const std::vector<int>& image_to_camera_index, double threshold_px,
                              const ReprojectionEvaluationCache* cache) {
  if (!store)
    return 0;
  const int n_images = store->num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images ||
      static_cast<int>(image_to_camera_index.size()) != n_images)
    return 0;
  const double thresh_sq = threshold_px * threshold_px;
  const bool reuse_evaluation =
      cache && cache->matches(*store, poses_R, poses_C, registered, cameras, image_to_camera_index);

  // ── Parallel phase: collect obs to delete ──────────────────────────────────
  // Each entry: (obs_id, restorable).  TrackStore writes happen in the serial phase.
  const int n_threads = omp_get_max_threads();
  std::vector<std::vector<std::pair<int, bool>>> to_delete(static_cast<size_t>(n_threads));

#pragma omp parallel for schedule(dynamic, 4)
  for (int im = 0; im < n_images; ++im) {
    if (!registered[static_cast<size_t>(im)])
      continue;
    if (reuse_evaluation) {
      const auto& ids = store->image_all_obs_ids_view(im);
      const auto& squared = cache->squared_errors[static_cast<size_t>(im)];
      auto& local = to_delete[static_cast<size_t>(omp_get_thread_num())];
      for (size_t oi = 0; oi < ids.size(); ++oi) {
        if (squared[oi] == -1.0)
          local.emplace_back(ids[oi], false);
        else if (squared[oi] > thresh_sq)
          local.emplace_back(ids[oi], true);
      }
      continue;
    }
    const Eigen::Matrix3d& R = poses_R[static_cast<size_t>(im)];
    const Eigen::Vector3d& C = poses_C[static_cast<size_t>(im)];
    const camera::Intrinsics& K =
        cameras[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
    // Reuse per-thread vector to avoid repeated heap allocation across OMP iterations.
    thread_local std::vector<int> obs_ids;
    obs_ids.clear();
    store->get_image_observation_indices(im, &obs_ids);
    auto& local = to_delete[static_cast<size_t>(omp_get_thread_num())];
    for (int obs_id : obs_ids) {
      const int tid = store->obs_track_id(obs_id);
      if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
        continue;
      float tx, ty, tz;
      store->get_track_xyz(tid, &tx, &ty, &tz);
      const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                              static_cast<double>(tz));
      const Eigen::Vector3d p = R * (X - C);
      Eigen::Vector2d predicted;
      if (!camera::project_camera_point(K, p, &predicted)) {
        local.emplace_back(obs_id, false); // cheirality → permanent delete
        continue;
      }
      Observation obs;
      store->get_obs(obs_id, &obs);
      const double du = camera::horizontal_pixel_residual(K, obs.u, predicted.x());
      const double dv = static_cast<double>(obs.v) - predicted.y();
      if (du * du + dv * dv > thresh_sq)
        local.emplace_back(obs_id, true); // reproj error → restorable delete
    }
  }

  // ── Serial phase: apply deletions ─────────────────────────────────────────
  int marked = 0;
  std::unordered_set<int> dirty_tracks;
  for (auto& local : to_delete) {
    for (const auto& [obs_id, restorable] : local) {
#ifdef HAVE_CUDA
      record_ba_filter_deletion(obs_id, restorable);
#endif
      const int tid = store->obs_track_id(obs_id);
      if (restorable)
        store->mark_observation_deleted_restorable(obs_id);
      else
        store->mark_observation_deleted(obs_id);
      dirty_tracks.insert(tid);
      ++marked;
    }
  }

  // Clear XYZ for tracks that now have fewer than 2 valid registered observations.
  std::vector<int> obs_ids_chk;
  for (int tid : dirty_tracks) {
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;
    obs_ids_chk.clear();
    store->get_track_obs_ids(tid, &obs_ids_chk);
    int valid_registered_obs = 0;
    for (int oid : obs_ids_chk) {
      if (!store->is_obs_valid(oid))
        continue;
      Observation o;
      store->get_obs(oid, &o);
      const int im = static_cast<int>(o.image_index);
      if (im >= 0 && im < n_images && registered[static_cast<size_t>(im)])
        ++valid_registered_obs;
    }
    if (valid_registered_obs < 2)
      store->clear_track_xyz(tid);
  }
  return marked;
}

/// Mark observations whose max parallax angle (with any other view in the same track) is <
/// min_angle_deg.  Iterates tracks (not obs) to avoid redundant get_track_observations calls.
///
/// Fix A: OMP-parallelised over tracks (was the worst serial bottleneck at 3000+ images).
///   Parallel phase: O(N_tracks × k²) angle computation; results collected in per-thread vectors.
///   Serial phase 1: apply kRestorable deletions to TrackStore.
///   Serial phase 2: clear XYZ for tracks with < 2 valid registered observations.
int reject_outliers_angle_multiview(TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
                                    const std::vector<Eigen::Vector3d>& poses_C,
                                    const std::vector<bool>& registered, double min_angle_deg,
                                    double max_angle_deg) {
  if (!store || min_angle_deg <= 0)
    return 0;
  const int n_images = store->num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images)
    return 0;
  const double min_angle_rad = min_angle_deg * (3.141592653589793 / 180.0);
  const double max_angle_rad = max_angle_deg * (3.141592653589793 / 180.0);
  // Precompute cos thresholds: angle ∈ [min_angle, max_angle] ⇔ dot ∈ [cos(max_angle),
  // cos(min_angle)] Using dot-product comparison avoids expensive std::acos() entirely.
  const double cos_min_angle = std::cos(min_angle_rad);
  const double cos_max_angle = std::cos(max_angle_rad);
  const int n_tracks = static_cast<int>(store->num_tracks());

  // ── CSR build: single-pass over registered images → contiguous per-track obs array ──────────
  // We store obs_id only (not image_index) — the latter is fetched on the fly from
  // store->obs_image_index() in Pass B, avoiding an extra parallel array and its fill pass.
  // Pass 0: count registered valid triangulated obs per track.
  std::vector<int> track_obs_count(static_cast<size_t>(n_tracks), 0);
  {
    for (int im = 0; im < n_images; ++im) {
      if (!registered[static_cast<size_t>(im)])
        continue;
      for (int obs_id : store->image_all_obs_ids_view(im)) {
        if (!store->is_obs_valid(obs_id))
          continue;
        const int tid = store->obs_track_id(obs_id);
        if (tid < 0 || tid >= n_tracks)
          continue;
        if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
          continue;
        ++track_obs_count[static_cast<size_t>(tid)];
      }
    }
  }

  // Build compact list of active tracks (count ≥ 2) to avoid O(n_total_tracks) loop in Pass B.
  // n_total_tracks includes all feature tracks (millions); active tracks are O(n_tri) ≪ n_total.
  std::vector<int> active_tracks;
  active_tracks.reserve(static_cast<size_t>(200000));
  for (int tid = 0; tid < n_tracks; ++tid)
    if (track_obs_count[static_cast<size_t>(tid)] >= 2)
      active_tracks.push_back(tid);

  // Prefix-sum → CSR start offsets.
  std::vector<int> track_start(static_cast<size_t>(n_tracks + 1), 0);
  for (int tid = 0; tid < n_tracks; ++tid)
    track_start[static_cast<size_t>(tid + 1)] =
        track_start[static_cast<size_t>(tid)] + track_obs_count[static_cast<size_t>(tid)];
  const int total_obs = track_start[static_cast<size_t>(n_tracks)];

  std::vector<int> obs_flat(static_cast<size_t>(total_obs));

  // Pass A: fill CSR obs_flat.  Write cursors start at track_start[tid].
  // image_flat is NOT stored — image index is obtained from store->obs_image_index()
  // during Pass B, saving ~8 bytes × total_obs of memory and the fill pass bandwidth.
  {
    std::vector<int> fill_ptr(track_start.begin(), track_start.begin() + n_tracks);
    for (int im = 0; im < n_images; ++im) {
      if (!registered[static_cast<size_t>(im)])
        continue;
      for (int obs_id : store->image_all_obs_ids_view(im)) {
        if (!store->is_obs_valid(obs_id))
          continue;
        const int tid = store->obs_track_id(obs_id);
        if (tid < 0 || tid >= n_tracks)
          continue;
        if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
          continue;
        obs_flat[static_cast<size_t>(fill_ptr[static_cast<size_t>(tid)]++)] = obs_id;
      }
    }
  }

  // ── Pass B (OMP-parallel over active tracks): angle check ────────────────────────────────────
  // For each observation i, find the first j≠i such that dot(ray_i, ray_j) ∈ [cos_max, cos_min].
  // If found → observation has sufficient parallax AND is not excessively far → good (skip).
  //
  // Optimisations applied (from slowest → fastest):
  //   1. Eliminated std::acos: compare dot product directly against cos thresholds.
  //      angle ∈ [θ_min, θ_max] ⇔ dot ∈ [cos(θ_max), cos(θ_min)]
  //   2. Early termination: break inner j-loop as soon as a valid pair is found.
  //   3. Split j-loop: j ∈ [0, i) ∪ (i, k) avoids the `j == i` branch in the hot inner path.
  //   4. image_flat eliminated: image index read from store->obs_image_index() on the fly.
  //      No parallel array allocation → less memory traffic and no second fill pass.
  //   5. Larger OMP chunk (256 → less scheduling overhead for fast per-track kernels).
  const int n_active = static_cast<int>(active_tracks.size());
  const int n_threads = omp_get_max_threads();
  std::vector<std::vector<int>> per_thread_marked(static_cast<size_t>(n_threads));
  std::vector<std::vector<int>> per_thread_dirty(static_cast<size_t>(n_threads));

  // Grab flat SoA views once (avoid per-call function overhead in the OMP parallel loop).
  const std::vector<uint32_t>& obs_img = store->obs_image_id_view();
  const float* track_xyz = store->track_xyz_data();

#pragma omp parallel for schedule(dynamic, 256)
  for (int ai = 0; ai < n_active; ++ai) {
    const int tid = active_tracks[static_cast<size_t>(ai)];
    const int k = track_obs_count[static_cast<size_t>(tid)];
    // Direct SoA access: track_xyz[tid*3 + 0..2]
    const float* xyz = track_xyz + static_cast<size_t>(tid) * 3;
    const Eigen::Vector3d X(static_cast<double>(xyz[0]), static_cast<double>(xyz[1]),
                            static_cast<double>(xyz[2]));
    const int start = track_start[static_cast<size_t>(tid)];

    // Compute all k rays once (cache-friendly: sequential access to poses_C via obs_img view).
    std::vector<Eigen::Vector3d> rays(static_cast<size_t>(k));
    for (int i = 0; i < k; ++i) {
      const int oid = obs_flat[static_cast<size_t>(start + i)];
      const int im = static_cast<int>(obs_img[static_cast<size_t>(oid)]);
      rays[static_cast<size_t>(i)] = (X - poses_C[static_cast<size_t>(im)]).normalized();
    }

    const int th = omp_get_thread_num();
    bool any_marked = false;
    for (int i = 0; i < k; ++i) {
      bool good = false;
      const Eigen::Vector3d& r_i = rays[static_cast<size_t>(i)];
      // j in [0, i): no `j == i` check needed.
      for (int j = 0; j < i; ++j) {
        const double dot = r_i.dot(rays[static_cast<size_t>(j)]);
        if (dot >= cos_max_angle && dot <= cos_min_angle) {
          good = true;
          goto next_obs; // single-level break into the outer loop
        }
      }
      // j in (i, k): no `j == i` check needed.
      for (int j = i + 1; j < k; ++j) {
        const double dot = r_i.dot(rays[static_cast<size_t>(j)]);
        if (dot >= cos_max_angle && dot <= cos_min_angle) {
          good = true;
          break;
        }
      }
    next_obs:
      if (!good) {
        per_thread_marked[static_cast<size_t>(th)].push_back(
            obs_flat[static_cast<size_t>(start + i)]);
        any_marked = true;
      }
    }
    if (any_marked)
      per_thread_dirty[static_cast<size_t>(th)].push_back(tid);
  }

  // ── Merge & apply ─────────────────────────────────────────────────────────────────────────────
  int marked = 0;
  std::vector<bool> track_dirty(static_cast<size_t>(n_tracks), false);
  for (int th = 0; th < n_threads; ++th) {
    for (int oid : per_thread_marked[static_cast<size_t>(th)]) {
#ifdef HAVE_CUDA
      record_ba_filter_deletion(oid, true);
#endif
      store->mark_observation_deleted_restorable(oid);
      ++marked;
    }
    for (int tid : per_thread_dirty[static_cast<size_t>(th)])
      track_dirty[static_cast<size_t>(tid)] = true;
  }

  // Clear XYZ for dirty tracks that now have <2 valid registered views.
  for (int ai = 0; ai < n_active; ++ai) {
    const int tid = active_tracks[static_cast<size_t>(ai)];
    if (!track_dirty[static_cast<size_t>(tid)])
      continue;
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;
    const int start = track_start[static_cast<size_t>(tid)];
    const int k = track_obs_count[static_cast<size_t>(tid)];
    int still_valid = 0;
    for (int i = 0; i < k; ++i) {
      if (store->is_obs_valid(obs_flat[static_cast<size_t>(start + i)]))
        ++still_valid;
    }
    if (still_valid < 2)
      store->clear_track_xyz(tid);
  }
  return marked;
}

/// Reject observations whose 3D point is behind the camera or depth > max_depth_factor × median.
/// Image-indexed traversal; pass 1 is parallel for fast median computation.
int reject_outliers_depth(TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
                          const std::vector<Eigen::Vector3d>& poses_C,
                          const std::vector<bool>& registered, double max_depth_factor,
                          const std::vector<camera::Intrinsics>* cameras,
                          const std::vector<int>* image_to_camera_index) {
  if (!store)
    return 0;
  const int n_images = store->num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images)
    return 0;
  const bool use_model_depth = cameras && image_to_camera_index &&
                               static_cast<int>(image_to_camera_index->size()) == n_images;

  // Pass 1 (parallel): collect positive depths from registered images for median computation.
  const int n_threads = omp_get_max_threads();
  std::vector<std::vector<double>> per_thread_depths(static_cast<size_t>(n_threads));
#pragma omp parallel for schedule(dynamic, 4)
  for (int im = 0; im < n_images; ++im) {
    if (!registered[static_cast<size_t>(im)])
      continue;
    auto& local = per_thread_depths[static_cast<size_t>(omp_get_thread_num())];
    for (int obs_id : store->image_all_obs_ids_view(im)) {
      if (!store->is_obs_valid(obs_id))
        continue;
      const int tid = store->obs_track_id(obs_id);
      if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
        continue;
      float tx, ty, tz;
      store->get_track_xyz(tid, &tx, &ty, &tz);
      const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                              static_cast<double>(tz));
      double depth = (poses_R[static_cast<size_t>(im)] * (X - poses_C[static_cast<size_t>(im)]))(2);
      if (use_model_depth) {
        const int cam_ix = (*image_to_camera_index)[static_cast<size_t>(im)];
        if (cam_ix < 0 || cam_ix >= static_cast<int>(cameras->size()))
          continue;
        Observation obs;
        store->get_obs(obs_id, &obs);
        if (!observation_signed_depth(
                (*cameras)[static_cast<size_t>(cam_ix)], poses_R[static_cast<size_t>(im)],
                poses_C[static_cast<size_t>(im)], X, static_cast<double>(obs.u),
                static_cast<double>(obs.v), &depth))
          continue;
      }
      if (depth > 0.0)
        local.push_back(depth);
    }
  }

  std::vector<double> depths;
  {
    size_t total = 0;
    for (const auto& v : per_thread_depths)
      total += v.size();
    depths.reserve(total);
    for (auto& v : per_thread_depths)
      depths.insert(depths.end(), v.begin(), v.end());
  }

  double max_depth = std::numeric_limits<double>::max();
  if (max_depth_factor > 0.0 && !depths.empty()) {
    std::nth_element(depths.begin(), depths.begin() + static_cast<ptrdiff_t>(depths.size() / 2),
                     depths.end());
    max_depth = depths[depths.size() / 2] * max_depth_factor;
  }

  // Pass 2 (serial): mark observations violating depth bounds.
  int marked = 0;
  std::unordered_set<int> dirty_tracks;
  for (int im = 0; im < n_images; ++im) {
    if (!registered[static_cast<size_t>(im)])
      continue;
    for (int obs_id : store->image_all_obs_ids_view(im)) {
      if (!store->is_obs_valid(obs_id))
        continue;
      const int tid = store->obs_track_id(obs_id);
      if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
        continue;
      float tx, ty, tz;
      store->get_track_xyz(tid, &tx, &ty, &tz);
      const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                              static_cast<double>(tz));
      double depth = (poses_R[static_cast<size_t>(im)] * (X - poses_C[static_cast<size_t>(im)]))(2);
      bool in_front = depth > 0.0;
      if (use_model_depth) {
        const int cam_ix = (*image_to_camera_index)[static_cast<size_t>(im)];
        if (cam_ix < 0 || cam_ix >= static_cast<int>(cameras->size()))
          continue;
        Observation obs;
        store->get_obs(obs_id, &obs);
        in_front = observation_signed_depth(
                       (*cameras)[static_cast<size_t>(cam_ix)], poses_R[static_cast<size_t>(im)],
                       poses_C[static_cast<size_t>(im)], X, static_cast<double>(obs.u),
                       static_cast<double>(obs.v), &depth) &&
                   depth > 0.0;
      }
      if (!in_front) {
#ifdef HAVE_CUDA
        record_ba_filter_deletion(obs_id, false);
#endif
        store->mark_observation_deleted(obs_id);
        dirty_tracks.insert(tid);
        ++marked;
      } else if (depth > max_depth) {
#ifdef HAVE_CUDA
        record_ba_filter_deletion(obs_id, true);
#endif
        store->mark_observation_deleted_restorable(obs_id);
        dirty_tracks.insert(tid);
        ++marked;
      }
    }
  }

  // Clear XYZ of tracks that lost support (< 2 valid observations).
  std::vector<int> obs_ids_chk;
  for (int tid : dirty_tracks) {
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;
    obs_ids_chk.clear();
    store->get_track_obs_ids(tid, &obs_ids_chk);
    int valid_obs = 0;
    for (int oid : obs_ids_chk)
      if (store->is_obs_valid(oid))
        ++valid_obs;
    if (valid_obs < 2)
      store->clear_track_xyz(tid);
  }
  return marked;
}

// ─────────────────────────────────────────────────────────────────────────────
// MAD-based coarse rejection helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Collect per-observation reprojection errors (px) for all valid triangulated observations
/// across registered images.  Image-indexed traversal (skips unregistered images entirely).
/// Thread-parallel via OpenMP.
std::vector<double> collect_reproj_errors(const TrackStore& store,
                                          const std::vector<Eigen::Matrix3d>& poses_R,
                                          const std::vector<Eigen::Vector3d>& poses_C,
                                          const std::vector<bool>& registered,
                                          const std::vector<camera::Intrinsics>& cameras,
                                          const std::vector<int>& image_to_camera_index,
                                          ReprojectionEvaluationCache* cache) {
  std::vector<double> errors;
  if (cache)
    cache->valid = false;
  const int n_images = store.num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images ||
      static_cast<int>(image_to_camera_index.size()) != n_images)
    return errors;

  if (cache) {
    cache->source = &store;
    cache->obs_epoch = store.obs_epoch();
    cache->xyz_epoch = store.xyz_epoch();
    cache->registration_epoch = store.registration_epoch();
    cache->tri_status_epoch = store.tri_status_epoch();
    cache->poses_R = poses_R;
    cache->poses_C = poses_C;
    cache->registered = registered;
    cache->cameras = cameras;
    cache->image_to_camera_index = image_to_camera_index;
    cache->squared_errors.resize(static_cast<size_t>(n_images));
  }

  const int n_threads = omp_get_max_threads();
  std::vector<std::vector<double>> per_thread(static_cast<size_t>(n_threads));

#pragma omp parallel for schedule(dynamic, 4)
  for (int im = 0; im < n_images; ++im) {
    if (!registered[static_cast<size_t>(im)])
      continue;
    const Eigen::Matrix3d& R = poses_R[static_cast<size_t>(im)];
    const Eigen::Vector3d& C = poses_C[static_cast<size_t>(im)];
    const camera::Intrinsics& K =
        cameras[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
    const auto& obs_ids = store.image_all_obs_ids_view(im);
    auto* squared = cache ? &cache->squared_errors[static_cast<size_t>(im)] : nullptr;
    if (squared)
      squared->assign(obs_ids.size(), -2.0);
    auto& local = per_thread[static_cast<size_t>(omp_get_thread_num())];
    for (size_t oi = 0; oi < obs_ids.size(); ++oi) {
      const int obs_id = obs_ids[oi];
      if (!store.is_obs_valid(obs_id))
        continue;
      const int tid = store.obs_track_id(obs_id);
      if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
        continue;
      float tx, ty, tz;
      store.get_track_xyz(tid, &tx, &ty, &tz);
      const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                              static_cast<double>(tz));
      const Eigen::Vector3d p = R * (X - C);
      Eigen::Vector2d predicted;
      if (!camera::project_camera_point(K, p, &predicted)) {
        if (squared)
          (*squared)[oi] = -1.0;
        continue;
      }
      Observation obs;
      store.get_obs(obs_id, &obs);
      const double du = camera::horizontal_pixel_residual(K, obs.u, predicted.x());
      const double dv = static_cast<double>(obs.v) - predicted.y();
      const double error_sq = du * du + dv * dv;
      if (squared)
        (*squared)[oi] = error_sq;
      local.push_back(std::sqrt(error_sq));
    }
  }

  size_t total = 0;
  for (const auto& v : per_thread)
    total += v.size();
  errors.reserve(total);
  for (auto& v : per_thread)
    errors.insert(errors.end(), v.begin(), v.end());
  if (cache)
    cache->valid = true;
  return errors;
}

ReprojectionErrorStatistics compute_reproj_error_statistics(const std::vector<double>& errors,
                                                            std::vector<double>* scratch) {
  ReprojectionErrorStatistics result;
  result.count = errors.size();
  if (errors.empty())
    return result;
  scratch->assign(errors.begin(), errors.end());
  auto mid = scratch->begin() + static_cast<ptrdiff_t>(scratch->size() / 2);
  std::nth_element(scratch->begin(), mid, scratch->end());
  result.median = *mid;
  for (double& value : *scratch)
    value = std::abs(value - result.median);
  std::nth_element(scratch->begin(), mid, scratch->end());
  result.mad = *mid;
  return result;
}

namespace {

struct BAObsCandidate {
  Observation obs;
  int observation_id = -1;
  int ba_image_index = -1;
  int global_image_index = -1;
  int camera_index = -1;
  double reproj_error_px = 1e9;
  Eigen::Vector3d ray = Eigen::Vector3d::Zero();
};

struct BAObservationScore {
  double error;
  double time_gap = 0.0;
  double angle_gap = 0.0;
};

// Reused for every track while assembling one BA problem. A scene may contribute
// hundreds of thousands of tracks to a local BA, so keeping these buffers alive
// avoids repeated small heap allocations in the observation-selection loop.
struct BAObservationSelectionWorkspace {
  std::vector<BAObsCandidate> candidates;
  std::vector<BAObsCandidate> selected_observations;
  std::vector<int> order;
  std::vector<int> selected;
  std::vector<int> selected_cameras;
  std::vector<uint8_t> selected_mark;
  std::vector<BAObservationScore> scores;
};

// Preserve lower_bound's first-index behavior even for duplicate subset entries.
static std::vector<int> make_global_to_ba_index(int n_images, const std::vector<int>& images) {
  std::vector<int> index(static_cast<size_t>(n_images), -1);
  for (size_t bi = 0; bi < images.size(); ++bi)
    if (index[static_cast<size_t>(images[bi])] < 0)
      index[static_cast<size_t>(images[bi])] = static_cast<int>(bi);
  return index;
}

// Visit selected tracks in the legacy observation order without an O(all tracks) map.
static std::vector<int> ba_points_in_track_order(const std::vector<int>& point_to_track) {
  std::vector<int> order(point_to_track.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    if (point_to_track[a] != point_to_track[b])
      return point_to_track[a] < point_to_track[b];
    return a > b; // Legacy map used the last point when callers supplied duplicate track IDs.
  });
  order.erase(std::unique(order.begin(), order.end(),
                          [&](int a, int b) { return point_to_track[a] == point_to_track[b]; }),
              order.end());
  return order;
}

static const std::vector<BAObsCandidate>& select_track_observations_for_ba(
    const std::vector<Observation>& obs_buf, const std::vector<int>& global_to_ba_index,
    const std::vector<Eigen::Matrix3d>& poses_R, const std::vector<Eigen::Vector3d>& poses_C,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    const Eigen::Vector3d& X, int max_observations_per_track,
    BAObservationSelectionWorkspace* workspace,
    const std::vector<uint8_t>* required_image_mask = nullptr, int* n_considered_out = nullptr,
    int* n_required_considered_out = nullptr, int* n_required_selected_out = nullptr,
    const std::vector<int>* observation_ids = nullptr) {
  if (n_considered_out)
    *n_considered_out = 0;
  if (n_required_considered_out)
    *n_required_considered_out = 0;
  if (n_required_selected_out)
    *n_required_selected_out = 0;

  auto is_required_image = [&](int g) -> bool {
    return required_image_mask && g >= 0 && static_cast<size_t>(g) < required_image_mask->size() &&
           (*required_image_mask)[static_cast<size_t>(g)] != 0;
  };

  BAObservationSelectionWorkspace fallback_workspace;
  if (!workspace)
    workspace = &fallback_workspace;
  auto& cands = workspace->candidates;
  cands.clear();
  cands.reserve(obs_buf.size());
  for (size_t oi = 0; oi < obs_buf.size(); ++oi) {
    const auto& o = obs_buf[oi];
    const int g = static_cast<int>(o.image_index);
    if (g < 0 || static_cast<size_t>(g) >= global_to_ba_index.size() ||
        global_to_ba_index[static_cast<size_t>(g)] < 0)
      continue;
    BAObsCandidate c;
    c.obs = o;
    c.observation_id = observation_ids ? (*observation_ids)[oi] : -1;
    c.ba_image_index = global_to_ba_index[static_cast<size_t>(g)];
    c.global_image_index = g;
    c.camera_index = image_to_camera_index[static_cast<size_t>(g)];
    cands.push_back(c);
  }
  if (n_considered_out)
    *n_considered_out = static_cast<int>(cands.size());
  if (n_required_considered_out) {
    int n = 0;
    for (const auto& c : cands)
      if (is_required_image(c.global_image_index))
        ++n;
    *n_required_considered_out = n;
  }
  if (max_observations_per_track <= 0 ||
      static_cast<int>(cands.size()) <= max_observations_per_track) {
    if (n_required_selected_out) {
      int n = 0;
      for (const auto& c : cands)
        if (is_required_image(c.global_image_index))
          ++n;
      *n_required_selected_out = n;
    }
    workspace->selected_observations.assign(cands.begin(), cands.end());
    return workspace->selected_observations;
  }

  // Reprojection error and viewing ray affect only the sampling decision. Most short tracks
  // keep every observation, so avoid that geometry work for them entirely.
  for (auto& c : cands) {
    const int g = c.global_image_index;
    if (c.camera_index >= 0 && c.camera_index < static_cast<int>(cameras.size())) {
      const Eigen::Vector3d p =
          poses_R[static_cast<size_t>(g)] * (X - poses_C[static_cast<size_t>(g)]);
      Eigen::Vector2d predicted;
      if (camera::project_camera_point(cameras[static_cast<size_t>(c.camera_index)], p,
                                       &predicted)) {
        const double du = camera::horizontal_pixel_residual(
            cameras[static_cast<size_t>(c.camera_index)], c.obs.u, predicted.x());
        const double dv = static_cast<double>(c.obs.v) - predicted.y();
        c.reproj_error_px = std::sqrt(du * du + dv * dv);
      }
    }
    c.ray = (X - poses_C[static_cast<size_t>(g)]).normalized();
  }

  const int cap = std::max(2, max_observations_per_track);
  const int keep_min = std::min({3, cap, static_cast<int>(cands.size())});
  auto& order = workspace->order;
  order.resize(cands.size());
  std::iota(order.begin(), order.end(), 0);
  // Most tracks have only a few observations. Stable insertion sort avoids
  // stable_sort's temporary heap buffer for every sampled track while keeping
  // the exact tie order used by the observation-selection policy.
  const auto lower_reproj_error = [&](int a, int b) {
    return cands[a].reproj_error_px < cands[b].reproj_error_px;
  };
  if (order.size() <= 64) {
    for (size_t i = 1; i < order.size(); ++i) {
      const int value = order[i];
      size_t j = i;
      while (j > 0 && lower_reproj_error(value, order[j - 1])) {
        order[j] = order[j - 1];
        --j;
      }
      order[j] = value;
    }
  } else {
    std::stable_sort(order.begin(), order.end(), lower_reproj_error);
  }

  auto& selected = workspace->selected;
  selected.clear();
  selected.reserve(cap);
  auto& selected_cam = workspace->selected_cameras;
  selected_cam.clear();
  selected_cam.reserve(cap);
  auto& selected_mark = workspace->selected_mark;
  selected_mark.assign(cands.size(), 0);
  auto has_selected_cam = [&](int cam_idx) -> bool {
    return std::find(selected_cam.begin(), selected_cam.end(), cam_idx) != selected_cam.end();
  };

  // Phase 0 (hard constraint): in local BA, preserve at least one observation from variable
  // cameras if this track has any, so variable camera blocks keep direct constraints.
  if (required_image_mask && !required_image_mask->empty()) {
    int best_req = -1;
    double best_req_err = 1e18;
    for (size_t i = 0; i < cands.size(); ++i) {
      if (!is_required_image(cands[i].global_image_index))
        continue;
      if (cands[i].reproj_error_px < best_req_err) {
        best_req_err = cands[i].reproj_error_px;
        best_req = static_cast<int>(i);
      }
    }
    if (best_req >= 0) {
      selected.push_back(best_req);
      selected_mark[static_cast<size_t>(best_req)] = 1;
      if (!has_selected_cam(cands[static_cast<size_t>(best_req)].camera_index))
        selected_cam.push_back(cands[static_cast<size_t>(best_req)].camera_index);
    }
  }

  // Phase 0b: if required set has >=2 observations on this track, keep a second required
  // observation when possible to avoid collapsing to a single-view variable constraint.
  if (required_image_mask && !required_image_mask->empty()) {
    int required_count = 0;
    for (const auto& c : cands)
      if (is_required_image(c.global_image_index))
        ++required_count;
    if (required_count >= 2 && static_cast<int>(selected.size()) < keep_min) {
      int best_req2 = -1;
      double best_req2_score = -1e18;
      for (size_t i = 0; i < cands.size(); ++i) {
        if (selected_mark[i])
          continue;
        if (!is_required_image(cands[i].global_image_index))
          continue;
        const BAObsCandidate& c = cands[i];
        double angle_gap = 0.0;
        for (int sidx : selected) {
          const BAObsCandidate& s = cands[static_cast<size_t>(sidx)];
          const double cosv = std::max(-1.0, std::min(1.0, c.ray.dot(s.ray)));
          constexpr double kRad2Deg = 57.2957795130823208768;
          const double ang = std::acos(cosv) * kRad2Deg;
          angle_gap = std::max(angle_gap, std::min(1.0, ang / 20.0));
        }
        const double score = -std::min(1.0, c.reproj_error_px / 8.0) + 0.6 * angle_gap;
        if (score > best_req2_score) {
          best_req2_score = score;
          best_req2 = static_cast<int>(i);
        }
      }
      if (best_req2 >= 0) {
        selected.push_back(best_req2);
        selected_mark[static_cast<size_t>(best_req2)] = 1;
        if (!has_selected_cam(cands[static_cast<size_t>(best_req2)].camera_index))
          selected_cam.push_back(cands[static_cast<size_t>(best_req2)].camera_index);
      }
    }
  }
  for (int idx : order) {
    if (static_cast<int>(selected.size()) >= keep_min)
      break;
    if (selected_mark[static_cast<size_t>(idx)])
      continue;
    if (!has_selected_cam(cands[idx].camera_index)) {
      selected.push_back(idx);
      selected_mark[static_cast<size_t>(idx)] = 1;
      selected_cam.push_back(cands[idx].camera_index);
    }
  }
  for (int idx : order) {
    if (static_cast<int>(selected.size()) >= keep_min)
      break;
    if (!selected_mark[static_cast<size_t>(idx)]) {
      selected.push_back(idx);
      selected_mark[static_cast<size_t>(idx)] = 1;
      if (!has_selected_cam(cands[idx].camera_index))
        selected_cam.push_back(cands[idx].camera_index);
    }
  }

  auto& scores = workspace->scores;
  const auto update_gaps = [&](int selected_index) {
    const auto& s = cands[static_cast<size_t>(selected_index)];
    for (size_t i = 0; i < cands.size(); ++i) {
      if (selected_mark[i])
        continue;
      auto& score = scores[i];
      const auto& c = cands[i];
      if (score.time_gap < 1.0) {
        score.time_gap =
            std::max(score.time_gap,
                     std::min(1.0, std::abs(c.global_image_index - s.global_image_index) / 50.0));
      }
      if (score.angle_gap < 1.0) {
        const double cosv = std::max(-1.0, std::min(1.0, c.ray.dot(s.ray)));
        constexpr double kRad2Deg = 57.2957795130823208768;
        const double ang = std::acos(cosv) * kRad2Deg;
        score.angle_gap = std::max(score.angle_gap, std::min(1.0, ang / 20.0));
      }
    }
  };
  if (static_cast<int>(selected.size()) < cap) {
    scores.clear();
    scores.reserve(cands.size());
    for (const auto& c : cands)
      scores.push_back({-std::min(1.0, c.reproj_error_px / 8.0)});
    for (int idx : selected)
      update_gaps(idx);
  }

  while (static_cast<int>(selected.size()) < cap) {
    int best_idx = -1;
    double best_score = -1e18;
    for (size_t i = 0; i < cands.size(); ++i) {
      if (selected_mark[i])
        continue;
      const BAObsCandidate& c = cands[i];
      const double cam_term = has_selected_cam(c.camera_index) ? 0.0 : 0.8;
      const auto& parts = scores[i];
      const double score =
          1.0 + parts.error + cam_term + 0.35 * parts.time_gap + 0.45 * parts.angle_gap;
      if (score > best_score) {
        best_score = score;
        best_idx = static_cast<int>(i);
      }
    }
    if (best_idx < 0)
      break;
    selected.push_back(best_idx);
    selected_mark[static_cast<size_t>(best_idx)] = 1;
    if (!has_selected_cam(cands[static_cast<size_t>(best_idx)].camera_index))
      selected_cam.push_back(cands[static_cast<size_t>(best_idx)].camera_index);
    // Existing maxima stay valid. Evaluate only pairs involving the new selection.
    if (static_cast<int>(selected.size()) < cap)
      update_gaps(best_idx);
  }

  auto& out = workspace->selected_observations;
  out.clear();
  out.reserve(selected.size());
  for (int idx : selected)
    out.push_back(cands[static_cast<size_t>(idx)]);
  std::sort(out.begin(), out.end(), [](const BAObsCandidate& a, const BAObsCandidate& b) {
    return a.global_image_index < b.global_image_index;
  });
  if (n_required_selected_out) {
    int n = 0;
    for (const auto& c : out)
      if (is_required_image(c.global_image_index))
        ++n;
    *n_required_selected_out = n;
  }
  return out;
}

/// Same projection as `collect_reproj_errors`, plus cheirality skips — for step-wise pipeline
/// debug.
struct PipelineReprojStats {
  int n_obs = 0;                ///< valid observations used in sums
  int n_skipped_behind = 0;     ///< triangulated obs skipped (depth ≤ 0)
  double sum_euclidean = 0.0;   ///< sum of per-obs Euclidean px
  double sum_sq_residual = 0.0; ///< sum of (du²+dv²) = sum of e²
  double max_euclidean_px = 0.0;
};

static PipelineReprojStats compute_pipeline_reproj_stats(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index) {
  PipelineReprojStats s;
  const int n_images = store.num_images();
  if (static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images ||
      static_cast<int>(image_to_camera_index.size()) != n_images)
    return s;
  for (size_t i = 0; i < store.num_observations(); ++i) {
    const int obs_id = static_cast<int>(i);
    if (!store.is_obs_valid(obs_id))
      continue;
    Observation obs;
    store.get_obs(obs_id, &obs);
    const int im = static_cast<int>(obs.image_index);
    if (im < 0 || im >= n_images || !registered[static_cast<size_t>(im)])
      continue;
    const int tid = store.obs_track_id(obs_id);
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    float tx, ty, tz;
    store.get_track_xyz(tid, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    const Eigen::Matrix3d& R = poses_R[static_cast<size_t>(im)];
    const Eigen::Vector3d& C = poses_C[static_cast<size_t>(im)];
    Eigen::Vector3d p = R * (X - C);
    const int cam_ix = image_to_camera_index[static_cast<size_t>(im)];
    if (cam_ix < 0 || cam_ix >= static_cast<int>(cameras.size()))
      continue;
    const camera::Intrinsics& K = cameras[static_cast<size_t>(cam_ix)];
    if (!observation_in_front(K, R, C, X, static_cast<double>(obs.u), static_cast<double>(obs.v))) {
      ++s.n_skipped_behind;
      continue;
    }
    Eigen::Vector2d predicted;
    if (!camera::project_camera_point(K, p, &predicted)) {
      ++s.n_skipped_behind;
      continue;
    }
    const double u_pred = predicted.x();
    const double v_pred = predicted.y();
    const double du = camera::horizontal_pixel_residual(K, obs.u, u_pred);
    const double dv = static_cast<double>(obs.v) - v_pred;
    const double e = std::sqrt(du * du + dv * dv);
    ++s.n_obs;
    s.sum_euclidean += e;
    s.sum_sq_residual += du * du + dv * dv;
    if (e > s.max_euclidean_px)
      s.max_euclidean_px = e;
  }
  return s;
}

// #region agent log
static void agent_log_pipeline_reproj_step(const char* step, int sfm_iter, int num_registered,
                                           const PipelineReprojStats& st) {
  const double mean_e = (st.n_obs > 0) ? (st.sum_euclidean / static_cast<double>(st.n_obs)) : 0.0;
  // Match Ceres bundle_adjustment_analytic: sqrt(2*cost/n_residuals) with 2 residuals per obs.
  const double rmse_ceres_equiv =
      (st.n_obs > 0) ? std::sqrt(st.sum_sq_residual / (2.0 * static_cast<double>(st.n_obs))) : 0.0;
  LOG(INFO) << "[reproj_diag] step=" << step << "  sfm_iter=" << sfm_iter
            << "  registered=" << num_registered << "  n_obs=" << st.n_obs
            << "  n_behind=" << st.n_skipped_behind << "  mean_e_px=" << mean_e
            << "  rmse_ceres_equiv_px=" << rmse_ceres_equiv << "  max_e_px=" << st.max_euclidean_px;
}
// #endregion

/// Return image indices to optimize for local BA: new_registered + most connected neighbors (by
/// shared tracks), up to local_ba_window.
std::vector<int> choose_local_ba_indices_by_connectivity(
    const TrackStore& store, const std::vector<bool>& registered,
    const std::vector<int>& new_registered_indices, int local_ba_window) {
  const int n_images = store.num_images();
  if (n_images == 0 || static_cast<int>(registered.size()) != n_images || local_ba_window <= 0)
    return {};
  std::set<int> optimize_set;
  for (int im : new_registered_indices)
    if (im >= 0 && im < n_images && registered[static_cast<size_t>(im)])
      optimize_set.insert(im);
  std::vector<int> reg_list;
  for (int i = 0; i < n_images; ++i)
    if (registered[static_cast<size_t>(i)])
      reg_list.push_back(i);
  if (reg_list.size() <= static_cast<size_t>(local_ba_window))
    return reg_list;
  std::unordered_map<int, int> shared_count;
  std::vector<int> track_ids_conn; // hoisted — reused across images
  for (int im : reg_list) {
    if (optimize_set.count(im))
      continue;
    track_ids_conn.clear();
    store.get_image_track_observations(im, &track_ids_conn, nullptr);
    int count = 0;
    for (int tid : track_ids_conn) {
      if (!store.track_has_triangulated_xyz(tid))
        continue;
      const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
      for (int obs_id : track_obs_ids) {
        if (!store.is_obs_valid(obs_id))
          continue;
        const int oim = static_cast<int>(store.obs_image_index(obs_id));
        if (optimize_set.count(oim)) {
          ++count;
          break;
        }
      }
    }
    shared_count[im] = count;
  }
  std::vector<std::pair<int, int>> by_count(shared_count.begin(), shared_count.end());
  std::sort(by_count.begin(), by_count.end(),
            [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
              return a.second > b.second;
            });
  for (const auto& p : by_count) {
    if (static_cast<int>(optimize_set.size()) >= local_ba_window)
      break;
    optimize_set.insert(p.first);
  }
  return std::vector<int>(optimize_set.begin(), optimize_set.end());
}

int count_two_view_valid_tracks(const TrackStore& store, int im0, int im1) {
  const uint32_t uim0 = static_cast<uint32_t>(im0), uim1 = static_cast<uint32_t>(im1);
  int n = 0;
  for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
    const int tid = static_cast<int>(ti);
    if (!store.is_track_valid(tid))
      continue;
    bool has0 = false, has1 = false;
    const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const uint32_t image_index = store.obs_image_index(obs_id);
      if (image_index == uim0)
        has0 = true;
      if (image_index == uim1)
        has1 = true;
    }
    if (has0 && has1)
      ++n;
  }
  return n;
}

// ─────────────────────────────────────────────────────────────────────────────
// COLMAP-style initial pair selection helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Load geo for pair (im0, im1); geo files are always stored as min_max.isat_geo.
/// If im0 > im1 the stored pose is inverted so that im0 is always the reference camera.
// Returns kOk and fills R/t on success; otherwise returns status and leaves R/t untouched.
GeoLoadStatus load_pair_geo_flexible(const std::string& dir, int im0, int im1, Eigen::Matrix3d* R,
                                     Eigen::Vector3d* t) {
  const int lo = std::min(im0, im1);
  const int hi = std::max(im0, im1);
  const std::string path = dir + std::to_string(lo) + "_" + std::to_string(hi) + ".isat_geo";
  Eigen::Matrix3d R_file;
  Eigen::Vector3d t_file;
  const GeoLoadStatus st = load_pair_geo_ex(path, &R_file, &t_file);
  if (st != GeoLoadStatus::kOk)
    return st;
  if (im0 == lo) {
    // File stores lo→hi; caller wants im0→im1, same direction
    *R = R_file;
    *t = t_file;
  } else {
    // File stores lo→hi (= im1→im0); invert so im0 is reference
    *R = R_file.transpose();
    *t = -(R_file.transpose() * t_file);
  }
  return GeoLoadStatus::kOk;
}

/// Rank all images by total correspondence count (sum over tracks of (track_len - 1)).
/// More correspondences = better hub image for initialization.
/// Returns {image_index, correspondence_count} sorted descending.
std::vector<std::pair<int, int>> find_initial_first_images(const TrackStore& store) {
  const int n = store.num_images();
  std::vector<std::pair<int, int>> result;
  result.reserve(static_cast<size_t>(n));
  for (int im = 0; im < n; ++im) {
    std::vector<int> track_ids;
    store.get_image_track_observations(im, &track_ids, nullptr);
    int corr_count = 0;
    for (int tid : track_ids) {
      if (!store.is_track_valid(tid))
        continue;
      int n_alive_obs = 0;
      const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
      for (int obs_id : track_obs_ids) {
        if (store.is_obs_valid(obs_id))
          ++n_alive_obs;
      }
      corr_count += std::max(0, n_alive_obs - 1);
    }
    if (corr_count > 0)
      result.push_back({im, corr_count});
  }
  std::sort(result.begin(), result.end(),
            [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
              return a.second > b.second;
            });
  return result;
}

std::vector<double> build_init_median_angle_schedule(double min_median_angle_deg) {
  if (min_median_angle_deg <= 0.0)
    return {0.0};

  std::vector<double> schedule;
  schedule.push_back(min_median_angle_deg);

  // Strict-first, then progressively relax for low-parallax datasets (e.g. ETH3D).
  // Keep 10° as the lower bound to avoid collapsing to very weak baselines.
  if (min_median_angle_deg > 20.0)
    schedule.push_back(std::max(20.0, min_median_angle_deg * 0.67));
  if (min_median_angle_deg > 15.0)
    schedule.push_back(15.0);
  if (min_median_angle_deg > 10.0)
    schedule.push_back(10.0);

  // Deduplicate near-identical entries caused by rounding or small input values.
  std::vector<double> uniq;
  uniq.reserve(schedule.size());
  for (double v : schedule) {
    bool exists = false;
    for (double u : uniq) {
      if (std::abs(u - v) < 1e-6) {
        exists = true;
        break;
      }
    }
    if (!exists)
      uniq.push_back(v);
  }
  return uniq;
}

/// Trial result for an initial pair candidate (no store mutation).
struct InitPairTrialResult {
  bool success = false;
  Eigen::Matrix3d R1 = Eigen::Matrix3d::Identity();
  Eigen::Vector3d C1 = Eigen::Vector3d::Zero();
  double rmse_px = 1e9;
  double reproject_px = 1e9;
  int n_inlier_tracks = 0;
  int n_triangulated = 0;
  std::vector<std::pair<int, Eigen::Vector3d>> track_xyz; ///< inlier track_id -> refined XYZ
  std::unordered_set<int> inlier_track_ids;               ///< set version for O(1) lookup
  bool has_bootstrap_intrinsics = false;
  camera::Intrinsics bootstrap_camera0;
  camera::Intrinsics bootstrap_camera1;
};

/// Try an initial pair WITHOUT mutating the store. Estimates R/t from shared track
/// correspondences via 5-pt RANSAC (poselib) with prior K, triangulates inliers into
/// a local buffer, runs BA locally, checks quality. Returns trial result.
InitPairTrialResult try_initial_pair_candidate(const TrackStore& store, int im0, int im1,
                                               const std::vector<camera::Intrinsics>& cameras,
                                               const std::vector<int>& image_to_camera_index,
                                               int min_tracks_for_intital_pair, int min_num_inliers,
                                               double max_forward_motion, double ba_rmse_max,
                                               double outlier_thresh_px, double min_angle_deg,
                                               double max_angle_deg, double min_median_angle_deg,
                                               BASnapshotSession* snapshot_session,
                                               const InitialPoses* fixed_pose = nullptr) {

  const double kPi = 3.141592653589793;
  const double min_angle_rad_q = min_angle_deg * (kPi / 180.0);
  const double max_angle_rad_q = max_angle_deg * (kPi / 180.0);

  InitPairTrialResult result;

  if (im0 < 0 || im1 < 0 || im0 >= static_cast<int>(image_to_camera_index.size()) ||
      im1 >= static_cast<int>(image_to_camera_index.size()))
    return result;
  const int cam_index0 = image_to_camera_index[static_cast<size_t>(im0)];
  const int cam_index1 = image_to_camera_index[static_cast<size_t>(im1)];
  if (cam_index0 < 0 || cam_index1 < 0 || cam_index0 >= static_cast<int>(cameras.size()) ||
      cam_index1 >= static_cast<int>(cameras.size()))
    return result;
  // Keep trial-local copies.  A successful uncalibrated bootstrap is committed
  // only after every initial-pair quality gate passes.
  camera::Intrinsics K0 = cameras[static_cast<size_t>(cam_index0)];
  camera::Intrinsics K1 = cameras[static_cast<size_t>(cam_index1)];
  const uint32_t uim0 = static_cast<uint32_t>(im0);
  const uint32_t uim1 = static_cast<uint32_t>(im1);

  // 1. Collect ALL shared track pixel correspondences (raw pixel coords).
  struct TrackCorr {
    int tid;
    double u0, v0, u1, v1;
  };
  std::vector<TrackCorr> corrs;
  std::vector<Observation> obs_buf;
  for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
    const int tid = static_cast<int>(ti);
    if (!store.is_track_valid(tid))
      continue;
    double u0 = 0, v0 = 0, u1 = 0, v1 = 0;
    bool has0 = false, has1 = false;
    const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const uint32_t image_index = store.obs_image_index(obs_id);
      if (image_index == uim0) {
        u0 = static_cast<double>(store.obs_u(obs_id));
        v0 = static_cast<double>(store.obs_v(obs_id));
        has0 = true;
      }
      if (image_index == uim1) {
        u1 = static_cast<double>(store.obs_u(obs_id));
        v1 = static_cast<double>(store.obs_v(obs_id));
        has1 = true;
      }
    }
    if (!has0 || !has1)
      continue;
    corrs.push_back({tid, u0, v0, u1, v1});
  }

  if (static_cast<int>(corrs.size()) < min_tracks_for_intital_pair) {
    DLOG(INFO) << "    pair (" << im0 << "," << im1 << "): only " << corrs.size()
               << " shared tracks (need " << min_tracks_for_intital_pair << ")";
    return result;
  }

  // Fisheye pairs must already have checked user initials. Brown may still
  // recover a missing focal from F. Distortion of 0 is valid when the user
  // supplied it explicitly.
  if (K0.is_equirectangular() != K1.is_equirectangular() ||
      ((K0.is_fisheye() || K1.is_fisheye()) &&
       (K0.is_equirectangular() || K1.is_equirectangular()))) {
    LOG(INFO) << "    pair (" << im0 << "," << im1
              << "): REJECTED (panorama and center cameras cannot share a project)";
    return result;
  }
  if (K0.is_fisheye() || K1.is_fisheye()) {
    std::string reason0;
    std::string reason1;
    if (!model_geometry_camera_ready(K0, &reason0) || !model_geometry_camera_ready(K1, &reason1)) {
      LOG(INFO) << "    pair (" << im0 << "," << im1
                << "): REJECTED (fisheye-involving pair needs usable initials: "
                << (reason0.empty() ? reason1 : reason0) << ")";
      return result;
    }
  }
  // 2. If calibration is missing, initialize it from the raw pixel matches.
  // Brown uses F -> focal.
  const bool needs_bootstrap =
      !K0.is_fisheye() && !K1.is_fisheye() && (!K0.is_valid() || !K1.is_valid());
  if (needs_bootstrap) {
    std::vector<BootstrapMatch> bootstrap_matches;
    bootstrap_matches.reserve(corrs.size());
    for (const auto& c : corrs)
      bootstrap_matches.push_back({c.u0, c.v0, c.u1, c.v1});

    IntrinsicsBootstrapOptions bootstrap_options;
    bootstrap_options.min_matches = std::max(8, min_num_inliers);
    bootstrap_options.min_inlier_ratio = 0.45;
    bootstrap_options.ransac_iterations = 2000;
    const auto bootstrap = bootstrap_pair_intrinsics(bootstrap_matches, K0, K1, bootstrap_options);
    if (!bootstrap.ok || !bootstrap.observable) {
      LOG(INFO) << "    pair (" << im0 << "," << im1
                << "): REJECTED (intrinsics bootstrap unavailable: "
                << (bootstrap.failure_reason.empty() ? "unknown" : bootstrap.failure_reason) << ")";
      return result;
    }
    K0 = bootstrap.camera1;
    K1 = bootstrap.camera2;
    result.has_bootstrap_intrinsics = true;
    result.bootstrap_camera0 = K0;
    result.bootstrap_camera1 = K1;
  }
  if (!K0.is_valid() || !K1.is_valid()) {
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): REJECTED (invalid camera intrinsics)";
    return result;
  }

  InitialPoses stored_pose;
  const InitialPoses* pose_lock = fixed_pose;
  if (!pose_lock && g_stored_relative_poses) {
    if (!fill_stored_initial_pose(im0, im1, &stored_pose)) {
      LOG(INFO) << "    pair (" << im0 << "," << im1
                << "): REJECTED (stored geometry pose missing)";
      return result;
    }
    pose_lock = &stored_pose;
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): using stored geometry pose";
  }

  // 3. Estimate relative pose via 5-pt RANSAC with the camera model.
  Eigen::Matrix3d R;
  Eigen::Vector3d C1;
  std::vector<int> track_ids;
  std::vector<Eigen::Vector3d> points3d;
  {
    std::vector<poselib::Point2D> x0_pts, x1_pts;
    x0_pts.reserve(corrs.size());
    x1_pts.reserve(corrs.size());
    for (const auto& c : corrs) {
      const double offset0 = K0.is_equirectangular() ? 0.5 : 0.0;
      const double offset1 = K1.is_equirectangular() ? 0.5 : 0.0;
      x0_pts.push_back({c.u0 + offset0, c.v0 + offset0});
      x1_pts.push_back({c.u1 + offset1, c.v1 + offset1});
    }

    const bool camera_aware =
        g_pipeline_camera_mode
            ? g_pipeline_camera_mode->camera_aware
            : (K0.is_fisheye() || K1.is_fisheye() || K0.is_equirectangular() ||
               K1.is_equirectangular() ||
               std::any_of(cameras.begin(), cameras.end(), [](const camera::Intrinsics& K) {
                 return K.is_fisheye() || K.is_equirectangular();
               }));
    poselib::Camera cam0_pl =
        camera_aware ? poselib_camera_from_intrinsics(K0)
                     : poselib::Camera(poselib::CameraModelId::PINHOLE,
                                       {K0.fx, K0.fy, K0.cx, K0.cy});
    poselib::Camera cam1_pl =
        camera_aware ? poselib_camera_from_intrinsics(K1)
                     : poselib::Camera(poselib::CameraModelId::PINHOLE,
                                       {K1.fx, K1.fy, K1.cx, K1.cy});
    poselib::RelativePoseOptions opt;
    opt.max_error = outlier_thresh_px;
    opt.ransac.max_iterations = 2000;
    opt.ransac.min_iterations = 100;
    opt.bundle.max_iterations = 250;
    opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
    opt.bundle.loss_scale = outlier_thresh_px;
    if (sfm_random_seed() >= 0)
      opt.ransac.seed = static_cast<unsigned long>(sfm_random_seed());

    poselib::CameraPose pose;
    std::vector<char> pl_inliers;
    const bool spherical = K0.is_equirectangular() || K1.is_equirectangular();
    poselib::RansacStats stats{};
    if (pose_lock) {
      const Eigen::Quaterniond q(pose_lock->R1);
      pose.q = Eigen::Vector4d(q.w(), q.x(), q.y(), q.z());
      pose.t = -pose_lock->R1 * pose_lock->C1;
      pl_inliers.assign(corrs.size(), 0);
      for (size_t ci = 0; ci < corrs.size(); ++ci) {
        const auto& c = corrs[ci];
        Eigen::Vector3d b0, b1, X;
        Eigen::Vector2d p0, p1;
        if (!camera::pixel_to_bearing(K0, Eigen::Vector2d(c.u0, c.v0), &b0) ||
            !camera::pixel_to_bearing(K1, Eigen::Vector2d(c.u1, c.v1), &b1) ||
            !triangulate_bearings(b0, b1, pose_lock->R1, pose.t, &X))
          continue;
        if (!camera::project_camera_point(K0, X, &p0) ||
            !camera::project_camera_point(K1, pose_lock->R1 * (X - pose_lock->C1), &p1))
          continue;
        if ((p0 - Eigen::Vector2d(c.u0, c.v0)).norm() <= outlier_thresh_px &&
            (p1 - Eigen::Vector2d(c.u1, c.v1)).norm() <= outlier_thresh_px) {
          pl_inliers[ci] = 1;
          ++stats.num_inliers;
        }
      }
    } else {
      stats = spherical
                  ? poselib::ransac_relpose(x0_pts, x1_pts, cam0_pl, cam1_pl, opt, &pose,
                                            &pl_inliers)
                  : poselib::estimate_relative_pose(x0_pts, x1_pts, cam0_pl, cam1_pl, opt, &pose,
                                                    &pl_inliers);
    }

    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): E-RANSAC inliers=" << stats.num_inliers
              << "/" << corrs.size();

    if (static_cast<int>(stats.num_inliers) < min_num_inliers) {
      LOG(INFO) << "    pair (" << im0 << "," << im1
                << "): REJECTED (E-RANSAC inliers too few, need " << min_num_inliers << ")";
      return result;
    }

    // COLMAP-style forward-motion gate.
    // t is up-to-scale; forwardness ratio uses direction only.
    const Eigen::Vector3d t01 = pose.t;
    const double t_norm = t01.norm();
    if (t_norm <= 1e-12) {
      LOG(INFO) << "    pair (" << im0 << "," << im1 << "): REJECTED (invalid relative t)";
      return result;
    }
    const double forward_motion = std::abs(t01.z()) / t_norm;
    if (!spherical && max_forward_motion > 0.0 && forward_motion >= max_forward_motion) {
      LOG(INFO) << "    pair (" << im0 << "," << im1 << "): REJECTED (forward motion "
                << forward_motion << " >= " << max_forward_motion << ")";
      return result;
    }

    // Apply inlier mask: keep only RANSAC inliers for triangulation.
    std::vector<TrackCorr> inlier_corrs;
    inlier_corrs.reserve(static_cast<size_t>(stats.num_inliers));
    for (size_t ci = 0; ci < corrs.size(); ++ci) {
      if (pl_inliers[ci])
        inlier_corrs.push_back(corrs[ci]);
    }
    corrs = std::move(inlier_corrs);

    R = pose.R();
    C1 = -R.transpose() * pose.t;
    if (pose_lock) {
      R = pose_lock->R1;
      C1 = pose_lock->C1;
    }
  }

  // 4. Triangulate RANSAC-inlier tracks into LOCAL buffer (no store mutation).
  const bool spherical_pair = K0.is_equirectangular() || K1.is_equirectangular();
  const bool fisheye_pair = K0.is_fisheye() || K1.is_fisheye();
  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d C0 = Eigen::Vector3d::Zero();
  for (const auto& c : corrs) {
    // Fisheye and panorama triangulate from model bearings so theta > 90 deg
    // observations are not lost by a virtual-pinhole conversion. Brown keeps
    // the existing virtual-pinhole two-view triangulation.
    const Eigen::Vector3d t_cam = -R * C1;
    Eigen::Vector3d X;
    if (spherical_pair || fisheye_pair) {
      Eigen::Vector3d b0, b1;
      if (!camera::pixel_to_bearing(K0, Eigen::Vector2d(c.u0, c.v0), &b0) ||
          !camera::pixel_to_bearing(K1, Eigen::Vector2d(c.u1, c.v1), &b1) ||
          !triangulate_bearings(b0, b1, R, t_cam, &X))
        continue;
    } else {
      Eigen::Vector2d n0, n1;
      if (!camera::pixel_to_virtual_pinhole(K0, Eigen::Vector2d(c.u0, c.v0), &n0) ||
          !camera::pixel_to_virtual_pinhole(K1, Eigen::Vector2d(c.u1, c.v1), &n1))
        continue;
      X = triangulate_point(n0, n1, R, t_cam);
    }

    // ── Pre-BA geometric filters ─────────────────────────────────────────
    // Cheirality — Brown uses camera z; fisheye uses observation-ray depth.
    Eigen::Vector3d X_in_cam1_pre = R * (X - C1);
    if (fisheye_pair) {
      if (!observation_in_front(K0, R0, C0, X, c.u0, c.v0) ||
          !observation_in_front(K1, R, C1, X, c.u1, c.v1))
        continue;
    } else if (!spherical_pair) {
      if (X(2) <= 1e-9)
        continue;
      if (X_in_cam1_pre(2) <= 1e-9)
        continue;
    }

    // Triangulation angle must be in [min_angle_deg, max_angle_deg].
    {
      Eigen::Vector3d r0_dir = X.normalized();
      Eigen::Vector3d r1_dir = (X - C1).normalized();
      double cos_a = std::max(-1.0, std::min(1.0, r0_dir.dot(r1_dir)));
      double ang = std::acos(cos_a);
      if (ang > max_angle_rad_q || ang < min_angle_rad_q)
        continue;
    }
    // ────────────────────────────────────────────────────────────────────

    track_ids.push_back(c.tid);
    points3d.push_back(X);
  }
  result.n_triangulated = static_cast<int>(track_ids.size());

  if (track_ids.size() < 8u) {
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): only " << track_ids.size()
              << " triangulated tracks (need >=8)";
    return result;
  }

  // 5. Two-view BA with local data (no store mutation)
  int c0 = cam_index0, c1 = cam_index1;
  std::vector<camera::Intrinsics> ba_cameras;
  std::vector<int> ba_image_camera_index(2);
  if (c0 == c1) {
    // Use the trial-local calibration.  In particular, a successful
    // bootstrap must be evaluated with the same focal/distortion values that
    // were used by the camera-aware pose and triangulation stages.
    ba_cameras.push_back(K0);
    ba_image_camera_index[0] = ba_image_camera_index[1] = 0;
  } else {
    ba_cameras.push_back(K0);
    ba_cameras.push_back(K1);
    ba_image_camera_index[0] = 0;
    ba_image_camera_index[1] = 1;
  }

  BAInput ba_in;
  ba_in.poses_R = {Eigen::Matrix3d::Identity(), R};
  ba_in.poses_C = {Eigen::Vector3d::Zero(), C1};
  ba_in.image_camera_index = ba_image_camera_index;
  ba_in.cameras = ba_cameras;
  ba_in.optimize_intrinsics = false;
  ba_in.fix_pose = {true, pose_lock != nullptr};
  ba_in.fix_point.resize(track_ids.size(), false);
  ba_in.points3d = points3d;

  for (size_t i = 0; i < track_ids.size(); ++i) {
    obs_buf.clear();
    const auto& track_obs_ids = store.track_all_obs_ids_view(track_ids[i]);
    obs_buf.reserve(track_obs_ids.size());
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      Observation o;
      o.image_index = store.obs_image_index(obs_id);
      o.feature_id = store.obs_feature_id(obs_id);
      o.u = store.obs_u(obs_id);
      o.v = store.obs_v(obs_id);
      o.scale = store.obs_scale(obs_id);
      obs_buf.push_back(o);
    }
    const int pt_idx = static_cast<int>(i);
    for (const auto& o : obs_buf) {
      const double sigma_feat = (o.scale > 1e-6f) ? static_cast<double>(o.scale) : 1.0;
      const double std_sigma_obs_px = sigma_to_ba_stddev(sigma_feat);
      if (o.image_index == uim0) {
        BAObservation bo;
        bo.image_index = 0;
        bo.point_index = pt_idx;
        bo.u = static_cast<double>(o.u);
        bo.v = static_cast<double>(o.v);
        bo.std_sigma_obs_px = std_sigma_obs_px;
        ba_in.observations.push_back(bo);
      } else if (o.image_index == uim1) {
        BAObservation bo;
        bo.image_index = 1;
        bo.point_index = pt_idx;
        bo.u = static_cast<double>(o.u);
        bo.v = static_cast<double>(o.v);
        bo.std_sigma_obs_px = std_sigma_obs_px;
        ba_in.observations.push_back(bo);
      }
    }
  }

  BAResult ba_out;
  const int kIterForInitialBA = 500;
  BASnapshotMetadata snapshot_metadata;
  if (snapshot_session && snapshot_session->enabled()) {
    snapshot_metadata.problem_kind = "two_view";
    snapshot_metadata.pipeline_stage = "initial_pair_candidate";
    snapshot_metadata.sfm_iteration = 2;
    snapshot_metadata.registered_images = 2;
    snapshot_metadata.reference_is_ceres = true;
    snapshot_metadata.tags["backend"] = "ceres";
    snapshot_metadata.tags["image_a"] = std::to_string(im0);
    snapshot_metadata.tags["image_b"] = std::to_string(im1);
    snapshot_metadata.tags["snapshot_tag"] = "";
  }
  configure_pipeline_ba(&ba_in);
  const bool ba_ok = global_bundle_analytic(ba_in, &ba_out, kIterForInitialBA);
  capture_ba_snapshot_after_solve(snapshot_session, ba_in, &ba_out, ba_ok, snapshot_metadata);
  if (!ba_ok) {
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): BA failed";
    return result;
  }
  result.rmse_px = ba_out.rmse_px;
  R = ba_out.poses_R[1];
  C1 = ba_out.poses_C[1];
  if (pose_lock) {
    R = pose_lock->R1;
    C1 = pose_lock->C1;
  }

  // 6. Adaptive inlier selection via MAD-based reprojection threshold.
  //
  // Using a fixed pixel threshold is unreliable at this stage because the initial
  // focal length estimate may be off by 5-15%, introducing a systematic reproj
  // bias proportional to image_diag * (f_err/f).  Instead we use the sample
  // distribution itself to set the cutoff:
  //
  //   threshold = median(errors) + k * 1.4826 * MAD(errors)
  //
  // MAD has 50% breakdown point — up to half the points can be outliers without
  // distorting the estimate.  We try k = 3.0, 3.5, 4.0 progressively until we
  // have enough inliers; if still too few, fall back to the p99 error quantile.
  //
  // Hard floor / ceiling: threshold is clamped to [2 px, 50 px] to avoid
  // degenerate cases (near-zero MAD when most points are perfect, or huge MAD
  // when reconstruction is poor).

  // Per-point geometry check + reprojection error (max over both views).
  struct PointQuality {
    size_t idx;           // index into track_ids / ba_out.points3d
    double max_reproj_px; // max reprojection error over both views
  };
  std::vector<PointQuality> pt_quality;
  pt_quality.reserve(ba_out.points3d.size());

  for (size_t i = 0; i < ba_out.points3d.size() && i < track_ids.size(); ++i) {
    const Eigen::Vector3d& X = ba_out.points3d[i];

    // Step 1: Cheirality — Brown keeps camera z; fisheye uses ray depth.
    Eigen::Vector3d p1_q = R * (X - C1);
    if (fisheye_pair) {
      bool front0 = false;
      bool front1 = false;
      obs_buf.clear();
      const auto& track_obs_ids_front = store.track_all_obs_ids_view(track_ids[i]);
      for (int obs_id : track_obs_ids_front) {
        if (!store.is_obs_valid(obs_id))
          continue;
        const uint32_t image_index = store.obs_image_index(obs_id);
        const double u = static_cast<double>(store.obs_u(obs_id));
        const double v = static_cast<double>(store.obs_v(obs_id));
        if (image_index == uim0)
          front0 = observation_in_front(K0, R0, C0, X, u, v);
        else if (image_index == uim1)
          front1 = observation_in_front(K1, R, C1, X, u, v);
      }
      if (!front0 || !front1)
        continue;
    } else if (!spherical_pair) {
      if (X(2) <= 1e-9)
        continue;
      if (p1_q(2) <= 1e-9)
        continue;
    }

    // Step 2: Max angle (<= 60°).  Step 3: Min angle (>= min_angle_deg).
    // Double-check after BA: point positions may shift slightly.
    {
      Eigen::Vector3d r0_q = X.normalized();
      Eigen::Vector3d r1_q = (X - C1).normalized();
      double cos_a_q = std::max(-1.0, std::min(1.0, r0_q.dot(r1_q)));
      double ang_q = std::acos(cos_a_q);
      if (ang_q > max_angle_rad_q || ang_q < min_angle_rad_q)
        continue;
    }

    // Compute reprojection errors for both views.
    Eigen::Vector2d pixel0_q, pixel1_q;
    if (!camera::project_camera_point(K0, X, &pixel0_q) ||
        !camera::project_camera_point(K1, p1_q, &pixel1_q))
      continue;
    const double u0_pred = pixel0_q.x();
    const double v0_pred = pixel0_q.y();
    const double u1_pred = pixel1_q.x();
    const double v1_pred = pixel1_q.y();

    // TODO，这里图像内参应该加上图像的宽高，这样可以剔除外面的点
    obs_buf.clear();
    const auto& track_obs_ids_q = store.track_all_obs_ids_view(track_ids[i]);
    obs_buf.reserve(track_obs_ids_q.size());
    for (int obs_id : track_obs_ids_q) {
      if (!store.is_obs_valid(obs_id))
        continue;
      Observation o;
      o.image_index = store.obs_image_index(obs_id);
      o.feature_id = store.obs_feature_id(obs_id);
      o.u = store.obs_u(obs_id);
      o.v = store.obs_v(obs_id);
      o.scale = store.obs_scale(obs_id);
      obs_buf.push_back(o);
    }
    double max_e = 0.0;
    for (const auto& o : obs_buf) {
      double u_pred, v_pred;
      if (o.image_index == uim0) {
        u_pred = u0_pred;
        v_pred = v0_pred;
      } else if (o.image_index == uim1) {
        u_pred = u1_pred;
        v_pred = v1_pred;
      } else
        continue;
      double du = camera::horizontal_pixel_residual(o.image_index == uim0 ? K0 : K1, o.u, u_pred);
      double dv = static_cast<double>(o.v) - v_pred;
      max_e = std::max(max_e, std::sqrt(du * du + dv * dv));
    }
    pt_quality.push_back({i, max_e});
  }

  // Step 4: MAD-based adaptive threshold.
  int n_inlier = 0;
  std::vector<std::pair<int, Eigen::Vector3d>> accepted_xyz;
  double mad_thr = outlier_thresh_px; // fallback to caller-supplied value

  if (!pt_quality.empty()) {
    // Collect errors and sort for median / MAD computation.
    std::vector<double> errors;
    errors.reserve(pt_quality.size());
    for (const auto& pq : pt_quality)
      errors.push_back(pq.max_reproj_px);
    std::sort(errors.begin(), errors.end());

    const double median_e = errors[errors.size() / 2];

    std::vector<double> abs_dev;
    abs_dev.reserve(errors.size());
    for (double e : errors)
      abs_dev.push_back(std::abs(e - median_e));
    std::sort(abs_dev.begin(), abs_dev.end());
    const double mad = abs_dev[abs_dev.size() / 2];
    const double sigma_hat = 1.4826 * mad;

    // Progressive k: try 3.0 → 3.5 → 4.0 until we have enough inliers.
    const double k_levels[] = {3.0, 3.5, 4.0};
    double chosen_thr = 0.0;
    for (double k : k_levels) {
      double thr_k = std::max(2.0, std::min(50.0, median_e + k * sigma_hat));
      int cnt = 0;
      for (const auto& pq : pt_quality)
        if (pq.max_reproj_px <= thr_k)
          ++cnt;
      chosen_thr = thr_k;
      if (cnt >= min_tracks_for_intital_pair)
        break;
    }
    // If still short, extend to p99 as a last resort.
    {
      int cnt = 0;
      for (const auto& pq : pt_quality)
        if (pq.max_reproj_px <= chosen_thr)
          ++cnt;
      if (cnt < min_tracks_for_intital_pair && errors.size() >= 10) {
        const size_t p99_idx = (errors.size() * 99) / 100;
        chosen_thr = std::max(chosen_thr, errors[std::min(p99_idx, errors.size() - 1)]);
      }
    }
    mad_thr = chosen_thr;

    LOG(INFO) << "    pair (" << im0 << "," << im1 << ") MAD filter:"
              << " median=" << median_e << " MAD=" << mad << " sigma_hat=" << sigma_hat
              << " thr=" << mad_thr << " geom_ok=" << pt_quality.size();

    for (const auto& pq : pt_quality) {
      if (pq.max_reproj_px <= mad_thr) {
        ++n_inlier;
        accepted_xyz.push_back({track_ids[pq.idx], ba_out.points3d[pq.idx]});
      }
    }
    result.reproject_px = mad_thr;
  } else {
    result.success = false;
    return result;
  }

  result.n_inlier_tracks = n_inlier;

  LOG(INFO) << "    pair (" << im0 << "," << im1 << "): tri=" << track_ids.size()
            << " geom_ok=" << pt_quality.size() << " inlier=" << n_inlier
            << " RMSE=" << ba_out.rmse_px << " px"
            << " mad_thr=" << mad_thr;

  // Step 7: Minimum inlier count and RMSE gate.
  if (n_inlier < min_tracks_for_intital_pair) {
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): REJECTED (need "
              << min_tracks_for_intital_pair << " inlier tracks, got " << n_inlier << ")";
    return result;
  }
  if (ba_out.rmse_px > ba_rmse_max) {
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): REJECTED (RMSE " << ba_out.rmse_px
              << " > " << ba_rmse_max << ")";
    return result;
  }

  // Step 8: Median triangulation angle gate.
  // Rejects near-degenerate forward-motion pairs (e.g. two consecutive nadir frames) whose
  // per-point angles each pass min_angle_deg but whose MEDIAN angle is still very small,
  // indicating poor baseline-to-depth ratio and unstable scale.
  if (min_median_angle_deg > 0.0 && !accepted_xyz.empty()) {
    const double kPiOver180 = 3.141592653589793 / 180.0;
    std::vector<double> tri_angles;
    tri_angles.reserve(accepted_xyz.size());
    for (const auto& kv : accepted_xyz) {
      const Eigen::Vector3d& X = kv.second;
      Eigen::Vector3d r0 = X.normalized();
      Eigen::Vector3d r1 = (X - C1).normalized();
      double cos_a = std::max(-1.0, std::min(1.0, r0.dot(r1)));
      tri_angles.push_back(std::acos(cos_a) / kPiOver180);
    }
    const size_t mid = tri_angles.size() / 2;
    std::nth_element(tri_angles.begin(), tri_angles.begin() + static_cast<ptrdiff_t>(mid),
                     tri_angles.end());
    const double median_tri_deg = tri_angles[mid];
    LOG(INFO) << "    pair (" << im0 << "," << im1 << "): median tri angle = " << median_tri_deg
              << "° (min=" << min_median_angle_deg << "°)";
    if (median_tri_deg < min_median_angle_deg) {
      LOG(INFO) << "    pair (" << im0 << "," << im1 << "): REJECTED (median tri angle "
                << median_tri_deg << "° < " << min_median_angle_deg << "°)";
      return result;
    }
  }

  // All filters passed — package result (no store mutation).
  result.success = true;
  result.R1 = R;
  result.C1 = C1;
  result.track_xyz = std::move(accepted_xyz);
  result.inlier_track_ids.reserve(result.track_xyz.size());
  for (const auto& p : result.track_xyz)
    result.inlier_track_ids.insert(p.first);
  return result;
}

} // namespace

namespace {
bool commit_initial_pair_trial(
    TrackStore* store, int im1, int im2, const InitPairTrialResult& trial,
    double pass_min_median_angle_deg, const std::vector<int>& image_to_camera_index,
    uint32_t* initial_im0_out, uint32_t* initial_im1_out,
    std::vector<Eigen::Matrix3d>* poses_R_out, std::vector<Eigen::Vector3d>* poses_C_out,
    std::vector<bool>* registered_out, std::vector<camera::Intrinsics>* cameras_in_out) {
  const int n_images = store->num_images();
  if (trial.has_bootstrap_intrinsics && cameras_in_out) {
    const int cam0 = image_to_camera_index[static_cast<size_t>(im1)];
    const int cam1 = image_to_camera_index[static_cast<size_t>(im2)];
    if (cam0 >= 0 && cam0 < static_cast<int>(cameras_in_out->size()) && cam1 >= 0 &&
        cam1 < static_cast<int>(cameras_in_out->size())) {
      (*cameras_in_out)[static_cast<size_t>(cam0)] = trial.bootstrap_camera0;
      (*cameras_in_out)[static_cast<size_t>(cam1)] = trial.bootstrap_camera1;
      LOG(INFO) << "  Initial-pair intrinsics bootstrap committed for cameras " << cam0
                << " and " << cam1;
    }
  }

  // ── Pair accepted! Now commit to store ──
  LOG(INFO) << "  >> ACCEPTED pair (" << im1 << ", " << im2 << "): " << trial.n_inlier_tracks
            << " inlier tracks, RMSE=" << trial.rmse_px
            << " px, reproj_thr=" << trial.reproject_px
            << " px, min_median_angle_deg=" << pass_min_median_angle_deg;

  // Write refined XYZ for inlier tracks.
  for (const auto& p : trial.track_xyz) {
    store->set_track_xyz(p.first, static_cast<float>(p.second(0)),
                         static_cast<float>(p.second(1)), static_cast<float>(p.second(2)));
  }

  // Reject observations of NON-inlier tracks in im1/im2 using the per-image reverse index.
  // get_image_observation_indices() returns only obs for that image (O(obs_in_image)),
  // so total cost here is O(obs_im1 + obs_im2), not O(num_observations_total).
  // Observations from OTHER images on the same track are intentionally left intact
  // so future cameras can still observe those tracks.
  {
    int rej_obs = 0;
    std::vector<int> img_obs_ids;
    for (int target_im : {im1, im2}) {
      img_obs_ids.clear();
      store->get_image_observation_indices(target_im, &img_obs_ids);
      for (int obs_id : img_obs_ids) {
        const int tid = store->obs_track_id(obs_id);
        if (trial.inlier_track_ids.count(tid) == 0) {
          store->mark_observation_deleted(obs_id);
          ++rej_obs;
        }
      }
    }
    int n_valid = count_two_view_valid_tracks(*store, im1, im2);
    LOG(INFO) << "  After commit: valid_tracks=" << n_valid << ", rejected_obs=" << rej_obs
              << " (MAD-consistent, image reverse-index)";
  }

  if (initial_im0_out)
    *initial_im0_out = static_cast<uint32_t>(im1);
  if (initial_im1_out)
    *initial_im1_out = static_cast<uint32_t>(im2);
  poses_R_out->resize(static_cast<size_t>(n_images));
  poses_C_out->resize(static_cast<size_t>(n_images));
  registered_out->resize(static_cast<size_t>(n_images), false);
  (*poses_R_out)[static_cast<size_t>(im1)] = Eigen::Matrix3d::Identity();
  (*poses_C_out)[static_cast<size_t>(im1)] = Eigen::Vector3d::Zero();
  (*poses_R_out)[static_cast<size_t>(im2)] = trial.R1;
  (*poses_C_out)[static_cast<size_t>(im2)] = trial.C1;
  (*registered_out)[static_cast<size_t>(im1)] = true;
  (*registered_out)[static_cast<size_t>(im2)] = true;
  LOG(INFO) << "================================================================";
  return true;
}
} // namespace

// ─────────────────────────────────────────────────────────────────────────────
// Initial pair selection: COLMAP-style two-level search from TrackStore
// ─────────────────────────────────────────────────────────────────────────────
bool run_initial_pair_loop(
    const ViewGraph& view_graph, TrackStore* store, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& image_to_camera_index, int min_tracks_for_intital_pair,
    int min_num_inliers, double max_forward_motion, double min_angle_deg,
    double min_median_angle_deg, uint32_t* initial_im0_out, uint32_t* initial_im1_out,
    std::vector<Eigen::Matrix3d>* poses_R_out, std::vector<Eigen::Vector3d>* poses_C_out,
    std::vector<bool>* registered_out, int max_first_images, int max_second_images,
    BASnapshotSession* snapshot_session, std::vector<camera::Intrinsics>* cameras_in_out) {
  const std::vector<camera::Intrinsics>& active_cameras =
      cameras_in_out ? *cameras_in_out : cameras;
  if (!store || !poses_R_out || !poses_C_out || !registered_out || active_cameras.empty())
    return false;
  const int n_images = store->num_images();

  std::string camera_contract_reason;
  if (!check_default_sfm_camera_contract(active_cameras, nullptr, nullptr,
                                         &camera_contract_reason)) {
    LOG(ERROR) << "Initial pair: " << camera_contract_reason;
    return false;
  }

  LOG(INFO) << "================================================================";
  LOG(INFO)
      << "Initial pair selection: first image by track correspondences, second by ViewGraph score";
  LOG(INFO) << "  n_images=" << n_images << ", n_tracks=" << store->num_tracks()
            << ", n_obs=" << store->num_observations();
  LOG(INFO) << "  min_tracks_for_intital_pair=" << min_tracks_for_intital_pair
            << ", min_num_inliers=" << min_num_inliers
            << ", max_forward_motion=" << max_forward_motion << ", min_angle_deg=" << min_angle_deg
            << ", min_median_angle_deg=" << min_median_angle_deg;
  LOG(INFO) << "  ViewGraph pairs (informational): " << view_graph.num_pairs();

  const std::vector<double> median_angle_schedule =
      build_init_median_angle_schedule(min_median_angle_deg);
  if (median_angle_schedule.size() > 1) {
    std::ostringstream oss;
    oss << "  init median-angle fallback schedule:";
    for (double v : median_angle_schedule)
      oss << " " << v << "°";
    LOG(INFO) << oss.str();
  }

  // Step 1: Rank first images by total correspondence count
  auto first_images = find_initial_first_images(*store);
  LOG(INFO) << "  First-image candidates: " << first_images.size();
  for (size_t i = 0; i < std::min(first_images.size(), size_t(10)); ++i) {
    LOG(INFO) << "    #" << i << ": image " << first_images[i].first
              << " (corr_count=" << first_images[i].second << ")";
  }
  if (first_images.empty()) {
    LOG(ERROR) << "  No images with correspondences found!";
    return false;
  }

  const size_t max_first = std::min(first_images.size(), static_cast<size_t>(max_first_images));
  size_t total_tried_pairs = 0;

  for (size_t pass = 0; pass < median_angle_schedule.size(); ++pass) {
    const double pass_min_median_angle_deg = median_angle_schedule[pass];
    if (pass > 0) {
      LOG(INFO) << "  [fallback pass " << pass << "] Relax min_median_angle_deg to "
                << pass_min_median_angle_deg << "°";
    }
    std::set<std::pair<int, int>> tried_pairs;

    for (size_t fi = 0; fi < max_first; ++fi) {
      const int im1 = first_images[fi].first;

      // Phase 2: rank second-image candidates via ViewGraph quality score.
      // ViewGraph accepts calibrated E-only edges, or non-degenerate F edges
      // when E is unavailable.  The score uses the selected geometry's inlier
      // count and rewards twoview stability and valid point count.
      const std::set<uint32_t> registered_so_far; // empty during initial-pair search
      auto second_candidates = view_graph.get_second_image_candidates_sorted(
          static_cast<uint32_t>(im1), registered_so_far);
      if (second_candidates.empty())
        continue;

      LOG(INFO) << "  --- Trying first image " << im1 << " (corr=" << first_images[fi].second
                << "), " << second_candidates.size() << " second candidates (ViewGraph-scored) ---";
      {
        const size_t show_n = std::min(second_candidates.size(), size_t(5));
        for (size_t si = 0; si < show_n; ++si) {
          const auto& sc = second_candidates[si];
          LOG(INFO) << "    second #" << si << ": image " << sc.image_index
                    << " score_prelim=" << sc.score_prelim << " F_inliers=" << sc.F_inliers
                    << " E_ok=" << sc.E_ok << " twoview_ok=" << sc.twoview_ok
                    << " stable=" << sc.stable << " n_pts=" << sc.num_valid_points;
        }
        if (second_candidates.size() > show_n)
          LOG(INFO) << "    ... (" << second_candidates.size() - show_n << " more)";
      }

      const size_t max_second =
          std::min(second_candidates.size(), static_cast<size_t>(max_second_images));
      for (size_t si = 0; si < max_second; ++si) {
        const int im2 = static_cast<int>(second_candidates[si].image_index);
        auto pair_key = std::make_pair(std::min(im1, im2), std::max(im1, im2));
        if (tried_pairs.count(pair_key))
          continue;
        tried_pairs.insert(pair_key);
        ++total_tried_pairs;

        // Try this pair (NO store mutation)
        const float ba_rmse_max = 10.0;
        double outlier_thresh_px = 4.0;
        double max_angle_deg = 120.0;
        auto trial = try_initial_pair_candidate(
            *store, im1, im2, active_cameras, image_to_camera_index, min_tracks_for_intital_pair,
            min_num_inliers, max_forward_motion, ba_rmse_max, outlier_thresh_px, min_angle_deg,
            max_angle_deg, pass_min_median_angle_deg, snapshot_session);
        if (!trial.success)
          continue;

        return commit_initial_pair_trial(store, im1, im2, trial, pass_min_median_angle_deg,
                                         image_to_camera_index, initial_im0_out, initial_im1_out,
                                         poses_R_out, poses_C_out, registered_out, cameras_in_out);
      }
    }
  }

  LOG(ERROR) << "  No initial pair found after trying " << total_tried_pairs << " pairs";
  LOG(INFO) << "================================================================";
  return false;
}

// ─── BA: build from Store, write back ────────────────────────────────────────
namespace {

/// For each registered image, compute whether it has enough high-quality track support
/// to allow 2-degree tracks to be skipped in global BA.
/// S(track) = sin²(parallax_angle) computed from poses_C and track XYZ.
/// Only 2-view tracks (exactly 2 registered observers) contribute variable S;
/// higher-degree tracks always contribute S=1.0 (implicitly stable) to both their images.
static std::vector<bool> compute_image_stability(const TrackStore& store,
                                                 const std::vector<Eigen::Vector3d>& poses_C,
                                                 const std::vector<bool>& registered,
                                                 double min_angle_score, int min_stable_obs,
                                                 double stable_ratio) {
  const int n = store.num_images();
  std::vector<int> obs_count(static_cast<size_t>(n), 0);
  std::vector<int> stable_count(static_cast<size_t>(n), 0);
  for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
    const int tid = static_cast<int>(ti);
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
    // Collect registered observer image indices.
    int reg_imgs[2];
    int n_reg = 0;
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int im = static_cast<int>(store.obs_image_index(obs_id));
      if (im >= 0 && im < n && registered[static_cast<size_t>(im)]) {
        if (n_reg < 2)
          reg_imgs[n_reg] = im;
        ++n_reg;
      }
    }
    if (n_reg == 0)
      continue;
    // Compute S = sin²(θ) only for 2-degree tracks; higher-degree tracks are always stable.
    double S = 1.0;
    if (n_reg == 2) {
      float tx, ty, tz;
      store.get_track_xyz(tid, &tx, &ty, &tz);
      const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                              static_cast<double>(tz));
      const Eigen::Vector3d r0 = (X - poses_C[static_cast<size_t>(reg_imgs[0])]).normalized();
      const Eigen::Vector3d r1 = (X - poses_C[static_cast<size_t>(reg_imgs[1])]).normalized();
      const double cos_a = std::max(-1.0, std::min(1.0, r0.dot(r1)));
      const double sin_a = std::sqrt(1.0 - cos_a * cos_a);
      S = sin_a * sin_a;
    }
    // Accumulate per-image stats (cap n_reg at actual array size for higher-degree tracks).
    int alive_obs_count = 0;
    for (int obs_id : track_obs_ids)
      if (store.is_obs_valid(obs_id))
        ++alive_obs_count;
    const int cap = std::min(n_reg, alive_obs_count);
    int counted = 0;
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      if (counted >= cap)
        break;
      const int im = static_cast<int>(store.obs_image_index(obs_id));
      if (im >= 0 && im < n && registered[static_cast<size_t>(im)]) {
        obs_count[static_cast<size_t>(im)]++;
        if (S >= min_angle_score)
          stable_count[static_cast<size_t>(im)]++;
        ++counted;
      }
    }
  }
  std::vector<bool> stable(static_cast<size_t>(n), false);
  for (int i = 0; i < n; ++i) {
    if (!registered[static_cast<size_t>(i)])
      continue;
    const int oc = obs_count[static_cast<size_t>(i)];
    stable[static_cast<size_t>(i)] =
        (oc >= min_stable_obs) &&
        (static_cast<double>(stable_count[static_cast<size_t>(i)]) / oc >= stable_ratio);
  }
  return stable;
}

// ─────────────────────────────────────────────────────────────────────────────
// Adaptive grid-NMS BA subset selection
// ─────────────────────────────────────────────────────────────────────────────

/// Per-image adaptive grid-NMS: for each registered image, split into cells of size
/// sqrt(W*H/target) and keep the highest-scoring track per cell.  A track is included in
/// BA iff it is the winner in at least one cell of at least one image.  All other valid
/// triangulated tracks get kSkipFromBA; the flag persists and is reused across rounds.
///
/// Track score = w_deg × clamp(deg/deg_cap, 0, 1)  +  w_score × S(track)
///   S=sin²(parallax_angle) for degree-2 tracks; S=1.0 for degree≥3.
static void select_ba_subset(const TrackStore& store, const std::vector<Eigen::Vector3d>& poses_C,
                             const std::vector<bool>& registered,
                             const std::vector<int>& image_to_camera_index,
                             const std::vector<camera::Intrinsics>& cameras,
                             const GlobalBAOptions& opts, TrackStore* store_mut,
                             BARegisteredVisibility* visibility_out) {
  if (!store_mut)
    return;
  const int n_images = store.num_images();
  const int n_tracks = static_cast<int>(store.num_tracks());

  // ── Pass 1: per-track registered degree + sin²(θ) for 2-degree tracks ────────────────────────
  // Old: iterate N_total_tracks, for each tri track scan all obs → O(N_tri_tracks × avg_obs).
  // New: iterate registered images, accumulate degree per track → O(N_registered_obs).
  std::vector<int> track_degree(static_cast<size_t>(n_tracks), 0);
  std::vector<float> track_S(static_cast<size_t>(n_tracks), 1.0f);
  std::vector<int> track_reg_im0(static_cast<size_t>(n_tracks), -1);
  std::vector<int> track_reg_im1(static_cast<size_t>(n_tracks), -1);
  {
    for (int im = 0; im < n_images; ++im) {
      if (!registered[static_cast<size_t>(im)])
        continue;
      for (int obs_id : store.image_all_obs_ids_view(im)) {
        if (!store.is_obs_valid(obs_id))
          continue;
        const int tid = store.obs_track_id(obs_id);
        if (tid < 0 || tid >= n_tracks)
          continue;
        if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
          continue;
        const int deg = track_degree[static_cast<size_t>(tid)];
        if (deg == 0)
          track_reg_im0[static_cast<size_t>(tid)] = im;
        else if (deg == 1)
          track_reg_im1[static_cast<size_t>(tid)] = im;
        ++track_degree[static_cast<size_t>(tid)];
      }
    }
  }
  // Compute sin²(θ) for degree-2 tracks (needed for grid NMS scoring).
  for (int tid = 0; tid < n_tracks; ++tid) {
    if (track_degree[static_cast<size_t>(tid)] != 2)
      continue;
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    const int reg_im0 = track_reg_im0[static_cast<size_t>(tid)];
    const int reg_im1 = track_reg_im1[static_cast<size_t>(tid)];
    if (reg_im0 < 0 || reg_im1 < 0)
      continue;
    float tx, ty, tz;
    store.get_track_xyz(tid, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    const Eigen::Vector3d r0 = (X - poses_C[static_cast<size_t>(reg_im0)]).normalized();
    const Eigen::Vector3d r1 = (X - poses_C[static_cast<size_t>(reg_im1)]).normalized();
    const double cos_a = std::max(-1.0, std::min(1.0, r0.dot(r1)));
    const double sin_a = std::sqrt(1.0 - cos_a * cos_a);
    track_S[static_cast<size_t>(tid)] = static_cast<float>(sin_a * sin_a);
  }

  // ── Pass 2: per-image grid NMS → collect winning track IDs ───────────────────────────────────
  const double w_deg = opts.ba_grid_w_degree;
  const double w_S = opts.ba_grid_w_score;
  const double deg_cap_d = static_cast<double>(opts.ba_grid_degree_cap);
  const int target = std::max(1, opts.ba_grid_target_per_image);

  // Each image has independent grid cells. Keep its winners in a separate slot,
  // then merge in image order so ties within a cell retain the original result.
  std::vector<std::vector<int>> image_winners(static_cast<size_t>(n_images));
  const int n_workers = std::max(1, std::min(8, omp_get_max_threads()));
#pragma omp parallel for schedule(static) num_threads(n_workers)
  for (int im = 0; im < n_images; ++im) {
    if (!registered[static_cast<size_t>(im)])
      continue;

    // Get image dimensions from camera intrinsics
    int W = 0, H = 0;
    const int cam_idx =
        (im < static_cast<int>(image_to_camera_index.size())) ? image_to_camera_index[im] : -1;
    if (cam_idx >= 0 && cam_idx < static_cast<int>(cameras.size())) {
      W = cameras[static_cast<size_t>(cam_idx)].width;
      H = cameras[static_cast<size_t>(cam_idx)].height;
      if (W <= 0)
        W = static_cast<int>(cameras[static_cast<size_t>(cam_idx)].cx * 2.0);
      if (H <= 0)
        H = static_cast<int>(cameras[static_cast<size_t>(cam_idx)].cy * 2.0);
    }

    const auto& obs_ids = store.image_all_obs_ids_view(im);
    auto& winners = image_winners[static_cast<size_t>(im)];

    if (W <= 0 || H <= 0) {
      // Unknown image size: select all tracks for this image (safe fallback).
      for (int obs_id : obs_ids) {
        if (!store.is_obs_valid(obs_id))
          continue;
        const int tid = store.obs_track_id(obs_id);
        if (store.is_track_valid(tid) && store.track_has_triangulated_xyz(tid) &&
            track_degree[static_cast<size_t>(tid)] >= 2)
          winners.push_back(tid);
      }
      continue;
    }

    // Adaptive cell size so the image contains ~target cells.
    const int gridsize =
        std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(W) * H / target))));
    const int gw = (W + gridsize - 1) / gridsize;
    const int gh = (H + gridsize - 1) / gridsize;
    const int n_cells = gw * gh;

    // Per-cell winner: (score, track_id), initialised empty.
    std::vector<std::pair<float, int>> grid(static_cast<size_t>(n_cells), {-1.0f, -1});

    for (int obs_id : obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int tid = store.obs_track_id(obs_id);
      if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
        continue;
      const int deg = track_degree[static_cast<size_t>(tid)];
      if (deg < 2)
        continue;
      const double deg_contrib = std::min(1.0, static_cast<double>(deg) / deg_cap_d);
      const float score =
          static_cast<float>(w_deg * deg_contrib + w_S * track_S[static_cast<size_t>(tid)]);
      const float u = store.obs_u(obs_id);
      const float v = store.obs_v(obs_id);
      const int cx_cell = std::min(static_cast<int>(u / gridsize), gw - 1);
      const int cy_cell = std::min(static_cast<int>(v / gridsize), gh - 1);
      const int cell_idx = cy_cell * gw + cx_cell;
      auto& cell = grid[static_cast<size_t>(cell_idx)];
      if (score > cell.first)
        cell = {score, tid};
    }

    for (const auto& [sc, tid] : grid) {
      if (tid >= 0)
        winners.push_back(tid);
    }
  }

  std::vector<uint8_t> selected(static_cast<size_t>(n_tracks), 0);
  size_t n_selected = 0;
  for (const auto& winners : image_winners) {
    for (int tid : winners) {
      uint8_t& flag = selected[static_cast<size_t>(tid)];
      if (!flag) {
        flag = 1;
        ++n_selected;
      }
    }
  }

  // ── Pass 3: update kSkipFromBA flags atomically ───────────────────────────────────────────────
  store_mut->clear_all_skip_ba_flags();
  int n_skip = 0;
  for (int tid = 0; tid < n_tracks; ++tid) {
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    if (track_degree[static_cast<size_t>(tid)] < 2)
      continue;
    if (!selected[static_cast<size_t>(tid)]) {
      store_mut->set_track_skip_ba(tid, true);
      ++n_skip;
    }
  }
  LOG(INFO) << "  [ba_grid] select_ba_subset: " << n_selected << " in BA, " << n_skip
            << " marked kSkipFromBA  (target/img=" << target << "  gridsize≈"
            << std::max(
                   1, static_cast<int>(std::ceil(std::sqrt(
                          static_cast<double>(std::max(1, cameras.empty() ? 1 : cameras[0].width)) *
                          std::max(1, cameras.empty() ? 1 : cameras[0].height) / target))))
            << "px)";
  if (visibility_out) {
    visibility_out->degree = std::move(track_degree);
    visibility_out->first_image = std::move(track_reg_im0);
    visibility_out->second_image = std::move(track_reg_im1);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// Fixed-pose point optimisation for kSkipFromBA tracks
// ─────────────────────────────────────────────────────────────────────────────

} // namespace

/// Build a BAInput containing only the kSkipFromBA tracks.
/// ALL poses and intrinsics are fixed; ONLY 3D points are free.
bool build_ba_input_skipped_tracks_fixed_pose(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    BAInput* ba_input_out, std::vector<int>* ba_image_index_to_global_out,
    std::vector<int>* point_index_to_track_id_out) {
  if (!ba_input_out || !ba_image_index_to_global_out || !point_index_to_track_id_out)
    return false;
  const int n_images = store.num_images();

  // Collect skipped tracks and their registered observers.
  struct SkipEntry {
    int track_id;
    float x, y, z;
    size_t observation_count = 0;
  };
  std::vector<SkipEntry> entries;
  std::vector<uint8_t> relevant_imgs(static_cast<size_t>(n_images), 0);
  size_t total_observations = 0;

  for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
    const int tid = static_cast<int>(ti);
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    if (!store.is_track_skip_ba(tid))
      continue;
    SkipEntry e;
    e.track_id = tid;
    const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int im = static_cast<int>(store.obs_image_index(obs_id));
      if (im >= 0 && im < n_images && registered[static_cast<size_t>(im)]) {
        ++e.observation_count;
        // Keep observers of single-view skipped tracks too, matching the old builder.
        relevant_imgs[static_cast<size_t>(im)] = 1;
      }
    }
    if (e.observation_count < 2)
      continue;
    total_observations += e.observation_count;
    store.get_track_xyz(tid, &e.x, &e.y, &e.z);
    entries.push_back(std::move(e));
  }
  if (entries.empty())
    return false;

  // Build global→ba index.
  std::vector<int> global_indices;
  for (int image = 0; image < n_images; ++image)
    if (relevant_imgs[static_cast<size_t>(image)])
      global_indices.push_back(image);
  const auto g2ba = make_global_to_ba_index(n_images, global_indices);

  BAInput& ba = *ba_input_out;
  ba.poses_R.clear();
  ba.poses_C.clear();
  ba.points3d.clear();
  ba.observations.clear();
  ba.observations.reserve(total_observations);
  ba.image_camera_index.clear();
  ba.cameras = cameras;
  for (int g : global_indices) {
    ba.poses_R.push_back(poses_R[static_cast<size_t>(g)]);
    ba.poses_C.push_back(poses_C[static_cast<size_t>(g)]);
    const int ci = image_to_camera_index[static_cast<size_t>(g)];
    ba.image_camera_index.push_back(ci >= 0 && ci < static_cast<int>(cameras.size()) ? ci : 0);
  }
  // Fix ALL poses and intrinsics.
  ba.fix_pose.assign(global_indices.size(), true);
  ba.fix_intrinsics_flags.assign(cameras.size(),
                                 static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
  ba.optimize_intrinsics = false;

  point_index_to_track_id_out->clear();
  for (const auto& e : entries) {
    const int pt_idx = static_cast<int>(point_index_to_track_id_out->size());
    point_index_to_track_id_out->push_back(e.track_id);
    ba.points3d.emplace_back(static_cast<double>(e.x), static_cast<double>(e.y),
                             static_cast<double>(e.z));
    // Count first, then fill directly from TrackStore: no per-track observation arrays.
    for (int obs_id : store.track_all_obs_ids_view(e.track_id)) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int g = static_cast<int>(store.obs_image_index(obs_id));
      if (g < 0 || g >= n_images || !registered[static_cast<size_t>(g)])
        continue;
      const float scale = store.obs_scale(obs_id);
      const double sc = (scale > 1e-6f) ? static_cast<double>(scale) : 1.0;
      BAObservation bo;
      bo.image_index = g2ba[static_cast<size_t>(g)];
      bo.point_index = pt_idx;
      bo.u = static_cast<double>(store.obs_u(obs_id));
      bo.v = static_cast<double>(store.obs_v(obs_id));
      bo.std_sigma_obs_px = sc;
      ba.observations.push_back(bo);
    }
  }
  ba.fix_point.assign(ba.points3d.size(), false); // 3D points are FREE
  *ba_image_index_to_global_out = global_indices;
  return true;
}

/// Run a fixed-pose Ceres solve for all kSkipFromBA tracks.
/// Poses + intrinsics are frozen; only 3D point positions are optimised.
/// Writes back updated XYZ to the store. Returns false if nothing to optimise.
static bool retri_skipped_tracks_fixed_pose(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    int max_iterations, double* rmse_px_out, int ceres_num_threads,
    BASnapshotSession* snapshot_session) {
  BAInput ba_in;
  std::vector<int> ba_image_index_to_global;
  std::vector<int> point_index_to_track_id;
  if (!build_ba_input_skipped_tracks_fixed_pose(
          *store, poses_R, poses_C, registered, image_to_camera_index, cameras, &ba_in,
          &ba_image_index_to_global, &point_index_to_track_id))
    return false;
  if (ceres_num_threads > 0)
    ba_in.num_threads = ceres_num_threads;
  LOG(INFO) << "retri_skipped_tracks_fixed_pose: " << ba_in.poses_R.size() << " images, "
            << ba_in.points3d.size() << " skipped points, " << ba_in.observations.size() << " obs";
  BAResult ba_out;
  BASnapshotMetadata snapshot_metadata;
  snapshot_metadata.problem_kind = "fixed_pose_points";
  snapshot_metadata.pipeline_stage = "fixed_pose_skipped_tracks";
  snapshot_metadata.sfm_iteration =
      static_cast<int>(std::count(registered.begin(), registered.end(), true));
  snapshot_metadata.registered_images = snapshot_metadata.sfm_iteration;
  snapshot_metadata.reference_is_ceres = true;
  snapshot_metadata.tags["backend"] = "ceres";
  snapshot_metadata.tags["only_points_variable"] = "true";
  configure_pipeline_ba(&ba_in);
  const bool ba_ok = global_bundle_analytic(ba_in, &ba_out, max_iterations);
  capture_ba_snapshot_after_solve(snapshot_session, ba_in, &ba_out, ba_ok, snapshot_metadata);
  if (!ba_ok) {
    LOG(WARNING) << "retri_skipped_tracks_fixed_pose: solver failed";
    return false;
  }
  // Write back only 3D points (poses/intrinsics are fixed and unchanged).
  for (size_t pi = 0; pi < ba_out.points3d.size() && pi < point_index_to_track_id.size(); ++pi) {
    const int tid = point_index_to_track_id[pi];
    const Eigen::Vector3d& p = ba_out.points3d[pi];
    store->set_track_xyz(tid, static_cast<float>(p(0)), static_cast<float>(p(1)),
                         static_cast<float>(p(2)));
  }
  if (rmse_px_out)
    *rmse_px_out = ba_out.rmse_px;
  LOG(INFO) << "retri_skipped_tracks_fixed_pose: RMSE=" << ba_out.rmse_px
            << " px  success=" << ba_out.success;
  return ba_out.success;
}

bool build_ba_input_from_store(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>* image_subset, std::vector<int>* ba_image_index_to_global_out,
    BAInput* ba_input_out, std::vector<int>* point_index_to_track_id_out,
    const std::vector<bool>* skip_2deg_image_stable, // nullptr = disabled
    double skip_2deg_min_angle_score, int max_observations_per_track, int* n_skipped_2deg_out,
    int* n_skipped_grid_out, // nullptr = don't report grid-skip count
    std::vector<int>* observation_id_out, const BARegisteredVisibility* registered_visibility) {
  if (!ba_input_out || !point_index_to_track_id_out || !ba_image_index_to_global_out)
    return false;
  const int n_images = store.num_images();
  if (n_images == 0 || static_cast<int>(poses_R.size()) != n_images ||
      static_cast<int>(poses_C.size()) != n_images ||
      static_cast<int>(registered.size()) != n_images ||
      static_cast<int>(image_to_camera_index.size()) != n_images)
    return false;

  std::vector<int> global_indices;
  if (image_subset && !image_subset->empty()) {
    for (int g : *image_subset) {
      if (g >= 0 && g < n_images && registered[static_cast<size_t>(g)])
        global_indices.push_back(g);
    }
    std::sort(global_indices.begin(), global_indices.end());
  } else {
    for (int g = 0; g < n_images; ++g)
      if (registered[static_cast<size_t>(g)])
        global_indices.push_back(g);
  }
  if (global_indices.empty())
    return false;

  *ba_image_index_to_global_out = global_indices;

  BAInput& ba = *ba_input_out;
  ba.poses_R.clear();
  ba.poses_C.clear();
  ba.points3d.clear();
  ba.observations.clear();
  ba.image_camera_index.clear();
  ba.cameras = cameras;
  ba.fix_pose.clear();
  ba.fix_point.clear();
  ba.fix_intrinsics_flags.clear();
  if (observation_id_out)
    observation_id_out->clear();

  ba.poses_R.reserve(global_indices.size());
  ba.poses_C.reserve(global_indices.size());
  ba.image_camera_index.reserve(global_indices.size());
  for (int g : global_indices) {
    ba.poses_R.push_back(poses_R[static_cast<size_t>(g)]);
    ba.poses_C.push_back(poses_C[static_cast<size_t>(g)]);
    const int cam_idx = image_to_camera_index[static_cast<size_t>(g)];
    ba.image_camera_index.push_back(
        cam_idx >= 0 && cam_idx < static_cast<int>(cameras.size()) ? cam_idx : 0);
  }
  const auto global_to_ba_index = make_global_to_ba_index(n_images, global_indices);
  const int n_ba_images = static_cast<int>(global_indices.size());

  // ── Image-indexed two-pass approach ──────────────────────────────────────────────────────────
  // Old: iterate N_total_tracks (~400K), load obs for every tri+non-skip track to count
  //      how many obs land in BA window → O(N_tri_tracks × avg_obs_per_track).
  //      At n_reg=383 with 70K BA tracks out of 400K tri tracks, 90%+ obs loads are wasted.
  //
  // New:
  //   Pass A – iterate BA-window images (n_reg images × avg_obs/img),
  //            build track_ba_degree[tid] and track_ba_im_a/b for each tid seen ≥1 times.
  //            Cost: O(N_window_obs) — e.g. 383×~10K = ~3.8M ops, vs 400K×10 = 4M (similar)
  //            but memory access pattern is image_obs_ids_[] which is sequential/warm.
  //   Pass B – iterate only tids with track_ba_degree[tid] >= 2 (the accepted tracks),
  //            load track_all_obs_ids_view for those tracks only → O(N_accepted × avg_obs).
  //            Saves loading obs for N_tri_tracks - N_accepted ≈ 330K tracks.

  const int n_tracks = static_cast<int>(store.num_tracks());
  // Per-track BA-window visibility counters. -1 = unseen. Use a flat vector for O(1) access.
  // We also store the first two BA images that see each track (needed for 2-deg check and
  // select_track_observations_for_ba which sorts by view angle).
  const bool reuse_visibility =
      registered_visibility && (!image_subset || image_subset->empty()) &&
      registered_visibility->degree.size() == static_cast<size_t>(n_tracks) &&
      registered_visibility->first_image.size() == static_cast<size_t>(n_tracks) &&
      registered_visibility->second_image.size() == static_cast<size_t>(n_tracks);
  std::vector<int8_t> track_ba_degree;
  std::vector<int> track_ba_im_a;
  std::vector<int> track_ba_im_b;
  size_t n_candidate_tracks = 0;

  // Grid selection has already scanned the same registered observations. Its counts include
  // grid-skipped tracks, so apply the skip flag here exactly as the original pass did.
  if (reuse_visibility) {
    for (int tid = 0; tid < n_tracks; ++tid) {
      if (registered_visibility->degree[static_cast<size_t>(tid)] >= 2 &&
          !store.is_track_skip_ba(tid))
        ++n_candidate_tracks;
    }
  } else {
    track_ba_degree.assign(static_cast<size_t>(n_tracks), 0);
    track_ba_im_a.assign(static_cast<size_t>(n_tracks), -1);
    track_ba_im_b.assign(static_cast<size_t>(n_tracks), -1);
    // Pass A: accumulate per-track BA-window degree by iterating registered images.
    for (int im : global_indices) {
      for (int obs_id : store.image_all_obs_ids_view(im)) {
        if (!store.is_obs_valid(obs_id))
          continue;
        const int tid = store.obs_track_id(obs_id);
        if (tid < 0 || tid >= n_tracks)
          continue;
        if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
          continue;
        if (store.is_track_skip_ba(tid))
          continue;
        const int8_t deg = track_ba_degree[static_cast<size_t>(tid)];
        if (deg == 0) {
          track_ba_im_a[static_cast<size_t>(tid)] = im;
        } else if (deg == 1) {
          track_ba_im_b[static_cast<size_t>(tid)] = im;
          ++n_candidate_tracks;
        }
        // Cap at 127 to avoid int8_t overflow (only degree < 2 and == 2 matter for logic).
        if (deg < 127)
          track_ba_degree[static_cast<size_t>(tid)] = deg + 1;
      }
    }
  }

  // Count grid-skipped tracks for reporting (Pass A already skips them above; count them once).
  if (n_skipped_grid_out) {
    for (int tid = 0; tid < n_tracks; ++tid) {
      if (store.is_track_valid(tid) && store.track_has_triangulated_xyz(tid) &&
          store.is_track_skip_ba(tid))
        ++(*n_skipped_grid_out);
    }
  }

  point_index_to_track_id_out->clear();
  point_index_to_track_id_out->reserve(n_candidate_tracks);
  ba.points3d.reserve(n_candidate_tracks);
  const size_t min_ba_observations =
      std::min(n_candidate_tracks * 2, static_cast<size_t>(store.num_valid_observations()));
  ba.observations.reserve(min_ba_observations);
  if (observation_id_out)
    observation_id_out->reserve(min_ba_observations);
  // Each worker owns a contiguous track-ID range. Merge in range order below so the
  // point and observation indices presented to BA are identical to the serial build.
  struct BABuildChunk {
    std::vector<Eigen::Vector3d> points;
    std::vector<int> track_ids;
    std::vector<BAObservation> observations;
    std::vector<int> observation_ids;
    int obs_before_sampling = 0;
    int obs_after_sampling = 0;
    int tracks_sampled = 0;
    int skipped_2deg = 0;
  };
  const int n_chunks = std::max(1, std::min(8, omp_get_max_threads()));
  std::vector<BABuildChunk> chunks(static_cast<size_t>(n_chunks));
#pragma omp parallel for schedule(static) num_threads(n_chunks)
  for (int chunk_index = 0; chunk_index < n_chunks; ++chunk_index) {
    BABuildChunk& chunk = chunks[static_cast<size_t>(chunk_index)];
    std::vector<Observation> obs_buf;
    std::vector<int> obs_ids_buf;
    BAObservationSelectionWorkspace selection_workspace;
    const int first_track =
        static_cast<int>((static_cast<int64_t>(n_tracks) * chunk_index) / n_chunks);
    const int end_track =
        static_cast<int>((static_cast<int64_t>(n_tracks) * (chunk_index + 1)) / n_chunks);
    // Pass B: process only tracks with BA-window degree >= 2.
    for (int track_id = first_track; track_id < end_track; ++track_id) {
      const int visible_in_ba =
          reuse_visibility ? registered_visibility->degree[static_cast<size_t>(track_id)]
                           : static_cast<int>(track_ba_degree[static_cast<size_t>(track_id)]);
      if (visible_in_ba < 2 || (reuse_visibility && store.is_track_skip_ba(track_id)))
        continue;

      const int im_a = reuse_visibility
                           ? registered_visibility->first_image[static_cast<size_t>(track_id)]
                           : track_ba_im_a[static_cast<size_t>(track_id)];
      const int im_b = reuse_visibility
                           ? registered_visibility->second_image[static_cast<size_t>(track_id)]
                           : track_ba_im_b[static_cast<size_t>(track_id)];

      // 2-degree track pruning: only when exactly 2 BA images see the track.
      if (skip_2deg_image_stable && !skip_2deg_image_stable->empty() && visible_in_ba == 2) {
        if (im_a >= 0 && im_b >= 0 && static_cast<size_t>(im_a) < skip_2deg_image_stable->size() &&
            static_cast<size_t>(im_b) < skip_2deg_image_stable->size() &&
            (*skip_2deg_image_stable)[static_cast<size_t>(im_a)] &&
            (*skip_2deg_image_stable)[static_cast<size_t>(im_b)]) {
          float tx, ty, tz;
          store.get_track_xyz(track_id, &tx, &ty, &tz);
          const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                                  static_cast<double>(tz));
          const Eigen::Vector3d r0 = (X - poses_C[static_cast<size_t>(im_a)]).normalized();
          const Eigen::Vector3d r1 = (X - poses_C[static_cast<size_t>(im_b)]).normalized();
          const double cos_a = std::max(-1.0, std::min(1.0, r0.dot(r1)));
          const double sin_a_sq = 1.0 - cos_a * cos_a;
          if (sin_a_sq >= skip_2deg_min_angle_score) {
            ++chunk.skipped_2deg;
            continue;
          }
        }
      }

      // Load all obs for this accepted track (needed by select_track_observations_for_ba).
      obs_buf.clear();
      obs_ids_buf.clear();
      const auto& track_obs_ids = store.track_all_obs_ids_view(track_id);
      obs_buf.reserve(track_obs_ids.size());
      obs_ids_buf.reserve(track_obs_ids.size());
      for (int obs_id : track_obs_ids) {
        if (!store.is_obs_valid(obs_id))
          continue;
        const uint32_t image = store.obs_image_index(obs_id);
        if (image >= global_to_ba_index.size() || global_to_ba_index[image] < 0)
          continue;
        Observation o;
        o.image_index = image;
        o.u = store.obs_u(obs_id);
        o.v = store.obs_v(obs_id);
        o.scale = store.obs_scale(obs_id);
        obs_buf.push_back(o);
        obs_ids_buf.push_back(obs_id);
      }

      // Register point.
      const int pt_idx = static_cast<int>(chunk.track_ids.size());
      chunk.track_ids.push_back(track_id);
      float x, y, z;
      store.get_track_xyz(track_id, &x, &y, &z);
      chunk.points.emplace_back(static_cast<double>(x), static_cast<double>(y),
                                static_cast<double>(z));

      const Eigen::Vector3d X = chunk.points.back();
      int n_considered = 0;
      const auto& selected_obs = select_track_observations_for_ba(
          obs_buf, global_to_ba_index, poses_R, poses_C, cameras, image_to_camera_index, X,
          max_observations_per_track, &selection_workspace, nullptr, &n_considered, nullptr,
          nullptr, &obs_ids_buf);
      chunk.obs_before_sampling += n_considered;
      chunk.obs_after_sampling += static_cast<int>(selected_obs.size());
      ++chunk.tracks_sampled;
      for (const auto& c : selected_obs) {
        const double scale = (c.obs.scale > 1e-6f) ? static_cast<double>(c.obs.scale) : 1.0;
        const int observation_id = c.observation_id;
        BAObservation bo;
        bo.image_index = c.ba_image_index;
        bo.point_index = pt_idx;
        bo.observation_id = observation_id;
        bo.u = static_cast<double>(c.obs.u);
        bo.v = static_cast<double>(c.obs.v);
        bo.std_sigma_obs_px = scale;
        chunk.observations.push_back(bo);
        if (observation_id_out)
          chunk.observation_ids.push_back(observation_id);
      }
    }
  }

  int obs_before_sampling = 0;
  int obs_after_sampling = 0;
  int tracks_sampled = 0;
  for (auto& chunk : chunks) {
    const int point_offset = static_cast<int>(ba.points3d.size());
    for (auto& observation : chunk.observations)
      observation.point_index += point_offset;
    ba.points3d.insert(ba.points3d.end(), std::make_move_iterator(chunk.points.begin()),
                       std::make_move_iterator(chunk.points.end()));
    point_index_to_track_id_out->insert(point_index_to_track_id_out->end(), chunk.track_ids.begin(),
                                        chunk.track_ids.end());
    ba.observations.insert(ba.observations.end(),
                           std::make_move_iterator(chunk.observations.begin()),
                           std::make_move_iterator(chunk.observations.end()));
    if (observation_id_out)
      observation_id_out->insert(observation_id_out->end(), chunk.observation_ids.begin(),
                                 chunk.observation_ids.end());
    obs_before_sampling += chunk.obs_before_sampling;
    obs_after_sampling += chunk.obs_after_sampling;
    tracks_sampled += chunk.tracks_sampled;
    if (n_skipped_2deg_out)
      *n_skipped_2deg_out += chunk.skipped_2deg;
  }

  ba.fix_point.resize(ba.points3d.size(), false);

  if (tracks_sampled > 0 && obs_before_sampling > 0) {
    LOG(INFO) << "BA obs sampling(global): tracks=" << tracks_sampled
              << " before=" << obs_before_sampling << " after=" << obs_after_sampling
              << " kept_ratio="
              << (100.0 * static_cast<double>(obs_after_sampling) /
                  static_cast<double>(obs_before_sampling))
              << "% max_per_track=" << max_observations_per_track;
  }

  ba.fix_pose.resize(static_cast<size_t>(n_ba_images), false);
  return true;
}

void write_ba_result_back(const BAResult& result, const std::vector<int>& ba_image_index_to_global,
                          const std::vector<int>& point_index_to_track_id, TrackStore* store,
                          std::vector<Eigen::Matrix3d>* poses_R,
                          std::vector<Eigen::Vector3d>* poses_C,
                          std::vector<camera::Intrinsics>* cameras_in_out) {
  if (!result.success || !store)
    return;
  for (size_t i = 0; i < result.poses_R.size() && i < ba_image_index_to_global.size(); ++i) {
    const int g = ba_image_index_to_global[i];
    if (poses_R && g < static_cast<int>(poses_R->size()))
      (*poses_R)[static_cast<size_t>(g)] = result.poses_R[i];
    if (poses_C && g < static_cast<int>(poses_C->size()))
      (*poses_C)[static_cast<size_t>(g)] = result.poses_C[i];
  }
  for (size_t i = 0; i < result.points3d.size() && i < point_index_to_track_id.size(); ++i) {
    const int track_id = point_index_to_track_id[i];
    const Eigen::Vector3d& p = result.points3d[i];
    store->set_track_xyz(track_id, static_cast<float>(p(0)), static_cast<float>(p(1)),
                         static_cast<float>(p(2)));
  }
  if (cameras_in_out && !result.cameras.empty()) {
    if (cameras_in_out->size() == result.cameras.size()) {
      for (size_t c = 0; c < result.cameras.size(); ++c) {
        camera::Intrinsics& current = (*cameras_in_out)[c];
        if (explicit_intrinsics_fix_mask(current) != 0u)
          continue;
        const camera::Intrinsics previous = current;
        current = result.cameras[c];
        current.source = previous.source;
        current.allow_refinement = previous.allow_refinement;
      }
    } else {
      *cameras_in_out = result.cameras;
    }
  }
}

// Log all camera intrinsics at INFO level (called after each global BA)
static void log_cameras(const std::vector<camera::Intrinsics>& cameras, const char* label) {
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& K = cameras[i];
    LOG(INFO) << label << "  cam[" << i << "]:"
              << "  fx=" << K.fx << "  fy=" << K.fy << "  cx=" << K.cx << "  cy=" << K.cy
              << "  k1=" << K.k1 << "  k2=" << K.k2 << "  k3=" << K.k3 << "  p1=" << K.p1
              << "  p2=" << K.p2;
  }
}

/// COLMAP-style local BA input builder.
///
/// Expansion from `batch` (newly registered images):
///   Hop-1  seed_points  = triangulated tracks visible from any image in batch.
///   Hop-2  variable_set = registered cameras observing seed_points, sorted by
///                         shared-point count descending, capped at max_variable_cameras.
///   Hop-3  constant_set = remaining registered observers of seed_points (frozen).
///
/// BAInput produced:
///   images  = variable_set ∪ constant_set (sorted by global index)
///   points  = seed_points with ≥2 observations in that image set
///   fix_pose: false for variable, true for constant
///   fix_intrinsics: all fixed (local BA never touches intrinsics)
bool build_ba_input_colmap_local(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& batch, int max_variable_cameras, int max_observations_per_track,
    std::vector<int>* ba_image_index_to_global_out, BAInput* ba_input_out,
    std::vector<int>* point_index_to_track_id_out) {
  if (!ba_input_out || !ba_image_index_to_global_out || !point_index_to_track_id_out)
    return false;
  const int n_images = store.num_images();

  // ── Hop 1: seed tracks visible from at least one batch image ─────────────
  std::set<int> batch_set(batch.begin(), batch.end());
  std::vector<int> seed_track_ids;
  for (int image : batch_set) {
    if (image < 0 || image >= n_images)
      continue;
    for (int obs_id : store.image_all_obs_ids_view(image)) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int track_id = store.obs_track_id(obs_id);
      if (store.is_track_valid(track_id) && store.track_has_triangulated_xyz(track_id))
        seed_track_ids.push_back(track_id);
    }
  }
  std::sort(seed_track_ids.begin(), seed_track_ids.end());
  seed_track_ids.erase(std::unique(seed_track_ids.begin(), seed_track_ids.end()),
                       seed_track_ids.end());
  if (seed_track_ids.empty())
    return false;

  // ── Hop 2: score cameras by number of seed tracks observed ───────────────
  std::unordered_map<int, int> cam_score;
  for (int track_id : seed_track_ids) {
    const auto& track_obs_ids = store.track_all_obs_ids_view(track_id);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int g = static_cast<int>(store.obs_image_index(obs_id));
      if (g >= 0 && g < n_images && registered[static_cast<size_t>(g)])
        cam_score[g]++;
    }
  }
  // Sort descending by score; take top max_variable_cameras.
  std::vector<std::pair<int, int>> score_list; // (score, global_idx)
  score_list.reserve(cam_score.size());
  for (const auto& kv : cam_score)
    score_list.push_back({kv.second, kv.first});
  std::sort(
      score_list.begin(), score_list.end(),
      [](const std::pair<int, int>& a, const std::pair<int, int>& b) { return a.first > b.first; });
  // Batch images MUST be variable: their pose is a raw PnP result not yet BA-refined.
  // Freezing any batch image as a constant would corrupt the BA (its stale pose acts as a
  // wrong anchor and pulls 3D points to wrong positions).
  // Strategy: fill the variable set from batch first, then top-scored historical cameras
  // up to max_variable_cameras total.
  std::set<int> variable_set;
  for (int g : batch)
    if (cam_score.count(g))
      variable_set.insert(g);
  const int historical_slots =
      std::max(0, max_variable_cameras - static_cast<int>(variable_set.size()));
  int historical_taken = 0;
  for (const auto& p : score_list) {
    if (historical_taken >= historical_slots)
      break;
    if (!variable_set.count(p.second)) {
      variable_set.insert(p.second);
      ++historical_taken;
    }
  }

  // ── Hop 3: constant cameras – observe seed points but outside variable set ─
  std::set<int> constant_set;
  for (const auto& kv : cam_score)
    if (!variable_set.count(kv.first))
      constant_set.insert(kv.first);

  // ── Union image list (sorted) ─────────────────────────────────────────────
  std::set<int> all_image_set;
  for (int g : variable_set)
    all_image_set.insert(g);
  for (int g : constant_set)
    all_image_set.insert(g);
  std::vector<int>& global_indices = *ba_image_index_to_global_out;
  global_indices.assign(all_image_set.begin(), all_image_set.end());
  if (global_indices.empty())
    return false;

  // ── Populate BAInput ──────────────────────────────────────────────────────
  BAInput& ba = *ba_input_out;
  ba.poses_R.clear();
  ba.poses_C.clear();
  ba.points3d.clear();
  ba.observations.clear();
  ba.image_camera_index.clear();
  ba.cameras = cameras;
  ba.fix_pose.clear();
  ba.fix_point.clear();
  ba.fix_intrinsics_flags.clear();
  ba.optimize_intrinsics = false;
  ba.poses_R.reserve(global_indices.size());
  ba.poses_C.reserve(global_indices.size());
  ba.image_camera_index.reserve(global_indices.size());
  for (int g : global_indices) {
    ba.poses_R.push_back(poses_R[static_cast<size_t>(g)]);
    ba.poses_C.push_back(poses_C[static_cast<size_t>(g)]);
    const int cam_idx = image_to_camera_index[static_cast<size_t>(g)];
    ba.image_camera_index.push_back(
        cam_idx >= 0 && cam_idx < static_cast<int>(cameras.size()) ? cam_idx : 0);
  }
  const auto global_to_ba_index = make_global_to_ba_index(n_images, global_indices);
  const int n_ba_images = static_cast<int>(global_indices.size());
  // variable cameras free, constant cameras frozen.
  ba.fix_pose.resize(static_cast<size_t>(n_ba_images), false);
  for (int bi = 0; bi < n_ba_images; ++bi)
    ba.fix_pose[static_cast<size_t>(bi)] = (constant_set.count(global_indices[bi]) > 0);
  ba.fix_intrinsics_flags.resize(ba.cameras.size(),
                                 static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
  std::vector<uint8_t> batch_image_mask(static_cast<size_t>(n_images), 0);
  for (int g : batch_set) {
    if (g >= 0 && g < n_images)
      batch_image_mask[static_cast<size_t>(g)] = 1;
  }
  std::vector<uint8_t> variable_image_mask(static_cast<size_t>(n_images), 0);
  for (int g : variable_set) {
    if (g >= 0 && g < n_images)
      variable_image_mask[static_cast<size_t>(g)] = 1;
  }

  // ── Seed points: ≥2 observations in all_image_set AND ≥1 in variable cameras ─
  // Points only seen by constant cameras contribute zero gradient to variable
  // camera parameters (their Jacobian rows only affect constant blocks).
  // Filtering them out reduces BA scale without losing any information for the
  // variables we actually want to optimize.
  point_index_to_track_id_out->clear();
  point_index_to_track_id_out->reserve(seed_track_ids.size());
  ba.points3d.reserve(seed_track_ids.size());
  std::vector<Observation> obs_buf;
  BAObservationSelectionWorkspace selection_workspace;
  for (int track_id : seed_track_ids) {
    int visible_in_ba = 0;
    int visible_in_variable = 0;
    const auto& track_obs_ids = store.track_all_obs_ids_view(track_id);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int g = static_cast<int>(store.obs_image_index(obs_id));
      if (all_image_set.count(g)) {
        ++visible_in_ba;
        if (variable_set.count(g))
          ++visible_in_variable;
      }
    }
    if (visible_in_ba < 2 || visible_in_variable < 1)
      continue;
    point_index_to_track_id_out->push_back(track_id);
    float x, y, z;
    store.get_track_xyz(track_id, &x, &y, &z);
    ba.points3d.emplace_back(static_cast<double>(x), static_cast<double>(y),
                             static_cast<double>(z));
  }
  if (ba.points3d.empty())
    return false;
  ba.fix_point.resize(ba.points3d.size(), false);
  ba.observations.reserve(ba.points3d.size() * static_cast<size_t>(max_observations_per_track));

  // ── Observations ─────────────────────────────────────────────────────────
  int obs_before_sampling = 0;
  int obs_after_sampling = 0;
  int required_obs_before_sampling = 0;
  int required_obs_after_sampling = 0;
  int tracks_sampled = 0;
  int tracks_with_required = 0;
  for (int pt_idx : ba_points_in_track_order(*point_index_to_track_id_out)) {
    const int track_id = (*point_index_to_track_id_out)[static_cast<size_t>(pt_idx)];
    obs_buf.clear();
    const auto& track_obs_ids = store.track_all_obs_ids_view(track_id);
    obs_buf.reserve(track_obs_ids.size());
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const uint32_t image = store.obs_image_index(obs_id);
      if (image >= global_to_ba_index.size() || global_to_ba_index[image] < 0)
        continue;
      Observation o;
      o.image_index = image;
      o.u = store.obs_u(obs_id);
      o.v = store.obs_v(obs_id);
      o.scale = store.obs_scale(obs_id);
      obs_buf.push_back(o);
    }
    float tx, ty, tz;
    store.get_track_xyz(track_id, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    int n_considered = 0;
    int n_required_considered = 0;
    int n_required_selected = 0;
    const auto& selected_obs = select_track_observations_for_ba(
        obs_buf, global_to_ba_index, poses_R, poses_C, cameras, image_to_camera_index, X,
        max_observations_per_track, &selection_workspace, &variable_image_mask, &n_considered,
        &n_required_considered, &n_required_selected);
    obs_before_sampling += n_considered;
    obs_after_sampling += static_cast<int>(selected_obs.size());
    required_obs_before_sampling += n_required_considered;
    required_obs_after_sampling += n_required_selected;
    if (n_required_considered > 0)
      ++tracks_with_required;
    ++tracks_sampled;
    for (const auto& c : selected_obs) {
      const double scale = (c.obs.scale > 1e-6f) ? static_cast<double>(c.obs.scale) : 1.0;
      BAObservation bo;
      bo.image_index = c.ba_image_index;
      bo.point_index = pt_idx;
      bo.u = static_cast<double>(c.obs.u);
      bo.v = static_cast<double>(c.obs.v);
      bo.std_sigma_obs_px = scale;
      ba.observations.push_back(bo);
    }
  }
  if (tracks_sampled > 0 && obs_before_sampling > 0) {
    const double kept_ratio =
        100.0 * static_cast<double>(obs_after_sampling) / static_cast<double>(obs_before_sampling);
    const double required_kept_ratio =
        (required_obs_before_sampling > 0)
            ? (100.0 * static_cast<double>(required_obs_after_sampling) /
               static_cast<double>(required_obs_before_sampling))
            : 100.0;
    LOG(INFO) << "BA obs sampling(local-colmap): tracks=" << tracks_sampled
              << " tracks_with_required=" << tracks_with_required
              << " before=" << obs_before_sampling << " after=" << obs_after_sampling
              << " kept_ratio=" << kept_ratio
              << "% required_before=" << required_obs_before_sampling
              << " required_after=" << required_obs_after_sampling
              << " required_kept_ratio=" << required_kept_ratio
              << "% max_per_track=" << max_observations_per_track;
  }
  return !ba.observations.empty();
}

namespace {
/// Weight for soft prior ‖C_anchor − C_im1‖ (distance target = current baseline at BA entry).
constexpr double kInitialPairDistancePriorWeight = 1e4;
constexpr double kInitialPairDistancePriorMinBaselineM = 1e-9;
} // namespace

bool run_global_ba(TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                   std::vector<Eigen::Vector3d>* poses_C, const std::vector<bool>& registered,
                   const std::vector<int>& image_to_camera_index,
                   const std::vector<camera::Intrinsics>& cameras,
                   std::vector<camera::Intrinsics>* cameras_in_out, bool optimize_intrinsics,
                   int max_iterations, double* rmse_px_out, int anchor_image,
                   int max_observations_per_track, double focal_prior_weight,
                   const BASolverOverrides& solver_overrides,
                   const std::vector<uint32_t>* partial_intr_fix_per_cam,
                   int initial_pair_global_im1, const std::vector<bool>* precomputed_image_stable,
                   double skip_2deg_min_angle_score) {
  if (!store || !poses_R || !poses_C)
    return false;
  using Clock = std::chrono::steady_clock;
  double initial_pair_baseline_m = 0.0;
  if (anchor_image >= 0 && initial_pair_global_im1 >= 0 &&
      static_cast<size_t>(anchor_image) < poses_C->size() &&
      static_cast<size_t>(initial_pair_global_im1) < poses_C->size() &&
      registered[static_cast<size_t>(anchor_image)] &&
      registered[static_cast<size_t>(initial_pair_global_im1)]) {
    initial_pair_baseline_m =
        ((*poses_C)[anchor_image] - (*poses_C)[initial_pair_global_im1]).norm();
  }
  std::vector<int> ba_image_index_to_global;
  std::vector<int> point_index_to_track_id;
  BAInput ba_in;
  int n_skipped_2deg = 0;
  int n_skipped_grid = 0;
  const auto t_build0 = Clock::now();
  if (!build_ba_input_from_store(*store, *poses_R, *poses_C, registered, image_to_camera_index,
                                 cameras, nullptr, &ba_image_index_to_global, &ba_in,
                                 &point_index_to_track_id, precomputed_image_stable,
                                 skip_2deg_min_angle_score, max_observations_per_track,
                                 &n_skipped_2deg, &n_skipped_grid)) {
    CHECK(false) << "Failed to build BA input from store";
    return false;
  }
  // Apply optional Ceres solver overrides.
  ba_in.solver_gradient_tolerance = solver_overrides.gradient_tolerance;
  ba_in.solver_function_tolerance = solver_overrides.function_tolerance;
  ba_in.solver_parameter_tolerance = solver_overrides.parameter_tolerance;
  ba_in.solver_dense_schur_max_variable_cams = solver_overrides.dense_schur_max_variable_cams;
  if (solver_overrides.max_num_iterations > 0)
    ba_in.solver_max_num_iterations = solver_overrides.max_num_iterations;
  if (solver_overrides.huber_loss_delta > 0.0)
    ba_in.huber_loss_delta = solver_overrides.huber_loss_delta;
  ba_in.tikhonov_lambda = solver_overrides.tikhonov_lambda;
  if (solver_overrides.num_threads > 0)
    ba_in.num_threads = solver_overrides.num_threads;
  // Build per-camera intrinsics fix flags.
  // camera_frozen: frozen cameras keep kFixIntrAll (Schur-complement sparsity benefit).
  // partial_intr_fix_per_cam (priority): per-camera schedule mask based on each camera's own
  //   registered image count. When provided, replaces the scalar partial_intr_fix for
  //   non-frozen cameras, enabling independent phase progression per camera.
  // partial_intr_fix (fallback): scalar applied to all non-frozen cameras when
  //   partial_intr_fix_per_cam is not provided.
  {
    ba_in.fix_intrinsics_flags.assign(ba_in.cameras.size(), 0u);
    if (!optimize_intrinsics) {
      ba_in.fix_intrinsics_flags.assign(ba_in.cameras.size(),
                                        static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
    } else {
      CHECK(partial_intr_fix_per_cam != nullptr &&
            partial_intr_fix_per_cam->size() == ba_in.cameras.size())
          << "partial_intr_fix_per_cam size must match number of cameras";
      for (size_t c = 0; c < ba_in.cameras.size(); ++c) {
        ba_in.fix_intrinsics_flags[c] = (*partial_intr_fix_per_cam)[c];
      }
    }
    bool any_variable = false;
    for (const uint32_t f : ba_in.fix_intrinsics_flags)
      if (f != static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll)) {
        any_variable = true;
        break;
      }
    ba_in.optimize_intrinsics = any_variable;
    ba_in.focal_prior_weight = focal_prior_weight;
  }
  // Fix the coordinate-system anchor: prefer the initial-pair reference camera (anchor_image).
  // Falling back to index 0 risks anchoring a newly-PnP-estimated camera instead of the true
  // origin, causing the whole reconstruction to drift/collapse.
  int anchor_ba_idx = 0;
  {
    if (anchor_image >= 0) {
      for (size_t bi = 0; bi < ba_image_index_to_global.size(); ++bi) {
        if (ba_image_index_to_global[bi] == anchor_image) {
          anchor_ba_idx = static_cast<int>(bi);
          break;
        }
      }
    }
    ba_in.fix_pose[static_cast<size_t>(anchor_ba_idx)] = true;
  }
  // Initial pair: soft prior ‖C_anchor − C_im1‖ → baseline at BA entry (anchor fixed; im1 free).
  if (initial_pair_global_im1 >= 0) {
    int ba_im1 = -1;
    for (size_t bi = 0; bi < ba_image_index_to_global.size(); ++bi) {
      if (ba_image_index_to_global[bi] == initial_pair_global_im1) {
        ba_im1 = static_cast<int>(bi);
        break;
      }
    }
    if (ba_im1 >= 0 && ba_im1 != anchor_ba_idx &&
        initial_pair_baseline_m > kInitialPairDistancePriorMinBaselineM) {
      BACameraDistancePrior p;
      p.image_index_a = anchor_ba_idx;
      p.image_index_b = ba_im1;
      p.distance_m = initial_pair_baseline_m;
      p.weight = kInitialPairDistancePriorWeight;
      ba_in.camera_distance_priors.push_back(p);
      LOG(INFO) << "run_global_ba: initial-pair distance prior anchor_ba=" << anchor_ba_idx
                << " im1_ba=" << ba_im1 << " target_m=" << initial_pair_baseline_m
                << " weight=" << kInitialPairDistancePriorWeight;
    } else if (ba_im1 >= 0 && ba_im1 != anchor_ba_idx) {
      LOG(WARNING) << "run_global_ba: skipping initial-pair distance prior (baseline too small): "
                   << initial_pair_baseline_m;
    }
  }
  const int ms_build = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_build0).count());
  const int effective_max_iter =
      (ba_in.solver_max_num_iterations > 0) ? ba_in.solver_max_num_iterations : max_iterations;
  LOG(INFO) << "run_global_ba: " << ba_in.poses_R.size() << " images, " << ba_in.points3d.size()
            << " points (" << n_skipped_2deg << " 2deg-skip, " << n_skipped_grid << " grid-skip), "
            << ba_in.observations.size() << " obs, max_iter=" << effective_max_iter
            << "  build=" << ms_build << "ms  anchor_ba_idx=" << anchor_ba_idx;
  const auto t_ceres0 = Clock::now();
  BAResult ba_out;
  configure_pipeline_ba(&ba_in, &solver_overrides);
  if (!global_bundle_analytic(ba_in, &ba_out, max_iterations)) {
    LOG(INFO) << "run_global_ba: solver failed";
    return false;
  }
  const int ms_ceres = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_ceres0).count());
  LOG(INFO) << "run_global_ba: RMSE=" << ba_out.rmse_px << " px  ceres=" << ms_ceres << "ms";
  write_ba_result_back(ba_out, ba_image_index_to_global, point_index_to_track_id, store, poses_R,
                       poses_C, cameras_in_out);
  // Log current intrinsics so drift / optimisation progress is visible
  log_cameras(cameras_in_out ? *cameras_in_out : cameras, "run_global_ba");
  // Epoch-gate: bump pose epoch so that the next full-scan retriangulation knows
  // poses have changed and all stable tracks are stale.  Between two GBA calls,
  // local BA does NOT bump the epoch, so periodic full scans can skip tracks
  // that were successfully triangulated after the last GBA.
  store->bump_global_pose_epoch();
  if (rmse_px_out)
    *rmse_px_out = ba_out.rmse_px;
  return true;
}

bool run_local_ba(TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                  std::vector<Eigen::Vector3d>* poses_C, const std::vector<bool>& registered,
                  const std::vector<int>& image_to_camera_index,
                  const std::vector<camera::Intrinsics>& cameras, int local_ba_window,
                  int max_iterations, double* rmse_px_out,
                  const std::vector<int>* indices_to_optimize, int anchor_image,
                  int max_observations_per_track, const BASolverOverrides& overrides) {
  if (!store || !poses_R || !poses_C || local_ba_window <= 0)
    return false;
  std::set<int> optimize_set;
  if (indices_to_optimize && !indices_to_optimize->empty()) {
    for (int im : *indices_to_optimize)
      if (im >= 0 && im < store->num_images() && registered[static_cast<size_t>(im)])
        optimize_set.insert(im);
  }
  if (optimize_set.empty()) {
    std::vector<int> reg_indices;
    const int n_images = store->num_images();
    for (int i = 0; i < n_images; ++i)
      if (registered[static_cast<size_t>(i)])
        reg_indices.push_back(i);
    if (reg_indices.empty())
      return false;
    const int n_optimize = std::min(local_ba_window, static_cast<int>(reg_indices.size()));
    optimize_set.insert(reg_indices.end() - static_cast<size_t>(n_optimize), reg_indices.end());
  }
  // Always freeze the anchor (gauge fix): connectivity-based selection may include it.
  if (anchor_image >= 0)
    optimize_set.erase(anchor_image);

  std::vector<int> ba_image_index_to_global;
  std::vector<int> point_index_to_track_id;
  BAInput ba_in;
  if (!build_ba_input_from_store(*store, *poses_R, *poses_C, registered, image_to_camera_index,
                                 cameras, nullptr, &ba_image_index_to_global, &ba_in,
                                 &point_index_to_track_id, nullptr, 0.0, max_observations_per_track,
                                 nullptr, nullptr))
    return false;
  ba_in.optimize_intrinsics = false;
  for (size_t i = 0; i < ba_image_index_to_global.size(); ++i)
    ba_in.fix_pose[i] = (optimize_set.count(ba_image_index_to_global[i]) == 0);
  ba_in.fix_intrinsics_flags.resize(ba_in.cameras.size(),
                                    static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
  if (overrides.max_num_iterations > 0)
    ba_in.solver_max_num_iterations = overrides.max_num_iterations;
  if (overrides.huber_loss_delta > 0.0)
    ba_in.huber_loss_delta = overrides.huber_loss_delta;
  if (overrides.function_tolerance > 0.0)
    ba_in.solver_function_tolerance = overrides.function_tolerance;
  if (overrides.gradient_tolerance > 0.0)
    ba_in.solver_gradient_tolerance = overrides.gradient_tolerance;
  if (overrides.parameter_tolerance > 0.0)
    ba_in.solver_parameter_tolerance = overrides.parameter_tolerance;
  if (overrides.num_threads > 0)
    ba_in.num_threads = overrides.num_threads;
  int n_optimized = 0;
  for (size_t i = 0; i < ba_in.fix_pose.size(); ++i)
    if (!ba_in.fix_pose[i])
      ++n_optimized;
  LOG(INFO) << "run_local_ba: " << ba_image_index_to_global.size() << " images (" << n_optimized
            << " optimized), " << ba_in.points3d.size() << " points";
  BAResult ba_out;
  BASnapshotMetadata snapshot_metadata;
  snapshot_metadata.problem_kind = "local";
  snapshot_metadata.pipeline_stage = "local_ba_window";
  snapshot_metadata.registered_images =
      static_cast<int>(std::count(registered.begin(), registered.end(), true));
  snapshot_metadata.reference_is_ceres = true;
  snapshot_metadata.tags["backend"] = "ceres";
  snapshot_metadata.tags["strategy"] = "window";
  if (auto* history = fisheye_support_history())
    history->before_solve(*store, ba_in, ba_image_index_to_global, false);
  configure_pipeline_ba(&ba_in, &overrides);
  const bool ba_ok = global_bundle_analytic(ba_in, &ba_out, max_iterations);
  capture_ba_snapshot_after_solve(overrides.snapshot_session, ba_in, &ba_out, ba_ok,
                                  snapshot_metadata);
  if (!ba_ok) {
    LOG(WARNING) << "run_local_ba: solver failed";
    return false;
  }
  LOG(INFO) << "run_local_ba: RMSE=" << ba_out.rmse_px << " px";
  write_ba_result_back(ba_out, ba_image_index_to_global, point_index_to_track_id, store, poses_R,
                       poses_C, nullptr);
  if (auto* history = fisheye_support_history())
    history->after_solve(*store, ba_in, ba_image_index_to_global, false);
  // Intrinsics are fixed in local BA, but log current values for tracking.
  log_cameras(cameras, "run_local_ba");
  if (rmse_px_out)
    *rmse_px_out = ba_out.rmse_px;
  return true;
}

/// Outlier rejection pass for kColmap local BA, called after write_ba_result_back.
///
/// Three-tier deletion policy based on camera category AND point type:
///
///   For batch cameras (newly registered):
///     ALL tracks — tight threshold: max(2·1.4826·MAD(batch_errors), 2px)
///     Reason: fresh PnP pose may have incorrect observations for any track.
///
///   For variable historical cameras:
///     VARIABLE tracks only (newly triangulated, fix_point=false):
///       loose threshold: max(2·tight, 8px) + min-obs-count protection
///     CONSTANT tracks (old established tracks, fix_point=true):
///       NEVER deleted — their XYZ was not changed by this BA, they are stable.
///
///   Constant cameras (gauge anchors, frozen pose):
///     DEFAULT: never delete (historical behaviour).
///     OPTIONAL (late scene): if scene_num_registered ≥ gross_min_reg and reproj > gross_px,
///       mark kRestorable — gross mismatches only (intrinsics assumed stable); still honour
///       kMinObsProtect using per-image valid obs counts for those constant cameras.
///
/// This mirrors the kBatchNeighbor philosophy: only clean up observations that
/// involve newly introduced geometry; leave established tracks untouched so that
/// global BA (with full scene context) decides their fate.
///
/// After deleting observations, tracks with <2 valid registered observations
/// have XYZ cleared so run_retriangulation can recover them on the next pass.
///
/// Returns number of observations deleted.
static int reject_outliers_local_colmap(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    const std::vector<int>& ba_image_index_to_global,
    const std::vector<int>& point_index_to_track_id, const std::vector<bool>& fix_pose,
    const std::unordered_set<int>& batch_global_set,
    const std::unordered_set<int>& variable_track_set, int scene_num_registered,
    double constant_cam_gross_outlier_px, int constant_cam_gross_outlier_min_registered) {
  if (!store || ba_image_index_to_global.empty() || point_index_to_track_id.empty())
    return 0;

  const int n_global = static_cast<int>(poses_R.size());

  // Build lookup: global image index → BA-local index
  std::unordered_map<int, int> global_to_ba_local;
  global_to_ba_local.reserve(ba_image_index_to_global.size() * 2);
  for (int bi = 0; bi < static_cast<int>(ba_image_index_to_global.size()); ++bi)
    global_to_ba_local[ba_image_index_to_global[bi]] = bi;

  // Computes Euclidean reprojection error (px) using updated global poses.
  // Returns -1 if point/camera is invalid, 1e9 if point is behind camera.
  auto compute_error = [&](int g, float u_obs, float v_obs, int track_id) -> double {
    if (g < 0 || g >= n_global || !registered[static_cast<size_t>(g)])
      return -1.0;
    if (!store->is_track_valid(track_id) || !store->track_has_triangulated_xyz(track_id))
      return -1.0;
    float tx, ty, tz;
    store->get_track_xyz(track_id, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    const Eigen::Vector3d p =
        poses_R[static_cast<size_t>(g)] * (X - poses_C[static_cast<size_t>(g)]);
    const int cam_idx = image_to_camera_index[static_cast<size_t>(g)];
    if (cam_idx < 0 || cam_idx >= static_cast<int>(cameras.size()))
      return -1.0;
    const camera::Intrinsics& K = cameras[static_cast<size_t>(cam_idx)];
    Eigen::Vector2d predicted;
    if (!camera::project_camera_point(K, p, &predicted))
      return 1e9;
    const double du = camera::horizontal_pixel_residual(K, u_obs, predicted.x());
    const double dv = static_cast<double>(v_obs) - predicted.y();
    return std::sqrt(du * du + dv * dv);
  };

  // Pass 1: collect batch-camera errors to estimate tight threshold via MAD
  std::vector<double> batch_errors;
  batch_errors.reserve(1024);
  for (int track_id : point_index_to_track_id) {
    if (!store->is_track_valid(track_id) || !store->track_has_triangulated_xyz(track_id))
      continue;
    for (int obs_id : store->track_all_obs_ids_view(track_id)) {
      if (!store->is_obs_valid(obs_id))
        continue;
      const int g = static_cast<int>(store->obs_image_index(obs_id));
      if (!global_to_ba_local.count(g) || !batch_global_set.count(g))
        continue;
      const double err = compute_error(g, store->obs_u(obs_id), store->obs_v(obs_id), track_id);
      if (err >= 0.0 && err < 1e8)
        batch_errors.push_back(err);
    }
  }

  // MAD-based tight threshold; fall back to 4px if too few samples
  double tight_thresh = 4.0;
  if (batch_errors.size() >= 4) {
    std::vector<double> sorted_errs = batch_errors;
    std::sort(sorted_errs.begin(), sorted_errs.end());
    const double median = sorted_errs[sorted_errs.size() / 2];
    std::vector<double> abs_devs;
    abs_devs.reserve(sorted_errs.size());
    for (double e : sorted_errs)
      abs_devs.push_back(std::abs(e - median));
    std::sort(abs_devs.begin(), abs_devs.end());
    const double mad = abs_devs[abs_devs.size() / 2];
    tight_thresh = std::max(2.0 * 1.4826 * mad, 2.0);
  }
  // Loose threshold for variable historical cameras: use a generous floor (8px) to
  // prevent cascading observation loss.  Tight = for batch cameras only.
  const double loose_thresh = std::max(2.0 * tight_thresh, 8.0);

  const bool gross_constant = constant_cam_gross_outlier_px > 0.0 &&
                              constant_cam_gross_outlier_min_registered > 0 &&
                              scene_num_registered >= constant_cam_gross_outlier_min_registered;
  constexpr int kMinObsProtect = 50;
  int marked = 0;
  std::unordered_set<int> dirty_tracks;
  const auto apply_outlier = [&](int oid, int tid, int* support) {
    if (support && *support <= kMinObsProtect)
      return;
    store->mark_observation_deleted_restorable(oid);
    if (support)
      --*support;
    dirty_tracks.insert(tid);
    ++marked;
  };

#ifdef HAVE_CUDA
  const char* gpu_mode = std::getenv("ISAT_GPU_LOCAL_BA_FILTER");
  const bool verify_gpu = gpu_mode && std::strcmp(gpu_mode, "verify") == 0;
  const bool use_gpu = verify_gpu || (gpu_mode && std::strcmp(gpu_mode, "1") == 0);
  struct LocalImagePolicy {
    int global_image;
    double threshold;
    bool constant;
    bool protected_image;
    int support;
  };
  struct LocalObservation {
    int id;
    int track;
  };
  struct LocalFilterBuffers {
    std::vector<cuda::BAFilterImage> images;
    std::vector<LocalImagePolicy> policies;
    std::vector<cuda::BAProjectionSample> samples;
    std::vector<LocalObservation> observations;
    std::vector<double> errors;
  };
  thread_local LocalFilterBuffers workspace;
  workspace.images.clear();
  workspace.policies.clear();
  workspace.samples.clear();
  workspace.observations.clear();
#endif

  // Pass 2 keeps the existing image and observation order. Geometry is needed only
  // when policy allows rejecting the observation. Image support is maintained by TrackStore.
  for (const auto& [g, ba_local] : global_to_ba_local) {
    if (g < 0 || g >= n_global || !registered[static_cast<size_t>(g)])
      continue;
    const bool is_constant =
        ba_local < static_cast<int>(fix_pose.size()) && fix_pose[static_cast<size_t>(ba_local)];
    if (is_constant && !gross_constant)
      continue;
    const bool is_batch = batch_global_set.count(g) > 0;
    const bool protected_image = is_constant || !is_batch;
    int support = protected_image ? store->image_tri_count(g) : 0;
    if (protected_image && support <= kMinObsProtect)
      continue;
    const double threshold = is_constant ? constant_cam_gross_outlier_px
                             : is_batch  ? tight_thresh
                                         : loose_thresh;
#ifdef HAVE_CUDA
    const int camera_slot = static_cast<int>(workspace.images.size());
    if (use_gpu) {
      workspace.images.push_back(
          make_ba_filter_image(poses_R[g], poses_C[g], cameras[image_to_camera_index[g]]));
      workspace.policies.push_back({g, threshold, is_constant, protected_image, support});
    }
#endif
    for (int oid : store->image_all_obs_ids_view(g)) {
      if (!store->is_obs_valid(oid))
        continue;
      const int tid = store->obs_track_id(oid);
      if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
        continue;
      if (!is_constant && !is_batch && !variable_track_set.count(tid))
        continue;

      const float u = store->obs_u(oid);
      const float v = store->obs_v(oid);
#ifdef HAVE_CUDA
      if (use_gpu) {
        cuda::BAProjectionSample sample{{}, u, v, camera_slot};
        store->get_track_xyz(tid, &sample.xyz[0], &sample.xyz[1], &sample.xyz[2]);
        workspace.samples.push_back(sample);
        workspace.observations.push_back({oid, tid});
        continue;
      }
#endif
      const double err = compute_error(g, u, v, tid);
      if (is_constant ? !(err <= threshold) : err > threshold) {
        apply_outlier(oid, tid, protected_image ? &support : nullptr);
        if (protected_image && support <= kMinObsProtect)
          break;
      }
    }
  }

#ifdef HAVE_CUDA
  if (use_gpu && !workspace.samples.empty()) {
    const auto project_start = std::chrono::steady_clock::now();
    const bool projected =
        cuda::project_ba_samples(workspace.samples, workspace.images, &workspace.errors);
    const double project_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - project_start)
            .count();
    size_t mismatches = 0;
    for (size_t i = 0; i < workspace.samples.size(); ++i) {
      const auto& sample = workspace.samples[i];
      const auto& obs = workspace.observations[i];
      auto& policy = workspace.policies[sample.image];
      const auto is_outlier = [&](double err) {
        return policy.constant ? !(err <= policy.threshold) : err > policy.threshold;
      };
      bool reject = projected && is_outlier(workspace.errors[i]);
      // Check near-threshold cases with the original host arithmetic.
      if (!projected || verify_gpu ||
          std::abs(workspace.errors[i] - policy.threshold) <=
              1e-10 * std::max(1.0, std::abs(policy.threshold))) {
        const bool cpu_reject =
            is_outlier(compute_error(policy.global_image, sample.u, sample.v, obs.track));
        if (projected && verify_gpu && cpu_reject != reject)
          ++mismatches;
        reject = cpu_reject;
      }
      if (reject)
        apply_outlier(obs.id, obs.track, policy.protected_image ? &policy.support : nullptr);
    }
    LOG(INFO) << "[gpu_local_ba_filter] samples=" << workspace.samples.size()
              << " projected=" << projected << " projection_ms=" << project_ms
              << " verify=" << verify_gpu << " mismatches=" << mismatches;
  }
#endif

  // Clear XYZ for tracks that now lack ≥2 valid registered observations
  const int n_total = static_cast<int>(registered.size());
  for (int tid : dirty_tracks) {
    if (!store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
      continue;
    int valid_reg = 0;
    for (int oid : store->track_all_obs_ids_view(tid)) {
      if (!store->is_obs_valid(oid))
        continue;
      const int im = static_cast<int>(store->obs_image_index(oid));
      if (im >= 0 && im < n_total && registered[static_cast<size_t>(im)] && ++valid_reg == 2)
        break;
    }
    if (valid_reg < 2)
      store->clear_track_xyz(tid);
  }
  return marked;
}

bool run_local_ba_colmap(TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                         std::vector<Eigen::Vector3d>* poses_C, const std::vector<bool>& registered,
                         const std::vector<int>& image_to_camera_index,
                         const std::vector<camera::Intrinsics>& cameras,
                         const std::vector<int>& batch, int max_variable_cameras,
                         int max_iterations, double* rmse_px_out, int max_observations_per_track,
                         const BASolverOverrides& overrides, int scene_num_registered,
                         double constant_cam_gross_outlier_px,
                         int constant_cam_gross_outlier_min_registered) {
  if (!store || !poses_R || !poses_C || batch.empty())
    return false;
  std::vector<int> ba_image_index_to_global;
  std::vector<int> point_index_to_track_id;
  BAInput ba_in;
  if (!build_ba_input_colmap_local(*store, *poses_R, *poses_C, registered, image_to_camera_index,
                                   cameras, batch, max_variable_cameras, max_observations_per_track,
                                   &ba_image_index_to_global, &ba_in, &point_index_to_track_id))
    return false;
  // Local BA never optimises intrinsics: ensure consistent kFixIntrAll regardless of how
  // build_ba_input_colmap_local initialised fix_intrinsics_flags.
  ba_in.optimize_intrinsics = false;
  ba_in.fix_intrinsics_flags.assign(ba_in.cameras.size(),
                                    static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
  if (overrides.max_num_iterations > 0)
    ba_in.solver_max_num_iterations = overrides.max_num_iterations;
  if (overrides.huber_loss_delta > 0.0)
    ba_in.huber_loss_delta = overrides.huber_loss_delta;
  if (overrides.function_tolerance > 0.0)
    ba_in.solver_function_tolerance = overrides.function_tolerance;
  if (overrides.gradient_tolerance > 0.0)
    ba_in.solver_gradient_tolerance = overrides.gradient_tolerance;
  if (overrides.parameter_tolerance > 0.0)
    ba_in.solver_parameter_tolerance = overrides.parameter_tolerance;
  if (overrides.num_threads > 0)
    ba_in.num_threads = overrides.num_threads;
  int n_variable = 0, n_constant = 0;
  for (bool f : ba_in.fix_pose) {
    if (f)
      ++n_constant;
    else
      ++n_variable;
  }
  LOG(INFO) << "run_local_ba_colmap: variable=" << n_variable << " constant=" << n_constant
            << " images=" << ba_image_index_to_global.size() << " points=" << ba_in.points3d.size()
            << " obs=" << ba_in.observations.size();
  BAResult ba_out;
  BASnapshotMetadata snapshot_metadata;
  snapshot_metadata.problem_kind = "local";
  snapshot_metadata.pipeline_stage = "local_ba_colmap";
  snapshot_metadata.sfm_iteration = scene_num_registered;
  snapshot_metadata.registered_images = scene_num_registered;
  snapshot_metadata.reference_is_ceres = true;
  snapshot_metadata.tags["backend"] = "ceres";
  snapshot_metadata.tags["strategy"] = "colmap";
  if (auto* history = fisheye_support_history())
    history->before_solve(*store, ba_in, ba_image_index_to_global, false);
  configure_pipeline_ba(&ba_in, &overrides);
  const bool ba_ok = global_bundle_analytic(ba_in, &ba_out, max_iterations);
  capture_ba_snapshot_after_solve(overrides.snapshot_session, ba_in, &ba_out, ba_ok,
                                  snapshot_metadata);
  if (!ba_ok) {
    LOG(WARNING) << "run_local_ba_colmap: solver failed";
    return false;
  }
  LOG(INFO) << "run_local_ba_colmap: RMSE=" << ba_out.rmse_px << " px";
  write_ba_result_back(ba_out, ba_image_index_to_global, point_index_to_track_id, store, poses_R,
                       poses_C, nullptr);
  if (auto* history = fisheye_support_history())
    history->after_solve(*store, ba_in, ba_image_index_to_global, false);
  // Outlier rejection on the local window using updated poses/points.
  // Only variable 3D points (newly triangulated, fix_point=false) are subject to deletion
  // for historical cameras.  Constant (old established) tracks are left for global BA.
  const std::unordered_set<int> batch_global_set(batch.begin(), batch.end());
  std::unordered_set<int> variable_track_set;
  for (size_t pi = 0; pi < point_index_to_track_id.size(); ++pi) {
    if (pi < ba_in.fix_point.size() && !ba_in.fix_point[pi])
      variable_track_set.insert(point_index_to_track_id[pi]);
  }
  const int n_rejected = reject_outliers_local_colmap(
      store, *poses_R, *poses_C, registered, cameras, image_to_camera_index,
      ba_image_index_to_global, point_index_to_track_id, ba_in.fix_pose, batch_global_set,
      variable_track_set, scene_num_registered, constant_cam_gross_outlier_px,
      constant_cam_gross_outlier_min_registered);
  LOG(INFO) << "run_local_ba_colmap: outlier_rejected=" << n_rejected
            << " (variable_tracks=" << variable_track_set.size() << ")";
  if (rmse_px_out)
    *rmse_px_out = ba_out.rmse_px;
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// kBatchNeighbor local BA
// ─────────────────────────────────────────────────────────────────────────────

/// Build BA input for the neighbor-anchored strategy.
/// Variable cameras : batch.
/// Variable 3D points: new_track_ids (just triangulated this iteration).
/// Constant cameras : union of per-batch-image top-neighbor_k historical neighbors
///                    (ranked by shared triangulated point count).
/// Constant 3D points: old triangulated tracks visible from ≥1 batch AND ≥1 constant camera.
bool build_ba_input_batch_neighbor(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& batch, const std::vector<int>& new_track_ids, int neighbor_k,
    int max_observations_per_track, std::vector<int>* ba_image_index_to_global_out,
    BAInput* ba_input_out, std::vector<int>* point_index_to_track_id_out) {
  if (!ba_input_out || !ba_image_index_to_global_out || !point_index_to_track_id_out)
    return false;
  using Clock = std::chrono::steady_clock;
  const auto t_neighbors0 = Clock::now();
  const int n_images = store.num_images();
  std::unordered_set<int> new_track_set(new_track_ids.begin(), new_track_ids.end());
  // Each call records only the triangulated tracks seen by its batch, without
  // clearing an array the size of the scene on every local BA.
  struct BatchVisibility {
    std::vector<uint32_t> stamps;
    uint32_t epoch = 0;
  };
  thread_local BatchVisibility batch_visibility;
  if (++batch_visibility.epoch == 0) {
    std::fill(batch_visibility.stamps.begin(), batch_visibility.stamps.end(), 0);
    ++batch_visibility.epoch;
  }
  if (batch_visibility.stamps.size() < store.num_tracks())
    batch_visibility.stamps.resize(store.num_tracks(), 0);
  std::vector<uint8_t> batch_image_mask(static_cast<size_t>(n_images), 0);
  for (int g : batch) {
    if (g >= 0 && g < n_images)
      batch_image_mask[static_cast<size_t>(g)] = 1;
  }

  // ── Per-batch-image top-K neighbors ──────────────────────────────────────
  std::set<int> constant_set;
  std::vector<Observation> obs_buf;
  for (int b : batch) {
    // Count shared triangulated tracks between b and each registered historical image.
    std::unordered_map<int, int> neighbor_score;
    const auto& batch_obs_ids = store.image_all_obs_ids_view(b);
    for (int obs_id : batch_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int tid = store.obs_track_id(obs_id);
      if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
        continue;
      batch_visibility.stamps[static_cast<size_t>(tid)] = batch_visibility.epoch;
      const auto& track_obs_ids = store.track_all_obs_ids_view(tid);
      for (int track_obs_id : track_obs_ids) {
        if (!store.is_obs_valid(track_obs_id))
          continue;
        const int g = static_cast<int>(store.obs_image_index(track_obs_id));
        if (g >= 0 && g < n_images && registered[static_cast<size_t>(g)] &&
            !batch_image_mask[static_cast<size_t>(g)])
          neighbor_score[g]++;
      }
    }
    // Sort descending; take top-neighbor_k for this batch image.
    std::vector<std::pair<int, int>> sorted(neighbor_score.begin(), neighbor_score.end());
    std::sort(sorted.begin(), sorted.end(),
              [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
                return a.second > b.second;
              });
    int taken = 0;
    for (const auto& p : sorted) {
      if (taken >= neighbor_k)
        break;
      constant_set.insert(p.first);
      ++taken;
    }
  }
  const auto t_neighbors1 = Clock::now();

  // ── Image sets ────────────────────────────────────────────────────────────
  std::set<int> all_image_set;
  for (int g : batch)
    all_image_set.insert(g);
  for (int g : constant_set)
    all_image_set.insert(g);
  if (all_image_set.empty())
    return false;
  std::vector<uint8_t> all_image_mask(static_cast<size_t>(n_images), 0);
  for (int g : all_image_set) {
    if (g >= 0 && g < n_images)
      all_image_mask[static_cast<size_t>(g)] = 1;
  }

  std::vector<int>& global_indices = *ba_image_index_to_global_out;
  global_indices.assign(all_image_set.begin(), all_image_set.end());

  // ── BAInput: poses + cameras ──────────────────────────────────────────────
  BAInput& ba = *ba_input_out;
  ba.poses_R.clear();
  ba.poses_C.clear();
  ba.points3d.clear();
  ba.observations.clear();
  ba.image_camera_index.clear();
  ba.cameras = cameras;
  ba.fix_pose.clear();
  ba.fix_point.clear();
  ba.fix_intrinsics_flags.clear();
  ba.optimize_intrinsics = false;
  ba.poses_R.reserve(global_indices.size());
  ba.poses_C.reserve(global_indices.size());
  ba.image_camera_index.reserve(global_indices.size());
  for (int g : global_indices) {
    ba.poses_R.push_back(poses_R[static_cast<size_t>(g)]);
    ba.poses_C.push_back(poses_C[static_cast<size_t>(g)]);
    const int cam_idx = image_to_camera_index[static_cast<size_t>(g)];
    ba.image_camera_index.push_back(
        cam_idx >= 0 && cam_idx < static_cast<int>(cameras.size()) ? cam_idx : 0);
  }
  const auto global_to_ba_index = make_global_to_ba_index(n_images, global_indices);
  const int n_ba_images = static_cast<int>(global_indices.size());
  ba.fix_pose.resize(static_cast<size_t>(n_ba_images), false);
  for (int bi = 0; bi < n_ba_images; ++bi)
    ba.fix_pose[static_cast<size_t>(bi)] = (constant_set.count(global_indices[bi]) > 0);
  ba.fix_intrinsics_flags.resize(ba.cameras.size(),
                                 static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));

  // ── Points ────────────────────────────────────────────────────────────────
  // Variable: new_track_ids (just triangulated, XYZ needs refinement).
  // Constant: old tracks visible from ≥1 batch AND ≥1 constant camera (anchors).
  point_index_to_track_id_out->clear();

  const auto append_track = [&](int track_id, bool fix_pt) {
    point_index_to_track_id_out->push_back(track_id);
    float x, y, z;
    store.get_track_xyz(track_id, &x, &y, &z);
    ba.points3d.emplace_back(static_cast<double>(x), static_cast<double>(y),
                             static_cast<double>(z));
    ba.fix_point.push_back(fix_pt);
  };

  // Helper: add a track if ≥2 obs in all_image_set. Returns true if added.
  auto try_add_track = [&](int track_id, bool fix_pt) -> bool {
    if (!store.is_track_valid(track_id) || !store.track_has_triangulated_xyz(track_id))
      return false;
    int vis = 0;
    const auto& track_obs_ids = store.track_all_obs_ids_view(track_id);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int g = static_cast<int>(store.obs_image_index(obs_id));
      if (g >= 0 && g < n_images && all_image_mask[static_cast<size_t>(g)] && ++vis == 2)
        break;
    }
    if (vis < 2)
      return false;
    append_track(track_id, fix_pt);
    return true;
  };

  // Constant anchor points: old tracks shared between batch and constant cameras.
  // Collect candidates from constant cameras' reverse index, then check batch visibility.
  std::unordered_set<int> old_candidates;
  for (int c : constant_set) {
    const auto& const_obs_ids = store.image_all_obs_ids_view(c);
    for (int obs_id : const_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int tid = store.obs_track_id(obs_id);
      if (!new_track_set.count(tid))
        old_candidates.insert(tid);
    }
  }
  // The candidate sets give an upper bound before point filtering. Reserve once
  // so point vectors do not repeatedly grow while building this BA problem.
  const size_t max_points = new_track_ids.size() + old_candidates.size();
  point_index_to_track_id_out->reserve(max_points);
  ba.points3d.reserve(max_points);
  ba.fix_point.reserve(max_points);

  // Variable points: new tracks (order matters for readability only).
  for (int tid : new_track_ids)
    try_add_track(tid, false);

  for (int tid : old_candidates) {
    // A valid observation in each of the disjoint camera sets gives two views.
    // Keep the original candidate traversal to preserve point indices.
    if (batch_visibility.stamps[static_cast<size_t>(tid)] == batch_visibility.epoch)
      append_track(tid, true);
  }

  if (ba.points3d.empty())
    return false;
  const auto t_points1 = Clock::now();

  ba.observations.reserve(ba.points3d.size() * static_cast<size_t>(max_observations_per_track));

  // ── Observations ─────────────────────────────────────────────────────────
  int obs_before_sampling = 0;
  int obs_after_sampling = 0;
  int required_obs_before_sampling = 0;
  int required_obs_after_sampling = 0;
  int tracks_sampled = 0;
  int tracks_with_required = 0;
  BAObservationSelectionWorkspace selection_workspace;
  for (int pt_idx : ba_points_in_track_order(*point_index_to_track_id_out)) {
    const int track_id = (*point_index_to_track_id_out)[static_cast<size_t>(pt_idx)];
    obs_buf.clear();
    const auto& track_obs_ids = store.track_all_obs_ids_view(track_id);
    obs_buf.reserve(track_obs_ids.size());
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const uint32_t image = store.obs_image_index(obs_id);
      if (image >= global_to_ba_index.size() || global_to_ba_index[image] < 0)
        continue;
      Observation o;
      o.image_index = image;
      o.u = store.obs_u(obs_id);
      o.v = store.obs_v(obs_id);
      o.scale = store.obs_scale(obs_id);
      obs_buf.push_back(o);
    }
    float tx, ty, tz;
    store.get_track_xyz(track_id, &tx, &ty, &tz);
    const Eigen::Vector3d X(static_cast<double>(tx), static_cast<double>(ty),
                            static_cast<double>(tz));
    int n_considered = 0;
    int n_required_considered = 0;
    int n_required_selected = 0;
    const auto& selected_obs = select_track_observations_for_ba(
        obs_buf, global_to_ba_index, poses_R, poses_C, cameras, image_to_camera_index, X,
        max_observations_per_track, &selection_workspace, &batch_image_mask, &n_considered,
        &n_required_considered, &n_required_selected);
    obs_before_sampling += n_considered;
    obs_after_sampling += static_cast<int>(selected_obs.size());
    required_obs_before_sampling += n_required_considered;
    required_obs_after_sampling += n_required_selected;
    if (n_required_considered > 0)
      ++tracks_with_required;
    ++tracks_sampled;
    for (const auto& c : selected_obs) {
      const double sigma_feat = (c.obs.scale > 1e-6f) ? static_cast<double>(c.obs.scale) : 1.0;
      BAObservation bo;
      bo.image_index = c.ba_image_index;
      bo.point_index = pt_idx;
      bo.u = static_cast<double>(c.obs.u);
      bo.v = static_cast<double>(c.obs.v);
      bo.std_sigma_obs_px = sigma_to_ba_stddev(sigma_feat);
      ba.observations.push_back(bo);
    }
  }
  if (tracks_sampled > 0 && obs_before_sampling > 0) {
    const double kept_ratio =
        100.0 * static_cast<double>(obs_after_sampling) / static_cast<double>(obs_before_sampling);
    const double required_kept_ratio =
        (required_obs_before_sampling > 0)
            ? (100.0 * static_cast<double>(required_obs_after_sampling) /
               static_cast<double>(required_obs_before_sampling))
            : 100.0;
    LOG(INFO) << "BA obs sampling(local-batch-neighbor): tracks=" << tracks_sampled
              << " tracks_with_required=" << tracks_with_required
              << " before=" << obs_before_sampling << " after=" << obs_after_sampling
              << " kept_ratio=" << kept_ratio
              << "% required_before=" << required_obs_before_sampling
              << " required_after=" << required_obs_after_sampling
              << " required_kept_ratio=" << required_kept_ratio
              << "% max_per_track=" << max_observations_per_track;
  }
  const auto t_observations1 = Clock::now();
  const auto elapsed_ms = [](Clock::time_point t0, Clock::time_point t1) {
    return std::chrono::duration<double, std::milli>(t1 - t0).count();
  };
  LOG(INFO) << "[timing][local_ba_build] neighbors=" << elapsed_ms(t_neighbors0, t_neighbors1)
            << "ms points=" << elapsed_ms(t_neighbors1, t_points1)
            << "ms observations=" << elapsed_ms(t_points1, t_observations1) << "ms";
  return !ba.observations.empty();
}

bool run_local_ba_batch_neighbor(
    TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R, std::vector<Eigen::Vector3d>* poses_C,
    const std::vector<bool>& registered, const std::vector<int>& image_to_camera_index,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& batch,
    const std::vector<int>& new_track_ids, int neighbor_k, int max_iterations, double* rmse_px_out,
    int max_observations_per_track, const BASolverOverrides& overrides, int scene_num_registered,
    double constant_cam_gross_outlier_px, int constant_cam_gross_outlier_min_registered) {
  if (!store || !poses_R || !poses_C || batch.empty())
    return false;
  using Clock = std::chrono::steady_clock;
  const auto t_build0 = Clock::now();
  std::vector<int> ba_image_index_to_global;
  std::vector<int> point_index_to_track_id;
  BAInput ba_in;
  if (!build_ba_input_batch_neighbor(*store, *poses_R, *poses_C, registered, image_to_camera_index,
                                     cameras, batch, new_track_ids, neighbor_k,
                                     max_observations_per_track, &ba_image_index_to_global, &ba_in,
                                     &point_index_to_track_id))
    return false;
  const auto t_build1 = Clock::now();
  int n_variable_cams = 0, n_constant_cams = 0, n_variable_pts = 0, n_constant_pts = 0;
  for (bool f : ba_in.fix_pose) {
    if (f)
      ++n_constant_cams;
    else
      ++n_variable_cams;
  }
  for (bool f : ba_in.fix_point) {
    if (f)
      ++n_constant_pts;
    else
      ++n_variable_pts;
  }
  LOG(INFO) << "run_local_ba_batch_neighbor: var_cams=" << n_variable_cams
            << " const_cams=" << n_constant_cams << " var_pts=" << n_variable_pts
            << " const_pts=" << n_constant_pts << " obs=" << ba_in.observations.size();
  if (overrides.max_num_iterations > 0)
    ba_in.solver_max_num_iterations = overrides.max_num_iterations;
  if (overrides.huber_loss_delta > 0.0)
    ba_in.huber_loss_delta = overrides.huber_loss_delta;
  if (overrides.function_tolerance > 0.0)
    ba_in.solver_function_tolerance = overrides.function_tolerance;
  if (overrides.gradient_tolerance > 0.0)
    ba_in.solver_gradient_tolerance = overrides.gradient_tolerance;
  if (overrides.parameter_tolerance > 0.0)
    ba_in.solver_parameter_tolerance = overrides.parameter_tolerance;
  if (overrides.num_threads > 0)
    ba_in.num_threads = overrides.num_threads;
  BAResult ba_out;
  BASnapshotMetadata snapshot_metadata;
  snapshot_metadata.problem_kind = "local";
  snapshot_metadata.pipeline_stage = "local_ba_batch_neighbor";
  snapshot_metadata.sfm_iteration = scene_num_registered;
  snapshot_metadata.registered_images = scene_num_registered;
  snapshot_metadata.reference_is_ceres = true;
  snapshot_metadata.tags["backend"] = "ceres";
  snapshot_metadata.tags["strategy"] = "batch_neighbor";
  const auto t_solve0 = Clock::now();
  if (auto* history = fisheye_support_history())
    history->before_solve(*store, ba_in, ba_image_index_to_global, false);
  configure_pipeline_ba(&ba_in, &overrides);
  const bool ba_ok = global_bundle_analytic(ba_in, &ba_out, max_iterations);
  const auto t_solve1 = Clock::now();
  capture_ba_snapshot_after_solve(overrides.snapshot_session, ba_in, &ba_out, ba_ok,
                                  snapshot_metadata);
  if (!ba_ok) {
    LOG(WARNING) << "run_local_ba_batch_neighbor: solver failed";
    return false;
  }
  LOG(INFO) << "run_local_ba_batch_neighbor: RMSE=" << ba_out.rmse_px << " px";
  const auto t_write0 = Clock::now();
  write_ba_result_back(ba_out, ba_image_index_to_global, point_index_to_track_id, store, poses_R,
                       poses_C, nullptr);
  if (auto* history = fisheye_support_history())
    history->after_solve(*store, ba_in, ba_image_index_to_global, false);
  const auto t_write1 = Clock::now();

  // Outlier rejection: batch cameras — MAD tight thresh on all tracks; constant cameras — optional
  // gross-outlier path when scene_num_registered is past intrinsics convergence (see
  // LocalBAOptions).
  const auto t_reject0 = Clock::now();
  const std::unordered_set<int> batch_global_set(batch.begin(), batch.end());
  std::unordered_set<int> variable_track_set;
  for (size_t pi = 0; pi < point_index_to_track_id.size(); ++pi) {
    if (pi < ba_in.fix_point.size() && !ba_in.fix_point[pi])
      variable_track_set.insert(point_index_to_track_id[pi]);
  }
  const int n_rejected = reject_outliers_local_colmap(
      store, *poses_R, *poses_C, registered, cameras, image_to_camera_index,
      ba_image_index_to_global, point_index_to_track_id, ba_in.fix_pose, batch_global_set,
      variable_track_set, scene_num_registered, constant_cam_gross_outlier_px,
      constant_cam_gross_outlier_min_registered);
  const auto t_reject1 = Clock::now();
  LOG(INFO) << "run_local_ba_batch_neighbor: outlier_rejected=" << n_rejected
            << " (variable_tracks=" << variable_track_set.size() << ")";
  const auto elapsed_ms = [](Clock::time_point t0, Clock::time_point t1) {
    return std::chrono::duration<double, std::milli>(t1 - t0).count();
  };
  LOG(INFO) << "[timing][local_ba_batch_neighbor] build=" << elapsed_ms(t_build0, t_build1)
            << "ms solve=" << elapsed_ms(t_solve0, t_solve1)
            << "ms writeback=" << elapsed_ms(t_write0, t_write1)
            << "ms reject=" << elapsed_ms(t_reject0, t_reject1) << "ms";

  if (rmse_px_out)
    *rmse_px_out = ba_out.rmse_px;
  return true;
}

static bool run_local_ba_dispatch_impl(const LocalBAOptions& opts, int anchor_image, int scene_num_registered,
                           TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                           std::vector<Eigen::Vector3d>* poses_C,
                           const std::vector<bool>& registered,
                           const std::vector<int>& image_to_camera_index,
                           const std::vector<camera::Intrinsics>& cameras,
                           const std::vector<int>& batch, const std::vector<int>& new_track_ids,
                           const BASolverOverrides& ov, double* rmse_px_out) {
  const int gross_min_eff = effective_local_ba_gross_constant_cam_min_reg(opts);
  switch (opts.strategy) {
  case LocalBAStrategy::kColmap:
    return run_local_ba_colmap(store, poses_R, poses_C, registered, image_to_camera_index, cameras,
                               batch, opts.colmap_max_variable_images, opts.max_iterations,
                               rmse_px_out, opts.max_observations_per_track, ov,
                               scene_num_registered, opts.constant_cam_gross_outlier_px,
                               gross_min_eff);
  case LocalBAStrategy::kBatchNeighbor:
    return run_local_ba_batch_neighbor(
        store, poses_R, poses_C, registered, image_to_camera_index, cameras, batch, new_track_ids,
        opts.neighbor_k, opts.max_iterations, rmse_px_out, opts.max_observations_per_track, ov,
        scene_num_registered, opts.constant_cam_gross_outlier_px, gross_min_eff);
  case LocalBAStrategy::kWindow: {
    std::vector<int> connectivity_indices;
    const std::vector<int>* local_indices = nullptr;
    if (opts.by_connectivity && !batch.empty()) {
      connectivity_indices =
          choose_local_ba_indices_by_connectivity(*store, registered, batch, opts.window);
      if (!connectivity_indices.empty())
        local_indices = &connectivity_indices;
    }
    return run_local_ba(store, poses_R, poses_C, registered, image_to_camera_index, cameras,
                        opts.window, opts.max_iterations, rmse_px_out, local_indices, anchor_image,
                        opts.max_observations_per_track, ov);
  }
  default:
    LOG(ERROR) << "run_local_ba_dispatch: unknown LocalBAStrategy";
    return false;
  }
}

bool run_local_ba_dispatch(const LocalBAOptions& opts, int anchor_image, int scene_num_registered,
                           TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                           std::vector<Eigen::Vector3d>* poses_C,
                           const std::vector<bool>& registered,
                           const std::vector<int>& image_to_camera_index,
                           const std::vector<camera::Intrinsics>& cameras,
                           const std::vector<int>& batch, const std::vector<int>& new_track_ids,
                           const BASolverOverrides& ov, double* rmse_px_out) {
  const bool ok = run_local_ba_dispatch_impl(opts, anchor_image, scene_num_registered, store,
                                             poses_R, poses_C, registered, image_to_camera_index,
                                             cameras, batch, new_track_ids, ov, rmse_px_out);
  if (auto* history = fisheye_support_history())
    history->finish_local(*store);
  return ok;
}

// ── Track structure diagnostics (called on BA failure to understand JtJ degeneracy) ──────────
static void diagnose_track_structure(const TrackStore& store, const std::vector<bool>& registered,
                                     const std::vector<int>& image_to_camera_index) {
  const int n_images = store.num_images();
  const int n_tracks = static_cast<int>(store.num_tracks());

  // Per-image observation count
  std::vector<int> obs_per_image(static_cast<size_t>(n_images), 0);
  // Track length histogram: track_len_hist[k] = number of tracks seen by exactly k cameras
  std::map<int, int> track_len_hist;
  // Co-visibility: covis[i][j] = number of shared tracks between image i and j
  // We use a flat upper-triangle map to avoid O(n^2) memory for large n
  std::unordered_map<uint64_t, int> covis_map;

  for (int t = 0; t < n_tracks; ++t) {
    if (!store.is_track_valid(t) || !store.track_has_triangulated_xyz(t))
      continue;
    // Count only registered images
    std::vector<int> reg_imgs;
    const auto& track_obs_ids = store.track_all_obs_ids_view(t);
    for (int obs_id : track_obs_ids) {
      if (!store.is_obs_valid(obs_id))
        continue;
      const int im = static_cast<int>(store.obs_image_index(obs_id));
      if (im >= 0 && im < n_images && registered[static_cast<size_t>(im)])
        reg_imgs.push_back(im);
    }
    const int len = static_cast<int>(reg_imgs.size());
    if (len < 1)
      continue;
    track_len_hist[len]++;
    for (int im : reg_imgs)
      obs_per_image[static_cast<size_t>(im)]++;
    // Co-visibility pairs (only for tracks seen by ≥2 cameras)
    for (int a = 0; a < len; ++a) {
      for (int b = a + 1; b < len; ++b) {
        const int ia = reg_imgs[static_cast<size_t>(a)];
        const int ib = reg_imgs[static_cast<size_t>(b)];
        const uint64_t key = (static_cast<uint64_t>(std::min(ia, ib)) << 32) |
                             static_cast<uint64_t>(std::max(ia, ib));
        covis_map[key]++;
      }
    }
  }

  // ── Track length distribution ─────────────────────────────────────────────
  int total_tracks = 0, short_tracks = 0;
  for (const auto& kv : track_len_hist)
    total_tracks += kv.second;
  for (const auto& kv : track_len_hist)
    if (kv.first <= 2)
      short_tracks += kv.second;

  std::ostringstream oss;
  oss << "[track_diag] track_len_distribution (len: count):";
  for (const auto& kv : track_len_hist)
    oss << "  " << kv.first << ":" << kv.second;
  LOG(INFO) << oss.str();
  LOG(INFO) << "[track_diag] total_triangulated_tracks=" << total_tracks
            << "  short_tracks(len<=2)=" << short_tracks
            << "  short_ratio=" << (total_tracks > 0 ? 100.0 * short_tracks / total_tracks : 0.0)
            << "%";

  // ── Per-image observation count; flag under-constrained cameras ──────────
  int n_registered = 0;
  for (bool r : registered)
    if (r)
      ++n_registered;
  const int kMinObsForWellConstrained = 30;
  int n_underconstrained = 0;
  for (int i = 0; i < n_images; ++i) {
    if (!registered[static_cast<size_t>(i)])
      continue;
    if (obs_per_image[static_cast<size_t>(i)] < kMinObsForWellConstrained) {
      ++n_underconstrained;
      LOG(WARNING) << "[track_diag] underconstrained image " << i
                   << " (cam=" << image_to_camera_index[static_cast<size_t>(i)]
                   << ")  obs=" << obs_per_image[static_cast<size_t>(i)];
    }
  }
  // Obs count percentiles
  std::vector<int> obs_sorted;
  obs_sorted.reserve(static_cast<size_t>(n_registered));
  for (int i = 0; i < n_images; ++i)
    if (registered[static_cast<size_t>(i)])
      obs_sorted.push_back(obs_per_image[static_cast<size_t>(i)]);
  std::sort(obs_sorted.begin(), obs_sorted.end());
  const int p10 = obs_sorted.empty() ? 0 : obs_sorted[obs_sorted.size() / 10];
  const int p50 = obs_sorted.empty() ? 0 : obs_sorted[obs_sorted.size() / 2];
  const int p90 = obs_sorted.empty() ? 0 : obs_sorted[obs_sorted.size() * 9 / 10];
  LOG(INFO) << "[track_diag] obs_per_registered_image  p10=" << p10 << "  p50=" << p50
            << "  p90=" << p90 << "  underconstrained(<" << kMinObsForWellConstrained
            << ")=" << n_underconstrained << "/" << n_registered;

  // ── Co-visibility sparsity ────────────────────────────────────────────────
  const int n_pairs_possible = n_registered * (n_registered - 1) / 2;
  const int n_pairs_with_covis = static_cast<int>(covis_map.size());
  // Collect covis counts for percentile
  std::vector<int> covis_counts;
  covis_counts.reserve(covis_map.size());
  int isolated_pairs = 0;
  for (const auto& kv : covis_map) {
    covis_counts.push_back(kv.second);
    if (kv.second < 5)
      ++isolated_pairs;
  }
  std::sort(covis_counts.begin(), covis_counts.end());
  const int cp10 = covis_counts.empty() ? 0 : covis_counts[covis_counts.size() / 10];
  const int cp50 = covis_counts.empty() ? 0 : covis_counts[covis_counts.size() / 2];
  const int cp90 = covis_counts.empty() ? 0 : covis_counts[covis_counts.size() * 9 / 10];
  LOG(INFO) << "[track_diag] covis_pairs=" << n_pairs_with_covis << "/" << n_pairs_possible
            << "  sparsity="
            << (n_pairs_possible > 0
                    ? 100.0 * (n_pairs_possible - n_pairs_with_covis) / n_pairs_possible
                    : 0.0)
            << "%  covis_count p10=" << cp10 << " p50=" << cp50 << " p90=" << cp90
            << "  weak_pairs(<5)=" << isolated_pairs;

  // ── Per-camera summary ────────────────────────────────────────────────────
  if (image_to_camera_index.empty())
    return;
  const int n_cameras = static_cast<int>(
      *std::max_element(image_to_camera_index.begin(), image_to_camera_index.end()) + 1);
  std::vector<int> obs_per_camera(static_cast<size_t>(n_cameras), 0);
  std::vector<int> images_per_camera(static_cast<size_t>(n_cameras), 0);
  for (int i = 0; i < n_images; ++i) {
    if (!registered[static_cast<size_t>(i)])
      continue;
    const int c = image_to_camera_index[static_cast<size_t>(i)];
    if (c >= 0 && c < n_cameras) {
      obs_per_camera[static_cast<size_t>(c)] += obs_per_image[static_cast<size_t>(i)];
      images_per_camera[static_cast<size_t>(c)]++;
    }
  }
  for (int c = 0; c < n_cameras; ++c) {
    LOG(INFO) << "[track_diag] camera " << c
              << ": registered_images=" << images_per_camera[static_cast<size_t>(c)]
              << "  total_obs=" << obs_per_camera[static_cast<size_t>(c)];
  }
}

// ─── Alternating BA: fallback when joint SPARSE_SCHUR/CHOLMOD fails ──────────
//
// When the joint Schur complement is not positive definite (e.g. due to near-collinear
// cameras, distortion over-fitting, or degenerate scene geometry), we fall back to
// alternating optimization:
//   Step A: fix all 3D points, optimize poses + intrinsics  (small Schur complement,
//           DENSE_SCHUR is robust even for near-degenerate configurations)
//   Step B: fix all poses + intrinsics, optimize 3D points  (block-diagonal Hessian,
//           never singular)
// Iterate until convergence (RMSE change < tol) or max_outer_iters reached.
//
// Returns true if at least one outer iteration succeeded and the final RMSE is finite.
static bool run_alternating_ba(
    TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R, std::vector<Eigen::Vector3d>* poses_C,
    const std::vector<bool>& registered, const std::vector<int>& image_to_camera_index,
    std::vector<camera::Intrinsics>* cameras, int anchor_image, bool optimize_intrinsics,
    const std::vector<uint32_t>* partial_intr_fix_per_cam, double focal_prior_weight,
    double* rmse_px_out, int max_outer_iters = 5, int inner_iters = 100,
    double convergence_tol = 1e-3, int ceres_num_threads = 0) {
  if (!store || !poses_R || !poses_C || !cameras)
    return false;

  double prev_rmse = std::numeric_limits<double>::max();
  bool any_success = false;

  for (int outer = 0; outer < max_outer_iters; ++outer) {
    // ── Step A: fix points, optimize poses + intrinsics ───────────────────
    {
      std::vector<int> ba_image_index_to_global;
      std::vector<int> point_index_to_track_id;
      BAInput ba_in;
      if (!build_ba_input_from_store(*store, *poses_R, *poses_C, registered, image_to_camera_index,
                                     *cameras, nullptr, &ba_image_index_to_global, &ba_in,
                                     &point_index_to_track_id, nullptr, 0.0, 0, nullptr, nullptr))
        break;

      // Fix all 3D points
      ba_in.fix_point.assign(ba_in.points3d.size(), true);

      // Intrinsics flags
      ba_in.fix_intrinsics_flags.assign(ba_in.cameras.size(), 0u);
      if (!optimize_intrinsics) {
        ba_in.fix_intrinsics_flags.assign(ba_in.cameras.size(),
                                          static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
      } else if (partial_intr_fix_per_cam &&
                 partial_intr_fix_per_cam->size() == ba_in.cameras.size()) {
        for (size_t c = 0; c < ba_in.cameras.size(); ++c)
          ba_in.fix_intrinsics_flags[c] = (*partial_intr_fix_per_cam)[c];
      }
      bool any_variable_intr = false;
      for (const uint32_t f : ba_in.fix_intrinsics_flags)
        if (f != static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll)) {
          any_variable_intr = true;
          break;
        }
      ba_in.optimize_intrinsics = any_variable_intr;
      ba_in.focal_prior_weight = focal_prior_weight;

      // Anchor
      ba_in.fix_pose.assign(ba_in.poses_R.size(), false);
      for (size_t bi = 0; bi < ba_image_index_to_global.size(); ++bi) {
        if (ba_image_index_to_global[bi] == anchor_image) {
          ba_in.fix_pose[bi] = true;
          break;
        }
      }

      // Use DENSE_SCHUR — robust for near-degenerate pose-only problems
      ba_in.solver_dense_schur_max_variable_cams = static_cast<int>(ba_in.poses_R.size()) + 1;
      ba_in.huber_loss_delta = 4.0;
      if (ceres_num_threads > 0)
        ba_in.num_threads = ceres_num_threads;

      BAResult ba_out;
      configure_pipeline_ba(&ba_in);
      if (!global_bundle_analytic(ba_in, &ba_out, inner_iters) || !ba_out.success) {
        LOG(WARNING) << "  [alternating_ba] outer=" << outer << " step A failed";
        break;
      }
      write_ba_result_back(ba_out, ba_image_index_to_global, point_index_to_track_id, store,
                           poses_R, poses_C, cameras);
      any_success = true;
      LOG(INFO) << "  [alternating_ba] outer=" << outer << " step A RMSE=" << ba_out.rmse_px
                << " px";
    }

    // ── Step B: fix poses + intrinsics, optimize 3D points ───────────────
    double rmse_b = 0.0;
    {
      std::vector<int> ba_image_index_to_global;
      std::vector<int> point_index_to_track_id;
      BAInput ba_in;
      if (!build_ba_input_from_store(*store, *poses_R, *poses_C, registered, image_to_camera_index,
                                     *cameras, nullptr, &ba_image_index_to_global, &ba_in,
                                     &point_index_to_track_id, nullptr, 0.0, 0, nullptr, nullptr))
        break;

      // Fix all poses
      ba_in.fix_pose.assign(ba_in.poses_R.size(), true);
      // Fix all intrinsics
      ba_in.fix_intrinsics_flags.assign(ba_in.cameras.size(),
                                        static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
      ba_in.optimize_intrinsics = false;
      ba_in.focal_prior_weight = 0.0;

      // Points are free (default fix_point = false from build_ba_input_from_store)
      ba_in.huber_loss_delta = 4.0;
      // DENSE_SCHUR with all poses fixed degenerates to point-only; use SPARSE_NORMAL_CHOLESKY
      // which is block-diagonal and always positive definite for point-only problems.
      ba_in.solver_dense_schur_max_variable_cams = 0; // force SPARSE_SCHUR path
      if (ceres_num_threads > 0)
        ba_in.num_threads = ceres_num_threads;

      BAResult ba_out;
      configure_pipeline_ba(&ba_in);
      if (!global_bundle_analytic(ba_in, &ba_out, inner_iters) || !ba_out.success) {
        LOG(WARNING) << "  [alternating_ba] outer=" << outer << " step B failed";
        break;
      }
      write_ba_result_back(ba_out, ba_image_index_to_global, point_index_to_track_id, store,
                           poses_R, poses_C, cameras);
      rmse_b = ba_out.rmse_px;
      LOG(INFO) << "  [alternating_ba] outer=" << outer << " step B RMSE=" << rmse_b << " px";
    }

    // ── Convergence check ─────────────────────────────────────────────────
    if (prev_rmse < std::numeric_limits<double>::max()) {
      const double delta = std::abs(prev_rmse - rmse_b) / std::max(prev_rmse, 1e-6);
      if (delta < convergence_tol) {
        LOG(INFO) << "  [alternating_ba] converged at outer=" << outer << " delta_rmse=" << delta
                  << " rmse=" << rmse_b << " px";
        if (rmse_px_out)
          *rmse_px_out = rmse_b;
        return true;
      }
    }
    prev_rmse = rmse_b;
  }

  if (rmse_px_out)
    *rmse_px_out = prev_rmse;

  log_cameras(*cameras, "run_global_ba");
  return any_success;
}

namespace {
using PipelineBAHook = std::function<void(bool global, bool success)>;
thread_local PipelineBAHook* g_pipeline_ba_hook = nullptr;
thread_local std::function<void()>* g_pipeline_before_ba = nullptr;

class PipelineHooks {
public:
  PipelineHooks(const IncrementalSfMOptions& opts, TrackStore* store,
                const std::vector<Eigen::Matrix3d>* R, const std::vector<Eigen::Vector3d>* C,
                const std::vector<bool>* registered)
      : store_(store), R_(R), C_(C), registered_(registered), previous_(g_pipeline_ba_hook),
        previous_seed_(sfm_random_seed()) {
    set_sfm_random_seed(opts.track_mode.random_seed);
    if (!opts.track_mode.pose_snapshot_path.empty()) {
      out_.open(opts.track_mode.pose_snapshot_path);
      if (!out_)
        LOG(ERROR) << "Cannot open pose snapshot file " << opts.track_mode.pose_snapshot_path;
    }
    callback_ = [this](bool global, bool success) {
      if (after_ba)
        after_ba(global, success);
      if (global)
        write("global_ba", -1, success);
    };
    g_pipeline_ba_hook = &callback_;
    previous_before_ = g_pipeline_before_ba;
    g_pipeline_before_ba = &before_ba;
  }
  ~PipelineHooks() {
    g_pipeline_ba_hook = previous_;
    g_pipeline_before_ba = previous_before_;
    set_sfm_random_seed(previous_seed_);
  }
  void write(const char* event, int image = -1, bool success = true) {
    if (!out_.is_open())
      return;
    nlohmann::json j;
    j["event"] = event;
    j["image"] = image;
    j["success"] = success;
    j["elapsed_s"] =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
    j["points"] = store_->num_triangulated_tracks();
    nlohmann::json images = nlohmann::json::array();
    for (size_t i = 0; i < registered_->size(); ++i) {
      if (!(*registered_)[i])
        continue;
      std::vector<double> r;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          r.push_back((*R_)[i](a, b));
      images.push_back({{"image", i},
                        {"R", r},
                        {"C", {(*C_)[i](0), (*C_)[i](1), (*C_)[i](2)}},
                        {"observations", store_->image_tri_count(static_cast<int>(i))}});
    }
    j["registered"] = images.size();
    j["images"] = std::move(images);
    out_ << j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) << "\n";
    out_.flush();
  }
  PipelineBAHook after_ba;
  std::function<void()> before_ba;

private:
  TrackStore* store_;
  const std::vector<Eigen::Matrix3d>* R_;
  const std::vector<Eigen::Vector3d>* C_;
  const std::vector<bool>* registered_;
  PipelineBAHook* previous_;
  std::function<void()>* previous_before_ = nullptr;
  int previous_seed_;
  PipelineBAHook callback_;
  std::ofstream out_;
  std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
};
} // namespace

static bool run_ba_with_outlier_detection_impl(TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                                   std::vector<Eigen::Vector3d>* poses_C,
                                   const std::vector<bool>& registered,
                                   const std::vector<int>& image_to_camera_index,
                                   std::vector<camera::Intrinsics>* cameras, int anchor_image,
                                   int num_registered, const IncrementalSfMOptions& opts,
                                   double* rmse_px_out, int initial_pair_im1_global,
                                   BASnapshotSession* snapshot_session,
                                   cuda::BAOutlierFilter* gpu_filter, bool verify_gpu_filter) {
  std::unique_ptr<PipelineCameraModeScope> standalone_mode;
  if (!g_pipeline_camera_mode && cameras)
    standalone_mode = std::make_unique<PipelineCameraModeScope>(opts, *cameras);
  using Clock = std::chrono::steady_clock;
  BAPhaseTimings timing; // Also reports failed/early-return calls.
  double rmse = 0.0;
  bool ok = false;
  const bool do_reject = (num_registered >= opts.outlier.min_registered_images);
  const int n_fine_rounds = std::max(1, opts.outlier.max_rounds);

  // Sub-phase timing accumulators (profiling).
  // ms_run_global_ba: total time inside run_global_ba (build_input + Ceres + writeback).
  uint64_t ms_run_global_ba = 0, ms_collect_reproj = 0, ms_outlier_reject = 0;
  int n_ba_calls = 0;
  auto add_ms_u = [](uint64_t* acc, const Clock::time_point& a, const Clock::time_point& b) {
    *acc +=
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(b - a).count());
  };

  // Precompute per-image stability for 2-degree track pruning once; reused across all fine rounds.
  std::vector<bool> precomputed_image_stable_2deg;
  if (opts.global_ba.skip_2degree_tracks) {
    const auto t_stability = Clock::now();
    precomputed_image_stable_2deg = compute_image_stability(
        *store, *poses_C, registered, opts.global_ba.skip_2degree_min_angle_score,
        opts.global_ba.skip_2degree_min_stable_obs, opts.global_ba.skip_2degree_stable_ratio);
    timing.stability += BAPhaseTimings::elapsed_ms(t_stability);
    int n_stable = 0;
    for (bool b : precomputed_image_stable_2deg)
      if (b)
        ++n_stable;
    LOG(INFO) << "  [ba_outlier] 2deg-skip: " << n_stable << " / "
              << precomputed_image_stable_2deg.size() << " images stable";
  }
  const std::vector<bool>* p_image_stable_2deg =
      opts.global_ba.skip_2degree_tracks ? &precomputed_image_stable_2deg : nullptr;
  // Candidate timing comes from registered-image counts; late parameters also
  // need information-matrix and holdout support. Reuse across fallback rounds.
  const std::vector<uint32_t> per_cam_masks =
      store ? opts.intrinsics.fix_masks_per_camera(registered, image_to_camera_index,
                                                   static_cast<int>(cameras->size()), *store,
                                                   *cameras, *poses_R, *poses_C)
            : opts.intrinsics.fix_masks_per_camera(registered, image_to_camera_index,
                                                   static_cast<int>(cameras->size()));

  // Grid-NMS BA subset selection: recompute every ba_grid_reselect_every_n calls.
  BARegisteredVisibility selected_visibility;
  bool selected_visibility_available = false;
  if (opts.global_ba.ba_grid_subset && num_registered > 50) {
    static thread_local int ba_grid_call_count = 0;
    ++ba_grid_call_count;
    if ((ba_grid_call_count - 1) % std::max(1, opts.global_ba.ba_grid_reselect_every_n) == 0) {
      using Clock = std::chrono::steady_clock;
      auto t0 = Clock::now();
      select_ba_subset(*store, *poses_C, registered, image_to_camera_index, *cameras,
                       opts.global_ba, store, &selected_visibility);
      selected_visibility_available = true;
      timing.subset += BAPhaseTimings::elapsed_ms(t0);
      LOG(INFO) << "  [ba_grid] reselect done in "
                << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count()
                << " ms";
    }
  }

  // ── Fix C: BA input cache ─────────────────────────────────────────────────────────────────────
  // When the observation graph is unchanged, skip build_ba_input_from_store and update only
  // poses/XYZ in the cached BAInput. After deletions, compact the
  // affected cached observations/points instead of rebuilding the full graph.
  //
  // Cache layout: BAInput + index mappings from the most recent full rebuild.
  // The cache stores TrackStore observation IDs so deleted observations and invalidated tracks
  // can be compacted in-place before the next BA solve.
  struct GlobalBACache {
    BAInput ba_in;
    std::vector<int> ba_image_index_to_global;
    std::vector<int> point_index_to_track_id;
    std::vector<int> observation_id;
    int n_skipped_2deg = 0;
    int n_skipped_grid = 0;
    bool valid = false;
  } gba_cache;

  // Pre-compute initial-pair baseline once (used for the distance prior on every BA round).
  const double gba_init_pair_baseline_m = [&]() -> double {
    if (anchor_image >= 0 && initial_pair_im1_global >= 0 &&
        static_cast<size_t>(anchor_image) < poses_C->size() &&
        static_cast<size_t>(initial_pair_im1_global) < poses_C->size() &&
        registered[static_cast<size_t>(anchor_image)] &&
        registered[static_cast<size_t>(initial_pair_im1_global)])
      return ((*poses_C)[anchor_image] - (*poses_C)[initial_pair_im1_global]).norm();
    return 0.0;
  }();

  // Keep the store-wide count for the retry threshold below.  Cache invalidation must use
  // the number of observations in the current BA input, not this larger store-wide count:
  // the cache only contains a sampled subset of the TrackStore observations.
  const int total_valid_obs_before = store->num_valid_observations();
  int last_rejected_count = 0; // updated after each fine round's outlier rejection

  // Synchronize the changed part of a cached BA graph after outlier rejection. This is
  // O(num_cached_points + num_cached_observations), instead of rebuilding from the full store.
  const auto sync_cached_ba_graph = [&]() -> bool {
    if (!gba_cache.valid || gba_cache.observation_id.size() != gba_cache.ba_in.observations.size())
      return false;

    const size_t n_old_points = gba_cache.point_index_to_track_id.size();
    std::vector<int> old_to_new(n_old_points, -1);
    std::vector<int> new_point_to_track_id;
    std::vector<Eigen::Vector3d> new_points;
    new_point_to_track_id.reserve(n_old_points);
    new_points.reserve(n_old_points);
    for (size_t old_pi = 0; old_pi < n_old_points; ++old_pi) {
      const int tid = gba_cache.point_index_to_track_id[old_pi];
      if (tid < 0 || !store->is_track_valid(tid) || !store->track_has_triangulated_xyz(tid))
        continue;
      float x, y, z;
      store->get_track_xyz(tid, &x, &y, &z);
      old_to_new[old_pi] = static_cast<int>(new_points.size());
      new_point_to_track_id.push_back(tid);
      new_points.emplace_back(static_cast<double>(x), static_cast<double>(y),
                              static_cast<double>(z));
    }

    std::vector<BAObservation> new_observations;
    std::vector<int> new_observation_ids;
    new_observations.reserve(gba_cache.ba_in.observations.size());
    new_observation_ids.reserve(gba_cache.observation_id.size());
    for (size_t oi = 0; oi < gba_cache.ba_in.observations.size(); ++oi) {
      const BAObservation& old_obs = gba_cache.ba_in.observations[oi];
      const int old_pi = old_obs.point_index;
      if (old_pi < 0 || static_cast<size_t>(old_pi) >= old_to_new.size())
        continue;
      const int new_pi = old_to_new[static_cast<size_t>(old_pi)];
      const int obs_id = gba_cache.observation_id[oi];
      if (new_pi < 0 || obs_id < 0 || !store->is_obs_valid(obs_id))
        continue;
      if (store->obs_track_id(obs_id) !=
          gba_cache.point_index_to_track_id[static_cast<size_t>(old_pi)])
        continue;

      const int ba_im = old_obs.image_index;
      if (ba_im < 0 || static_cast<size_t>(ba_im) >= gba_cache.ba_image_index_to_global.size())
        continue;
      Observation current_obs;
      store->get_obs(obs_id, &current_obs);
      if (static_cast<int>(current_obs.image_index) !=
          gba_cache.ba_image_index_to_global[static_cast<size_t>(ba_im)])
        continue;

      BAObservation updated = old_obs;
      updated.point_index = new_pi;
      updated.u = static_cast<double>(current_obs.u);
      updated.v = static_cast<double>(current_obs.v);
      updated.std_sigma_obs_px =
          (current_obs.scale > 1e-6f) ? static_cast<double>(current_obs.scale) : 1.0;
      new_observations.push_back(updated);
      new_observation_ids.push_back(obs_id);
    }
    if (new_point_to_track_id.empty() || new_observations.empty())
      return false;

    gba_cache.point_index_to_track_id.swap(new_point_to_track_id);
    gba_cache.ba_in.points3d.swap(new_points);
    gba_cache.ba_in.observations.swap(new_observations);
    gba_cache.observation_id.swap(new_observation_ids);
    gba_cache.ba_in.fix_point.assign(gba_cache.ba_in.points3d.size(), false);
    return true;
  };

  // run_one_ba: build (or incrementally update) BA input, apply options, run Ceres, write back.
  // force_rebuild=true must be used whenever the observation set may have changed significantly
  // (angle-rejection fallbacks, Tikhonov recovery paths — called with !ok after BA failure).
  const auto run_one_ba = [&](BASolverOverrides ov, bool force_rebuild = false) -> bool {
    auto t_ba = Clock::now();
    ++n_ba_calls;
    timing.ba_calls = n_ba_calls;
    const auto t_input = Clock::now();

    // Decide rebuild vs. incremental-update.
    const int cache_obs_before =
        gba_cache.valid ? static_cast<int>(gba_cache.ba_in.observations.size()) : 0;
    const float rej_rate = (cache_obs_before > 0) ? static_cast<float>(last_rejected_count) /
                                                        static_cast<float>(cache_obs_before)
                                                  : 1.0f;
    bool do_rebuild = force_rebuild || !gba_cache.valid;
    if (!do_rebuild && last_rejected_count > 0) {
      // Prefer compacting the cached graph. If the cache cannot be synchronized safely,
      // fall back to a full rebuild for this round.
      do_rebuild = !sync_cached_ba_graph();
      last_rejected_count = 0;
    }

    if (do_rebuild) {
      const auto t_build0 = Clock::now();
      gba_cache.ba_in = BAInput{};
      gba_cache.ba_in.cameras = *cameras;
      gba_cache.ba_image_index_to_global.clear();
      gba_cache.point_index_to_track_id.clear();
      gba_cache.observation_id.clear();
      gba_cache.n_skipped_2deg = 0;
      gba_cache.n_skipped_grid = 0;
      if (!build_ba_input_from_store(
              *store, *poses_R, *poses_C, registered, image_to_camera_index, *cameras, nullptr,
              &gba_cache.ba_image_index_to_global, &gba_cache.ba_in,
              &gba_cache.point_index_to_track_id, p_image_stable_2deg,
              opts.global_ba.skip_2degree_min_angle_score,
              opts.global_ba.max_observations_per_track, &gba_cache.n_skipped_2deg,
              &gba_cache.n_skipped_grid, &gba_cache.observation_id,
              selected_visibility_available ? &selected_visibility : nullptr)) {
        CHECK(false) << "Failed to build BA input from store";
        return false;
      }
      // Rejected observations can change visibility before a later fine round.
      selected_visibility_available = false;
      selected_visibility = BARegisteredVisibility{};
      gba_cache.valid = true;
      last_rejected_count = 0;
      const int ms_build = static_cast<int>(
          std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_build0).count());
      LOG(INFO) << "run_global_ba(rebuild): " << gba_cache.ba_in.poses_R.size() << " images, "
                << gba_cache.ba_in.points3d.size() << " points (" << gba_cache.n_skipped_2deg
                << " 2deg-skip, " << gba_cache.n_skipped_grid << " grid-skip), "
                << gba_cache.ba_in.observations.size() << " obs  build=" << ms_build
                << "ms  rej_rate=" << (rej_rate * 100.0f) << "%";
    } else {
      // Incremental update: re-read poses and XYZ from current state.
      // The observation list was synchronized above when the previous round rejected data.
      for (size_t bi = 0; bi < gba_cache.ba_image_index_to_global.size(); ++bi) {
        const int g = gba_cache.ba_image_index_to_global[bi];
        if (g >= 0 && g < static_cast<int>(poses_R->size())) {
          gba_cache.ba_in.poses_R[bi] = (*poses_R)[static_cast<size_t>(g)];
          gba_cache.ba_in.poses_C[bi] = (*poses_C)[static_cast<size_t>(g)];
        }
      }
      for (size_t pi = 0; pi < gba_cache.point_index_to_track_id.size(); ++pi) {
        const int tid = gba_cache.point_index_to_track_id[pi];
        if (store->is_track_valid(tid) && store->track_has_triangulated_xyz(tid)) {
          float x, y, z;
          store->get_track_xyz(tid, &x, &y, &z);
          gba_cache.ba_in.points3d[pi] = Eigen::Vector3d(x, y, z);
        }
      }
      gba_cache.ba_in.cameras = *cameras; // pick up any intrinsics updates from prior rounds
      LOG(INFO) << "run_global_ba(cached): reused " << gba_cache.ba_in.poses_R.size() << " images, "
                << gba_cache.ba_in.points3d.size() << " points, "
                << gba_cache.ba_in.observations.size() << " obs  (rej_rate=" << (rej_rate * 100.0f)
                << "%, skipped rebuild)";
    }

    if (do_rebuild)
      timing.input_build += BAPhaseTimings::elapsed_ms(t_input);
    else
      timing.input_cache += BAPhaseTimings::elapsed_ms(t_input);

    // Apply solver overrides.
    BAInput& ba = gba_cache.ba_in;
    ba.solver_gradient_tolerance = ov.gradient_tolerance;
    ba.solver_function_tolerance = ov.function_tolerance;
    ba.solver_parameter_tolerance = ov.parameter_tolerance;
    ba.solver_dense_schur_max_variable_cams = ov.dense_schur_max_variable_cams;
    if (ov.max_num_iterations > 0)
      ba.solver_max_num_iterations = ov.max_num_iterations;
    if (ov.huber_loss_delta > 0.0)
      ba.huber_loss_delta = ov.huber_loss_delta;
    ba.tikhonov_lambda = ov.tikhonov_lambda;
    if (ov.num_threads > 0)
      ba.num_threads = ov.num_threads;

    // Build per-camera intrinsics fix flags.
    {
      ba.fix_intrinsics_flags.assign(ba.cameras.size(), 0u);
      if (!opts.global_ba.optimize_intrinsics) {
        ba.fix_intrinsics_flags.assign(ba.cameras.size(),
                                       static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
      } else {
        for (size_t c = 0; c < ba.cameras.size(); ++c)
          ba.fix_intrinsics_flags[c] = per_cam_masks[c];
      }
      bool any_variable = false;
      for (const uint32_t f : ba.fix_intrinsics_flags)
        if (f != static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll)) {
          any_variable = true;
          break;
        }
      ba.optimize_intrinsics = any_variable;
      ba.focal_prior_weight = opts.intrinsics.focal_prior_weight;
    }

    // Fix the coordinate-system anchor.
    int anchor_ba_idx = 0;
    {
      if (anchor_image >= 0) {
        for (size_t bi = 0; bi < gba_cache.ba_image_index_to_global.size(); ++bi) {
          if (gba_cache.ba_image_index_to_global[bi] == anchor_image) {
            anchor_ba_idx = static_cast<int>(bi);
            break;
          }
        }
      }
      ba.fix_pose[static_cast<size_t>(anchor_ba_idx)] = true;
    }

    // Initial-pair distance prior (soft scale anchor).
    ba.camera_distance_priors.clear();
    if (initial_pair_im1_global >= 0 &&
        gba_init_pair_baseline_m > kInitialPairDistancePriorMinBaselineM) {
      int ba_im1 = -1;
      for (size_t bi = 0; bi < gba_cache.ba_image_index_to_global.size(); ++bi) {
        if (gba_cache.ba_image_index_to_global[bi] == initial_pair_im1_global) {
          ba_im1 = static_cast<int>(bi);
          break;
        }
      }
      if (ba_im1 >= 0 && ba_im1 != anchor_ba_idx) {
        BACameraDistancePrior pr;
        pr.image_index_a = anchor_ba_idx;
        pr.image_index_b = ba_im1;
        pr.distance_m = gba_init_pair_baseline_m;
        pr.weight = kInitialPairDistancePriorWeight;
        ba.camera_distance_priors.push_back(pr);
      }
    }

    const int effective_max_iter = (ba.solver_max_num_iterations > 0)
                                       ? ba.solver_max_num_iterations
                                       : opts.global_ba.max_iterations;
    LOG(INFO) << "run_global_ba: " << ba.poses_R.size() << " images, " << ba.points3d.size()
              << " points (" << gba_cache.n_skipped_2deg << " 2deg-skip, "
              << gba_cache.n_skipped_grid << " grid-skip), " << ba.observations.size()
              << " obs, max_iter=" << effective_max_iter << "  anchor_ba_idx=" << anchor_ba_idx;
    const bool capture_ba_snapshot = snapshot_session && snapshot_session->enabled() &&
                                     (snapshot_session->max_cases <= 0 ||
                                      snapshot_session->next_case < snapshot_session->max_cases);
    configure_pipeline_ba(&ba, &ov);
    // `ba` is overwritten with the solution below, so the problem must be copied first.
    BAProblem snapshot_problem;
    if (capture_ba_snapshot)
      snapshot_problem = make_ba_problem(ba);
    const auto t_ceres0 = Clock::now();
    BAResult ba_out;
    if (auto* history = fisheye_support_history())
      history->before_solve(*store, ba, gba_cache.ba_image_index_to_global, true);
    const bool step_ok = global_bundle_analytic(ba, &ba_out, opts.global_ba.max_iterations);
    // Includes graph conversion, transfers and solver work; not GPU-kernel-only time.
    timing.solve_call += BAPhaseTimings::elapsed_ms(t_ceres0);
    const int ms_ceres = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_ceres0).count());
    LOG(INFO) << "run_global_ba: RMSE=" << ba_out.rmse_px << " px  ceres=" << ms_ceres << "ms";

    // The solver retries camera-aware BA without unprojectable observations. Only delete
    // observations that are also unprojectable in the state retained by this pipeline:
    // the restored input after failure, or the accepted solution after a successful retry.
    const std::vector<int>& reported_invalid =
        step_ok ? ba_out.excluded_observation_indices : ba_out.invalid_observation_indices;
    if (!reported_invalid.empty()) {
      BAInput accepted;
      const BAInput* retained = &ba;
      if (step_ok) {
        accepted.poses_R = ba_out.poses_R;
        accepted.poses_C = ba_out.poses_C;
        accepted.points3d = ba_out.points3d;
        accepted.cameras = ba_out.cameras.empty() ? ba.cameras : ba_out.cameras;
        accepted.image_camera_index = ba.image_camera_index;
        accepted.observations = ba.observations;
        retained = &accepted;
      }
      int removed_invalid = 0;
      for (const int ba_obs_index : reported_invalid) {
        if (ba_obs_index < 0 ||
            static_cast<size_t>(ba_obs_index) >= gba_cache.observation_id.size())
          continue;
        const int obs_id = gba_cache.observation_id[static_cast<size_t>(ba_obs_index)];
        if (obs_id < 0 || !store->is_obs_valid(obs_id))
          continue;
        if (ba_observation_projectable(*retained, ba_obs_index))
          continue;
        store->mark_observation_deleted(obs_id);
        ++removed_invalid;
      }
      if (removed_invalid > 0) {
        last_rejected_count += removed_invalid;
        LOG(WARNING) << "run_global_ba: removed " << removed_invalid
                     << " invalid pixel-domain observations reported by BA";
      }
    }

    if (step_ok) {
      const auto t_writeback = Clock::now();
      // Update cache in-place from Ceres results (fast: avoids re-reading from store next round).
      for (size_t bi = 0; bi < ba_out.poses_R.size() && bi < ba.poses_R.size(); ++bi) {
        ba.poses_R[bi] = ba_out.poses_R[bi];
        ba.poses_C[bi] = ba_out.poses_C[bi];
      }
      for (size_t pi = 0; pi < ba_out.points3d.size() && pi < ba.points3d.size(); ++pi)
        ba.points3d[pi] = ba_out.points3d[pi];
      if (!ba_out.cameras.empty())
        ba.cameras = ba_out.cameras;
      // Write results back to the external state (store XYZ, poses_R/C, cameras).
      write_ba_result_back(ba_out, gba_cache.ba_image_index_to_global,
                           gba_cache.point_index_to_track_id, store, poses_R, poses_C, cameras);
      if (auto* history = fisheye_support_history())
        history->after_solve(*store, ba, gba_cache.ba_image_index_to_global, true);
      timing.writeback += BAPhaseTimings::elapsed_ms(t_writeback);
      log_cameras(*cameras, "run_global_ba");
      rmse = ba_out.rmse_px;
    }
    if (capture_ba_snapshot && (step_ok || opts.global_ba.ba_snapshot_capture_failures)) {
      BASnapshotMetadata snapshot_metadata;
      snapshot_metadata.problem_kind = "global";
      snapshot_metadata.pipeline_stage = "incremental_global_ba";
      snapshot_metadata.sfm_iteration = num_registered;
      snapshot_metadata.registered_images = num_registered;
      snapshot_metadata.reference_is_ceres = true;
      snapshot_metadata.tags["backend"] = "ceres";
      snapshot_metadata.tags["solve_call_in_outlier_pass"] = std::to_string(n_ba_calls);
      snapshot_metadata.tags["force_rebuild"] = force_rebuild ? "true" : "false";
      snapshot_metadata.tags["snapshot_tag"] = opts.global_ba.ba_snapshot_tag;
      if (!step_ok)
        snapshot_metadata.tags["solve"] = "failed";
      const auto snapshot_directory = snapshot_session->allocate(&snapshot_metadata);
      if (!snapshot_directory.empty() &&
          !write_ba_snapshot(snapshot_directory, snapshot_problem, step_ok ? &ba_out : nullptr,
                             snapshot_metadata))
        LOG(WARNING) << "run_global_ba: failed to write BA snapshot "
                     << snapshot_directory.string();
    }

    add_ms_u(&ms_run_global_ba, t_ba, Clock::now());
    VLOG(1) << "[PERF] ba_outlier: "
            << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_ba).count()
            << "ms  RMSE=" << rmse << " px";
    return step_ok;
  };

  // Collect reproj errors once; returns errors AND sets huber delta on ov.
  // Result is reused for both Huber-delta (next round) and MAD threshold (current round).
  std::vector<double> statistics_scratch;
  ReprojectionEvaluationCache reprojection_cache;
#ifdef HAVE_CUDA
  bool gpu_projection_ready = false;
  std::vector<cuda::BAFilterImage> filter_images;
  std::vector<cuda::BAFilterDeletion> gpu_deletions, cpu_deletions;
  const auto apply_filter = [&](const char* stage, bool gpu_ok, bool depth,
                                const auto& cpu_filter) {
    if (gpu_projection_ready && !gpu_ok)
      LOG(WARNING) << "[gpu_ba_filter] " << stage << " failed; using CPU";
    return apply_scene_filter(*store, registered, stage, gpu_ok, verify_gpu_filter, depth,
                              &gpu_deletions, &cpu_deletions, cpu_filter);
  };
#else
  (void)gpu_filter;
  (void)verify_gpu_filter;
#endif
  const auto collect_and_set_huber = [&](BASolverOverrides* ov,
                                         ReprojectionErrorStatistics* stats_out = nullptr,
                                         ReprojectionEvaluationCache* cache_out = nullptr) {
    ReprojectionErrorStatistics stats;
    bool use_cpu = true;
#ifdef HAVE_CUDA
    cuda::BAFilterStatistics gpu_stats;
    gpu_projection_ready = false;
    const bool scene_needs_cpu_depth =
        cameras && std::any_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
          return K.is_fisheye() || K.is_equirectangular();
        });
    if (gpu_filter && num_registered >= 100 && !scene_needs_cpu_depth) {
      const auto t0 = Clock::now();
      gpu_projection_ready =
          project_scene_on_gpu(*gpu_filter, *store, *poses_R, *poses_C, registered,
                               image_to_camera_index, *cameras, &filter_images, &gpu_stats);
      timing.collect += BAPhaseTimings::elapsed_ms(t0);
      add_ms_u(&ms_collect_reproj, t0, Clock::now());
      if (!gpu_projection_ready) {
        LOG(WARNING) << "[gpu_ba_filter] projection or statistics failed; using CPU";
      } else if (!verify_gpu_filter) {
        stats.count = gpu_stats.count;
        stats.median = gpu_stats.median;
        stats.mad = gpu_stats.mad;
        use_cpu = false;
      }
    }
#endif
    if (use_cpu) {
      const auto t0 = Clock::now();
      const auto errs = collect_reproj_errors(*store, *poses_R, *poses_C, registered, *cameras,
                                              image_to_camera_index, cache_out);
      timing.collect += BAPhaseTimings::elapsed_ms(t0);
      add_ms_u(&ms_collect_reproj, t0, Clock::now());
      const auto t_statistics = Clock::now();
      stats = compute_reproj_error_statistics(errs, &statistics_scratch);
      timing.statistics += BAPhaseTimings::elapsed_ms(t_statistics);
    }
#ifdef HAVE_CUDA
    if (gpu_projection_ready && verify_gpu_filter) {
      LOG(INFO) << "[gpu_ba_filter] verify statistics count_match="
                << (stats.count == gpu_stats.count)
                << " median_delta=" << (gpu_stats.median - stats.median)
                << " mad_delta=" << (gpu_stats.mad - stats.mad);
    }
#endif
    if (stats_out)
      *stats_out = stats;
    if (stats.count > 0) {
      const double sigma = 1.4826 * stats.mad;
      const double delta = std::max(opts.outlier.huber_delta_lo_px,
                                    std::min(opts.outlier.huber_delta_hi_px, 1.345 * sigma));
      ov->huber_loss_delta = std::max(delta, 4.0);
      LOG(INFO) << "  [ba_outlier] Huber \xce\xb4=" << ov->huber_loss_delta << " px";
    } else {
      ov->huber_loss_delta = 4.0;
    }
  };

  // No outlier pass: single BA (Huber δ from residuals when possible).
  if (!do_reject) {
    BASolverOverrides ov = opts.global_ba.solver_overrides;
    collect_and_set_huber(&ov);
    ok = run_one_ba(ov);
    if (rmse_px_out)
      *rmse_px_out = rmse;
    return ok;
  }

  // ── Fine BA + MAD reproj + angle rejection ────────────────────────────────────────────────────
  // Collect errors once before round 0 to seed Huber delta; thereafter reuse the post-BA errors
  // from the previous round (which also compute MAD threshold for outlier rejection).
  // const bool intermediate_loose_enabled =
  //     opts.global_ba.intermediate_loose_after_images > 0 &&
  //     num_registered >= opts.global_ba.intermediate_loose_after_images &&
  //     opts.global_ba.intermediate_function_tolerance > 0.0;
  const bool intermediate_loose_enabled = false;

  // Pre-round Huber delta seed.
  BASolverOverrides ov_seed = opts.global_ba.solver_overrides;
  collect_and_set_huber(&ov_seed);
  double next_huber_delta = ov_seed.huber_loss_delta;

  for (int r = 0; r < n_fine_rounds; ++r) {
    BASolverOverrides ov = opts.global_ba.solver_overrides;
    ov.huber_loss_delta = next_huber_delta;
    const BASolverOverrides& g = opts.global_ba.solver_overrides;
    if (ov.function_tolerance == 0.0)
      ov.function_tolerance = (g.function_tolerance > 0.0) ? g.function_tolerance : 1e-6;
    if (ov.gradient_tolerance == 0.0)
      ov.gradient_tolerance = (g.gradient_tolerance > 0.0) ? g.gradient_tolerance : 1e-8;
    if (ov.parameter_tolerance == 0.0 && g.parameter_tolerance > 0.0)
      ov.parameter_tolerance = g.parameter_tolerance;
    if (ov.max_num_iterations == 0)
      ov.max_num_iterations = opts.global_ba.max_iterations;
    // Intermediate rounds (r>0): pose already established, just re-converge after outlier removal.
    // Apply loose tolerances to exit quickly; only when intrinsics are mature enough.
    if (r > 0 && intermediate_loose_enabled) {
      ov.function_tolerance =
          std::max(ov.function_tolerance, opts.global_ba.intermediate_function_tolerance);
      if (opts.global_ba.intermediate_max_iterations > 0)
        ov.max_num_iterations =
            std::min(ov.max_num_iterations, opts.global_ba.intermediate_max_iterations);
    }
    ok = run_one_ba(ov);
    if (!ok) {
      double min_deg_angle = 1.5;
      int rejected = reject_outliers_angle_multiview(store, *poses_R, *poses_C, registered,
                                                     min_deg_angle, opts.outlier.max_angle_deg);
      LOG(INFO) << "  [ba_outlier] fine round " << r << ": BA failed; angle-rejected " << rejected
                << " obs with angle < " << min_deg_angle << " deg";
      // Fallback after outlier rejection: observation set changed, force BA input rebuild.
      ok = run_one_ba(ov, true);
      if (!ok) {
        min_deg_angle = 2.0;
        rejected = reject_outliers_angle_multiview(store, *poses_R, *poses_C, registered,
                                                   min_deg_angle, opts.outlier.max_angle_deg);
        LOG(INFO) << "  [ba_outlier] fine round " << r << ": BA failed; angle-rejected " << rejected
                  << " obs with angle < " << min_deg_angle << " deg";
        // Second angle-rejection fallback: force rebuild again.
        ok = run_one_ba(ov, true);
        if (!ok) {
          // Alternating BA: fallback when joint solver fails (degenerate geometry / near-collinear
          // cameras). Alternate between fixing 3D points (optimize poses+intrinsics) and fixing
          // poses+intrinsics (optimize 3D points) until convergence.
          LOG(INFO) << "  [ba_outlier] fine round " << r
                    << ": joint BA failed; trying alternating BA fallback";
          ok = run_alternating_ba(store, poses_R, poses_C, registered, image_to_camera_index,
                                  cameras, anchor_image, opts.global_ba.optimize_intrinsics,
                                  &per_cam_masks, opts.intrinsics.focal_prior_weight, &rmse,
                                  /*max_outer_iters=*/5, /*inner_iters=*/100,
                                  /*convergence_tol=*/1e-3,
                                  opts.global_ba.solver_overrides.num_threads);
          if (ok) {
            LOG(INFO) << "  [ba_outlier] fine round " << r
                      << ": alternating BA succeeded, RMSE=" << rmse << " px";
            if (rmse_px_out)
              *rmse_px_out = rmse;
          } else {
            LOG(WARNING) << "  [ba_outlier] fine round " << r << ": alternating BA also failed";
          }
        }
        if (!ok) {
          LOG(WARNING) << "  [ba_outlier] fine round " << r
                       << ": BA failed even after angle-based outlier rejection";
          // Diagnose track structure to understand JtJ degeneracy
          diagnose_track_structure(*store, registered, image_to_camera_index);
          // Step 3: Tikhonov λ=1e-4
          BASolverOverrides ov3 = ov;
          ov3.tikhonov_lambda = 1e-4;
          LOG(INFO) << "  [ba_recovery] step 3/4: tikhonov lambda=1e-4";
          auto t_step3_0 = Clock::now();
          // Tikhonov recovery: forced rebuild (stale cached observations from prior failures).
          ok = run_one_ba(ov3, true);
          auto t_step3_1 = Clock::now();
          const double ms_step3 =
              std::chrono::duration<double, std::milli>(t_step3_1 - t_step3_0).count();
          VLOG(1) << "[PERF] ba_recovery_step3: " << ms_step3 << "ms";
          if (ok) {
            LOG(INFO) << "  [ba_recovery] recovered at step 3 using tikhonov lambda=1e-4"
                      << ", RMSE=" << rmse << " px";
          } else {
            LOG(WARNING) << "  [ba_recovery] step 3 failed (tikhonov lambda=1e-4)";
            // Step 4: Tikhonov λ=1e-2
            BASolverOverrides ov4 = ov;
            ov4.tikhonov_lambda = 1e-2;
            LOG(INFO) << "  [ba_recovery] step 4/4: tikhonov lambda=1e-2";
            auto t_step4_0 = Clock::now();
            // Tikhonov recovery: forced rebuild (stale cached observations from prior failures).
            ok = run_one_ba(ov4, true);
            auto t_step4_1 = Clock::now();
            const double ms_step4 =
                std::chrono::duration<double, std::milli>(t_step4_1 - t_step4_0).count();
            VLOG(1) << "[PERF] ba_recovery_step4: " << ms_step4 << "ms";
            if (ok) {
              LOG(INFO) << "  [ba_recovery] recovered at step 4 using tikhonov lambda=1e-2"
                        << ", RMSE=" << rmse << " px";
            } else {
              LOG(WARNING) << "  [ba_recovery] step 4 failed (tikhonov lambda=1e-2)";
              LOG(ERROR) << "  [ba_recovery] all recovery steps failed"
                         << " (num_registered=" << num_registered
                         << ", n_pts=" << store->num_tracks()
                         << ", n_obs=" << store->num_observations() << ")";
              return false;
            }
          }
        }
      }
    }

    // Single post-BA collect: errors used for both MAD threshold and next-round Huber delta.
    BASolverOverrides ov_next = opts.global_ba.solver_overrides;
    ReprojectionErrorStatistics error_stats;
    collect_and_set_huber(&ov_next, &error_stats, &reprojection_cache);
    next_huber_delta = ov_next.huber_loss_delta;

    const auto t_mad = Clock::now();
    const double sigma_hat = 1.4826 * error_stats.mad;
    const double thr = error_stats.count > 0
                           ? std::max(opts.outlier.threshold_px,
                                      error_stats.median + opts.outlier.mad_k * sigma_hat)
                           : opts.outlier.threshold_px;
    const double outlier_threshold = std::max(thr, 4.0);
    timing.statistics += BAPhaseTimings::elapsed_ms(t_mad);

    auto t_rej = Clock::now();
    int rejected = 0;
    auto t_r0 = Clock::now();
    const auto cpu_reproject = [&]() {
      return reject_outliers_multiview(store, *poses_R, *poses_C, registered, *cameras,
                                       image_to_camera_index, outlier_threshold,
                                       &reprojection_cache);
    };
#ifdef HAVE_CUDA
    rejected += apply_filter("reprojection",
                             gpu_projection_ready &&
                                 gpu_filter->reprojection(outlier_threshold, &gpu_deletions),
                             false, cpu_reproject);
#else
    rejected += cpu_reproject();
#endif
    auto t_r1 = Clock::now();
    const auto cpu_angle = [&]() {
      return reject_outliers_angle_multiview(store, *poses_R, *poses_C, registered,
                                             opts.outlier.min_angle_deg,
                                             opts.outlier.max_angle_deg);
    };
#ifdef HAVE_CUDA
    if (opts.outlier.min_angle_deg > 0) {
      constexpr double radians_per_degree = 3.141592653589793 / 180.0;
      rejected += apply_filter(
          "angle",
          gpu_projection_ready &&
              gpu_filter->angle(*store, std::cos(opts.outlier.min_angle_deg * radians_per_degree),
                                std::cos(opts.outlier.max_angle_deg * radians_per_degree),
                                &gpu_deletions),
          false, cpu_angle);
    }
#else
    rejected += cpu_angle();
#endif
    auto t_r2 = Clock::now();
    const auto cpu_depth = [&]() {
      return reject_outliers_depth(store, *poses_R, *poses_C, registered,
                                   opts.outlier.max_depth_factor, cameras, &image_to_camera_index);
    };
#ifdef HAVE_CUDA
    rejected +=
        apply_filter("depth",
                     gpu_projection_ready &&
                         gpu_filter->depth(*store, opts.outlier.max_depth_factor, &gpu_deletions),
                     true, cpu_depth);
#else
    rejected += cpu_depth();
#endif
    auto t_r3 = Clock::now();
    timing.reject_reproj += std::chrono::duration<double, std::milli>(t_r1 - t_r0).count();
    timing.reject_angle += std::chrono::duration<double, std::milli>(t_r2 - t_r1).count();
    timing.reject_depth += std::chrono::duration<double, std::milli>(t_r3 - t_r2).count();
    add_ms_u(&ms_outlier_reject, t_rej, Clock::now());
    const int ms_multiview = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(t_r1 - t_r0).count());
    const int ms_angle = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(t_r2 - t_r1).count());
    const int ms_depth = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(t_r3 - t_r2).count());

    LOG(INFO) << "  [ba_outlier] fine round " << r << ": MAD reproj_thr=" << thr
              << " px  rejected=" << rejected << "  [diag] collect=" << ms_collect_reproj << "ms"
              << " multiview=" << ms_multiview << "ms"
              << " angle=" << ms_angle << "ms"
              << " depth=" << ms_depth << "ms";
    // Fix B: dynamic threshold scales with scene size (0.02% of total obs).
    // 476 imgs (399K obs): max(100, 80) = 100 → unchanged.
    // 3000 imgs (10.5M obs): max(100, 2100) = 2100 → ~2-3 fewer rounds per global BA call.
    last_rejected_count = rejected;
    const int dynamic_min_for_retry =
        std::max(opts.outlier.min_for_retry, static_cast<int>(total_valid_obs_before * 0.0002));
    if (rejected < std::max(1, dynamic_min_for_retry))
      break;
  }
  if (rmse_px_out)
    *rmse_px_out = rmse;

  // Fixed-pose solve for skipped tracks (after main BA converges).
  if (ok && opts.global_ba.ba_fixed_pose_optimize_skipped &&
      (opts.global_ba.ba_grid_subset || opts.global_ba.skip_2degree_tracks)) {
    const auto t_skipped = Clock::now();
    double skip_rmse = 0.0;
    retri_skipped_tracks_fixed_pose(store, *poses_R, *poses_C, registered, image_to_camera_index,
                                    *cameras, opts.global_ba.ba_fixed_pose_max_iterations,
                                    &skip_rmse, opts.global_ba.solver_overrides.num_threads,
                                    snapshot_session);
    timing.skipped += BAPhaseTimings::elapsed_ms(t_skipped);
  }

  // ms_run_global_ba covers: build_ba_input + Ceres solve + write_ba_result_back.
  const uint64_t ms_total = ms_run_global_ba + ms_collect_reproj + ms_outlier_reject;
  const auto pct_u = [&](uint64_t ms) -> double {
    return ms_total > 0 ? 100.0 * static_cast<double>(ms) / static_cast<double>(ms_total) : 0.0;
  };
  LOG(INFO) << "[ba_outlier][timing] run_global_ba=" << ms_run_global_ba << "ms("
            << static_cast<int>(pct_u(ms_run_global_ba))
            << "%) collect_reproj=" << ms_collect_reproj << "ms("
            << static_cast<int>(pct_u(ms_collect_reproj))
            << "%) outlier_reject=" << ms_outlier_reject << "ms("
            << static_cast<int>(pct_u(ms_outlier_reject)) << "%)  (ba_calls=" << n_ba_calls
            << ", total=" << ms_total << "ms)";

  return ok;
}

bool run_ba_with_outlier_detection(TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                                   std::vector<Eigen::Vector3d>* poses_C,
                                   const std::vector<bool>& registered,
                                   const std::vector<int>& image_to_camera_index,
                                   std::vector<camera::Intrinsics>* cameras, int anchor_image,
                                   int num_registered, const IncrementalSfMOptions& opts,
                                   double* rmse_px_out, int initial_pair_im1_global,
                                   BASnapshotSession* snapshot_session,
                                   cuda::BAOutlierFilter* gpu_filter, bool verify_gpu_filter) {
  if (g_pipeline_before_ba && *g_pipeline_before_ba)
    (*g_pipeline_before_ba)();
  const bool ok = run_ba_with_outlier_detection_impl(store, poses_R, poses_C, registered, image_to_camera_index, cameras, anchor_image, num_registered, opts, rmse_px_out, initial_pair_im1_global, snapshot_session, gpu_filter, verify_gpu_filter);
  if (auto* history = fisheye_support_history())
    history->finish_global(*store, registered);
  if (g_pipeline_ba_hook)
    (*g_pipeline_ba_hook)(true, ok);
  return ok;
}

bool run_ba_with_outlier_detection(TrackStore* store, std::vector<Eigen::Matrix3d>* poses_R,
                                   std::vector<Eigen::Vector3d>* poses_C,
                                   const std::vector<bool>& registered,
                                   const std::vector<int>& image_to_camera_index,
                                   std::vector<camera::Intrinsics>* cameras, int anchor_image,
                                   int num_registered, const IncrementalSfMOptions& opts,
                                   double* rmse_px_out, int initial_pair_im1_global) {
  return run_ba_with_outlier_detection(store, poses_R, poses_C, registered, image_to_camera_index,
                                       cameras, anchor_image, num_registered, opts, rmse_px_out,
                                       initial_pair_im1_global, nullptr, nullptr, false);
}

namespace {
bool run_fixed_initial_pair(
    TrackStore* store, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& image_to_camera_index, const IncrementalSfMOptions& opts,
    uint32_t* initial_im0_out, uint32_t* initial_im1_out,
    std::vector<Eigen::Matrix3d>* poses_R_out, std::vector<Eigen::Vector3d>* poses_C_out,
    std::vector<bool>* registered_out, BASnapshotSession* snapshot_session,
    std::vector<camera::Intrinsics>* cameras_in_out) {
  const auto& mode = opts.track_mode;
  const int im0 = mode.initial_image0;
  const int im1 = mode.initial_image1;
  if (!store || im0 < 0 || im1 < 0 || im0 == im1 || im0 >= store->num_images() ||
      im1 >= store->num_images()) {
    LOG(ERROR) << "Invalid specified initial pair (" << im0 << ", " << im1 << ")";
    return false;
  }
  for (double median : build_init_median_angle_schedule(opts.init.min_median_angle_deg)) {
    auto trial = try_initial_pair_candidate(
        *store, im0, im1, cameras, image_to_camera_index, opts.init.min_tracks_for_intital_pair,
        opts.init.min_num_inliers, opts.init.max_forward_motion, 10.0, 4.0,
        opts.init.min_angle_deg, 120.0, median, snapshot_session,
        mode.has_initial_poses ? &mode.initial_poses : nullptr);
    if (trial.success)
      return commit_initial_pair_trial(store, im0, im1, trial, median, image_to_camera_index,
                                       initial_im0_out, initial_im1_out, poses_R_out, poses_C_out,
                                       registered_out, cameras_in_out);
  }
  LOG(ERROR) << "Specified initial pair (" << im0 << ", " << im1
             << ") failed; no other pair will be tried";
  return false;
}

} // namespace

// Temporarily triangulate tracks that the candidate image sees but that still
// lack a 3D point. The caller rolls the new points back after the retry PnP.
static int temporarily_triangulate_candidate_tracks(
    TrackStore* store, int image, const Eigen::Matrix3d& R_new, const Eigen::Vector3d& C_new,
    const std::vector<Eigen::Matrix3d>& poses_R, const std::vector<Eigen::Vector3d>& poses_C,
    const std::vector<bool>& registered, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& image_to_camera_index, double min_angle_deg, double commit_reproj_px,
    std::vector<int>* added_tracks) {
  if (!store || !added_tracks || image < 0 || image >= store->num_images())
    return 0;
  added_tracks->clear();
  const int n_images = store->num_images();
  if (static_cast<int>(registered.size()) != n_images ||
      static_cast<int>(poses_R.size()) < n_images || static_cast<int>(poses_C.size()) < n_images ||
      static_cast<int>(image_to_camera_index.size()) != n_images)
    return 0;
  const int cand_cam = image_to_camera_index[static_cast<size_t>(image)];
  if (cand_cam < 0 || cand_cam >= static_cast<int>(cameras.size()))
    return 0;
  for (int oid : store->image_all_obs_ids_view(image)) {
    if (!store->is_obs_valid(oid))
      continue;
    const int tid = store->obs_track_id(oid);
    if (!store->is_track_valid(tid) || store->track_has_triangulated_xyz(tid))
      continue;

    std::vector<Eigen::Matrix3d> R_list;
    std::vector<Eigen::Vector3d> C_list;
    std::vector<Eigen::Vector2d> rays_n;
    std::vector<double> u_px, v_px;
    std::vector<camera::Intrinsics> K_list;
    int candidate_slot = -1;
    for (int other : store->track_all_obs_ids_view(tid)) {
      if (!store->is_obs_valid(other))
        continue;
      const int im = static_cast<int>(store->obs_image_index(other));
      if (im < 0 || im >= n_images)
        continue;
      const bool is_candidate = im == image;
      if (!is_candidate && !registered[static_cast<size_t>(im)])
        continue;
      const int cam = image_to_camera_index[static_cast<size_t>(im)];
      if (cam < 0 || cam >= static_cast<int>(cameras.size()))
        continue;
      const camera::Intrinsics& K = cameras[static_cast<size_t>(cam)];
      const double u = static_cast<double>(store->obs_u(other));
      const double v = static_cast<double>(store->obs_v(other));
      Eigen::Vector2d ray;
      if (!camera::pixel_to_virtual_pinhole(K, Eigen::Vector2d(u, v), &ray))
        continue;
      if (is_candidate)
        candidate_slot = static_cast<int>(R_list.size());
      R_list.push_back(is_candidate ? R_new : poses_R[static_cast<size_t>(im)]);
      C_list.push_back(is_candidate ? C_new : poses_C[static_cast<size_t>(im)]);
      rays_n.push_back(ray);
      u_px.push_back(u);
      v_px.push_back(v);
      K_list.push_back(K);
    }
    if (candidate_slot < 0 || R_list.size() < 2)
      continue;

    RobustTriangulationOptions tri_opt;
    tri_opt.min_inlier_views = 2;
    tri_opt.min_tri_angle_deg = min_angle_deg;
    tri_opt.ransac_inlier_px = commit_reproj_px;
    RobustTriangulationResult tri;
    if (!robust_triangulate_point_multiview(R_list, C_list, rays_n, K_list, u_px, v_px, tri_opt,
                                            &tri) ||
        !tri.success)
      continue;
    if (candidate_slot >= static_cast<int>(tri.inlier_mask.size()) ||
        !tri.inlier_mask[static_cast<size_t>(candidate_slot)])
      continue;
    store->set_track_xyz(tid, static_cast<float>(tri.X.x()), static_cast<float>(tri.X.y()),
                         static_cast<float>(tri.X.z()));
    added_tracks->push_back(tid);
  }
  return static_cast<int>(added_tracks->size());
}

bool run_incremental_sfm_pipeline(const std::string& tracks_idc_path,
                                  const std::string& pairs_json_path, const std::string& geo_dir,
                                  std::vector<camera::Intrinsics>* cameras,
                                  const std::vector<int>& image_to_camera_index,
                                  const IncrementalSfMOptions& opts, TrackStore* store_out,
                                  std::vector<Eigen::Matrix3d>* poses_R_out,
                                  std::vector<Eigen::Vector3d>* poses_C_out,
                                  std::vector<bool>* registered_out) {
  if (!store_out || !poses_R_out || !poses_C_out || !registered_out || !cameras)
    return false;

  // Apply OMP thread count if explicitly set (> 0).
  // -1 (default) leaves the system/OMP default unchanged (typically = hardware threads).
  if (opts.omp_num_threads > 0) {
    omp_set_num_threads(opts.omp_num_threads);
    LOG(INFO) << "run_incremental_sfm_pipeline: omp_num_threads=" << opts.omp_num_threads;
  }

  PipelineHooks pipeline_hooks(opts, store_out, poses_R_out, poses_C_out, registered_out);
  ViewGraph view_graph;
  std::vector<uint32_t> input_image_indices;
  const bool check_image_order = opts.track_mode.mode == TrackMode::kIncremental;
  if (!load_track_store_from_idc(tracks_idc_path, store_out,
                                 check_image_order ? &input_image_indices : nullptr, &view_graph)) {
    LOG(ERROR) << "run_incremental_sfm_pipeline: failed to load tracks from " << tracks_idc_path;
    return false;
  }
  if (check_image_order) {
    bool ordered = input_image_indices.empty() ||
                   static_cast<int>(input_image_indices.size()) == store_out->num_images();
    for (size_t i = 0; ordered && i < input_image_indices.size(); ++i)
      ordered = input_image_indices[i] == i;
    for (int c : image_to_camera_index)
      ordered = ordered && c >= 0 && static_cast<size_t>(c) < cameras->size();
    if (!ordered) {
      LOG(ERROR) << "--track-mode incremental: image order or camera mapping is inconsistent";
      return false;
    }
  }
  cuda::BAOutlierFilter* gpu_filter = nullptr;
  bool verify_gpu_filter = false;
#ifdef HAVE_CUDA
  std::unique_ptr<cuda::BAOutlierFilter> gpu_filter_storage;
  const char* gpu_filter_mode = std::getenv("ISAT_GPU_BA_FILTER");
  // Use the CUDA filter by default in CUDA builds. Keep an explicit CPU-only
  // override for diagnosing device-specific differences; verification mode
  // compares the CUDA statistics with the CPU implementation.
  if (!gpu_filter_mode || std::strcmp(gpu_filter_mode, "1") == 0 ||
      std::strcmp(gpu_filter_mode, "verify") == 0) {
    verify_gpu_filter = gpu_filter_mode && std::strcmp(gpu_filter_mode, "verify") == 0;
    gpu_filter_storage = std::make_unique<cuda::BAOutlierFilter>();
    gpu_filter = gpu_filter_storage.get();
  }
#endif
  const int n_images = store_out->num_images();
  if (n_images == 0 || static_cast<int>(image_to_camera_index.size()) != n_images) {
    LOG(ERROR) << "run_incremental_sfm_pipeline: num_images mismatch";
    return false;
  }
  poses_R_out->resize(static_cast<size_t>(n_images));
  poses_C_out->resize(static_cast<size_t>(n_images));
  registered_out->resize(static_cast<size_t>(n_images), false);

  std::string camera_contract_reason;
  if (!check_default_sfm_camera_contract(*cameras, nullptr, nullptr, &camera_contract_reason)) {
    LOG(ERROR) << "run_incremental_sfm_pipeline: " << camera_contract_reason;
    return false;
  }

  if (opts.track_mode.mode == TrackMode::kIncremental) {
    const bool all_fisheye =
        !cameras->empty() &&
        std::all_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
          return K.is_fisheye() && !K.is_equirectangular();
        });
    if (!all_fisheye) {
      LOG(ERROR) << "--track-mode incremental requires a project with only fisheye cameras";
      return false;
    }
    if (opts.refine_logical_tracks) {
      LOG(ERROR) << "--track-mode incremental conflicts with --logical-tracks";
      return false;
    }
  }
  const bool incremental_mode = opts.track_mode.mode == TrackMode::kIncremental;
  if (opts.pinhole_direct_match) {
    std::string reason;
    if (!check_fisheye_final_refinement(*cameras, !incremental_mode, &reason, true)) {
      LOG(ERROR) << reason;
      return false;
    }
  }
  if (opts.calibrated_tracks) {
    std::string reason;
    for (const auto& K : *cameras)
      if (K.is_equirectangular())
        reason = "--calibrated-tracks does not support equirectangular panoramas";
    if (reason.empty() && incremental_mode)
      reason = "--calibrated-tracks requires --track-mode prebuilt";
    if (reason.empty())
      check_final_postprocessing(*cameras, true, &reason);
    if (!reason.empty()) {
      LOG(ERROR) << reason;
      return false;
    }
  }
  if (opts.final_refinement.auto_intrinsics &&
      (opts.pinhole_direct_match || opts.calibrated_tracks)) {
    LOG(ERROR) << "--final-refinement-auto-intrinsics on is only for default-strategy runs; "
                  "it conflicts with --pinhole-direct-match and --calibrated-tracks";
    return false;
  }

  BASnapshotSession snapshot_session;
  if (!opts.global_ba.ba_snapshot_dir.empty()) {
    snapshot_session.directory =
        create_ba_snapshot_run_directory(opts.global_ba.ba_snapshot_dir, &snapshot_session.run_id);
    snapshot_session.max_cases = opts.global_ba.ba_snapshot_max_cases;
    snapshot_session.capture_failures = opts.global_ba.ba_snapshot_capture_failures;
    if (snapshot_session.directory.empty()) {
      LOG(WARNING) << "run_incremental_sfm_pipeline: cannot create BA snapshot run directory below "
                   << opts.global_ba.ba_snapshot_dir;
    } else {
      LOG(INFO) << "run_incremental_sfm_pipeline: BA snapshot run directory="
                << snapshot_session.directory.string();
    }
  }

  if (view_graph.num_pairs() == 0) {
    LOG(INFO) << "run_incremental_sfm_pipeline: no embedded view graph in tracks IDC; "
                 "building from pairs.json + geo_dir";
    if (!build_view_graph_from_geo(pairs_json_path, geo_dir, &view_graph)) {
      LOG(ERROR) << "run_incremental_sfm_pipeline: failed to build view graph";
      return false;
    }
  } else {
    LOG(INFO) << "run_incremental_sfm_pipeline: using embedded view graph from tracks IDC ("
              << view_graph.num_pairs() << " pairs)";
  }
  StoredRelativePoseIndex stored_relative_poses;
  const StoredRelativePoseIndex* stored_relative_poses_ptr = nullptr;
  if (opts.use_stored_relative_poses) {
    if (!stored_relative_poses.load(geo_dir)) {
      LOG(ERROR) << "run_incremental_sfm_pipeline: --use-stored-relative-poses needs accepted "
                    "geometry poses in "
                 << geo_dir;
      return false;
    }
    stored_relative_poses_ptr = &stored_relative_poses;
    LOG(INFO) << "run_incremental_sfm_pipeline: using " << stored_relative_poses.size()
              << " stored geometry relative poses";
  }
  StoredRelativePoseScope stored_relative_pose_scope(stored_relative_poses_ptr);

  PipelineCameraModeScope camera_mode_scope(opts, *cameras);
  const bool camera_aware_project =
      opts.calibrated_tracks || opts.pinhole_direct_match ||
      std::any_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
        return K.is_fisheye() || K.is_equirectangular();
      });
  const bool non_brown_project =
      std::any_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
        return K.is_fisheye() || K.is_equirectangular();
      });
  view_graph.set_prefer_essential(non_brown_project || opts.calibrated_tracks ||
                                  opts.pinhole_direct_match);
  // Always capture anchor internally; caller's output pointers may be null.
  uint32_t local_im0 = 0, local_im1 = 0;
  uint32_t* im0_ptr = &local_im0;
  uint32_t* im1_ptr = &local_im1;
  const bool final_refinement_enabled = opts.final_refinement.enabled();
  FisheyeInitialTracks refinement_initial_tracks;
  FisheyeSupportHistory refinement_history;
  FisheyeRefinementContext refinement_ctx;
  struct RefinementHistoryScope {
    FisheyeSupportHistory* previous = fisheye_support_history();
    bool active = false;
    ~RefinementHistoryScope() {
      if (active)
        set_fisheye_support_history(previous);
    }
  } refinement_scope;
  auto finish_refinement = [&]() -> bool {
    if (!final_refinement_enabled)
      return true;
    const auto& options = opts.final_refinement;
    if (options.resume_checkpoint.empty()) {
      refinement_ctx.initial0 = static_cast<int>(local_im0);
      refinement_ctx.initial1 = static_cast<int>(local_im1);
    }
    std::string checkpoint = options.save_checkpoint;
    if (checkpoint.empty() && options.resume_checkpoint.empty() && !options.output_dir.empty())
      checkpoint = (std::filesystem::path(options.output_dir) / "checkpoint").string();
    if (!checkpoint.empty() && !save_fisheye_refinement_checkpoint(checkpoint, refinement_ctx)) {
      LOG(ERROR) << "Failed to save final refinement checkpoint to " << checkpoint;
      return false;
    }
    if (options.stop_after_checkpoint) {
      LOG(INFO) << "Stopped after saving final refinement checkpoint " << checkpoint;
      return true;
    }
    if (options.reregistration == "off" && options.high_precision == "off" && !options.ba_only)
      return true;
    return run_fisheye_final_refinement(options, refinement_ctx);
  };
  auto record_refinement_support = [&](int im) {
    auto& h = refinement_history.images[static_cast<size_t>(im)];
    const auto& k = (*cameras)[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
    std::unordered_set<int> points;
    std::bitset<64> cells;
    h.committed = 0;
    for (int o : store_out->image_all_obs_ids_view(im)) {
      const int t = store_out->obs_track_id(o);
      if (!store_out->is_obs_valid(o) || !store_out->is_track_valid(t) ||
          !store_out->track_has_triangulated_xyz(t))
        continue;
      ++h.committed;
      points.insert(t);
      const double w = k.width > 0 ? k.width : std::max(1.0, 2.0 * k.cx);
      const double ht = k.height > 0 ? k.height : std::max(1.0, 2.0 * k.cy);
      const int x = std::clamp(static_cast<int>(store_out->obs_u(o) / w * 8), 0, 7);
      const int y = std::clamp(static_cast<int>(store_out->obs_v(o) / ht * 8), 0, 7);
      cells.set(static_cast<size_t>(y * 8 + x));
    }
    h.committed_points = static_cast<int>(points.size());
    h.committed_cells = static_cast<int>(cells.count());
    h.max_observations = h.committed;
  };

  if (final_refinement_enabled) {
    std::string reason;
    if (!check_final_postprocessing(*cameras, opts.track_mode.mode == TrackMode::kPrebuilt,
                                    &reason)) {
      LOG(ERROR) << reason;
      return false;
    }
    const auto& fo = opts.final_refinement;
    if (fo.ba_only && (fo.reregistration == "on" || fo.high_precision == "on")) {
      LOG(ERROR) << "--final-refinement-ba-only cannot be combined with re-registration or "
                    "high-precision refinement";
      return false;
    }
    if (fo.stop_after_checkpoint && fo.save_checkpoint.empty() &&
        (fo.output_dir.empty() || !fo.resume_checkpoint.empty())) {
      LOG(ERROR) << "--final-refinement-stop-after-save requires a checkpoint directory";
      return false;
    }
    refinement_ctx.matches_path = opts.verified_matches_path.empty()
                                      ? verified_matches_path_from_tracks(tracks_idc_path)
                                      : opts.verified_matches_path;
    if (!std::filesystem::exists(refinement_ctx.matches_path)) {
      LOG(ERROR) << "Final refinement requires verified matches at " << refinement_ctx.matches_path
                 << "; supply --verified-matches or rebuild the graph with isat_tracks "
                    "--verified-matches-only";
      return false;
    }
    refinement_initial_tracks.capture(*store_out);
    refinement_history.init(n_images);
    refinement_ctx.store = store_out;
    refinement_ctx.R = poses_R_out;
    refinement_ctx.C = poses_C_out;
    refinement_ctx.registered = registered_out;
    refinement_ctx.cameras = cameras;
    refinement_ctx.image_to_camera = &image_to_camera_index;
    refinement_ctx.view_graph = &view_graph;
    refinement_ctx.geo_dir = geo_dir;
    refinement_ctx.threads = opts.omp_num_threads > 0 ? opts.omp_num_threads : omp_get_max_threads();
    refinement_ctx.ba_threads = opts.global_ba.solver_overrides.num_threads;
    refinement_ctx.max_observations_per_track = opts.global_ba.max_observations_per_track;
    refinement_ctx.grid_subset = opts.global_ba.ba_grid_subset;
    refinement_ctx.grid_target = opts.global_ba.ba_grid_target_per_image;
    refinement_ctx.skip_2degree = opts.global_ba.skip_2degree_tracks;
    refinement_ctx.optimize_intrinsics = opts.global_ba.optimize_intrinsics;
    refinement_ctx.max_registered_images = opts.max_registered_images;
    refinement_ctx.initial_tracks = &refinement_initial_tracks;
    refinement_ctx.history = &refinement_history;
    if (fo.auto_intrinsics) {
      refinement_ctx.focal_prior_weight = opts.intrinsics.focal_prior_weight;
      const IntrinsicsSchedule schedule = opts.intrinsics;
      const auto* mapping = &image_to_camera_index;
      refinement_ctx.intrinsics_schedule =
          [schedule, mapping](const TrackStore& store, const std::vector<bool>& registered,
                              const std::vector<camera::Intrinsics>& cams,
                              const std::vector<Eigen::Matrix3d>& R,
                              const std::vector<Eigen::Vector3d>& C) {
            return schedule.fix_masks_per_camera(registered, *mapping,
                                                 static_cast<int>(cams.size()), store, cams, R, C);
          };
    }
    refinement_scope.active = true;
    set_fisheye_support_history(&refinement_history);
    if (!fo.resume_checkpoint.empty()) {
      const std::vector<camera::Intrinsics> project_cameras = *cameras;
      if (!load_fisheye_refinement_checkpoint(fo.resume_checkpoint, refinement_ctx))
        return false;
      if (fo.auto_intrinsics) {
        // Respect cameras fixed in the current project without changing saved metadata.
        refinement_ctx.fixed_intrinsics.assign(cameras->size(), false);
        for (size_t c = 0; c < cameras->size() && c < project_cameras.size(); ++c) {
          const auto& current = project_cameras[c];
          refinement_ctx.fixed_intrinsics[c] =
              (current.source == camera::IntrinsicsSource::kUser ||
               current.source == camera::IntrinsicsSource::kImported) &&
              !current.allow_refinement;
        }
      }
      std::string loaded_reason;
      if (!check_final_postprocessing(*cameras, true, &loaded_reason)) {
        LOG(ERROR) << loaded_reason;
        return false;
      }
      set_fisheye_support_history(nullptr);
      if (!opts.track_mode.run_config_path.empty()) {
        nlohmann::json j;
        j["track_mode"] = "prebuilt";
        j["logical_tracks"] = opts.refine_logical_tracks;
        if (opts.pinhole_direct_match)
          j["pinhole_direct_match"] = true;
        if (opts.calibrated_tracks)
          j["calibrated_tracks"] = true;
        j["tracks"] = tracks_idc_path;
        j["pairs"] = pairs_json_path;
        j["geo"] = geo_dir;
        j["verified_matches"] = refinement_ctx.matches_path;
        j["initial_pair"] = {refinement_ctx.initial0, refinement_ctx.initial1};
        j["random_seed"] = opts.track_mode.random_seed;
        j["optimize_intrinsics"] = opts.global_ba.optimize_intrinsics;
        j["final_refinement"] = fisheye_refinement_options_json(fo);
        std::ofstream out(opts.track_mode.run_config_path);
        out << j.dump(2) << "\n";
        if (!out)
          return false;
      }
      const bool ok = finish_refinement();
      if (ok)
        pipeline_hooks.write("final");
      return ok;
    }
  }

  TrackContext track_ctx{store_out, poses_R_out, poses_C_out, registered_out, cameras,
                         &image_to_camera_index};
  VerifiedMatchIndex verified_matches;
  DirectMatchSupport direct_support;
  LogicalTrackRefiner refiner;
  std::unique_ptr<TrackStrategy> track_strategy;
  const bool strategy_fisheye =
      std::any_of(cameras->begin(), cameras->end(),
                  [](const camera::Intrinsics& K) { return camera::is_fisheye(K.model); });
  if (strategy_fisheye || opts.pinhole_direct_match || opts.calibrated_tracks) {
    track_strategy = std::make_unique<PrebuiltTrackStrategy>(
        &direct_support, &refiner, opts.refine_logical_tracks && store_out->has_components(),
        opts.triangulation.min_angle_deg, opts.triangulation.commit_reproj_px);
  }
  IncrementalTrackStrategy* incremental_strategy = nullptr;
  if (incremental_mode) {
    const std::string match_path = opts.verified_matches_path.empty()
                                       ? verified_matches_path_from_tracks(tracks_idc_path)
                                       : opts.verified_matches_path;
    verified_matches.set_cache_bytes(static_cast<uint64_t>(opts.track_mode.incremental.cache_mb) *
                                     1024ull * 1024ull);
    if (!verified_matches.open(match_path) || verified_matches.num_images() != n_images) {
      LOG(ERROR) << "--track-mode incremental requires a verified match graph with " << n_images
                 << " images at " << match_path;
      return false;
    }
    if (verified_matches.enable_mapped_reads()) {
      LOG(INFO) << "Incremental verified matches: using bounded memory-mapped reads";
    } else {
      LOG(WARNING) << "Incremental verified matches: memory mapping unavailable, using block cache";
    }
    FeatureCatalog catalog;
    if (!catalog.extract(*store_out)) {
      LOG(ERROR) << "Failed to extract a consistent feature catalog from " << tracks_idc_path;
      return false;
    }
    const uint64_t missing = catalog.count_missing_match_endpoints(verified_matches);
    LOG(INFO) << "Feature catalog: features=" << catalog.size()
              << " directed_match_edges_with_missing_endpoints=" << missing;
    IncrementalInitializationOptions init;
    init.min_tracks = opts.init.min_tracks_for_intital_pair;
    init.min_num_inliers = opts.init.min_num_inliers;
    init.max_forward_motion = opts.init.max_forward_motion;
    init.min_angle_deg = opts.init.min_angle_deg;
    init.min_median_angle_deg = opts.init.min_median_angle_deg;
    init.median_angle_schedule = build_init_median_angle_schedule(opts.init.min_median_angle_deg);
    auto strategy = std::make_unique<IncrementalTrackStrategy>(
        std::move(catalog), &verified_matches, opts.track_mode, init, opts.outlier.threshold_px);
    incremental_strategy = strategy.get();
    track_strategy = std::move(strategy);
    pipeline_hooks.before_ba = [&]() { incremental_strategy->before_ba(track_ctx); };
    pipeline_hooks.after_ba = [&](bool global, bool success) {
      incremental_strategy->after_ba(track_ctx, global, success);
    };
  }
  bool initialized = false;
  if (track_strategy) {
    InitialState initial_state;
    initial_state.prebuilt_initialize = [&](InitialState* state) {
      const bool ok =       opts.track_mode.fixed_initial_pair()
          ? run_fixed_initial_pair(store_out, *cameras, image_to_camera_index, opts, im0_ptr,
                                   im1_ptr, poses_R_out, poses_C_out, registered_out,
                                   &snapshot_session, cameras)
          : run_initial_pair_loop(view_graph, store_out, *cameras, image_to_camera_index,
                                  opts.init.min_tracks_for_intital_pair, opts.init.min_num_inliers,
                                  opts.init.max_forward_motion, opts.init.min_angle_deg,
                                  opts.init.min_median_angle_deg, im0_ptr, im1_ptr, poses_R_out,
                                  poses_C_out, registered_out, opts.init.max_first_images,
                                  opts.init.max_second_images, &snapshot_session, cameras);
      state->image0 = local_im0;
      state->image1 = local_im1;
      return ok;
    };
    if (incremental_mode) {
      initial_state.direct_initialize =
          [&](const TrackStore& pair_store, int image0, int image1, double median_angle,
              Eigen::Matrix3d* R1, Eigen::Vector3d* C1,
              std::vector<std::pair<int, Eigen::Vector3d>>* points) {
            auto trial = try_initial_pair_candidate(
                pair_store, image0, image1, *cameras, image_to_camera_index,
                opts.init.min_tracks_for_intital_pair, opts.init.min_num_inliers,
                opts.init.max_forward_motion, 10.0, 4.0, opts.init.min_angle_deg, 120.0,
                median_angle, &snapshot_session,
                opts.track_mode.has_initial_poses ? &opts.track_mode.initial_poses : nullptr);
            if (!trial.success)
              return false;
            *R1 = trial.R1;
            *C1 = trial.C1;
            *points = std::move(trial.track_xyz);
            return true;
          };
    }
    initialized = track_strategy->initialize(track_ctx, view_graph, &initial_state);
    if (initialized && incremental_mode) {
      local_im0 = initial_state.image0;
      local_im1 = initial_state.image1;
    }
  } else {
    initialized =       opts.track_mode.fixed_initial_pair()
          ? run_fixed_initial_pair(store_out, *cameras, image_to_camera_index, opts, im0_ptr,
                                   im1_ptr, poses_R_out, poses_C_out, registered_out,
                                   &snapshot_session, cameras)
          : run_initial_pair_loop(view_graph, store_out, *cameras, image_to_camera_index,
                                  opts.init.min_tracks_for_intital_pair, opts.init.min_num_inliers,
                                  opts.init.max_forward_motion, opts.init.min_angle_deg,
                                  opts.init.min_median_angle_deg, im0_ptr, im1_ptr, poses_R_out,
                                  poses_C_out, registered_out, opts.init.max_first_images,
                                  opts.init.max_second_images, &snapshot_session, cameras);
  }
  if (!initialized) {
    LOG(ERROR) << "run_incremental_sfm_pipeline: no initial pair succeeded";
    return false;
  }
  int num_registered = 2;
  {
    InitialPoses initial;
    initial.image0 = static_cast<int>(local_im0);
    initial.image1 = static_cast<int>(local_im1);
    initial.R1 = (*poses_R_out)[local_im1];
    initial.C1 = (*poses_C_out)[local_im1];
    if (!opts.track_mode.save_initial_poses_path.empty() &&
        !save_initial_poses(opts.track_mode.save_initial_poses_path, initial)) {
      LOG(ERROR) << "Failed to save initial poses to " << opts.track_mode.save_initial_poses_path;
      return false;
    }
    if (!opts.track_mode.run_config_path.empty()) {
      nlohmann::json j;
      j["track_mode"] =
          opts.track_mode.mode == TrackMode::kIncremental ? "incremental" : "prebuilt";
      j["logical_tracks"] = opts.refine_logical_tracks;
      if (opts.pinhole_direct_match)
        j["pinhole_direct_match"] = true;
      if (opts.calibrated_tracks)
        j["calibrated_tracks"] = true;
      j["tracks"] = tracks_idc_path;
      j["pairs"] = pairs_json_path;
      j["geo"] = geo_dir;
      j["verified_matches"] = opts.verified_matches_path.empty()
                                  ? verified_matches_path_from_tracks(tracks_idc_path)
                                  : opts.verified_matches_path;
      j["initial_pair"] = {initial.image0, initial.image1};
      std::vector<double> r;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          r.push_back(initial.R1(a, b));
      j["initial_R1"] = r;
      j["initial_C1"] = {initial.C1(0), initial.C1(1), initial.C1(2)};
      j["shared_initial_poses"] = opts.track_mode.has_initial_poses;
      j["random_seed"] = opts.track_mode.random_seed;
      j["max_registered_images"] = opts.max_registered_images;
      j["optimize_intrinsics"] = opts.global_ba.optimize_intrinsics;
      j["init"] = {{"min_num_inliers", opts.init.min_num_inliers},
                   {"min_tracks", opts.init.min_tracks_for_intital_pair},
                   {"max_forward_motion", opts.init.max_forward_motion},
                   {"min_angle_deg", opts.init.min_angle_deg},
                   {"min_median_angle_deg", opts.init.min_median_angle_deg}};
      j["resection"] = {{"min_inliers", opts.resection.min_inliers},
                        {"min_inlier_ratio", opts.resection.min_inlier_ratio},
                        {"ransac_max_error_px", opts.resection.ransac_max_error_px},
                        {"min_3d2d_count", opts.resection.min_3d2d_count},
                        {"max_trials_before_accept", opts.resection.max_trials_before_accept}};
      j["triangulation"] = {{"min_angle_deg", opts.triangulation.min_angle_deg},
                            {"max_angle_deg", opts.triangulation.max_angle_deg},
                            {"commit_reproj_px", opts.triangulation.commit_reproj_px},
                            {"restore_reproj_px", opts.triangulation.restore_reproj_px}};
      j["outlier_threshold_px"] = opts.outlier.threshold_px;
      if (final_refinement_enabled)
        j["final_refinement"] = fisheye_refinement_options_json(opts.final_refinement);
      j["global_ba"] = {{"max_iterations", opts.global_ba.max_iterations},
                        {"skip_2degree_tracks", opts.global_ba.skip_2degree_tracks},
                        {"ba_grid_subset", opts.global_ba.ba_grid_subset},
                        {"max_observations_per_track", opts.global_ba.max_observations_per_track}};
      j["local_ba"] = {{"enabled", opts.local_ba.enable},
                       {"max_iterations", opts.local_ba.max_iterations}};
      const auto& io = opts.track_mode.incremental;
      j["incremental"] = {{"create_max_angle_deg", io.create_max_angle_deg},
                          {"continue_max_angle_deg", io.continue_max_angle_deg},
                          {"complete_max_reproj_px", io.complete_max_reproj_px},
                          {"merge_max_reproj_px", io.merge_max_reproj_px},
                          {"retriangulate_max_angle_deg", io.retriangulate_max_angle_deg},
                          {"min_tri_angle_deg", io.min_tri_angle_deg},
                          {"max_tri_angle_deg", io.max_tri_angle_deg},
                          {"create_max_reproj_px", io.create_max_reproj_px},
                          {"continue_max_reproj_px", io.continue_max_reproj_px},
                          {"complete_max_transitivity", io.complete_max_transitivity},
                          {"max_completion_edges", io.max_completion_edges},
                          {"ransac_max_pair_samples", io.ransac_max_pair_samples},
                          {"cache_mb", io.cache_mb},
                          {"pnp", io.voted_pnp ? "voted" : "multiple"}};
      std::ofstream out(opts.track_mode.run_config_path);
      out << j.dump(2) << "\n";
      if (!out) {
        LOG(ERROR) << "Failed to write " << opts.track_mode.run_config_path;
        return false;
      }
    }
  }
  if (final_refinement_enabled) {
    for (uint32_t im : {local_im0, local_im1}) {
      refinement_history.images[im].initial_pair = true;
      record_refinement_support(static_cast<int>(im));
    }
  }
  pipeline_hooks.write("initial", static_cast<int>(local_im1));

  if (opts.max_registered_images > 0 && num_registered >= opts.max_registered_images) {
    LOG(INFO) << "Early stop: max_registered_images reached at initial pair (" << num_registered
              << "/" << opts.max_registered_images << ")";
    return true;
  }

  LOG(INFO) << "Initial pair done. Registered: " << num_registered << "/" << n_images;
  // ── Initial-pair diagnostic ──────────────────────────────────────────────
  {
    const int ip0 = static_cast<int>(*im0_ptr);
    const int ip1 = static_cast<int>(*im1_ptr);
    VLOG(1) << "  Initial pair images: im0=" << ip0 << " im1=" << ip1;
    const auto& C0 = (*poses_C_out)[static_cast<size_t>(ip0)];
    const auto& C1 = (*poses_C_out)[static_cast<size_t>(ip1)];
    VLOG(1) << "  C_im0=" << C0.transpose() << "  C_im1=" << C1.transpose()
            << "  baseline=" << (C1 - C0).norm();
    // Print first few triangulated 3D points and depth in im0's camera frame
    int shown = 0;
    for (size_t ti = 0; ti < store_out->num_tracks() && shown < 5; ++ti) {
      const int tid = static_cast<int>(ti);
      if (!store_out->is_track_valid(tid) || !store_out->track_has_triangulated_xyz(tid))
        continue;
      float px, py, pz;
      store_out->get_track_xyz(tid, &px, &py, &pz);
      const Eigen::Vector3d X(px, py, pz);
      const double depth0 = ((*poses_R_out)[static_cast<size_t>(ip0)] * (X - C0))(2);
      const double depth1 = ((*poses_R_out)[static_cast<size_t>(ip1)] * (X - C1))(2);
      VLOG(1) << "  track " << tid << ": X=" << X.transpose() << "  depth0=" << depth0
              << "  depth1=" << depth1;
      ++shown;
    }
  }
  // Warm-up GPU context before entering the main loop so the first resection
  // does not absorb the ~1-second EGL/shader-compile cost.
  set_resection_backend(opts.resection.backend);
  LOG(INFO) << "run_incremental_sfm_pipeline: resection_backend="
            << resection_backend_name(get_resection_backend());
  LOG(INFO) << "run_incremental_sfm_pipeline: resection_gate min_inliers="
            << opts.resection.min_inliers << " min_ratio=" << opts.resection.min_inlier_ratio
            << " ransac_max_error=" << opts.resection.ransac_max_error_px
            << " max_pose_rmse=" << opts.resection.max_pose_rmse_px
            << " adaptive=" << (opts.resection.enable_adaptive_acceptance ? 1 : 0)
            << " adaptive_min_inliers=" << opts.resection.adaptive_min_inliers
            << " adaptive_min_ratio=" << opts.resection.adaptive_min_inlier_ratio
            << " adaptive_max_rmse=" << opts.resection.adaptive_max_rmse_px
            << " max_trials=" << opts.resection.max_trials_before_accept;
  resection_init_gpu();
  if (resection_backend_uses_gpu(get_resection_backend())) {
    gpu_geo_set_solver(0); // use jacobian svd, resection slower but more robust
  }

  // ────────────────────────────────────────────────────────────────────────
  // The initial-pair im0 defines the world coordinate origin (C=0, R=I).
  // All global BA calls must fix this camera to preserve that origin.
  const int anchor_image = static_cast<int>(*im0_ptr);
  LOG(INFO) << "run_incremental_sfm_pipeline: anchor_image=" << anchor_image;

  // count_tri_tracks: O(1) via TrackStore counter instead of full scan.
  auto count_tri_tracks = [&]() -> int { return store_out->num_triangulated_tracks(); };
  LOG(INFO) << "Triangulated tracks after initial pair: " << count_tri_tracks();

  using Clock = std::chrono::steady_clock;

  // Resection: one new image per iteration; try candidates in sorted order until one succeeds.
  // Local BA (e.g. kColmap) still expects a single new camera per iteration.
  constexpr int kResectionCandidateListMax = 40; ///< max ranked candidates to try per iteration
  const int resection_max_candidates = kResectionCandidateListMax;
  bool project_has_fisheye = opts.pinhole_direct_match || opts.calibrated_tracks;
  for (const auto& K : *cameras) {
    if (camera::is_fisheye(K.model)) {
      project_has_fisheye = true;
      break;
    }
  }
  TrackStore::ImageNeighbors edges;
  if (project_has_fisheye) {
    LOG(INFO) << "run_incremental_sfm_pipeline: fisheye twoview_ok neighbors stay available "
                 "for guided triangulation";
    edges.resize(static_cast<size_t>(n_images));
    for (size_t pi = 0; pi < view_graph.num_pairs(); ++pi) {
      const PairGeoInfo& edge = view_graph.pair_at(pi);
      if (!edge.twoview_ok)
        continue;
      if (edge.image1_index >= static_cast<uint32_t>(n_images) ||
          edge.image2_index >= static_cast<uint32_t>(n_images))
        continue;
      edges[edge.image1_index].push_back(edge.image2_index);
      edges[edge.image2_index].push_back(edge.image1_index);
    }
  }

  store_out->set_twoview_neighbors(std::move(edges));
  const auto& twoview_neighbors = store_out->twoview_neighbors();
  // Default pinhole prebuilt tracks keep the same F tracks and seed search, but next-image
  // selection and trial PnP now use the verified direct-match graph, same as fisheye.
  const bool use_direct_match =
      (project_has_fisheye || !incremental_mode) &&
      !(opts.pinhole_track_resection && !project_has_fisheye);
  const bool pinhole_direct_resection = use_direct_match && !track_strategy && !incremental_mode;
  if (use_direct_match && !incremental_mode) {
    std::string match_path = opts.verified_matches_path;
    if (match_path.empty())
      match_path = verified_matches_path_from_tracks(tracks_idc_path);
    if (!verified_matches.open(match_path) || !direct_support.init(*store_out, &verified_matches)) {
      LOG(ERROR) << "Direct-match resection requires verified matches at " << match_path;
      return false;
    }
    LOG(INFO) << "run_incremental_sfm_pipeline: resection uses verified direct matches";
  }
  const bool logical = !incremental_mode && store_out->has_components() &&
                       (opts.refine_logical_tracks || pinhole_direct_resection);
  if (logical) {
    LOG(INFO) << "run_incremental_sfm_pipeline: logical track split enabled";
    store_out->reserve_tracks(store_out->num_tracks() + store_out->num_observations() / 4);
    for (int im = 0; im < n_images; ++im)
      if ((*registered_out)[im])
        refiner.observe(*store_out, im);
  } else if (opts.refine_logical_tracks) {
    LOG(WARNING) << "Ignoring --logical-tracks without component labels";
  }
  std::vector<ResectionCandidate> resection_candidates;

  // Per-image VisibilityPyramid score cache: avoids rebuilding the pyramid when n_tri has not
  // changed since the previous iteration (amortizes Eigen allocation + SetPoint cost).
  // n_tri watermark ensures automatic invalidation after triangulation without explicit
  // bookkeeping.
  ResectionScoreCache resection_score_cache;
  auto choose_next_images = [&](int min_3d2d, int max_cands) {
    if (track_strategy) {
      CandidateOptions co;
      co.min_3d2d = min_3d2d;
      co.max_candidates = max_cands;
      co.min_coverage = opts.resection.min_visibility_coverage;
      co.pyramid_levels =
          static_cast<size_t>(std::max(1, opts.resection.visibility_pyramid_levels));
      return track_strategy->choose_candidates(track_ctx, co);
    }
    if (pinhole_direct_resection) {
      return choose_fisheye_direct_match_resection_candidates(
          *store_out, direct_support, *registered_out, *cameras, image_to_camera_index, min_3d2d,
          max_cands, opts.resection.min_visibility_coverage,
          static_cast<size_t>(std::max(1, opts.resection.visibility_pyramid_levels)), true);
    }
    return choose_resection_candidates(
        *store_out, *registered_out, *cameras, image_to_camera_index, min_3d2d, max_cands,
        opts.resection.min_visibility_coverage,
        static_cast<size_t>(std::max(1, opts.resection.visibility_pyramid_levels)),
        &resection_score_cache);
  };
  // Experimental ranking is isolated from the PoseLib CUDA PnP switch.
  const char* degree_rank_env = std::getenv("ISAT_EXPERIMENTAL_DEGREE_RANK");
  const bool degree_rank_enabled = degree_rank_env && degree_rank_env[0] == '1';
  std::vector<uint16_t> degree_rank_stamp;
  std::vector<uint8_t> degree_rank_value;
  uint16_t degree_rank_epoch = 0;
  if (degree_rank_enabled) {
    degree_rank_stamp.resize(store_out->num_tracks(), 0);
    degree_rank_value.resize(store_out->num_tracks(), 0);
    LOG(INFO) << "[degree_rank] enabled: degree>=3 full weight, degree=2 weight=0.75";
  }
  const bool growth_ba = opts.global_ba.schedule != GlobalBASchedule::kLegacy &&
                         opts.global_ba.enabled && opts.local_ba.enable;
  const int early_end = opts.global_ba.early_phase_global_only_images;
  const int mid_end = opts.local_ba.switch_after_n_images;
  constexpr double kGrowthImageFraction = 0.15;
  constexpr double kCrossGroupImageFraction = 0.10;
  constexpr double kGrowthPointFraction = 0.25;
  constexpr double kPointTriggerMinImageFraction = 0.12;
  constexpr int kGrowthMinImageGap = 30;
  constexpr int kGrowthMaxImageGap = 500;
  int growth_last_global_n = 0;
  int growth_last_global_points = 0;
  std::vector<uint32_t> growth_last_intrinsics_masks;
  const auto current_intrinsics_masks = [&]() {
    if (!opts.global_ba.optimize_intrinsics)
      return std::vector<uint32_t>(cameras->size(),
                                   static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll));
    return opts.intrinsics.fix_masks_per_camera(*registered_out, image_to_camera_index,
                                                static_cast<int>(cameras->size()), *store_out,
                                                *cameras, *poses_R_out, *poses_C_out);
  };
  std::optional<AdaptiveGlobalBASchedule> adaptive_schedule;
  if (growth_ba && opts.global_ba.schedule == GlobalBASchedule::kAdaptive)
    adaptive_schedule.emplace(*cameras, current_intrinsics_masks());
  const auto record_growth_baseline = [&]() {
    if (!growth_ba)
      return;
    growth_last_global_n = num_registered;
    growth_last_global_points = count_tri_tracks();
    if (opts.global_ba.optimize_intrinsics || adaptive_schedule)
      growth_last_intrinsics_masks = current_intrinsics_masks();
    if (adaptive_schedule)
      adaptive_schedule->record_global_ba(num_registered, *cameras, growth_last_intrinsics_masks);
  };
  if (growth_ba) {
    LOG(INFO) << "[opts][ba_cadence] " << (adaptive_schedule ? "adaptive" : "growth")
              << ": global every registration for n<" << early_end
              << ", then local each registration, global at image growth=" << kGrowthImageFraction
              << " (gap " << kGrowthMinImageGap << ".." << kGrowthMaxImageGap << ")"
              << " or point growth=" << kGrowthPointFraction
              << " after image growth=" << kPointTriggerMinImageFraction
              << " with the same gap limits, or on intrinsics phase change";
    if (adaptive_schedule)
      LOG(INFO) << "[opts][ba_cadence] group support: cross-group image growth="
                << kCrossGroupImageFraction << ", earlier BA while supported intrinsics settle";
  }
  const char* dynamic_ba_env = std::getenv("ISAT_EXPERIMENTAL_DYNAMIC_EARLY_BA");
  const bool dynamic_early_ba = !growth_ba && dynamic_ba_env && dynamic_ba_env[0] == '1';
  const char* ba_correction_env = std::getenv("ISAT_DIAG_BA_CORRECTION");
  const bool ba_correction_diag = ba_correction_env && ba_correction_env[0] == '1';
  const char* dynamic_late_env = std::getenv("ISAT_EXPERIMENTAL_DYNAMIC_LATE_BA");
  const bool dynamic_late_ba = !growth_ba && dynamic_late_env && dynamic_late_env[0] == '1';
  int dynamic_late_stable_count = 0;
  int dynamic_last_global_n = 0;
  int dynamic_stable_ba_count = 0;
  std::vector<uint32_t> dynamic_last_intr_masks;
  if (dynamic_early_ba)
    LOG(INFO) << "[dynamic_early_ba] enabled for n=41..100";

  // Snapshot of camera intrinsics taken just before each global BA.
  // Used to detect significant focal-length changes that warrant re-evaluating kRestorable obs.
  std::vector<camera::Intrinsics> ba_cameras_snapshot;

  auto pipeline_start = Clock::now();
  int sfm_iter = 0;
  uint64_t ms_choose_candidates = 0;
  uint64_t ms_resection = 0;
  uint64_t ms_resection_trials = 0;
  uint64_t ms_resection_commit = 0;
  uint64_t ms_triangulation = 0;
  uint64_t ms_local_ba = 0;
  uint64_t ms_global_ba = 0;
  uint64_t ms_retriangulation = 0;
  auto add_ms = [](uint64_t* acc, const Clock::time_point& t0, const Clock::time_point& t1) {
    *acc += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count());
  };
  // How many consecutive iterations ended with zero resection candidates.
  // On each such iteration we run a global BA + kFullScan triangulation pass before retrying.
  // Only give up when we fail twice in a row with no improvement.
  int no_candidate_consecutive = 0;
  constexpr int kMaxNoCandidateRetries = 2;
  bool expansion_last_chance = false;
  int next_periodic_global_registered = -1; ///< Late-phase linear milestone for periodic global BA.
  int next_mid_global_registered = -1; ///< Mid-phase linear milestone for full global BA cadence.
  const auto retriangulate = [&](const IncrementalRetriangulationOptions& ro,
                                 bool final_pass = false, bool rescue = false) -> int {
    if (!track_strategy)
      return run_retriangulation(store_out, *poses_R_out, *poses_C_out, *registered_out, *cameras,
                                 image_to_camera_index, ro);
    RefineRequest request;
    switch (ro.scope) {
    case RetriangulationScope::kPendingOnly:
      request.scope = RefineScope::kPending;
      break;
    case RetriangulationScope::kNewImages:
      request.scope = RefineScope::kNewImages;
      break;
    case RetriangulationScope::kFullScan:
      request.scope = RefineScope::kFullScan;
      break;
    }
    if (final_pass)
      request.scope = RefineScope::kFinal;
    request.images = ro.restrict_image_indices;
    request.min_tri_angle_deg = ro.robust.min_tri_angle_deg;
    if (incremental_mode)
      request.min_tri_angle_deg = rescue ? 0.5 : opts.track_mode.incremental.min_tri_angle_deg;
    request.prebuilt = ro;
    return track_strategy->refine(track_ctx, request).score;
  };

  WeakImageRecovery recovery = opts.track_mode.weak_image_recovery;
  if (recovery == WeakImageRecovery::kDefault)
    recovery = incremental_mode ? WeakImageRecovery::kColmap : WeakImageRecovery::kOff;
  if (!track_strategy)
    recovery = WeakImageRecovery::kOff;
  std::vector<int> registration_observations(static_cast<size_t>(n_images), 0);
  std::vector<int> deregistration_counts(static_cast<size_t>(n_images), 0);
  int total_deregistrations = 0, total_relocalizations = 0;

  const auto recover_images = [&]() {
    if (recovery == WeakImageRecovery::kOff || num_registered < 20)
      return;
    for (int im = 0; im < n_images; ++im) {
      const size_t i = static_cast<size_t>(im);
      if (!(*registered_out)[i] || im == static_cast<int>(local_im0) ||
          im == static_cast<int>(local_im1) || deregistration_counts[i] >= 2)
        continue;
      const int count = store_out->image_tri_count(im);
      bool remove = count == 0;
      if (recovery == WeakImageRecovery::kWeak) {
        remove = remove || count < opts.resection.min_inliers ||
                 2 * count < registration_observations[i];
      }
      if (!remove)
        continue;
      track_strategy->release_image(track_ctx, im);
      --num_registered;
      ++deregistration_counts[i];
      ++total_deregistrations;
      LOG(INFO) << "Deregistered image " << im << ": observations=" << count
                << " at_registration=" << registration_observations[i]
                << " attempt=" << deregistration_counts[i];
      if (recovery == WeakImageRecovery::kWeak) {
        PoseTrial trial;
        trial.min_inliers = opts.resection.min_inliers;
        trial.ransac_max_error_px = opts.resection.ransac_max_error_px;
        trial.post_reproj_thresh_px = opts.resection.post_resection_reproj_thresh_px;
        bool accepted = track_strategy->trial_pose(track_ctx, im, &trial);
        if (accepted) {
          const auto& K = (*cameras)[static_cast<size_t>(image_to_camera_index[i])];
          const int width = K.width > 0 ? K.width : static_cast<int>(std::ceil(2.0 * K.cx));
          const int height = K.height > 0 ? K.height : static_cast<int>(std::ceil(2.0 * K.cy));
          const double ratio = trial.correspondences.empty()
                                   ? 0.0
                                   : static_cast<double>(trial.inliers) /
                                         static_cast<double>(trial.correspondences.size());
          accepted = trial.inliers >= opts.resection.min_inliers &&
                     ratio >= opts.resection.min_inlier_ratio &&
                     trial.rmse_px <= opts.resection.max_pose_rmse_px &&
                     track_strategy->inlier_grid_coverage(track_ctx, trial, width, height) >=
                         opts.resection.min_inlier_grid_cells;
        }
        TrackUpdate update;
        if (accepted && track_strategy->commit_pose(track_ctx, im, trial, &update)) {
          track_strategy->on_registered(track_ctx, im);
          track_strategy->triangulate(track_ctx, {im});
          ++num_registered;
          ++total_relocalizations;
          registration_observations[i] = store_out->image_tri_count(im);
          const bool has_brown =
              std::any_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
                return K.model == camera::CameraModelType::kBrownConrady;
              });
          if (final_refinement_enabled && (has_brown || opts.calibrated_tracks)) {
            auto& h = refinement_history.images[i];
            h = FisheyeImageHistory{};
            h.pnp_correspondences = trial.collected;
            h.pnp_inliers = trial.inliers;
            h.pnp_ratio = trial.correspondences.empty()
                              ? 0.0
                              : static_cast<double>(trial.inliers) /
                                    static_cast<double>(trial.correspondences.size());
            h.pnp_rmse = trial.rmse_px;
            for (size_t c = 0; c < trial.correspondences.size() && c < trial.inlier_mask.size();
                 ++c) {
              const int o = trial.correspondences[c].obs_id;
              if (trial.inlier_mask[c] && o >= 0 &&
                  static_cast<size_t>(o) < store_out->num_observations() &&
                  store_out->obs_image_index(o) == static_cast<uint32_t>(im))
                h.inlier_features.push_back(store_out->obs_feature_id(o));
            }
            record_refinement_support(im);
          }
          LOG(INFO) << "Relocalized image " << im << ": inliers=" << trial.inliers;
        }
      }
      pipeline_hooks.write("deregistration", im);
    }
  };

  for (;;) {
    if (opts.max_registered_images > 0 && num_registered >= opts.max_registered_images) {
      LOG(INFO) << "Early stop: max_registered_images reached (" << num_registered << "/"
                << opts.max_registered_images << ")";
      break;
    }

    ++sfm_iter;
    auto iter_start = Clock::now();
    const uint64_t iter_ms_choose_t0 = ms_choose_candidates;
    const uint64_t iter_ms_resect_t0 = ms_resection;
    const uint64_t iter_ms_tri_t0 = ms_triangulation;
    const uint64_t iter_ms_lba_t0 = ms_local_ba;
    const uint64_t iter_ms_gba_t0 = ms_global_ba;
    const uint64_t iter_ms_retri_t0 = ms_retriangulation;
    LOG(INFO) << "════ SfM iter #" << sfm_iter << ": registered=" << num_registered << "/"
              << n_images << ", tri_tracks=" << count_tri_tracks() << " ════";

    auto t_choose0 = Clock::now();
    std::vector<int> new_registered_image_indices;
    int resection_candidate_min_3d2d = opts.resection.min_3d2d_count;
    resection_candidates =
        choose_next_images(resection_candidate_min_3d2d, resection_max_candidates);
    auto t_choose1 = Clock::now();
    add_ms(&ms_choose_candidates, t_choose0, t_choose1);
    VLOG(1) << "[PERF] choose_resection_candidates: "
            << std::chrono::duration_cast<std::chrono::milliseconds>(t_choose1 - t_choose0).count()
            << "ms";
    if (resection_candidates.empty()) {
      if (pinhole_direct_resection) {
        direct_support.sync(*store_out, *registered_out);
        for (int im = 0; im < n_images; ++im) {
          if ((*registered_out)[static_cast<size_t>(im)])
            continue;
          const int direct_n = direct_support.visible_count(*store_out, im);
          const int union_n =
              direct_support.visible_count_with_tracks(*store_out, im, *registered_out);
          if (union_n <= 0 && direct_n <= 0)
            continue;
          LOG(INFO) << "  remaining image " << im << ": direct_3d2d=" << direct_n
                    << " track_or_direct_3d2d=" << union_n
                    << " candidate=" << (union_n >= resection_candidate_min_3d2d ? 1 : 0);
        }
      }
      if (no_candidate_consecutive >= kMaxNoCandidateRetries) {
        if (!track_strategy && !expansion_last_chance) {
          expansion_last_chance = true;
          LOG(INFO) << "  Last-chance expansion: re-ranking remaining pinhole images";
          resection_score_cache.invalidate_all();
          resection_candidates =
              choose_next_images(std::max(1, opts.resection.min_3d2d_count / 2), n_images);
          if (!resection_candidates.empty()) {
            no_candidate_consecutive = 0;
            goto has_candidates;
          }
        }
        LOG(INFO) << "  No resection candidates after " << no_candidate_consecutive
                  << " consecutive BA+triangulation retries, stopping";
        break;
      }
      ++no_candidate_consecutive;
      LOG(INFO) << "  No resection candidates (retry " << no_candidate_consecutive << "/"
                << kMaxNoCandidateRetries
                << "): running global BA + kFullScan triangulation to unlock new candidates";

      // ── Retry BA ─────────────────────────────────────────────────────────
      double rmse_retry = 0.0;
      auto t_retry_ba = Clock::now();
      const bool retry_ba_ok = run_ba_with_outlier_detection(
          store_out, poses_R_out, poses_C_out, *registered_out, image_to_camera_index, cameras,
          anchor_image, num_registered, opts, &rmse_retry, static_cast<int>(*im1_ptr),
          &snapshot_session, gpu_filter, verify_gpu_filter);
      if (!retry_ba_ok) {
        LOG(WARNING) << "  [no_cand_retry] BA failed (RMSE=" << rmse_retry << " px)";
      } else {
        LOG(INFO) << "  [no_cand_retry] BA ok (RMSE=" << rmse_retry << " px); "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() -
                                                                           t_retry_ba)
                         .count()
                  << "ms";
      }
      add_ms(&ms_global_ba, t_retry_ba, Clock::now());

      // ── Retry kFullScan triangulation ─────────────────────────────────────
      // Use a more permissive min_tri_angle (0.5°) than the normal threshold (2.0°).
      // Late-stage unregistered images are typically covered only by weak-baseline tracks
      // (overlap strips at low elevation or far range). These tracks pass angle=0.5° but fail
      // angle=2.0°, which is why the normal post-BA full scan added only +200 tracks while
      // a diagnostic re-triangulation at 0.5° recovers ~25,000 tracks.
      {
        auto t_retry_fs = Clock::now();
        IncrementalRetriangulationOptions fs_retry;
        fs_retry.scope = RetriangulationScope::kFullScan;
        fs_retry.robust.min_tri_angle_deg = 0.5; // rescue mode: permissive angle
        fs_retry.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
        fs_retry.full_scan_commit_reproj_px = opts.triangulation.commit_reproj_px;
        fs_retry.restore_strict_reproj_px = opts.triangulation.restore_reproj_px;
        const int n_retry_fs =
            retriangulate(fs_retry, false, true);
        LOG(INFO) << "  [no_cand_retry] kFullScan: score=" << n_retry_fs
                  << "  total_tri=" << count_tri_tracks() << "  "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() -
                                                                           t_retry_fs)
                         .count()
                  << "ms";
        add_ms(&ms_retriangulation, t_retry_fs, Clock::now());
      }
      if (retry_ba_ok)
        record_growth_baseline();
      // Invalidate score cache so choose_resection_candidates re-evaluates all images.
      resection_score_cache.invalidate_all();

      // ── Retry with relaxed min_3d2d_count ────────────────────────────────────
      // If BA + kFullScan still can't produce candidates at the normal threshold,
      // try immediately with a halved threshold using the same resection_score_cache.
      // This handles the late-stage case where a few remaining images have fewer
      // 3D-2D correspondences — enough to PnP-RANSAC successfully but not enough
      // to pass the stricter candidate filter.
      {
        const int relaxed_min =
            std::max(opts.resection.min_inliers, opts.resection.min_3d2d_count / 2);
        if (relaxed_min < opts.resection.min_3d2d_count) {
          auto relaxed_candidates = choose_next_images(relaxed_min, resection_max_candidates);
          if (!relaxed_candidates.empty()) {
            LOG(INFO) << "  [no_cand_retry] relaxed min_3d2d=" << relaxed_min << " unlocked "
                      << relaxed_candidates.size() << " candidates"
                      << " (best: im=" << relaxed_candidates[0].image_index
                      << " 3d2d=" << relaxed_candidates[0].num_3d2d << ")";
            // Swap into resection_candidates and fall through to normal processing.
            resection_candidates = std::move(relaxed_candidates);
            resection_candidate_min_3d2d = relaxed_min;
            // Do NOT reset no_candidate_consecutive here: relaxed unlock only lowers the 3D-2D
            // threshold — PnP can still fail every time. Resetting to 0 caused oscillation with
            // the [resection_fail] path (empty → BA → relaxed 1 candidate → fail → counter never
            // reached kMaxNoCandidateRetries). Successful resection still clears the counter below.
            // Don't continue — fall through to the rest of the loop (BA, tri, etc.).
            goto has_candidates;
          }
        }
      }
      continue; // re-run choose_resection_candidates next iteration
    }
    // Do NOT reset no_candidate_consecutive here: non-empty resection_candidates only means
    // images passed the candidate filter — PnP can still fail every time. Resetting here
    // prevented the [resection_fail] path from ever reaching kMaxNoCandidateRetries (infinite
    // outer iterations). Counter resets on successful resection below (no_candidate_consecutive
    // = 0 after new_registered_image_indices non-empty).
  has_candidates:
    if (degree_rank_enabled && resection_candidates.size() > 1) {
      // Recompute support degree once per track in this iteration; BA/outlier deletion
      // can change the valid observations, so support cannot be cached across iterations.
      if (degree_rank_stamp.size() < store_out->num_tracks()) {
        degree_rank_stamp.resize(store_out->num_tracks(), 0);
        degree_rank_value.resize(store_out->num_tracks(), 0);
      }
      if (++degree_rank_epoch == 0) {
        std::fill(degree_rank_stamp.begin(), degree_rank_stamp.end(), 0);
        degree_rank_epoch = 1;
      }
      const uint16_t stamp = degree_rank_epoch;
      const auto& obs_image_ids = store_out->obs_image_id_view();
      const size_t pyramid_levels =
          static_cast<size_t>(std::max(1, opts.resection.visibility_pyramid_levels));
      struct DegreeRankRow {
        ResectionCandidate candidate;
        double score = 0.0;
        int n2 = 0;
        int n3 = 0;
        double coverage3 = 0.0;
      };
      std::vector<DegreeRankRow> ranked;
      ranked.reserve(resection_candidates.size());
      auto t_degree_rank = Clock::now();
      for (const auto& cand : resection_candidates) {
        const int im = cand.image_index;
        const int cam_idx = image_to_camera_index[static_cast<size_t>(im)];
        const auto& K = (*cameras)[static_cast<size_t>(cam_idx)];
        const int width = K.width > 0 ? K.width : static_cast<int>(std::ceil(2.0 * K.cx));
        const int height = K.height > 0 ? K.height : static_cast<int>(std::ceil(2.0 * K.cy));
        if (width <= 0 || height <= 0) {
          ranked.push_back({cand, static_cast<double>(cand.num_3d2d), 0, 0, 0.0});
          continue;
        }
        VisibilityPyramid pyramid3(pyramid_levels, static_cast<size_t>(width),
                                   static_cast<size_t>(height));
        DegreeRankRow row;
        row.candidate = cand;
        for (int oid : store_out->image_all_obs_ids_view(im)) {
          if (!store_out->is_obs_valid(oid))
            continue;
          const int tid = store_out->obs_track_id(oid);
          if (!store_out->is_track_valid(tid) || !store_out->track_has_triangulated_xyz(tid))
            continue;
          const size_t track_index = static_cast<size_t>(tid);
          if (degree_rank_stamp[track_index] != stamp) {
            int support = 0;
            for (int other_oid : store_out->track_all_obs_ids_view(tid)) {
              if (!store_out->is_obs_valid(other_oid))
                continue;
              const size_t other_im =
                  static_cast<size_t>(obs_image_ids[static_cast<size_t>(other_oid)]);
              support += other_im < registered_out->size() && (*registered_out)[other_im];
              if (support >= 3)
                break;
            }
            degree_rank_stamp[track_index] = stamp;
            degree_rank_value[track_index] = static_cast<uint8_t>(support);
          }
          if (degree_rank_value[track_index] >= 3) {
            ++row.n3;
            pyramid3.SetPoint(store_out->obs_u(oid), store_out->obs_v(oid));
          } else {
            ++row.n2;
          }
        }
        row.coverage3 = pyramid3.MaxScore() > 0
                            ? static_cast<double>(pyramid3.Score()) / pyramid3.MaxScore()
                            : 0.0;
        // Sparse early maps have few high-support points: retain the existing
        // coverage estimate until the high-support subset can resolve the pyramid.
        const double coverage = row.n3 >= 100 ? row.coverage3 : cand.coverage;
        row.score = (row.n3 + 0.75 * row.n2) * (0.5 + 0.5 * coverage);
        ranked.push_back(std::move(row));
      }
      std::stable_sort(
          ranked.begin(), ranked.end(),
          [](const DegreeRankRow& a, const DegreeRankRow& b) { return a.score > b.score; });
      for (size_t i = 0; i < ranked.size(); ++i)
        resection_candidates[i] = ranked[i].candidate;
      const auto degree_rank_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_degree_rank)
              .count();
      LOG(INFO) << "[degree_rank] iter=" << sfm_iter << " cost_ms=" << degree_rank_ms
                << " best_image=" << ranked.front().candidate.image_index
                << " n2=" << ranked.front().n2 << " n3=" << ranked.front().n3
                << " coverage3=" << ranked.front().coverage3;
    }
    // Registration commits one image. In growth mode, use local BA starting at the
    // first registration whose resulting image count reaches the early phase boundary.
    const bool in_late_phase = opts.local_ba.enable && num_registered >= mid_end;
    const bool in_mid_phase = opts.local_ba.enable && early_end > 0 &&
                              num_registered >= early_end && num_registered < mid_end;
    bool use_local_ba =
        growth_ba ? num_registered >= std::max(0, early_end - 1) : num_registered > mid_end;
    if (dynamic_early_ba && opts.local_ba.enable && num_registered >= early_end &&
        num_registered <= mid_end) {
      const int max_gap = std::max(
          2, static_cast<int>(std::ceil(opts.global_ba.mid_global_spacing_a +
                                        opts.global_ba.mid_global_spacing_b * num_registered)));
      use_local_ba =
          dynamic_stable_ba_count >= 3 && num_registered - dynamic_last_global_n < max_gap;
    }
    VLOG(1) << "  [ba_phase] n_reg=" << num_registered
            << (adaptive_schedule ? " adaptive"
                : growth_ba       ? " growth"
                : in_late_phase   ? " late"
                : in_mid_phase    ? " mid"
                                  : " early")
            << " use_local=" << use_local_ba;

    auto t_resect0 = Clock::now();
    // Accumulate new track IDs across all successful resections in this SfM iteration
    // so that kBatchNeighbor local BA can see all newly triangulated points.
    std::vector<int> all_new_track_ids;
    std::vector<int> registered_images_buf;
    std::vector<int> new_track_ids_buf;
    registered_images_buf.reserve(4);
    new_track_ids_buf.reserve(2048);
    new_registered_image_indices.reserve(static_cast<size_t>(resection_candidates.size()));
    all_new_track_ids.reserve(4096);
    // Try top-ranked candidates: dry-run PnP on several, then accept the best that
    // passes the hard gate (not the first barely-OK). Prefer preferred_* thresholds.
    struct ResectionTrial {
      int image_index = -1;
      int n_3d2d = 0;
      int inliers = 0;
      double rmse_px = 0.0;
      double ratio = 0.0;
      Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
      Eigen::Vector3d t = Eigen::Vector3d::Zero();
      std::vector<int> pnp_obs_ids;
      std::vector<int> pnp_track_ids;
      std::vector<char> inlier_mask;
      PoseTrial pose_trial;
      bool preferred = false;
      bool adaptive = false;
      bool acceptable = false;
      bool solved = false;
      double score = -1.0;
    };
    const int resection_minliers = opts.resection.min_inliers;
    double resection_min_inlier_ratio = opts.resection.min_inlier_ratio;
    const bool use_large_scene_ratio =
        (n_images >= opts.resection.large_scene_min_images &&
         num_registered >= opts.resection.large_scene_min_registered);
    if (use_large_scene_ratio) {
      resection_min_inlier_ratio =
          std::max(resection_min_inlier_ratio, opts.resection.min_inlier_ratio_large_scene);
    }
    const int max_trials = std::max(1, std::min(opts.resection.max_trials_before_accept,
                                                static_cast<int>(resection_candidates.size())));
    // Dry runs only read the map. Give each candidate its own result slot; evaluate
    // PoseLib candidates concurrently, then score/select/commit in candidate order.
    // The OpenGL backend has a shared context and must remain serial.
    std::vector<ResectionTrial> trial_results(static_cast<size_t>(max_trials));
    const int trial_threads = opts.resection.backend == ResectionBackend::kPoseLib
                                  ? std::max(1, std::min(max_trials, omp_get_max_threads()))
                                  : 1;
    const auto evaluate_trial = [&](int ti) {
      const ResectionCandidate& cand = resection_candidates[static_cast<size_t>(ti)];
      const int im = cand.image_index;
      if (im < 0 || static_cast<size_t>(im) >= image_to_camera_index.size())
        return;
      if (static_cast<size_t>(im) < registered_out->size() &&
          (*registered_out)[static_cast<size_t>(im)])
        return;
      const camera::Intrinsics& K =
          (*cameras)[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
      ResectionTrial& tr = trial_results[static_cast<size_t>(ti)];
      tr.image_index = im;
      if (g_stored_relative_poses) {
        std::vector<DirectMatchCorrespondence> stored_corrs;
        if (pinhole_direct_resection)
          direct_support.collect_correspondences_with_tracks(*store_out, im, *registered_out,
                                                             &stored_corrs);
        StoredGrowthPlacement stored_place;
        const bool stored_ok = try_stored_relative_growth(
            *store_out, im, K, *poses_R_out, *poses_C_out, *registered_out, resection_minliers,
            opts.resection.ransac_max_error_px,
            pinhole_direct_resection ? &stored_corrs : nullptr, &stored_place);
        tr.n_3d2d = stored_place.n_3d2d;
        if (stored_ok) {
          tr.solved = true;
          tr.R = stored_place.R;
          tr.t = stored_place.t;
          tr.inliers = stored_place.inliers;
          tr.rmse_px = stored_place.rmse_px;
          tr.inlier_mask = std::move(stored_place.inlier_mask);
          tr.pnp_obs_ids = std::move(stored_place.obs_ids);
          tr.pnp_track_ids = std::move(stored_place.track_ids);
          LOG(INFO) << "  stored-pose growth image " << im << " from " << stored_place.neighbor
                    << ": scale=" << stored_place.scale << " inliers=" << tr.inliers
                    << " rmse=" << tr.rmse_px;
          return;
        }
        if (has_registered_stored_neighbor(im, *registered_out)) {
          LOG(INFO) << "  stored-pose growth image " << im
                    << ": deferred (3D-2D=" << tr.n_3d2d << ")";
          return;
        }
      }
      if (track_strategy) {
        tr.pose_trial.min_inliers = resection_minliers;
        tr.pose_trial.ransac_max_error_px = opts.resection.ransac_max_error_px;
        tr.pose_trial.post_reproj_thresh_px = opts.resection.post_resection_reproj_thresh_px;
        tr.solved = track_strategy->trial_pose(track_ctx, im, &tr.pose_trial);
        tr.n_3d2d = tr.pose_trial.collected;
        tr.R = tr.pose_trial.R;
        tr.t = tr.pose_trial.t;
        tr.inliers = tr.pose_trial.inliers;
        tr.rmse_px = tr.pose_trial.rmse_px;
        tr.inlier_mask = tr.pose_trial.inlier_mask;
        for (const auto& c : tr.pose_trial.correspondences) {
          tr.pnp_obs_ids.push_back(c.obs_id);
          tr.pnp_track_ids.push_back(c.track_id);
        }
      } else if (pinhole_direct_resection) {
        std::vector<DirectMatchCorrespondence> corrs;
        direct_support.collect_correspondences_with_tracks(*store_out, im, *registered_out, &corrs);
        tr.n_3d2d = static_cast<int>(corrs.size());
        tr.solved = resection_direct_match(
            K, *store_out, im, corrs, &tr.R, &tr.t, resection_minliers,
            opts.resection.ransac_max_error_px, &tr.inliers, &tr.rmse_px, &tr.pnp_obs_ids,
            &tr.inlier_mask);
        tr.pnp_track_ids.assign(tr.pnp_obs_ids.size(), -1);
        for (size_t i = 0; i < tr.pnp_obs_ids.size(); ++i) {
          for (const auto& c : corrs) {
            if (c.obs_id == tr.pnp_obs_ids[i]) {
              tr.pnp_track_ids[i] = c.track_id;
              break;
            }
          }
        }
      } else {
        tr.n_3d2d = cand.num_3d2d > 0 ? cand.num_3d2d : store_out->image_tri_count(im);
        if (camera_aware_project) {
          tr.solved = resection_single_image_camera_aware(
              K, *store_out, im, &tr.R, &tr.t, resection_minliers,
              opts.resection.ransac_max_error_px, &tr.inliers, &tr.rmse_px,
              /*min_inlier_ratio=*/0.0, /*commit_outliers=*/false, &tr.pnp_obs_ids,
              &tr.inlier_mask, nullptr);
        } else {
          tr.solved = resection_single_image(
              K, *store_out, im, &tr.R, &tr.t, resection_minliers,
              opts.resection.ransac_max_error_px, &tr.inliers, &tr.rmse_px,
              /*min_inlier_ratio=*/0.0, /*commit_outliers=*/false, &tr.pnp_obs_ids,
              &tr.inlier_mask, nullptr);
        }
      }
    };
    const auto evaluate_worker = [&](int worker) {
      for (int ti = worker; ti < max_trials; ti += trial_threads)
        evaluate_trial(ti);
    };
    const auto t_trials0 = Clock::now();
    std::vector<std::future<void>> trial_workers;
    trial_workers.reserve(static_cast<size_t>(trial_threads - 1));
    for (int worker = 1; worker < trial_threads; ++worker)
      trial_workers.push_back(std::async(std::launch::async, evaluate_worker, worker));
    evaluate_worker(0);
    for (auto& worker : trial_workers)
      worker.get();
    // A failed trial can still have a usable pose. Most shared tracks of a
    // bridge image are seen by only one registered camera, so the first PnP
    // lacks 3D points. Triangulate those tracks with the trial pose, retry
    // PnP against the original inlier gate, then roll the temporary points back.
    if (g_stored_relative_poses) {
      for (int ti = 0; ti < max_trials; ++ti) {
        ResectionTrial& tr = trial_results[static_cast<size_t>(ti)];
        const int im = tr.image_index;
        if (im < 0 || tr.solved || !has_registered_stored_neighbor(im, *registered_out))
          continue;
        const camera::Intrinsics& K =
            (*cameras)[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
        std::vector<DirectMatchCorrespondence> seed_corrs;
        if (pinhole_direct_resection)
          direct_support.collect_correspondences_with_tracks(*store_out, im, *registered_out,
                                                             &seed_corrs);
        int seed_neighbor = -1;
        InitialPoses relative;
        for (int neighbor : g_stored_relative_poses->neighbors(im)) {
          if (neighbor < 0 || static_cast<size_t>(neighbor) >= registered_out->size() ||
              !(*registered_out)[static_cast<size_t>(neighbor)])
            continue;
          if (seed_neighbor < 0 || std::abs(neighbor - im) < std::abs(seed_neighbor - im)) {
            if (g_stored_relative_poses->relative_pose(neighbor, im, &relative))
              seed_neighbor = neighbor;
          }
        }
        if (seed_neighbor < 0)
          continue;
        const double provisional =
            provisional_registered_baseline(*poses_C_out, *registered_out);
        const Eigen::Matrix3d seed_R =
            relative.R1 * (*poses_R_out)[static_cast<size_t>(seed_neighbor)];
        const Eigen::Vector3d world_direction =
            (*poses_R_out)[static_cast<size_t>(seed_neighbor)].transpose() *
            relative.C1.normalized();
        const Eigen::Vector3d seed_C = (*poses_C_out)[static_cast<size_t>(seed_neighbor)] +
                                       provisional * world_direction.normalized();
        std::vector<int> added_tracks;
        const int added = temporarily_triangulate_candidate_tracks(
            store_out, im, seed_R, seed_C, *poses_R_out, *poses_C_out, *registered_out, *cameras,
            image_to_camera_index, opts.triangulation.min_angle_deg,
            opts.triangulation.commit_reproj_px, &added_tracks);
        if (pinhole_direct_resection) {
          direct_support.sync(*store_out, *registered_out);
          seed_corrs.clear();
          direct_support.collect_correspondences_with_tracks(*store_out, im, *registered_out,
                                                             &seed_corrs);
        }
        StoredGrowthPlacement retry;
        const bool retry_ok =
            added > 0 &&
            try_stored_relative_growth(*store_out, im, K, *poses_R_out, *poses_C_out,
                                       *registered_out, resection_minliers,
                                       opts.resection.ransac_max_error_px,
                                       pinhole_direct_resection ? &seed_corrs : nullptr, &retry);
        LOG(INFO) << "  stored-pose rescue image " << im << " from " << seed_neighbor
                  << ": added_points=" << added << " retry_inliers=" << retry.inliers
                  << " retry_rmse=" << retry.rmse_px << (retry_ok ? " accepted" : " rejected");
        for (int tid : added_tracks)
          store_out->clear_track_xyz(tid);
        if (pinhole_direct_resection)
          direct_support.sync(*store_out, *registered_out);
        if (!retry_ok)
          continue;
        tr.solved = true;
        tr.R = retry.R;
        tr.t = retry.t;
        tr.inliers = retry.inliers;
        tr.rmse_px = retry.rmse_px;
        tr.n_3d2d = retry.n_3d2d;
        tr.pnp_obs_ids = std::move(retry.obs_ids);
        tr.pnp_track_ids = std::move(retry.track_ids);
        tr.inlier_mask = std::move(retry.inlier_mask);
      }
    }
    if (pinhole_direct_resection && !g_stored_relative_poses) {
      const int rescue_floor = std::max(12, resection_minliers / 2);
      for (int ti = 0; ti < max_trials; ++ti) {
        ResectionTrial& tr = trial_results[static_cast<size_t>(ti)];
        const int im = tr.image_index;
        if (im < 0 || tr.solved || tr.n_3d2d < rescue_floor)
          continue;
        const camera::Intrinsics& K =
            (*cameras)[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
        std::vector<DirectMatchCorrespondence> seed_corrs;
        direct_support.collect_correspondences_with_tracks(*store_out, im, *registered_out,
                                                           &seed_corrs);
        Eigen::Matrix3d seed_R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d seed_t = Eigen::Vector3d::Zero();
        int seed_inliers = 0;
        double seed_rmse = 0.0;
        if (!resection_direct_match(K, *store_out, im, seed_corrs, &seed_R, &seed_t, rescue_floor,
                                    opts.resection.ransac_max_error_px, &seed_inliers, &seed_rmse,
                                    nullptr, nullptr) ||
            seed_inliers < rescue_floor || seed_rmse > opts.resection.max_pose_rmse_px)
          continue;
        const Eigen::Vector3d seed_C = -seed_R.transpose() * seed_t;
        std::vector<int> added_tracks;
        const int added = temporarily_triangulate_candidate_tracks(
            store_out, im, seed_R, seed_C, *poses_R_out, *poses_C_out, *registered_out, *cameras,
            image_to_camera_index, opts.triangulation.min_angle_deg,
            opts.triangulation.commit_reproj_px, &added_tracks);
        std::vector<DirectMatchCorrespondence> grown;
        direct_support.sync(*store_out, *registered_out);
        direct_support.collect_correspondences_with_tracks(*store_out, im, *registered_out, &grown);
        Eigen::Matrix3d retry_R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d retry_t = Eigen::Vector3d::Zero();
        int retry_inliers = 0;
        double retry_rmse = 0.0;
        std::vector<int> retry_obs;
        std::vector<char> retry_mask;
        const bool retry_ok =
            added > 0 &&
            resection_direct_match(K, *store_out, im, grown, &retry_R, &retry_t, resection_minliers,
                                   opts.resection.ransac_max_error_px, &retry_inliers, &retry_rmse,
                                   &retry_obs, &retry_mask);
        LOG(INFO) << "  resection rescue image " << im << ": seed_3d2d=" << tr.n_3d2d
                  << " seed_inliers=" << seed_inliers << " added_points=" << added
                  << " retry_3d2d=" << grown.size() << " retry_inliers=" << retry_inliers
                  << " retry_rmse=" << retry_rmse << (retry_ok ? " accepted" : " rejected");
        for (int tid : added_tracks)
          store_out->clear_track_xyz(tid);
        direct_support.sync(*store_out, *registered_out);
        if (!retry_ok)
          continue;
        tr.solved = true;
        tr.R = retry_R;
        tr.t = retry_t;
        tr.inliers = retry_inliers;
        tr.rmse_px = retry_rmse;
        tr.n_3d2d = static_cast<int>(grown.size());
        tr.pnp_obs_ids = std::move(retry_obs);
        tr.inlier_mask = std::move(retry_mask);
        tr.pnp_track_ids.assign(tr.pnp_obs_ids.size(), -1);
        for (size_t i = 0; i < tr.pnp_obs_ids.size(); ++i) {
          for (const auto& c : grown) {
            if (c.obs_id == tr.pnp_obs_ids[i]) {
              tr.pnp_track_ids[i] = c.track_id;
              break;
            }
          }
        }
      }
    }
    // Record wall time, not the sum of concurrent candidate solve times.
    const auto t_trials1 = Clock::now();
    add_ms(&ms_resection, t_trials0, t_trials1);
    add_ms(&ms_resection_trials, t_trials0, t_trials1);
    VLOG(1)
        << "[PERF] resection_trials: "
        << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_trials0).count()
        << "ms  candidates=" << max_trials << " workers=" << trial_threads;

    std::vector<ResectionTrial> trials;
    trials.reserve(static_cast<size_t>(max_trials));
    for (int ti = 0; ti < max_trials; ++ti) {
      ResectionTrial& tr = trial_results[static_cast<size_t>(ti)];
      const int im = tr.image_index;
      if (im < 0)
        continue;
      if (!tr.solved) {
        LOG(INFO) << "  resection image " << im << ": FAILED (trial, 3D-2D=" << tr.n_3d2d
                  << ", inliers=" << tr.inliers << ", rmse=" << tr.rmse_px << ", need "
                  << resection_minliers << ", ratio>=" << resection_min_inlier_ratio << ")";
        continue;
      }
      const ResectionCandidate& cand = resection_candidates[static_cast<size_t>(ti)];
      const camera::Intrinsics& K =
          (*cameras)[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
      tr.ratio =
          !tr.pnp_obs_ids.empty()
              ? static_cast<double>(tr.inliers) / static_cast<double>(tr.pnp_obs_ids.size())
              : (tr.n_3d2d > 0 ? static_cast<double>(tr.inliers) / static_cast<double>(tr.n_3d2d)
                               : 0.0);
      tr.preferred = (tr.inliers >= opts.resection.preferred_min_inliers &&
                      tr.ratio >= opts.resection.preferred_min_inlier_ratio);
      const int image_width = K.width > 0 ? K.width : static_cast<int>(std::ceil(2.0 * K.cx));
      const int image_height = K.height > 0 ? K.height : static_cast<int>(std::ceil(2.0 * K.cy));
      const int inlier_grid_cells =
          track_strategy
              ? track_strategy->inlier_grid_coverage(track_ctx, tr.pose_trial, image_width,
                                                     image_height)
              : resection_inlier_grid_coverage(*store_out, tr.pnp_obs_ids, tr.inlier_mask,
                                               image_width, image_height, 4, 4);
      const bool strict_ok = tr.inliers >= resection_minliers &&
                             tr.ratio >= resection_min_inlier_ratio &&
                             tr.rmse_px <= opts.resection.max_pose_rmse_px &&
                             inlier_grid_cells >= opts.resection.min_inlier_grid_cells;
      tr.adaptive =
          opts.resection.enable_adaptive_acceptance &&
          tr.inliers >= std::max(resection_minliers, opts.resection.adaptive_min_inliers) &&
          tr.ratio >= opts.resection.adaptive_min_inlier_ratio &&
          tr.rmse_px <= opts.resection.adaptive_max_rmse_px &&
          inlier_grid_cells >= opts.resection.min_inlier_grid_cells;
      tr.acceptable = strict_ok || tr.adaptive;
      // Inlier count, ratio, spatial coverage, and RMSE rank candidates that pass the gate.
      const double ratio_factor =
          0.5 + 0.5 * std::min(1.0, tr.ratio / std::max(0.01, resection_min_inlier_ratio));
      const double coverage_factor = 0.5 + 0.5 * std::min(1.0, static_cast<double>(cand.coverage));
      tr.score = static_cast<double>(tr.inliers) * ratio_factor * coverage_factor /
                 (1.0 + tr.rmse_px / 4.0);
      LOG(INFO) << "  resection image " << im << ": TRIAL-OK (3D-2D=" << tr.n_3d2d
                << ", inliers=" << tr.inliers << ", ratio=" << tr.ratio << ", rmse=" << tr.rmse_px
                << ", inlier_grid=" << inlier_grid_cells << ", coverage=" << cand.coverage
                << ", score=" << tr.score << (tr.preferred ? ", preferred" : "")
                << (tr.adaptive ? ", adaptive" : "")
                << (tr.acceptable ? ", acceptable" : ", rejected") << ")";
      trials.push_back(std::move(tr));
    }

    int best_idx = -1;
    {
      auto expansion_of = [&](int image_index) {
        for (const auto& cand : resection_candidates) {
          if (cand.image_index == image_index)
            return cand.expansion;
        }
        return 0;
      };
      int best_pref = -1;
      double best_pref_score = -1.0;
      int best_pref_expansion = -1;
      int best_any = -1;
      double best_any_score = -1.0;
      int best_any_expansion = -1;
      for (int i = 0; i < static_cast<int>(trials.size()); ++i) {
        const auto& tr = trials[static_cast<size_t>(i)];
        if (!tr.acceptable)
          continue;
        const int expansion = track_strategy ? 0 : expansion_of(tr.image_index);
        if (tr.preferred) {
          const bool better_expansion = expansion > best_pref_expansion;
          const bool same_expansion_better_score =
              expansion == best_pref_expansion && tr.score > best_pref_score;
          if (best_pref < 0 || better_expansion || same_expansion_better_score) {
            best_pref_score = tr.score;
            best_pref_expansion = expansion;
            best_pref = i;
          }
        }
        const bool better_any_expansion = expansion > best_any_expansion;
        const bool same_any_expansion_better_score =
            expansion == best_any_expansion && tr.score > best_any_score;
        if (best_any < 0 || better_any_expansion || same_any_expansion_better_score) {
          best_any_score = tr.score;
          best_any_expansion = expansion;
          best_any = i;
        }
      }
      best_idx = (best_pref >= 0) ? best_pref : best_any;
    }

    if (best_idx >= 0) {
      const ResectionTrial& best = trials[static_cast<size_t>(best_idx)];
      registered_images_buf.clear();
      auto t_resect_commit0 = Clock::now();
      // Commit the exact dry-run pose and inlier mask. Re-running randomized PnP here could
      // select a different hypothesis than the one that was scored.
      const int best_im = best.image_index;
      const int best_cam_idx = image_to_camera_index[static_cast<size_t>(best_im)];
      const camera::Intrinsics& best_K = (*cameras)[static_cast<size_t>(best_cam_idx)];
      int n = 0;
      if (track_strategy) {
        TrackUpdate update;
        if (track_strategy->commit_pose(track_ctx, best_im, best.pose_trial, &update)) {
          if (adaptive_schedule) {
            adaptive_schedule->observe_registration(
                num_registered + 1, best_im, *store_out, *registered_out, image_to_camera_index,
                update.attached_observations, update.attached_mask);
          }
          track_strategy->on_registered(track_ctx, best_im);
          registered_images_buf.push_back(best_im);
          n = 1;
        }
      } else {
          const bool committed =
            commit_resection_result(*store_out, best.pnp_obs_ids, best.inlier_mask);
        if (committed) {
          if (pinhole_direct_resection)
            attach_direct_match_inliers(store_out, best.pnp_obs_ids, best.pnp_track_ids,
                                        best.inlier_mask);
          if (logical)
            refiner.observe(*store_out, best_im);
          const Eigen::Vector3d C = -best.R.transpose() * best.t;
          if (opts.resection.post_resection_reproj_thresh_px > 0.0) {
            const int n_pr = prune_resection_observations_reprojection(
                store_out, best_im, best.R, C, best_K,
                opts.resection.post_resection_reproj_thresh_px,
                nullptr);
            if (n_pr > 0)
              VLOG(1) << "  post_resection_reproj: image " << best_im << " pruned " << n_pr
                      << " obs (thr=" << opts.resection.post_resection_reproj_thresh_px << " px)";
          }
          if (static_cast<size_t>(best_im) >= poses_R_out->size())
            poses_R_out->resize(static_cast<size_t>(best_im) + 1);
          if (static_cast<size_t>(best_im) >= poses_C_out->size())
            poses_C_out->resize(static_cast<size_t>(best_im) + 1);
          if (static_cast<size_t>(best_im) >= registered_out->size())
            registered_out->resize(static_cast<size_t>(best_im) + 1);
          (*poses_R_out)[static_cast<size_t>(best_im)] = best.R;
          (*poses_C_out)[static_cast<size_t>(best_im)] = C;
          (*registered_out)[static_cast<size_t>(best_im)] = true;
          if (adaptive_schedule) {
            adaptive_schedule->observe_registration(num_registered + 1, best_im, *store_out,
                                                    *registered_out, image_to_camera_index,
                                                    best.pnp_obs_ids, best.inlier_mask);
          }
          registered_images_buf.push_back(best_im);
          n = 1;
        }
      }
      const auto t_resect_commit1 = Clock::now();
      add_ms(&ms_resection, t_resect_commit0, t_resect_commit1);
      add_ms(&ms_resection_commit, t_resect_commit0, t_resect_commit1);
      LOG(INFO) << "  [resection] picked im=" << best.image_index << " among " << trials.size()
                << "/" << max_trials << " trials (inliers=" << best.inliers
                << ", ratio=" << best.ratio << ", rmse=" << best.rmse_px
                << ", preferred=" << (best.preferred ? 1 : 0) << ")"
                << " trial_workers=" << trial_threads;
      if (n > 0) {
        num_registered += n;
        for (int idx : registered_images_buf)
          new_registered_image_indices.emplace_back(idx);
        VLOG(1) << "[PERF] resection: "
                << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_resect0)
                       .count()
                << "ms  added=" << new_registered_image_indices.size();
        if (VLOG_IS_ON(1)) {
          const PipelineReprojStats st_re =
              compute_pipeline_reproj_stats(*store_out, *poses_R_out, *poses_C_out, *registered_out,
                                            *cameras, image_to_camera_index);
          agent_log_pipeline_reproj_step("after_resection", sfm_iter, num_registered, st_re);
        }
        if (!new_registered_image_indices.empty()) {
          auto t_tri0 = Clock::now();
          new_track_ids_buf.clear();
          double triangle_error_thresh_px = opts.triangulation.commit_reproj_px;
          int n_new_tri = 0;
          if (track_strategy) {
            TrackUpdate update = track_strategy->triangulate(track_ctx, new_registered_image_indices);
            n_new_tri = update.score;
            new_track_ids_buf = std::move(update.new_tracks);
          } else {
            n_new_tri = run_batch_triangulation(
                store_out, new_registered_image_indices, *poses_R_out, *poses_C_out,
                *registered_out, *cameras, image_to_camera_index,
                opts.triangulation.min_angle_deg, &new_track_ids_buf, triangle_error_thresh_px);
          }
          add_ms(&ms_triangulation, t_tri0, Clock::now());
          all_new_track_ids.insert(all_new_track_ids.end(), new_track_ids_buf.begin(),
                                   new_track_ids_buf.end());
          VLOG(1) << "[PERF] triangulation: "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_tri0)
                         .count()
                  << "ms  new_tri=" << n_new_tri;

          if (VLOG_IS_ON(1)) {
            const PipelineReprojStats st_tri =
                compute_pipeline_reproj_stats(*store_out, *poses_R_out, *poses_C_out,
                                              *registered_out, *cameras, image_to_camera_index);
            agent_log_pipeline_reproj_step("after_triangulation", sfm_iter, num_registered, st_tri);
          }
          LOG(INFO) << "  After resection+triangulation: registered=" << num_registered
                    << ", new_tri=" << n_new_tri << ", total_tri=" << count_tri_tracks();
          if (recovery != WeakImageRecovery::kOff) {
            for (int idx : new_registered_image_indices) {
              registration_observations[static_cast<size_t>(idx)] = store_out->image_tri_count(idx);
              if (deregistration_counts[static_cast<size_t>(idx)] > 0)
                ++total_relocalizations;
            }
          }
          if (final_refinement_enabled) {
            auto& h = refinement_history.images[static_cast<size_t>(best_im)];
            h = FisheyeImageHistory{};
            h.pnp_correspondences = best.n_3d2d;
            h.pnp_inliers = best.inliers;
            h.pnp_ratio = best.ratio;
            h.pnp_rmse = best.rmse_px;
            const auto& cs = best.pose_trial.correspondences;
            const bool all_fisheye =
                std::all_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
                  return K.is_fisheye() && !K.is_equirectangular();
                });
            if (track_strategy && all_fisheye && !opts.calibrated_tracks) {
              for (size_t c = 0; c < cs.size() && c < best.pose_trial.inlier_mask.size(); ++c)
                if (best.pose_trial.inlier_mask[c])
                  h.inlier_features.push_back(cs[c].key.feature);
            } else {
              // Read the actual feature from the observation: direct-match trials do not
              // necessarily fill the correspondence key.
              for (size_t c = 0; c < best.pnp_obs_ids.size() && c < best.inlier_mask.size(); ++c) {
                const int o = best.pnp_obs_ids[c];
                if (best.inlier_mask[c] && o >= 0 &&
                    static_cast<size_t>(o) < store_out->num_observations() &&
                    store_out->obs_image_index(o) == static_cast<uint32_t>(best_im))
                  h.inlier_features.push_back(store_out->obs_feature_id(o));
              }
            }
            record_refinement_support(best_im);
          }
          pipeline_hooks.write("registration", new_registered_image_indices.back());
        }
      }
    }

    if (new_registered_image_indices.empty()) {
      // All candidates were found but every one failed PnP-RANSAC.
      // Apply the same BA + kFullScan rescue as the "no candidates" path so that
      // freshly registered cameras improve 3D coverage and unlock these images.
      LOG(INFO) << "  [resection_fail] All " << max_trials << " trial(s) / "
                << resection_candidates.size()
                << " candidate(s) failed PnP-RANSAC (iter=" << sfm_iter << ")";
      if (no_candidate_consecutive >= kMaxNoCandidateRetries) {
        if (!track_strategy && !expansion_last_chance) {
          expansion_last_chance = true;
          LOG(INFO) << "  Last-chance expansion: retrying remaining pinhole candidates after "
                       "resection failure";
          resection_score_cache.invalidate_all();
          no_candidate_consecutive = 0;
          continue;
        }
        LOG(INFO) << "  No progress after " << no_candidate_consecutive
                  << " consecutive retry(s), stopping";
        break;
      }
      ++no_candidate_consecutive;
      LOG(INFO) << "  [resection_fail] retry " << no_candidate_consecutive << "/"
                << kMaxNoCandidateRetries << ": running BA + kFullScan to rescue remaining images";

      // ── Retry BA ─────────────────────────────────────────────────────────
      double rmse_rescue = 0.0;
      auto t_rescue_ba = Clock::now();
      const bool rescue_ba_ok = run_ba_with_outlier_detection(
          store_out, poses_R_out, poses_C_out, *registered_out, image_to_camera_index, cameras,
          anchor_image, num_registered, opts, &rmse_rescue, static_cast<int>(*im1_ptr),
          &snapshot_session, gpu_filter, verify_gpu_filter);
      if (!rescue_ba_ok) {
        LOG(WARNING) << "  [resection_fail_retry] BA failed (RMSE=" << rmse_rescue << " px)";
      } else {
        LOG(INFO) << "  [resection_fail_retry] BA ok (RMSE=" << rmse_rescue << " px), "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() -
                                                                           t_rescue_ba)
                         .count()
                  << "ms";
      }
      add_ms(&ms_global_ba, t_rescue_ba, Clock::now());

      // ── Retry kFullScan triangulation (permissive angle) ─────────────────
      {
        auto t_rescue_fs = Clock::now();
        IncrementalRetriangulationOptions fs_rescue;
        fs_rescue.scope = RetriangulationScope::kFullScan;
        fs_rescue.robust.min_tri_angle_deg = 0.5; // rescue mode: permissive angle
        fs_rescue.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
        fs_rescue.full_scan_commit_reproj_px = opts.triangulation.commit_reproj_px;
        fs_rescue.restore_strict_reproj_px = opts.triangulation.restore_reproj_px;
        const int n_rescue_fs =
            retriangulate(fs_rescue, false, true);
        LOG(INFO) << "  [resection_fail_retry] kFullScan: score=" << n_rescue_fs
                  << "  total_tri=" << count_tri_tracks() << "  "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() -
                                                                           t_rescue_fs)
                         .count()
                  << "ms";
        add_ms(&ms_retriangulation, t_rescue_fs, Clock::now());
      }
      if (rescue_ba_ok)
        record_growth_baseline();

      // Invalidate score cache so choose_resection_candidates re-evaluates all images.
      resection_score_cache.invalidate_all();
      continue; // re-run choose_resection_candidates next iteration
    }
    no_candidate_consecutive = 0; // reset on successful resection
    expansion_last_chance = false;
    double rmse = 0.0;
    if (dynamic_early_ba && use_local_ba && num_registered <= mid_end) {
      const auto masks = opts.intrinsics.fix_masks_per_camera(
          *registered_out, image_to_camera_index, static_cast<int>(cameras->size()), *store_out,
          *cameras, *poses_R_out, *poses_C_out);
      if (masks != dynamic_last_intr_masks) {
        use_local_ba = false;
        LOG(INFO) << "[dynamic_early_ba] n=" << num_registered
                  << " global BA: camera intrinsics phase changed";
      }
    }
    // Scene normalization helper (shared between both branches).
    auto maybe_normalize = [&]() {
      const auto& sn = opts.scene_normalization;
      bool do_normalize = false;
      if (sn.normalize_scene_every_n_sfm_iters > 0 &&
          sfm_iter % sn.normalize_scene_every_n_sfm_iters == 0)
        do_normalize = true;
      if (sn.normalize_scene_every_n_registered_images > 0 &&
          num_registered >= sn.normalize_scene_every_n_registered_images &&
          num_registered % sn.normalize_scene_every_n_registered_images == 0)
        do_normalize = true;
      if (do_normalize)
        normalize_scene_median_tracks_and_poses(store_out, poses_C_out, *registered_out);
    };

    bool ran_global_ba_this_iter = false;
    bool global_ba_ok_this_iter = false;
    if (growth_ba)
      ba_cameras_snapshot.clear();
    if (!use_local_ba) {
      // ── Global-only phase ─────────────────────────────────────────────────
      ran_global_ba_this_iter = true;
      LOG(INFO) << "Running global BA (n=" << num_registered << ")";
      maybe_normalize();
      ba_cameras_snapshot = *cameras; // snapshot before BA for intrinsics-change restore
      auto t_ba0 = Clock::now();
      const bool ok_scheduled_global = run_ba_with_outlier_detection(
          store_out, poses_R_out, poses_C_out, *registered_out, image_to_camera_index, cameras,
          anchor_image, num_registered, opts, &rmse, static_cast<int>(*im1_ptr), &snapshot_session,
          gpu_filter, verify_gpu_filter);
      global_ba_ok_this_iter = ok_scheduled_global;
      if (!ok_scheduled_global) {
        LOG(ERROR) << "Global BA with outlier detection failed.";
      }
      if (dynamic_early_ba && num_registered <= mid_end) {
        const auto masks = opts.intrinsics.fix_masks_per_camera(
            *registered_out, image_to_camera_index, static_cast<int>(cameras->size()), *store_out,
            *cameras, *poses_R_out, *poses_C_out);
        bool stable = ok_scheduled_global && masks == dynamic_last_intr_masks;
        double max_focal_change = 0.0;
        double max_distortion_change = 0.0;
        for (size_t c = 0; c < cameras->size() && c < ba_cameras_snapshot.size(); ++c) {
          const auto& before = ba_cameras_snapshot[c];
          const auto& after = (*cameras)[c];
          if (before.fx > 1.0 && before.fy > 1.0) {
            max_focal_change =
                std::max(max_focal_change, std::max(std::abs(after.fx - before.fx) / before.fx,
                                                    std::abs(after.fy - before.fy) / before.fy));
          }
          max_distortion_change =
              std::max(max_distortion_change,
                       std::max({std::abs(after.k1 - before.k1), std::abs(after.k2 - before.k2),
                                 std::abs(after.k3 - before.k3)}));
          if (std::abs(after.cx - before.cx) > 1.0 || std::abs(after.cy - before.cy) > 1.0 ||
              std::abs(after.p1 - before.p1) > 0.0001 || std::abs(after.p2 - before.p2) > 0.0001)
            stable = false;
        }
        stable = stable && max_focal_change < 0.0005 && max_distortion_change < 0.001;
        dynamic_stable_ba_count = stable ? std::min(3, dynamic_stable_ba_count + 1) : 0;
        dynamic_last_global_n = num_registered;
        dynamic_last_intr_masks = masks;
        LOG(INFO) << "[dynamic_early_ba] n=" << num_registered
                  << " stable_count=" << dynamic_stable_ba_count
                  << " max_focal_delta_pct=" << max_focal_change * 100.0
                  << " max_distortion_delta=" << max_distortion_change;
      }
      if (ok_scheduled_global && opts.local_ba.enable &&
          opts.global_ba.mid_phase_global_linear_spacing &&
          (opts.global_ba.mid_global_spacing_a > 0.0 ||
           opts.global_ba.mid_global_spacing_b > 0.0) &&
          early_end > 0 && num_registered >= early_end && num_registered < mid_end) {
        bump_mid_global_milestone_linear(num_registered, opts.global_ba,
                                         &next_mid_global_registered);
      }
      add_ms(&ms_global_ba, t_ba0, Clock::now());
      VLOG(1) << "[PERF] global_ba: "
              << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_ba0).count()
              << "ms  n=" << num_registered << "  RMSE=" << rmse << " px";
    } else {
      // ── Local BA phase ────────────────────────────────────────────────────
      LOG(INFO) << "Running local BA ( n=" << num_registered << ")";
      if (opts.local_ba.strategy == LocalBAStrategy::kColmap) {
        LOG(INFO) << "  Local BA strategy: COLMAP-style local window optimization";
      } else if (opts.local_ba.strategy == LocalBAStrategy::kBatchNeighbor) {
        LOG(INFO) << "  Local BA strategy: batch neighbor optimization (all registered images)";
      }
      auto t_lba0 = Clock::now();
      BASolverOverrides local_ov{};
      local_ov.num_threads = opts.global_ba.solver_overrides.num_threads;
      local_ov.snapshot_session = &snapshot_session;
      // Local BA warm-starts periodic / full global BA.  Never reuse global BA's optional loose
      // solver_overrides (e.g. intermediate rounds use function_tolerance≈1e-4): enforce Ceres
      // defaults explicitly so local steps converge tightly before the next global solve.
      local_ov.function_tolerance = 1e-6;
      local_ov.gradient_tolerance = 1e-10;
      local_ov.parameter_tolerance = 1e-8;
      if (incremental_strategy)
        incremental_strategy->before_ba(track_ctx);
      const bool local_ba_ok =
          run_local_ba_dispatch(opts.local_ba, anchor_image, num_registered, store_out, poses_R_out,
                                poses_C_out, *registered_out, image_to_camera_index, *cameras,
                                new_registered_image_indices, all_new_track_ids, local_ov, &rmse);
      if (incremental_strategy)
        incremental_strategy->after_ba(track_ctx, false, local_ba_ok);
      add_ms(&ms_local_ba, t_lba0, Clock::now());
      if (!local_ba_ok) {
        LOG(WARNING) << "Local BA failed; falling back to global BA";
        if (dynamic_early_ba)
          dynamic_stable_ba_count = 0;
        if (dynamic_late_ba)
          dynamic_late_stable_count = 0;
        maybe_normalize();
        if (growth_ba)
          ba_cameras_snapshot = *cameras;
        ran_global_ba_this_iter = true;
        auto t_fallback_gba0 = Clock::now();
        global_ba_ok_this_iter = run_ba_with_outlier_detection(
            store_out, poses_R_out, poses_C_out, *registered_out, image_to_camera_index, cameras,
            anchor_image, num_registered, opts, &rmse, static_cast<int>(*im1_ptr),
            &snapshot_session, gpu_filter, verify_gpu_filter);
        if (!global_ba_ok_this_iter) {
          LOG(ERROR) << "Fallback global BA also failed.";
        }
        add_ms(&ms_global_ba, t_fallback_gba0, Clock::now());
      }
      VLOG(1)
          << "[PERF] local_ba: "
          << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_lba0).count()
          << "ms  n=" << num_registered << "  RMSE=" << rmse << " px";

      if (local_ba_ok && opts.triangulation.enable_post_local_ba_retriangulation &&
          !new_registered_image_indices.empty()) {
        auto t_rni = Clock::now();
        IncrementalRetriangulationOptions rni;
        rni.scope = RetriangulationScope::kNewImages;
        rni.restrict_image_indices = new_registered_image_indices;
        rni.robust.min_tri_angle_deg = opts.triangulation.min_angle_deg;
        rni.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
        rni.robust.ransac_inlier_px = opts.triangulation.commit_reproj_px;
        rni.restore_strict_reproj_px = opts.triangulation.restore_reproj_px;
        const int n_rn = retriangulate(rni);
        add_ms(&ms_retriangulation, t_rni, Clock::now());
        VLOG(1)
            << "[PERF] post_local_retri: "
            << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_rni).count()
            << "ms  score=" << n_rn << "  total_tri=" << count_tri_tracks();
      }

      const char* growth_trigger = nullptr;
      int unsettled_group = -1;
      if (growth_ba && local_ba_ok) {
        const auto image_gap = [&](double fraction) {
          return std::clamp(static_cast<int>(std::ceil(growth_last_global_n * fraction)),
                            kGrowthMinImageGap, kGrowthMaxImageGap);
        };
        const int added_images = num_registered - growth_last_global_n;
        if (growth_last_global_n == 0) {
          growth_trigger = "initial_baseline";
        } else if (opts.global_ba.optimize_intrinsics &&
                   current_intrinsics_masks() != growth_last_intrinsics_masks) {
          growth_trigger = "intrinsics_phase";
        } else if (adaptive_schedule && opts.global_ba.optimize_intrinsics &&
                   (unsettled_group = adaptive_schedule->unsettled_group()) >= 0) {
          growth_trigger = "intrinsics_unsettled";
        } else if (adaptive_schedule && adaptive_schedule->has_cross_group_support() &&
                   added_images >= image_gap(kCrossGroupImageFraction)) {
          growth_trigger = "cross_group_growth";
        } else if (added_images >= image_gap(kGrowthImageFraction)) {
          growth_trigger = "image_growth";
        } else if (added_images >= image_gap(kPointTriggerMinImageFraction) &&
                   count_tri_tracks() >=
                       (1.0 + kGrowthPointFraction) * std::max(1, growth_last_global_points)) {
          growth_trigger = "point_growth";
        }
      }
      const bool periodic_extra = growth_ba ? growth_trigger != nullptr
                                            : periodic_global_ba_should_run_after_local(
                                                  num_registered, in_late_phase, opts.global_ba,
                                                  mid_end, &next_periodic_global_registered);
      if (periodic_extra) {
        if (growth_trigger) {
          LOG(INFO) << "Running " << (adaptive_schedule ? "adaptive" : "growth")
                    << " global BA (n=" << num_registered << ") trigger=" << growth_trigger
                    << " unsettled_group=" << unsettled_group
                    << " last_global_n=" << growth_last_global_n << " points=" << count_tri_tracks()
                    << " last_global_points=" << growth_last_global_points;
        } else if (opts.global_ba.periodic_global_linear_spacing &&
                   (opts.global_ba.periodic_global_spacing_a > 0.0 ||
                    opts.global_ba.periodic_global_spacing_b > 0.0)) {
          const double raw_lin =
              opts.global_ba.periodic_global_spacing_a +
              opts.global_ba.periodic_global_spacing_b * static_cast<double>(num_registered);
          const int gap_lin = std::max(1, static_cast<int>(std::ceil(raw_lin)));
          LOG(INFO) << "Running periodic global BA (n=" << num_registered
                    << ")  linear_gap=" << gap_lin
                    << "  spacing=a+b*n with a=" << opts.global_ba.periodic_global_spacing_a
                    << " b=" << opts.global_ba.periodic_global_spacing_b;
        } else {
          LOG(INFO) << "Running periodic global BA (n=" << num_registered
                    << ")  fixed_every_n=" << opts.global_ba.periodic_every_n_images;
        }
        ran_global_ba_this_iter = true;
        maybe_normalize();
        std::vector<Eigen::Matrix3d> before_ba_R;
        std::vector<Eigen::Vector3d> before_ba_C;
        if (ba_correction_diag || dynamic_late_ba) {
          before_ba_R = *poses_R_out;
          before_ba_C = *poses_C_out;
        }
        const int valid_obs_before_ba = dynamic_late_ba ? store_out->num_valid_observations() : 0;
        ba_cameras_snapshot = *cameras; // snapshot before periodic BA
        auto t_gba0 = Clock::now();
        const bool periodic_ok = run_ba_with_outlier_detection(
            store_out, poses_R_out, poses_C_out, *registered_out, image_to_camera_index, cameras,
            anchor_image, num_registered, opts, &rmse, static_cast<int>(*im1_ptr),
            &snapshot_session, gpu_filter, verify_gpu_filter);
        global_ba_ok_this_iter = periodic_ok;
        if (!periodic_ok) {
          LOG(ERROR) << "Periodic global BA failed.";
          if (dynamic_late_ba)
            dynamic_late_stable_count = 0;
        }
        if ((ba_correction_diag || dynamic_late_ba) && periodic_ok) {
          std::vector<double> shifts;
          std::vector<double> angles;
          shifts.reserve(static_cast<size_t>(num_registered));
          angles.reserve(static_cast<size_t>(num_registered));
          for (size_t i = 0;
               i < registered_out->size() && i < before_ba_C.size() && i < poses_C_out->size() &&
               i < before_ba_R.size() && i < poses_R_out->size();
               ++i) {
            if (!(*registered_out)[i])
              continue;
            shifts.push_back(((*poses_C_out)[i] - before_ba_C[i]).norm());
            const Eigen::Matrix3d delta_R = (*poses_R_out)[i] * before_ba_R[i].transpose();
            const double cos_angle = std::clamp((delta_R.trace() - 1.0) * 0.5, -1.0, 1.0);
            angles.push_back(std::acos(cos_angle) * 180.0 / 3.14159265358979323846);
          }
          auto quantile = [](std::vector<double>* values, double fraction) {
            if (values->empty())
              return 0.0;
            auto pos = values->begin() + static_cast<size_t>(fraction * (values->size() - 1));
            std::nth_element(values->begin(), pos, values->end());
            return *pos;
          };
          const double median_shift = quantile(&shifts, 0.5);
          const double median_angle = quantile(&angles, 0.5);
          const double p90_shift = quantile(&shifts, 0.9);
          const double p90_angle = quantile(&angles, 0.9);
          if (ba_correction_diag)
            LOG(INFO) << "[ba_correction] n=" << num_registered
                      << " median_center_shift=" << median_shift
                      << " median_angle_deg=" << median_angle << " p90_center_shift=" << p90_shift
                      << " p90_angle_deg=" << p90_angle;
          if (dynamic_late_ba) {
            double max_focal_change = 0.0;
            double max_distortion_change = 0.0;
            for (size_t c = 0; c < cameras->size() && c < ba_cameras_snapshot.size(); ++c) {
              const auto& before = ba_cameras_snapshot[c];
              const auto& after = (*cameras)[c];
              if (before.fx > 1.0 && before.fy > 1.0)
                max_focal_change = std::max(max_focal_change,
                                            std::max(std::abs(after.fx - before.fx) / before.fx,
                                                     std::abs(after.fy - before.fy) / before.fy));
              max_distortion_change =
                  std::max(max_distortion_change,
                           std::max({std::abs(after.k1 - before.k1), std::abs(after.k2 - before.k2),
                                     std::abs(after.k3 - before.k3)}));
            }
            const double rejected_obs_fraction =
                valid_obs_before_ba > 0
                    ? static_cast<double>(
                          std::max(0, valid_obs_before_ba - store_out->num_valid_observations())) /
                          valid_obs_before_ba
                    : 0.0;
            const bool stable = num_registered >= 1000 && median_shift < 0.0001 &&
                                p90_shift < 0.001 && median_angle < 0.005 && p90_angle < 0.05 &&
                                max_focal_change < 0.0001 && max_distortion_change < 0.001 &&
                                rejected_obs_fraction < 0.005;
            dynamic_late_stable_count = stable ? std::min(2, dynamic_late_stable_count + 1) : 0;
            LOG(INFO) << "[dynamic_late_ba] n=" << num_registered
                      << " stable_count=" << dynamic_late_stable_count
                      << " median_shift=" << median_shift << " p90_shift=" << p90_shift
                      << " max_focal_delta_pct=" << max_focal_change * 100.0
                      << " max_distortion_delta=" << max_distortion_change
                      << " rejected_obs_pct=" << rejected_obs_fraction * 100.0;
          }
        }
        add_ms(&ms_global_ba, t_gba0, Clock::now());
        VLOG(1)
            << "[PERF] periodic_global_ba: "
            << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_gba0).count()
            << "ms  n=" << num_registered << "  RMSE=" << rmse << " px";
        if (!growth_ba && periodic_ok && opts.global_ba.periodic_global_linear_spacing &&
            (opts.global_ba.periodic_global_spacing_a > 0.0 ||
             opts.global_ba.periodic_global_spacing_b > 0.0)) {
          bump_periodic_global_milestone_linear(num_registered, opts.global_ba,
                                                &next_periodic_global_registered);
          if (dynamic_late_ba && dynamic_late_stable_count >= 2) {
            const int baseline_gap = next_periodic_global_registered - num_registered;
            next_periodic_global_registered =
                num_registered + static_cast<int>(std::ceil(1.5 * baseline_gap));
            LOG(INFO) << "[dynamic_late_ba] next_global_n=" << next_periodic_global_registered
                      << " baseline_gap=" << baseline_gap;
          }
        }
      }
    }
    // Intrinsics-change observation restore: if any camera's focal length changed significantly
    // during the global BA above, re-evaluate kRestorable deleted observations from that camera.
    // These are observations that were rejected by reject_outliers_multiview under wrong intrinsics
    // and may now have acceptable reprojection error under the updated intrinsics.
    // Uses the per-image obs index so only observations from affected cameras are scanned.
    if (opts.triangulation.enable_intrinsics_change_restore && !ba_cameras_snapshot.empty()) {
      const int n_cam_models = static_cast<int>(cameras->size());
      std::unordered_set<int> changed_cams;
      for (int c = 0; c < n_cam_models && c < static_cast<int>(ba_cameras_snapshot.size()); ++c) {
        const double prev_fx = ba_cameras_snapshot[static_cast<size_t>(c)].fx;
        const double cur_fx = (*cameras)[static_cast<size_t>(c)].fx;
        if (prev_fx > 1.0 && std::abs(cur_fx - prev_fx) / prev_fx >
                                 opts.triangulation.intrinsics_change_restore_threshold)
          changed_cams.insert(c);
      }
      if (!changed_cams.empty()) {
        auto t_restore0 = Clock::now();
        const int n_restored =
            track_strategy
                ? track_strategy
                      ->restore_after_intrinsics_change(track_ctx, changed_cams,
                                                        opts.triangulation.restore_reproj_px)
                      .score
                : restore_observations_from_cameras(
                      store_out, *poses_R_out, *poses_C_out, *registered_out, *cameras,
                      image_to_camera_index, changed_cams, opts.triangulation.restore_reproj_px);
        LOG(INFO) << "  Intrinsics-change restore: recovered " << n_restored << " obs from "
                  << changed_cams.size() << " changed camera(s) (thresh="
                  << opts.triangulation.intrinsics_change_restore_threshold * 100.0 << "%)";
        VLOG(1) << "[PERF] intrinsics_restore: "
                << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_restore0)
                       .count()
                << "ms";
      }
    }

    if (ran_global_ba_this_iter && opts.triangulation.enable_full_scan_after_global_ba) {
      auto t_pfs = Clock::now();
      IncrementalRetriangulationOptions fs_opts;
      fs_opts.scope = RetriangulationScope::kFullScan;
      fs_opts.robust.min_tri_angle_deg = opts.triangulation.min_angle_deg;
      fs_opts.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
      fs_opts.full_scan_commit_reproj_px = opts.triangulation.commit_reproj_px;
      fs_opts.restore_strict_reproj_px = opts.triangulation.restore_reproj_px;
      const int n_fs = retriangulate(fs_opts);
      add_ms(&ms_retriangulation, t_pfs, Clock::now());
      LOG(INFO) << "  Post-global-BA retriangulation (full_scan): score=" << n_fs
                << "  total_tri=" << count_tri_tracks();
      VLOG(1) << "[PERF] post_global_full_scan_retri: "
              << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_pfs).count()
              << "ms";
    }

    // Periodic re-triangulation: recover tracks flagged by outlier rejection.
    // ── Periodic kPendingOnly re-triangulation ────────────────────────────────
    // Drains the pending queue (tracks flagged when BA outlier rejection deleted observations).
    // After Fix-2 (mark_observation_deleted_restorable), these tracks retain their observations
    // as kRestorable so triangulate_track_common(include_deleted_restorable=true) can succeed.
    if (num_registered > 3 && opts.triangulation.retriangulation_every_n_iters > 0 &&
        sfm_iter % opts.triangulation.retriangulation_every_n_iters == 0) {
      auto t_retri = Clock::now();
      IncrementalRetriangulationOptions retri_opts;
      retri_opts.scope = RetriangulationScope::kPendingOnly;
      retri_opts.robust.min_tri_angle_deg = opts.triangulation.min_angle_deg;
      retri_opts.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
      retri_opts.restore_strict_reproj_px = 4.0;

      int n_retri = retriangulate(retri_opts);
      add_ms(&ms_retriangulation, t_retri, Clock::now());
      LOG(INFO)
          << "[PERF] periodic_retri: "
          << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_retri).count()
          << "ms  re_tri=" << n_retri << "  total_tri=" << count_tri_tracks();
    }

    // ── Periodic kFullScan re-triangulation ───────────────────────────────────
    // Independent of global BA frequency.  Catches lag tracks: tracks visible in multiple
    // recently-registered cameras that couldn't be triangulated when those cameras were first
    // added (not enough views yet), but are now triangulable with the current pose set.
    //
    // Skip if we already ran a full_scan via enable_full_scan_after_global_ba this iteration,
    // to avoid doing two consecutive full scans in the same iter.
    if (!ran_global_ba_this_iter && opts.triangulation.full_scan_every_n_iters > 0 &&
        num_registered > 3 && sfm_iter % opts.triangulation.full_scan_every_n_iters == 0) {
      auto t_pfs2 = Clock::now();
      IncrementalRetriangulationOptions fs2_opts;
      fs2_opts.scope = RetriangulationScope::kFullScan;
      fs2_opts.robust.min_tri_angle_deg = opts.triangulation.min_angle_deg;
      fs2_opts.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
      fs2_opts.full_scan_commit_reproj_px = opts.triangulation.commit_reproj_px;
      fs2_opts.restore_strict_reproj_px = opts.triangulation.restore_reproj_px;
      const int n_fs2 = retriangulate(fs2_opts);
      add_ms(&ms_retriangulation, t_pfs2, Clock::now());
      LOG(INFO) << "  Periodic full_scan retriangulation: score=" << n_fs2
                << "  total_tri=" << count_tri_tracks();
      VLOG(1)
          << "[PERF] periodic_full_scan_retri: "
          << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_pfs2).count()
          << "ms";
    }

    if (track_strategy && global_ba_ok_this_iter)
      track_strategy->refine_after_global_ba(track_ctx);
    else if (incremental_strategy && !ran_global_ba_this_iter)
      incremental_strategy->refine_after_global_ba(track_ctx);
    else if (logical && global_ba_ok_this_iter)
      refiner.refine(*store_out, *poses_R_out, *poses_C_out, *registered_out, *cameras,
                     image_to_camera_index);
    if (ran_global_ba_this_iter)
      recover_images();
    // Use the post-cleanup point count so points restored by this BA do not trigger the next one.
    if (global_ba_ok_this_iter)
      record_growth_baseline();

    // Debug snapshot callback — fires every N iters if configured.
    if (opts.debug.snapshot_every_n_iters > 0 &&
        sfm_iter % opts.debug.snapshot_every_n_iters == 0 && opts.debug.on_snapshot) {
      opts.debug.on_snapshot(sfm_iter, num_registered, *poses_R_out, *poses_C_out, *registered_out,
                             *store_out);
    }

    {
      const uint64_t d_ch = ms_choose_candidates - iter_ms_choose_t0;
      const uint64_t d_re = ms_resection - iter_ms_resect_t0;
      const uint64_t d_tr = ms_triangulation - iter_ms_tri_t0;
      const uint64_t d_lb = ms_local_ba - iter_ms_lba_t0;
      const uint64_t d_gb = ms_global_ba - iter_ms_gba_t0;
      const uint64_t d_rt = ms_retriangulation - iter_ms_retri_t0;
      const uint64_t d_tot = d_ch + d_re + d_tr + d_lb + d_gb + d_rt;
      LOG(INFO) << "[timing][iter] iter=" << sfm_iter << "  n_reg=" << num_registered
                << "  total=" << d_tot << "ms"
                << "  choose=" << d_ch << "ms"
                << "  resect=" << d_re << "ms"
                << "  tri=" << d_tr << "ms"
                << "  lba=" << d_lb << "ms"
                << "  gba=" << d_gb << "ms"
                << "  retri=" << d_rt << "ms";
    }
  }
  VLOG(1) << "[PERF] main_loop total: "
          << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - pipeline_start)
                 .count()
          << "ms  iters=" << sfm_iter;
  {
    const uint64_t ms_pipe_total = ms_choose_candidates + ms_resection + ms_triangulation +
                                   ms_local_ba + ms_global_ba + ms_retriangulation;
    const auto pct = [&](uint64_t ms) -> int {
      return ms_pipe_total > 0 ? static_cast<int>(100.0 * static_cast<double>(ms) /
                                                  static_cast<double>(ms_pipe_total))
                               : 0;
    };
    LOG(INFO) << "[timing][pipeline] total=" << ms_pipe_total
              << "ms  choose=" << ms_choose_candidates << "ms(" << pct(ms_choose_candidates)
              << "%) resection=" << ms_resection << "ms(" << pct(ms_resection)
              << "%) triangulation=" << ms_triangulation << "ms(" << pct(ms_triangulation)
              << "%) local_ba=" << ms_local_ba << "ms(" << pct(ms_local_ba)
              << "%) global_ba=" << ms_global_ba << "ms(" << pct(ms_global_ba)
              << "%) retriangulation=" << ms_retriangulation << "ms(" << pct(ms_retriangulation)
              << "%)";
    LOG(INFO) << "[timing][resection] trials=" << ms_resection_trials
              << "ms commit=" << ms_resection_commit << "ms";
  }

  // Drain any remaining pending-queue tracks before final BA.
  IncrementalRetriangulationOptions retri_opts_pre;
  retri_opts_pre.scope = RetriangulationScope::kPendingOnly;
  retri_opts_pre.robust.min_tri_angle_deg = opts.triangulation.min_angle_deg;
  retri_opts_pre.robust.max_tri_angle_deg = opts.triangulation.max_angle_deg;
  retri_opts_pre.restore_strict_reproj_px = 4.0;
  retriangulate(retri_opts_pre, true);
  LOG(INFO) << "Pre-final-BA retriangulation done. total_tri=" << count_tri_tracks();

  if (track_strategy)
    track_strategy->finish(track_ctx);
  else if (logical && !refiner.pending.empty())
    refiner.refine(*store_out, *poses_R_out, *poses_C_out, *registered_out, *cameras,
                   image_to_camera_index);
  LOG(INFO) << "Running final global BA...";
  double rmse = 0.0;
  run_ba_with_outlier_detection(store_out, poses_R_out, poses_C_out, *registered_out,
                                image_to_camera_index, cameras, anchor_image, num_registered, opts,
                                &rmse, static_cast<int>(*im1_ptr), &snapshot_session, gpu_filter,
                                verify_gpu_filter);
  LOG(INFO) << "Final BA RMSE=" << rmse << " px";

  // ── Post-BA cleanup ───────────────────────────────────────────────────────
  // No kFullScan retriangulation here: final BA already rejected outliers at a tight threshold
  // (~4 px); a kFullScan pass would attempt to re-triangulate those same cleared tracks at a
  // looser commit_reproj_px (16 px default), causing tug-of-war.
  // kSkipFromBA track refinement (fixed-pose Ceres) is performed internally by
  // run_ba_with_outlier_detection; calling it again here is redundant.
  // ── Post-BA cleanup ───────────────────────────────────────────────────────
  // No kFullScan retriangulation here: final BA already rejected outliers at a tight threshold
  // (~4 px); a kFullScan pass would attempt to re-triangulate those same cleared tracks at a
  // looser commit_reproj_px (16 px default), causing tug-of-war.  Instead we only:
  //   (a) refine kSkipFromBA track positions with fixed-pose Ceres (they never entered BA),
  //   (b) apply the same strict outlier rejection to any newly refined points.
  if (opts.global_ba.ba_fixed_pose_optimize_skipped &&
      (opts.global_ba.ba_grid_subset || opts.global_ba.skip_2degree_tracks)) {
    double skip_rmse = 0.0;
    retri_skipped_tracks_fixed_pose(store_out, *poses_R_out, *poses_C_out, *registered_out,
                                    image_to_camera_index, *cameras,
                                    opts.global_ba.ba_fixed_pose_max_iterations, &skip_rmse,
                                    opts.global_ba.solver_overrides.num_threads, &snapshot_session);
    LOG(INFO) << "Post-final fixed-pose BA (skipped tracks): RMSE=" << skip_rmse << " px";
  }

  {
    const auto cleanup_start = std::chrono::steady_clock::now();
    const double strict_thr = opts.outlier.threshold_px;
    const auto cpu_reproj = [&]() {
      return reject_outliers_multiview(store_out, *poses_R_out, *poses_C_out, *registered_out,
                                       *cameras, image_to_camera_index, strict_thr);
    };
    const auto cpu_angle = [&]() {
      return reject_outliers_angle_multiview(store_out, *poses_R_out, *poses_C_out, *registered_out,
                                             opts.outlier.min_angle_deg,
                                             opts.outlier.max_angle_deg);
    };
    const auto cpu_depth = [&]() {
      return reject_outliers_depth(store_out, *poses_R_out, *poses_C_out, *registered_out,
                                   opts.outlier.max_depth_factor, cameras, &image_to_camera_index);
    };
    int rej = 0;
#ifdef HAVE_CUDA
    const bool scene_needs_cpu_depth =
        cameras && std::any_of(cameras->begin(), cameras->end(), [](const camera::Intrinsics& K) {
          return K.is_fisheye() || K.is_equirectangular();
        });
    if (gpu_filter && num_registered >= 100 && !scene_needs_cpu_depth) {
      std::vector<cuda::BAFilterImage> images;
      std::vector<cuda::BAFilterDeletion> gpu_deletions, cpu_deletions;
      const bool projected =
          project_scene_on_gpu(*gpu_filter, *store_out, *poses_R_out, *poses_C_out, *registered_out,
                               image_to_camera_index, *cameras, &images, nullptr);
      const auto filter = [&](const char* stage, bool ok, bool depth, const auto& cpu) {
        if (!ok)
          LOG(WARNING) << "[gpu_ba_filter] " << stage << " failed; using CPU";
        return apply_scene_filter(*store_out, *registered_out, stage, ok, verify_gpu_filter, depth,
                                  &gpu_deletions, &cpu_deletions, cpu);
      };
      rej += filter("final reprojection",
                    projected && gpu_filter->reprojection(strict_thr, &gpu_deletions), false,
                    cpu_reproj);
      if (opts.outlier.min_angle_deg > 0.0) {
        constexpr double radians_per_degree = 3.141592653589793 / 180.0;
        rej += filter("final angle",
                      projected &&
                          gpu_filter->angle(
                              *store_out, std::cos(opts.outlier.min_angle_deg * radians_per_degree),
                              std::cos(opts.outlier.max_angle_deg * radians_per_degree),
                              &gpu_deletions),
                      false, cpu_angle);
      }
      rej += filter(
          "final depth",
          projected && gpu_filter->depth(*store_out, opts.outlier.max_depth_factor, &gpu_deletions),
          true, cpu_depth);
    } else
#endif
    {
      rej += cpu_reproj();
      rej += cpu_angle();
      rej += cpu_depth();
    }
    LOG(INFO) << "[timing][final_outlier_cleanup] elapsed="
              << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                           cleanup_start)
                     .count()
              << "ms";
    LOG(INFO) << "Post-final outlier cleanup: strict_thr=" << strict_thr << " px  rejected=" << rej
              << "  total_tri=" << count_tri_tracks();
  }

  if (incremental_strategy) {
    incremental_strategy->final_cleanup(track_ctx);
    if (recovery == WeakImageRecovery::kColmap && num_registered >= 20) {
      for (int im = 0; im < n_images; ++im) {
        if ((*registered_out)[static_cast<size_t>(im)] && im != static_cast<int>(local_im0) &&
            im != static_cast<int>(local_im1) && store_out->image_tri_count(im) == 0 &&
            deregistration_counts[static_cast<size_t>(im)] < 2) {
          incremental_strategy->release_image(track_ctx, im);
          --num_registered;
          ++total_deregistrations;
        }
      }
    }
    if (!incremental_strategy->validate(track_ctx))
      return false;
  }
  if (track_strategy && (incremental_strategy || recovery != WeakImageRecovery::kOff)) {
    LOG(INFO) << "[image_recovery] deregistrations=" << total_deregistrations
              << " relocalizations=" << total_relocalizations;
  }
  if (incremental_strategy) {
    const auto& st = incremental_strategy->stats();
    const auto ms = verified_matches.stats();
    LOG(INFO) << "[incremental_tracks] created=" << st.created_tracks
              << " continued=" << st.continued_observations
              << " completed=" << st.completed_observations << " merged=" << st.merged_tracks
              << " released=" << st.released_observations
              << " completion_budget_hits=" << st.completion_budget_hits
              << " triangulation_s=" << st.triangulation_s
              << " completion_s=" << st.completion_s << " merge_s=" << st.merge_s
              << " match_reads=" << ms.reads << " match_cache_hits=" << ms.hits
              << " match_bytes_read=" << ms.bytes_read;
  }
  if (final_refinement_enabled) {
    set_fisheye_support_history(nullptr);
    if (!finish_refinement()) {
      LOG(ERROR) << "Final fisheye refinement failed";
      return false;
    }
  }
  pipeline_hooks.write("final");

  // ── Diagnostic: report unregistered images ───────────────────────────────
  // For each image that was never registered, log:
  //   - 3D-2D match count (how many triangulated tracks it observes)
  //   - All ViewGraph pairs it has, with both neighbors' registration status,
  //     F/E/twoview quality so we can judge if the root cause is bad matches.
  {
    const int n_total = store_out->num_images();
    std::vector<int> unregistered_imgs;
    unregistered_imgs.reserve(static_cast<size_t>(n_total));
    for (int i = 0; i < n_total; ++i) {
      if (!(*registered_out)[static_cast<size_t>(i)])
        unregistered_imgs.push_back(i);
    }
    if (unregistered_imgs.empty()) {
      LOG(INFO) << "[unregistered_diag] All " << n_total << " images registered.";
    } else {
      LOG(INFO) << "[unregistered_diag] " << unregistered_imgs.size() << "/" << n_total
                << " images NOT registered.";
      if (VLOG_IS_ON(1)) {
        // Expensive deep diagnostics are only enabled at verbose level.
        std::vector<int> match_3d2d(static_cast<size_t>(n_total), 0);
        const int n_tracks = static_cast<int>(store_out->num_tracks());
        for (int t = 0; t < n_tracks; ++t) {
          if (!store_out->is_track_valid(t) || !store_out->track_has_triangulated_xyz(t))
            continue;
          const auto& track_obs_ids = store_out->track_all_obs_ids_view(t);
          for (int obs_id : track_obs_ids) {
            if (!store_out->is_obs_valid(obs_id))
              continue;
            const int image_index = static_cast<int>(store_out->obs_image_index(obs_id));
            if (image_index >= 0 && image_index < n_total)
              match_3d2d[static_cast<size_t>(image_index)]++;
          }
        }
        VLOG(1) << "[unregistered_diag] verbose pair-wise diagnostics:";
        for (int im : unregistered_imgs) {
          VLOG(1) << "  img=" << im << "  3d2d_obs=" << match_3d2d[static_cast<size_t>(im)];
          int n_pairs = 0;
          int n_F_ok = 0, n_E_ok = 0, n_twoview_ok = 0, n_stable = 0;
          int max_F_inliers = 0, max_valid_pts = 0;
          for (size_t pi = 0; pi < view_graph.num_pairs(); ++pi) {
            const PairGeoInfo& pg = view_graph.pair_at(pi);
            const int other =
                (static_cast<int>(pg.image1_index) == im)
                    ? static_cast<int>(pg.image2_index)
                    : (static_cast<int>(pg.image2_index) == im ? static_cast<int>(pg.image1_index)
                                                               : -1);
            if (other < 0)
              continue;
            ++n_pairs;
            if (pg.F_ok)
              ++n_F_ok;
            if (pg.E_ok)
              ++n_E_ok;
            if (pg.twoview_ok)
              ++n_twoview_ok;
            if (pg.stable)
              ++n_stable;
            max_F_inliers = std::max(max_F_inliers, pg.F_inliers);
            max_valid_pts = std::max(max_valid_pts, pg.num_valid_points);
            const bool other_registered =
                other < n_total && (*registered_out)[static_cast<size_t>(other)];
            VLOG(1) << "    pair(" << im << "," << other << ")"
                    << "  F_ok=" << pg.F_ok << "  F_inliers=" << pg.F_inliers
                    << "  E_ok=" << pg.E_ok << "  twoview_ok=" << pg.twoview_ok
                    << "  stable=" << pg.stable << "  valid_pts=" << pg.num_valid_points
                    << "  degenerate=" << pg.is_degenerate
                    << "  other_registered=" << other_registered;
          }
          VLOG(1) << "  img=" << im << "  summary: pairs=" << n_pairs << "  F_ok=" << n_F_ok
                  << "  E_ok=" << n_E_ok << "  twoview_ok=" << n_twoview_ok
                  << "  stable=" << n_stable << "  max_F_inliers=" << max_F_inliers
                  << "  max_valid_pts=" << max_valid_pts;
        }
      }
    }
  }

  return true;
}

} // namespace sfm
} // namespace insight
