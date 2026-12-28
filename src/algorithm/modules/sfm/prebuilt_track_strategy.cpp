#include "prebuilt_track_strategy.h"

#include "resection.h"
#include <Eigen/LU>
#include <glog/logging.h>

namespace insight {
namespace sfm {

PrebuiltTrackStrategy::PrebuiltTrackStrategy(DirectMatchSupport* support,
                                             LogicalTrackRefiner* refiner, bool logical,
                                             double min_tri_angle_deg, double commit_reproj_px)
    : support_(support), refiner_(refiner), logical_(logical),
      min_tri_angle_deg_(min_tri_angle_deg), commit_reproj_px_(commit_reproj_px) {}

bool PrebuiltTrackStrategy::initialize(TrackContext&, const ViewGraph&, InitialState* state) {
  return state && state->prebuilt_initialize && state->prebuilt_initialize(state);
}

std::vector<ResectionCandidate>
PrebuiltTrackStrategy::choose_candidates(TrackContext& ctx, const CandidateOptions& o) {
  if (!o.excluded)
    return choose_fisheye_direct_match_resection_candidates(
        *ctx.store, *support_, *ctx.registered, *ctx.cameras, *ctx.image_to_camera, o.min_3d2d,
        o.max_candidates, o.min_coverage, o.pyramid_levels);
  std::vector<bool> registered = *ctx.registered;
  for (size_t i = 0; i < registered.size() && i < o.excluded->size(); ++i)
    if ((*o.excluded)[i])
      registered[i] = true;
  return choose_fisheye_direct_match_resection_candidates(
      *ctx.store, *support_, registered, *ctx.cameras, *ctx.image_to_camera, o.min_3d2d,
      o.max_candidates, o.min_coverage, o.pyramid_levels);
}

bool PrebuiltTrackStrategy::trial_pose(const TrackContext& ctx, int image, PoseTrial* trial) const {
  const camera::Intrinsics& K =
      (*ctx.cameras)[static_cast<size_t>((*ctx.image_to_camera)[static_cast<size_t>(image)])];
  std::vector<DirectMatchCorrespondence> corrs;
  support_->collect_correspondences(*ctx.store, image, *ctx.registered, &corrs);
  trial->collected = static_cast<int>(corrs.size());
  std::vector<int> obs_ids;
  const bool solved = resection_direct_match(
      K, *ctx.store, image, corrs, &trial->R, &trial->t, trial->min_inliers,
      trial->ransac_max_error_px, &trial->inliers, &trial->rmse_px, &obs_ids, &trial->inlier_mask);
  trial->correspondences.assign(obs_ids.size(), PoseCorrespondence{});
  for (size_t i = 0; i < obs_ids.size(); ++i) {
    auto& out = trial->correspondences[i];
    out.key.image = static_cast<uint32_t>(image);
    out.obs_id = obs_ids[i];
    for (const auto& c : corrs) {
      if (c.obs_id == obs_ids[i]) {
        out.track_id = c.track_id;
        break;
      }
    }
  }
  return solved;
}

bool PrebuiltTrackStrategy::commit_pose(TrackContext& ctx, int image, const PoseTrial& trial,
                                        TrackUpdate* update) {
  TrackStore* store = ctx.store;
  std::vector<int> obs_ids, track_ids;
  obs_ids.reserve(trial.correspondences.size());
  track_ids.reserve(trial.correspondences.size());
  for (const auto& c : trial.correspondences) {
    obs_ids.push_back(c.obs_id);
    track_ids.push_back(c.track_id);
  }
  if (!commit_resection_result(*store, obs_ids, trial.inlier_mask))
    return false;
  std::vector<int> attached_inliers;
  attach_direct_match_inliers(store, obs_ids, track_ids, trial.inlier_mask);
  for (size_t i = 0; i < obs_ids.size(); ++i) {
    if (!trial.inlier_mask[i])
      continue;
    const int oid = obs_ids[i];
    if (store->is_obs_valid(oid) && store->obs_track_id(oid) == track_ids[i])
      attached_inliers.push_back(oid);
  }
  const Eigen::Vector3d C = -trial.R.transpose() * trial.t;
  const auto& K =
      (*ctx.cameras)[static_cast<size_t>((*ctx.image_to_camera)[static_cast<size_t>(image)])];
  if (trial.post_reproj_thresh_px > 0.0) {
    const int n_pr = prune_resection_observations_reprojection(
        store, image, trial.R, C, K, trial.post_reproj_thresh_px, &attached_inliers);
    if (n_pr > 0)
      VLOG(1) << "  post_resection_reproj: image " << image << " pruned " << n_pr
              << " obs (thr=" << trial.post_reproj_thresh_px << " px)";
  }
  const size_t im = static_cast<size_t>(image);
  if (im >= ctx.R->size())
    ctx.R->resize(im + 1);
  if (im >= ctx.C->size())
    ctx.C->resize(im + 1);
  if (im >= ctx.registered->size())
    ctx.registered->resize(im + 1);
  (*ctx.R)[im] = trial.R;
  (*ctx.C)[im] = C;
  (*ctx.registered)[im] = true;
  if (update) {
    update->attached_observations = std::move(obs_ids);
    update->attached_mask = trial.inlier_mask;
    update->added_observations = static_cast<int>(attached_inliers.size());
  }
  return true;
}

void PrebuiltTrackStrategy::on_registered(TrackContext& ctx, int image) {
  if (logical_)
    refiner_->observe(*ctx.store, image);
}

TrackUpdate PrebuiltTrackStrategy::triangulate(TrackContext& ctx, const std::vector<int>& images) {
  TrackUpdate u;
  u.score = run_batch_triangulation(ctx.store, images, *ctx.R, *ctx.C, *ctx.registered,
                                    *ctx.cameras, *ctx.image_to_camera, min_tri_angle_deg_,
                                    &u.new_tracks, commit_reproj_px_);
  return u;
}

TrackUpdate PrebuiltTrackStrategy::refine(TrackContext& ctx, const RefineRequest& request) {
  TrackUpdate u;
  u.score = run_retriangulation(ctx.store, *ctx.R, *ctx.C, *ctx.registered, *ctx.cameras,
                                *ctx.image_to_camera, request.prebuilt);
  return u;
}

TrackUpdate PrebuiltTrackStrategy::after_ba(TrackContext&, bool, bool) { return {}; }

TrackUpdate PrebuiltTrackStrategy::refine_after_global_ba(TrackContext& ctx) {
  if (logical_)
    refiner_->refine(*ctx.store, *ctx.R, *ctx.C, *ctx.registered, *ctx.cameras,
                     *ctx.image_to_camera);
  return {};
}

TrackUpdate PrebuiltTrackStrategy::restore_after_intrinsics_change(
    TrackContext& ctx, const std::unordered_set<int>& changed, double threshold_px) {
  TrackUpdate u;
  u.score = restore_observations_from_cameras(ctx.store, *ctx.R, *ctx.C, *ctx.registered,
                                              *ctx.cameras, *ctx.image_to_camera, changed,
                                              threshold_px);
  return u;
}

TrackUpdate PrebuiltTrackStrategy::finish(TrackContext& ctx) {
  if (logical_ && !refiner_->pending.empty())
    refiner_->refine(*ctx.store, *ctx.R, *ctx.C, *ctx.registered, *ctx.cameras,
                     *ctx.image_to_camera);
  return {};
}

TrackUpdate PrebuiltTrackStrategy::release_image(TrackContext& ctx, int image) {
  TrackUpdate u;
  TrackStore& s = *ctx.store;
  if (image < 0 || image >= s.num_images())
    return u;
  (*ctx.registered)[static_cast<size_t>(image)] = false;
  const std::vector<int> ids = s.image_all_obs_ids_view(image);
  for (int oid : ids) {
    if (!s.is_obs_valid(oid))
      continue;
    const int tid = s.obs_track_id(oid);
    if (!s.is_track_valid(tid) || !s.track_has_triangulated_xyz(tid))
      continue;
    // Keep the 2D feature available for relocalization in a separate, untriangulated track.
    const int detached = s.add_track(0, 0, 0);
    if (!s.reassign_observation(oid, detached)) {
      s.mark_track_deleted(detached);
      continue;
    }
    ++u.released_observations;
    int remaining = 0;
    for (int other : s.track_all_obs_ids_view(tid)) {
      if (s.is_obs_valid(other)) {
        const uint32_t im = s.obs_image_index(other);
        if (im < ctx.registered->size() && (*ctx.registered)[im])
          ++remaining;
      }
    }
    if (remaining < 2)
      s.clear_track_xyz(tid);
  }
  if (support_ && support_->ready())
    support_->sync(s, *ctx.registered);
  return u;
}

bool PrebuiltTrackStrategy::validate(const TrackContext& ctx) const {
  return ctx.store && ctx.R && ctx.C && ctx.registered && ctx.cameras && ctx.image_to_camera;
}

int PrebuiltTrackStrategy::inlier_grid_coverage(const TrackContext& ctx, const PoseTrial& trial,
                                                int width, int height) const {
  std::vector<int> ids;
  ids.reserve(trial.correspondences.size());
  for (const auto& c : trial.correspondences)
    ids.push_back(c.obs_id);
  return resection_inlier_grid_coverage(*ctx.store, ids, trial.inlier_mask, width, height, 4, 4);
}

} // namespace sfm
} // namespace insight
