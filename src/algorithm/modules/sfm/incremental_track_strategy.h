#pragma once

#include "feature_catalog.h"
#include "track_strategy.h"
#include <array>
#include <set>
#include <string>
#include <unordered_map>

namespace insight {
namespace sfm {

struct IncrementalInitializationOptions {
  int min_tracks = 50;
  int min_num_inliers = 100;
  double max_forward_motion = 0.95;
  double min_angle_deg = 2.0;
  double min_median_angle_deg = 5.0;
  int max_trials = 200;
  std::vector<double> median_angle_schedule;
};

struct IncrementalTrackStats {
  uint64_t created_tracks = 0;
  uint64_t continued_observations = 0;
  uint64_t completed_observations = 0;
  uint64_t merged_tracks = 0;
  uint64_t released_observations = 0;
  uint64_t completion_budget_hits = 0;
  double triangulation_s = 0;
  double completion_s = 0;
  double merge_s = 0;
};

/// Estimate a relative pose from verified direct matches, independent of track membership.
bool estimate_direct_initial_pose(const FeatureCatalog& catalog, const VerifiedMatchIndex& matches,
                                  const std::vector<camera::Intrinsics>& cameras,
                                  const std::vector<int>& image_to_camera, int image0, int image1,
                                  InitialPoses* pose, int* num_inliers = nullptr);

class IncrementalTrackStrategy : public TrackStrategy {
public:
  IncrementalTrackStrategy(FeatureCatalog catalog, VerifiedMatchIndex* matches,
                           const TrackModeOptions& options,
                           const IncrementalInitializationOptions& init,
                           double final_filter_px = 4.0);

  bool initialize(TrackContext& ctx, const ViewGraph& graph, InitialState* state) override;
  std::vector<ResectionCandidate> choose_candidates(TrackContext& ctx,
                                                    const CandidateOptions& options) override;
  bool trial_pose(const TrackContext& ctx, int image, PoseTrial* trial) const override;
  bool commit_pose(TrackContext& ctx, int image, const PoseTrial& trial,
                   TrackUpdate* update) override;
  TrackUpdate triangulate(TrackContext& ctx, const std::vector<int>& images) override;
  TrackUpdate refine(TrackContext& ctx, const RefineRequest& request) override;
  TrackUpdate after_ba(TrackContext& ctx, bool global, bool success) override;
  TrackUpdate refine_after_global_ba(TrackContext& ctx) override;
  TrackUpdate restore_after_intrinsics_change(TrackContext& ctx,
                                              const std::unordered_set<int>& changed,
                                              double threshold_px) override;
  TrackUpdate finish(TrackContext& ctx) override;
  bool validate(const TrackContext& ctx) const override;
  int inlier_grid_coverage(const TrackContext& ctx, const PoseTrial& trial, int width,
                           int height) const override;

  /// Release all observations of an image before it is deregistered.
  TrackUpdate release_image(TrackContext& ctx, int image) override;
  TrackUpdate final_cleanup(TrackContext& ctx);
  /// Synchronize deletions and release observations that cannot be projected before BA.
  TrackUpdate before_ba(TrackContext& ctx);

  const FeatureCatalog& catalog() const { return catalog_; }
  const IncrementalTrackStats& stats() const { return stats_; }
  void set_completion_enabled(bool enabled) { completion_enabled_ = enabled; }

private:
  struct Threshold {
    double angle_deg = 2.0;
    double pixel = 0.0;
  };

  bool prepare(TrackContext& ctx);
  void update_bearings(const TrackContext& ctx);
  const camera::Intrinsics& cam(const TrackContext& ctx, uint32_t image) const;
  bool is_registered(const TrackContext& ctx, uint32_t image) const;
  int track_of(const TrackContext& ctx, int feature) const;
  bool free_feature(const TrackContext& ctx, int feature) const;
  Eigen::Vector3d point(const TrackContext& ctx, int track) const;
  double angle_error(const TrackContext& ctx, int feature, const Eigen::Vector3d& X) const;
  double pixel_error(const TrackContext& ctx, int feature, const Eigen::Vector3d& X) const;
  bool accepts(const TrackContext& ctx, int feature, const Eigen::Vector3d& X,
               const Threshold& threshold, double* score = nullptr) const;
  void neighbors(int feature, std::vector<int>* out) const;

  bool attach(TrackContext& ctx, int track, int feature, TrackUpdate* update);
  void visibility_delta(int feature, int delta);
  TrackUpdate synchronize(TrackContext& ctx);

  bool triangulate_features(const TrackContext& ctx, const std::vector<int>& features,
                            const Threshold& threshold, double min_angle, Eigen::Vector3d* X,
                            std::vector<char>* mask) const;
  bool continue_feature(TrackContext& ctx, int feature, const std::vector<int>& nbrs,
                        const Threshold& threshold, TrackUpdate* update);
  void create_tracks(TrackContext& ctx, int reference, const std::vector<int>& nbrs,
                     const Threshold& threshold, double min_angle, TrackUpdate* update);
  void process_feature(TrackContext& ctx, int feature, const Threshold& create,
                       const Threshold& continuation, double min_angle, TrackUpdate* update);
  void complete(TrackContext& ctx, const std::vector<int>& tracks, TrackUpdate* update);
  void merge(TrackContext& ctx, const std::vector<int>& tracks, TrackUpdate* update);
  bool try_merge(TrackContext& ctx, int a, int b, TrackUpdate* update);
  void mark_modified(int track);
  std::vector<int> take_modified();
  void retriangulate_released(TrackContext& ctx, bool full, double min_angle, TrackUpdate* update);
  void release_track(TrackContext& ctx, int track, TrackUpdate* update);
  void release_observation(TrackContext& ctx, int obs, TrackUpdate* update);
  void strict_filter(TrackContext& ctx, TrackUpdate* update);
  void complete_and_merge(TrackContext& ctx, TrackUpdate* update, bool full = false);
  void ensure_bearings(const TrackContext& ctx);

  FeatureCatalog catalog_;
  VerifiedMatchIndex* matches_;
  TrackModeOptions mode_;
  IncrementalInitializationOptions init_;
  double final_filter_px_;
  bool prepared_ = false;
  bool completion_enabled_ = true;

  std::vector<Eigen::Vector3d> bearings_;
  std::vector<char> bearing_images_;
  std::vector<camera::Intrinsics> bearing_cameras_;
  bool final_stage_ = false;
  std::vector<int> obs_to_catalog_;
  std::vector<uint32_t> support_;
  std::vector<int> image_visible_;
  std::set<int> modified_;
  std::set<int> released_;
  std::set<int> retry_refinement_;
  // Track for which each feature's neighborhood was last searched.
  std::vector<int> completion_seen_;
  std::vector<int> merge_seen_;
  bool full_refinement_ = false;
  int last_full_refinement_registered_ = 0;
  std::vector<uint64_t> failed_version_;
  uint64_t pose_version_ = 1;
  uint64_t last_full_scan_state_ = 0;
  bool last_global_failed_ = false;
  mutable std::vector<int> image_slot_;
  std::unordered_map<uint64_t, int> pair_trials_;
  int last_pair_scan_registered_ = 0;
  IncrementalTrackStats stats_;
};

} // namespace sfm
} // namespace insight
