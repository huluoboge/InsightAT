#pragma once

#include "direct_match_support.h"
#include "track_strategy.h"

namespace insight {
namespace sfm {

/// Forwards fisheye reconstruction to the existing prebuilt-track implementation.
class PrebuiltTrackStrategy : public TrackStrategy {
public:
  PrebuiltTrackStrategy(DirectMatchSupport* support, LogicalTrackRefiner* refiner, bool logical,
                        double min_tri_angle_deg, double commit_reproj_px);

  bool initialize(TrackContext& ctx, const ViewGraph& graph, InitialState* state) override;
  std::vector<ResectionCandidate> choose_candidates(TrackContext& ctx,
                                                    const CandidateOptions& options) override;
  bool trial_pose(const TrackContext& ctx, int image, PoseTrial* trial) const override;
  bool commit_pose(TrackContext& ctx, int image, const PoseTrial& trial,
                   TrackUpdate* update) override;
  void on_registered(TrackContext& ctx, int image) override;
  TrackUpdate triangulate(TrackContext& ctx, const std::vector<int>& images) override;
  TrackUpdate refine(TrackContext& ctx, const RefineRequest& request) override;
  TrackUpdate after_ba(TrackContext& ctx, bool global, bool success) override;
  TrackUpdate refine_after_global_ba(TrackContext& ctx) override;
  TrackUpdate restore_after_intrinsics_change(TrackContext& ctx,
                                              const std::unordered_set<int>& changed,
                                              double threshold_px) override;
  TrackUpdate finish(TrackContext& ctx) override;
  bool validate(const TrackContext& ctx) const override;
  TrackUpdate release_image(TrackContext& ctx, int image) override;
  int inlier_grid_coverage(const TrackContext& ctx, const PoseTrial& trial, int width,
                           int height) const override;

private:
  DirectMatchSupport* support_;
  LogicalTrackRefiner* refiner_;
  bool logical_;
  double min_tri_angle_deg_;
  double commit_reproj_px_;
};

} // namespace sfm
} // namespace insight
