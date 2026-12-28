#pragma once

#include "../camera/camera_types.h"
#include "incremental_triangulation.h"
#include "resection_batch.h"
#include "track_mode.h"
#include "track_store.h"
#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <unordered_set>
#include <vector>

namespace insight {
namespace sfm {

class ViewGraph;

struct FeatureKey {
  uint32_t image = 0;
  uint32_t feature = 0;
};

struct PoseCorrespondence {
  FeatureKey key;
  float u = 0.f, v = 0.f;
  int obs_id = -1;
  int track_id = -1;
  int catalog_id = -1;
};

struct PoseTrial {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  std::vector<PoseCorrespondence> correspondences;
  std::vector<char> inlier_mask;
  int collected = 0;
  int inliers = 0;
  double rmse_px = 0.0;
  int min_inliers = 30;
  double ransac_max_error_px = 12.0;
  double post_reproj_thresh_px = 4.0;
};

enum class RefineScope { kNewImages, kPending, kFullScan, kFinal };

struct RefineRequest {
  RefineScope scope = RefineScope::kPending;
  std::vector<int> images;
  double min_tri_angle_deg = 0.5;
  IncrementalRetriangulationOptions prebuilt;
};

struct TrackContext {
  TrackStore* store = nullptr;
  std::vector<Eigen::Matrix3d>* R = nullptr;
  std::vector<Eigen::Vector3d>* C = nullptr;
  std::vector<bool>* registered = nullptr;
  std::vector<camera::Intrinsics>* cameras = nullptr;
  const std::vector<int>* image_to_camera = nullptr;
};

struct InitialState {
  uint32_t image0 = 0;
  uint32_t image1 = 0;
  /// Existing prebuilt initialization, including its snapshot and bootstrap settings.
  std::function<bool(InitialState*)> prebuilt_initialize;
  /// Solve an initial pair from a temporary store built from direct matches.
  std::function<bool(const TrackStore& pair_store, int image0, int image1, double median_angle_deg,
                     Eigen::Matrix3d* R1, Eigen::Vector3d* C1,
                     std::vector<std::pair<int, Eigen::Vector3d>>* points)>
      direct_initialize;
};

struct CandidateOptions {
  int min_3d2d = 30;
  int max_candidates = 40;
  float min_coverage = 0.02f;
  size_t pyramid_levels = 6;
  const std::vector<char>* excluded = nullptr;
};

struct TrackUpdate {
  std::vector<int> new_tracks;
  std::vector<int> attached_observations;
  std::vector<char> attached_mask;
  int added_observations = 0;
  int merged_tracks = 0;
  int released_observations = 0;
  int score = 0; ///< Legacy return value of the forwarded prebuilt operation.
};

class TrackStrategy {
public:
  virtual ~TrackStrategy() = default;
  virtual bool initialize(TrackContext&, const ViewGraph&, InitialState*) = 0;
  virtual std::vector<ResectionCandidate> choose_candidates(TrackContext&,
                                                            const CandidateOptions&) = 0;
  /// Read-only; different candidate images may be evaluated in parallel.
  virtual bool trial_pose(const TrackContext&, int image, PoseTrial*) const = 0;
  virtual bool commit_pose(TrackContext&, int image, const PoseTrial&, TrackUpdate*) = 0;
  virtual void on_registered(TrackContext&, int /*image*/) {}
  virtual TrackUpdate triangulate(TrackContext&, const std::vector<int>& images) = 0;
  virtual TrackUpdate refine(TrackContext&, const RefineRequest&) = 0;
  virtual TrackUpdate after_ba(TrackContext&, bool global, bool success) = 0;
  virtual TrackUpdate refine_after_global_ba(TrackContext&) = 0;
  virtual TrackUpdate restore_after_intrinsics_change(TrackContext&,
                                                      const std::unordered_set<int>& changed,
                                                      double threshold_px) = 0;
  virtual TrackUpdate finish(TrackContext&) = 0;
  virtual bool validate(const TrackContext&) const = 0;
  virtual TrackUpdate release_image(TrackContext&, int /*image*/) { return {}; }
  virtual int inlier_grid_coverage(const TrackContext&, const PoseTrial&, int width,
                                   int height) const = 0;
};

} // namespace sfm
} // namespace insight
