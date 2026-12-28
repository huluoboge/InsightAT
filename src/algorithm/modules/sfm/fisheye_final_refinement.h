#pragma once

#include "../camera/camera_types.h"
#include "fisheye_final_refinement_options.h"
#include "track_store.h"
#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace insight {
namespace sfm {

struct BAInput;
class ViewGraph;

/// Initial union-find tracks and all feature measurements, captured before incremental SfM.
struct FisheyeInitialTracks {
  struct Entry {
    uint32_t image = 0;
    uint32_t feature = 0;
    float u = 0, v = 0, scale = 1;
    int track = -1;
  };
  std::vector<Entry> entries;
  void capture(const TrackStore& store);
};

struct FisheyeBAHistory {
  int before = -1;
  int after = -1;
  int sampled = -1;
  int finished = -1;
};

struct FisheyeImageHistory {
  bool initial_pair = false;
  int pnp_correspondences = 0;
  int pnp_inliers = 0;
  double pnp_ratio = 0;
  double pnp_rmse = 0;
  int committed = 0;
  int committed_points = 0;
  int committed_cells = 0;
  int max_observations = 0;
  int consecutive_weak = 0;
  FisheyeBAHistory local;
  FisheyeBAHistory global;
  std::vector<uint32_t> inlier_features;
};

class FisheyeSupportHistory {
public:
  void init(int n) { images.assign(static_cast<size_t>(n), FisheyeImageHistory{}); }
  void before_solve(const TrackStore& store, const BAInput& input, const std::vector<int>& mapping,
                    bool global);
  void after_solve(const TrackStore& store, const BAInput& input, const std::vector<int>& mapping,
                   bool global);
  void finish_global(const TrackStore& store, const std::vector<bool>& registered);
  void finish_local(const TrackStore& store);

  std::vector<FisheyeImageHistory> images;

private:
  std::vector<int> pending_local_;
  std::vector<int> pending_global_;
};

/// Thread-local recorder; null unless the final fisheye stages are enabled.
FisheyeSupportHistory* fisheye_support_history();
void set_fisheye_support_history(FisheyeSupportHistory* history);

struct FisheyeRefinementContext {
  TrackStore* store = nullptr;
  std::vector<Eigen::Matrix3d>* R = nullptr;
  std::vector<Eigen::Vector3d>* C = nullptr;
  std::vector<bool>* registered = nullptr;
  std::vector<camera::Intrinsics>* cameras = nullptr;
  const std::vector<int>* image_to_camera = nullptr;
  const ViewGraph* view_graph = nullptr;
  std::string matches_path;
  std::string geo_dir;
  int initial0 = -1;
  int initial1 = -1;
  int threads = 0;
  int ba_threads = 0;
  int max_observations_per_track = 12;
  bool grid_subset = true;
  int grid_target = 1000;
  bool skip_2degree = true;
  bool optimize_intrinsics = false;
  int max_registered_images = 0;
  FisheyeInitialTracks* initial_tracks = nullptr;
  FisheyeSupportHistory* history = nullptr;
  double focal_prior_weight = 1.0;
  std::vector<bool> fixed_intrinsics;
  /// Returns the original pipeline's per-camera fixed-parameter masks.
  std::function<std::vector<uint32_t>(
      const TrackStore&, const std::vector<bool>&, const std::vector<camera::Intrinsics>&,
      const std::vector<Eigen::Matrix3d>&, const std::vector<Eigen::Vector3d>&)>
      intrinsics_schedule;
};

/// Validate postprocessing independently of the incremental frame-selection strategy.
bool check_final_postprocessing(const std::vector<camera::Intrinsics>& cameras, bool prebuilt,
                                std::string* error);

/// Validate camera and track-mode restrictions.
bool check_fisheye_final_refinement(const std::vector<camera::Intrinsics>& cameras, bool prebuilt,
                                    std::string* error, bool allow_pinhole = false);

bool save_fisheye_refinement_checkpoint(const std::string& path, FisheyeRefinementContext& ctx);
/// Load a checkpoint written above, or a previous output directory containing poses.json and
/// tracks.isat_tracks. In the latter case initial_tracks must already contain the input tracks.
bool load_fisheye_refinement_checkpoint(const std::string& path, FisheyeRefinementContext& ctx);

/// Run the enabled final stages. Individual failed stages roll back to the preceding result.
bool run_fisheye_final_refinement(const FisheyeFinalRefinementOptions& options,
                                  FisheyeRefinementContext& ctx);

struct FisheyeConfidence {
  int candidates = 0;
  int current_inliers2 = 0;
  int new_inliers2 = 0;
  int current_inliers4 = 0;
  int new_inliers4 = 0;
  int cells = 0;
  int observations = 0;
  double gain = 0;
  double median_reprojection = -1;
  bool solved = false;
  bool coincident = false;
  bool pnp_inconsistent = false;
  bool weak = false;
  bool marked = false;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d C = Eigen::Vector3d::Zero();
};

/// Evaluate all registered images without changing the reconstruction.
bool detect_fisheye_low_confidence(const FisheyeFinalRefinementOptions& options,
                                   FisheyeRefinementContext& ctx,
                                   std::vector<FisheyeConfidence>* out);

/// Check uniqueness of (image, feature), one observation per image in each track, and reverse
/// indexes of the triangulated reconstruction.
bool validate_fisheye_final_tracks(const TrackStore& store, std::string* error);

nlohmann::json fisheye_refinement_options_json(const FisheyeFinalRefinementOptions& options);

} // namespace sfm
} // namespace insight
