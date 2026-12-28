#pragma once

#include <Eigen/Core>
#include <string>

namespace insight {
namespace sfm {

enum class TrackMode { kPrebuilt, kIncremental };
enum class WeakImageRecovery { kDefault, kOff, kColmap, kWeak };

struct InitialPoses {
  int image0 = -1;
  int image1 = -1;
  Eigen::Matrix3d R1 = Eigen::Matrix3d::Identity();
  Eigen::Vector3d C1 = Eigen::Vector3d::Zero();
};

struct IncrementalTrackOptions {
  double create_max_angle_deg = 2.0;
  double continue_max_angle_deg = 2.0;
  double complete_max_reproj_px = 4.0;
  double merge_max_reproj_px = 4.0;
  double retriangulate_max_angle_deg = 5.0;
  double min_tri_angle_deg = 1.5;
  double max_tri_angle_deg = 120.0;
  // Positive values replace the angular creation/continuation thresholds.
  double create_max_reproj_px = 0.0;
  double continue_max_reproj_px = 0.0;
  int complete_max_transitivity = 5;
  int max_completion_edges = 20000;
  int ransac_max_pair_samples = 64;
  bool voted_pnp = false;
  int cache_mb = 512;
};

struct TrackModeOptions {
  TrackMode mode = TrackMode::kPrebuilt;
  int initial_image0 = -1;
  int initial_image1 = -1;
  bool has_initial_poses = false;
  InitialPoses initial_poses;
  std::string save_initial_poses_path;
  int random_seed = -1; ///< Negative keeps the existing solver defaults.
  std::string pose_snapshot_path;
  std::string run_config_path;
  WeakImageRecovery weak_image_recovery = WeakImageRecovery::kDefault;
  IncrementalTrackOptions incremental;

  bool fixed_initial_pair() const { return initial_image0 >= 0 && initial_image1 >= 0; }
};

bool parse_initial_pair(const std::string& text, int* image0, int* image1);
bool load_initial_poses(const std::string& path, InitialPoses* poses, std::string* error);
bool save_initial_poses(const std::string& path, const InitialPoses& poses);
bool load_incremental_track_options(const std::string& path, IncrementalTrackOptions* options,
                                    std::string* error);

/// Seed override for the current pipeline run; negative means existing defaults.
void set_sfm_random_seed(int seed);
int sfm_random_seed();

} // namespace sfm
} // namespace insight
