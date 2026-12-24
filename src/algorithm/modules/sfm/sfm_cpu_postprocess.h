#pragma once

#include "track_store.h"
#include "../camera/camera_types.h"
#include <Eigen/Core>
#include <vector>

namespace insight {
namespace sfm {

struct ReprojectionErrorStatistics {
  size_t count = 0;
  double median = 0.0;
  double mad = 0.0;
};

// Exact upper median and MAD; scratch capacity is retained for the next BA round.
ReprojectionErrorStatistics compute_reproj_error_statistics(
    const std::vector<double>& errors, std::vector<double>* scratch);

// Same-round evaluations indexed by each image's immutable all-observation list.
// -2 means unevaluated, -1 means non-positive depth, otherwise squared pixel error.
// Reuse requires exact camera/pose/registration snapshots and unchanged store epochs.
struct ReprojectionEvaluationCache {
  const TrackStore* source = nullptr;
  uint64_t obs_epoch = 0, xyz_epoch = 0, registration_epoch = 0, tri_status_epoch = 0;
  bool valid = false;
  std::vector<Eigen::Matrix3d> poses_R;
  std::vector<Eigen::Vector3d> poses_C;
  std::vector<bool> registered;
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> image_to_camera_index;
  std::vector<std::vector<double>> squared_errors;

  bool matches(const TrackStore& store, const std::vector<Eigen::Matrix3d>& R,
               const std::vector<Eigen::Vector3d>& C, const std::vector<bool>& reg,
               const std::vector<camera::Intrinsics>& intrinsics,
               const std::vector<int>& camera_index) const;
};

// Read-only parallel evaluation; returned errors are not ordered by observation ID.
std::vector<double> collect_reproj_errors(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    ReprojectionEvaluationCache* cache = nullptr);

// Evaluate independently in parallel, then apply TrackStore mutations serially.
int reject_outliers_multiview(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    double threshold_px, const ReprojectionEvaluationCache* cache = nullptr);
int reject_outliers_angle_multiview(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    double min_angle_deg, double max_angle_deg);
int reject_outliers_depth(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    double max_depth_factor,
    const std::vector<camera::Intrinsics>* cameras = nullptr,
    const std::vector<int>* image_to_camera_index = nullptr);

} // namespace sfm
} // namespace insight
