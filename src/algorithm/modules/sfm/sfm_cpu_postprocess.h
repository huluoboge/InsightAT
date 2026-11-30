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

// Read-only parallel evaluation; returned errors are not ordered by observation ID.
std::vector<double> collect_reproj_errors(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index);

// Evaluate independently in parallel, then apply TrackStore mutations serially.
int reject_outliers_multiview(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<camera::Intrinsics>& cameras, const std::vector<int>& image_to_camera_index,
    double threshold_px);
int reject_outliers_angle_multiview(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    double min_angle_deg, double max_angle_deg);
int reject_outliers_depth(
    TrackStore* store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    double max_depth_factor);

} // namespace sfm
} // namespace insight
