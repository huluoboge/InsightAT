#pragma once

#include "bundle_adjustment_analytic.h"
#include "track_store.h"

namespace insight {
namespace sfm {

// Visibility collected while selecting the global BA grid subset. Valid only for the
// immediately following build, before the TrackStore observation graph changes.
struct BARegisteredVisibility {
  std::vector<int> degree;
  std::vector<int> first_image;
  std::vector<int> second_image;
};

// Internal input builders, shared with objective-preservation regression tests.
bool build_ba_input_from_store(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>* image_subset, std::vector<int>* ba_image_index_to_global_out,
    BAInput* ba_input_out, std::vector<int>* point_index_to_track_id_out,
    const std::vector<bool>* skip_2deg_image_stable, double skip_2deg_min_angle_score,
    int max_observations_per_track, int* n_skipped_2deg_out, int* n_skipped_grid_out,
    std::vector<int>* observation_id_out = nullptr,
    const BARegisteredVisibility* registered_visibility = nullptr);

bool build_ba_input_colmap_local(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& batch, int max_variable_cameras, int max_observations_per_track,
    std::vector<int>* ba_image_index_to_global_out, BAInput* ba_input_out,
    std::vector<int>* point_index_to_track_id_out);

bool build_ba_input_batch_neighbor(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& batch, const std::vector<int>& new_track_ids, int neighbor_k,
    int max_observations_per_track, std::vector<int>* ba_image_index_to_global_out,
    BAInput* ba_input_out, std::vector<int>* point_index_to_track_id_out);

bool build_ba_input_skipped_tracks_fixed_pose(
    const TrackStore& store, const std::vector<Eigen::Matrix3d>& poses_R,
    const std::vector<Eigen::Vector3d>& poses_C, const std::vector<bool>& registered,
    const std::vector<int>& image_to_camera_index, const std::vector<camera::Intrinsics>& cameras,
    BAInput* ba_input_out, std::vector<int>* ba_image_index_to_global_out,
    std::vector<int>* point_index_to_track_id_out);

} // namespace sfm
} // namespace insight
