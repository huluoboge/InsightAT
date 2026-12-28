/**
 * @file  resection.h
 * @brief Resection (PnP) for incremental SfM: RANSAC PnP + pose-only BA.
 *
 * Uses GPU RANSAC PnP (gpu_ransac_pnp) when gpu_geo_init() has been called;
 * pose refinement via global_bundle_analytic (1 image, points fixed).
 * World frame = cam0 frame; poses are world-to-camera.
 *
 * When intrinsics have distortion (camera::Intrinsics), 2D observations are
 * pre-undistorted (via undistort_points) before the pinhole PnP kernel and BA.
 */

#pragma once

#include "../camera/camera_types.h"
#include "direct_match_support.h"
#include "track_store.h"
#include <Eigen/Core>
#include <vector>

namespace insight {
namespace sfm {

enum class ResectionBackend {
    kGpuRansac,
    kPoseLib,
};

/**
 * Check if a resection result is stable: inlier ratio and reprojection RMSE.
 *
 * @param inlier_count    Number of inliers.
 * @param total_correspondences  Total 3D–2D pairs used.
 * @param rmse_px        Reprojection RMSE in pixels (e.g. from pose refinement).
 * @param min_inlier_ratio  Minimum inlier ratio (default 0.4).
 * @param max_rmse_px    Maximum acceptable RMSE in pixels (default 10.0).
 * @return true if resection is considered stable.
 */
/// Pre-initialise the GPU RANSAC context.  Call once before the SfM pipeline's
/// main loop to amortise the ~1-second EGL/shader-compile cost on first use.
void resection_init_gpu();

void set_resection_backend(ResectionBackend backend);
ResectionBackend get_resection_backend();
const char* resection_backend_name(ResectionBackend backend);
bool resection_backend_uses_gpu(ResectionBackend backend);

bool is_resection_stable(int inlier_count, int total_correspondences, double rmse_px,
                         double min_inlier_ratio = 0.4, double max_rmse_px = 10.0);

/// Optional: after resection, prune 3D–2D obs on this image by reprojection (threshold <= 0 skips).
int prune_resection_observations_reprojection(TrackStore* store, int image_index,
                                              const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                                              const camera::Intrinsics& K, double threshold_px,
                                              const std::vector<int>* only_obs_ids = nullptr);

/**
 * Run resection for a single unregistered image: PnP RANSAC + pose refinement.
 * On success with commit_outliers=true, RANSAC outliers among 3D–2D correspondences are marked
 * deleted on this image. Set commit_outliers=false for dry-run trials (pose only, no store mutate).
 */
bool resection_single_image(TrackStore& store, int image_index, double fx, double fy, double cx,
                            double cy, Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out,
                            int min_inliers = 15, double ransac_thresh_px = 8.0,
                            int* inliers_out = nullptr, double* rmse_px_out = nullptr,
                            double min_inlier_ratio = 0.02, bool commit_outliers = true,
                            std::vector<int>* pnp_obs_ids_out = nullptr,
                            std::vector<char>* inlier_mask_out = nullptr,
                            const std::vector<int>* allowed_obs_ids = nullptr);

/// If K.has_distortion(), observations are undistorted before PnP.
/// When \p allowed_obs_ids is set, PnP uses only those observation ids.  Observations
/// outside the list stay in the store and are not marked as PnP outliers.
bool resection_single_image(const camera::Intrinsics& K, TrackStore& store, int image_index,
                            Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out,
                            int min_inliers = 15, double ransac_thresh_px = 8.0,
                            int* inliers_out = nullptr, double* rmse_px_out = nullptr,
                            double min_inlier_ratio = 0.02, bool commit_outliers = true,
                            std::vector<int>* pnp_obs_ids_out = nullptr,
                            std::vector<char>* inlier_mask_out = nullptr,
                            const std::vector<int>* allowed_obs_ids = nullptr);

/// Camera-aware PnP for mixed-camera projects and the explicit calibrated strategy.
/// With the GPU backend, Brown cameras retain the undistorted pinhole kernel.
bool resection_single_image_camera_aware(
    const camera::Intrinsics& K, TrackStore& store, int image_index, Eigen::Matrix3d* R_out,
    Eigen::Vector3d* t_out, int min_inliers = 15, double ransac_thresh_px = 8.0,
    int* inliers_out = nullptr, double* rmse_px_out = nullptr, double min_inlier_ratio = 0.02,
    bool commit_outliers = true, std::vector<int>* pnp_obs_ids_out = nullptr,
    std::vector<char>* inlier_mask_out = nullptr,
    const std::vector<int>* allowed_obs_ids = nullptr);

/// Fisheye trial PnP from explicit 2D observations and logical-track 3D points.
/// The unregistered observation's current Union-Find track is not used as the 3D source.
bool resection_direct_match(const camera::Intrinsics& K, TrackStore& store, int image_index,
                            const std::vector<DirectMatchCorrespondence>& correspondences,
                            Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out, int min_inliers,
                            double ransac_thresh_px, int* inliers_out, double* rmse_px_out,
                            std::vector<int>* pnp_obs_ids_out, std::vector<char>* inlier_mask_out);

/// Fisheye PnP directly from pixel coordinates and 3D points.
bool resection_fisheye_points(const camera::Intrinsics& K,
                              const std::vector<Eigen::Vector3d>& points3d,
                              const std::vector<Eigen::Vector2d>& pixels, int min_inliers,
                              double ransac_thresh_px, Eigen::Matrix3d* R_out,
                              Eigen::Vector3d* t_out, int* inliers_out, double* rmse_px_out,
                              std::vector<char>* inlier_mask_out);

/// Commit the exact PnP result from a dry-run without running randomized PnP again.
bool commit_resection_result(TrackStore& store, const std::vector<int>& pnp_obs_ids,
                             const std::vector<char>& inlier_mask);

/// After fisheye registration, attach PnP inliers to the logical tracks used as 3D points.
bool attach_direct_match_inliers(TrackStore* store, const std::vector<int>& pnp_obs_ids,
                                 const std::vector<int>& pnp_track_ids,
                                 const std::vector<char>& inlier_mask);

/**
 * Count grid cells that contain at least one 3D–2D observation (COLMAP-style
 * distribution check). Only observations from tracks with triangulated xyz are used.
 * Image area is the bounding box of those observations, divided into grid_cols x grid_rows.
 *
 * @return Number of cells with >= 1 observation (0 if none or no triangulated obs).
 */
int resection_image_grid_coverage(const TrackStore& store, int image_index, int grid_cols = 4,
                                  int grid_rows = 4);

/// Count fixed image-grid cells containing PnP inliers. Unlike candidate coverage, this only
/// considers the observations selected by the PnP inlier mask and uses the full image bounds.
int resection_inlier_grid_coverage(const TrackStore& store,
                                   const std::vector<int>& pnp_obs_ids,
                                   const std::vector<char>& inlier_mask,
                                   int image_width, int image_height,
                                   int grid_cols = 4, int grid_rows = 4);

/**
 * Select next image to register: unregistered image with the most
 * 3D–2D correspondences (tracks with triangulated xyz observed in that image).
 * Optionally requires minimum grid coverage (feature distribution) to avoid degenerate resection.
 *
 * @param store              Track store.
 * @param registered_indices  Set of image indices already registered.
 * @param skip_indices       Optional: if non-null, images with skip_indices[i]==true are excluded.
 * @param min_grid_cells     Minimum number of grid cells with observations (0 = disable).
 * Default 3.
 * @return Image index with max correspondences (and meeting min_grid_cells), or -1 if none.
 */
int choose_next_resection_image(const TrackStore& store,
                                const std::vector<bool>& registered_indices,
                                const std::vector<bool>* skip_indices = nullptr,
                                int min_grid_cells = 3);

} // namespace sfm
} // namespace insight
