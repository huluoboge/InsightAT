/**
 * @file intrinsics_bootstrap.h
 * @brief Uncalibrated focal/distortion bootstrap for an initial image pair.
 *
 * The bootstrap is deliberately only an initializer.  It never replaces the
 * pixel-domain reprojection objective used by BA:
 *   - Brown: estimate an ordinary F and recover a shared focal candidate.
 *   - OpenCV fisheye: estimate pairwise division radial-F models with an
 *     independent distortion parameter for each camera, then jointly
 *     bootstrap per-camera focal lengths from the connected view graph.
 *     The exact theta-domain model is refined later by pixel-domain BA.
 *
 * A failed or weakly observable bootstrap is reported explicitly.  Callers
 * must not silently turn that result into a valid camera.
 */
#pragma once

#include "../camera/camera_types.h"

#include <Eigen/Core>

#include <cstddef>
#include <string>
#include <vector>

namespace insight {
namespace sfm {

class TrackStore;
class ViewGraph;

struct BootstrapMatch {
  double u1 = 0.0;
  double v1 = 0.0;
  double u2 = 0.0;
  double v2 = 0.0;
};

struct IntrinsicsBootstrapOptions {
  int min_matches = 30;
  int ransac_iterations = 2000;
  double min_inlier_ratio = 0.5;
  double min_pixel_displacement = 8.0;
  double focal_min_ratio = 0.35;
  double focal_max_ratio = 1.8;
  double max_fisheye_k1 = 0.5;
  int max_network_pairs = 256;
  double max_network_focal_residual = 0.12;
};

struct IntrinsicsBootstrapPair {
  int camera1_index = -1;
  int camera2_index = -1;
  std::vector<BootstrapMatch> matches;
};

/**
 * Collect fisheye candidate image-pair matches from track co-visibility.
 * ViewGraph contributes only candidate image pairs; F_ok, F_inliers, and
 * ordinary-F degeneracy flags are deliberately ignored so this can bootstrap
 * the geometry that later verifies those pairs.
 */
std::vector<IntrinsicsBootstrapPair> collect_fisheye_bootstrap_pairs(
    const ViewGraph& view_graph, const TrackStore& track_store,
    const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& image_to_camera_index, std::size_t max_pairs = 256);

struct IntrinsicsBootstrapResult {
  bool ok = false;
  bool observable = false;
  bool used_radial_f = false;
  int inliers = 0;
  double inlier_ratio = 0.0;
  double median_displacement_px = 0.0;
  std::string failure_reason;
  camera::Intrinsics camera1;
  camera::Intrinsics camera2;
};

/**
 * Bootstrap missing focal/distortion parameters for one image pair.
 *
 * Existing positive focal/principal-point/distortion values are preserved.
 * Missing principal points use image centres when image dimensions are
 * available; if dimensions are unavailable, the match extent is used only
 * as a provisional centre and the result is marked observable only when the
 * geometry has sufficient support.
 */
IntrinsicsBootstrapResult bootstrap_pair_intrinsics(
    const std::vector<BootstrapMatch>& matches,
    const camera::Intrinsics& initial_camera1,
    const camera::Intrinsics& initial_camera2,
    const IntrinsicsBootstrapOptions& options = {});

struct MultiCameraIntrinsicsBootstrapResult {
  bool ok = false;
  bool observable = false;
  int accepted_pairs = 0;
  std::string failure_reason;
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> camera_pair_support;
};

/**
 * Jointly bootstrap OpenCV fisheye intrinsics from a graph of image pairs.
 * Every pair has its own radial fundamental matrix and per-side division
 * coefficients.  Pairwise estimates are then aggregated by camera identity;
 * focal lengths are solved together from the essential-matrix constraints
 * across the graph.  Principal points and aspect ratios are held at their
 * supplied values (or initialized to image centre / square pixels).
 */
MultiCameraIntrinsicsBootstrapResult bootstrap_fisheye_intrinsics_graph(
    const std::vector<IntrinsicsBootstrapPair>& pairs,
    const std::vector<camera::Intrinsics>& initial_cameras,
    const IntrinsicsBootstrapOptions& options = {});

}  // namespace sfm
}  // namespace insight
