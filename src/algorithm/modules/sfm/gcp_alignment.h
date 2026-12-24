/**
 * @file  gcp_alignment.h
 * @brief Similarity (Sim3) alignment from a free SfM frame onto control-point coordinates.
 */

#pragma once

#include <Eigen/Core>
#include <vector>

namespace insight {
namespace sfm {

struct Sim3 {
  double scale = 1.0;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();

  Eigen::Vector3d transform_point(const Eigen::Vector3d& x) const {
    return scale * (rotation * x) + translation;
  }
};

struct Sim3RansacOptions {
  int max_iterations = 256;
  double inlier_threshold = 0.0; ///< 0 = auto from target RMS radius
  int min_inliers = 3;
  unsigned seed = 1;
};

struct Sim3RansacResult {
  bool success = false;
  Sim3 sim3;
  std::vector<char> inlier_mask;
  int num_inliers = 0;
  double rmse = 0.0;
};

/// Umeyama Sim3: maps source points onto destination points.
bool estimate_sim3_umeyama(const std::vector<Eigen::Vector3d>& source,
                           const std::vector<Eigen::Vector3d>& destination, Sim3* sim3);

/// RANSAC Sim3 using 3-point samples, then Umeyama refine on inliers.
bool ransac_sim3(const std::vector<Eigen::Vector3d>& source,
                 const std::vector<Eigen::Vector3d>& destination, const Sim3RansacOptions& options,
                 Sim3RansacResult* result);

/// Apply Sim3 to a camera pose stored as world-to-camera R and centre C.
void apply_sim3_to_camera(const Sim3& sim3, Eigen::Matrix3d* R, Eigen::Vector3d* C);

} // namespace sfm
} // namespace insight
