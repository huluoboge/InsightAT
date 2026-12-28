/**
 * @file calibrated_pinhole_geometry.h
 * @brief Optional essential-matrix geometry for pinhole cameras with trusted calibration.
 */
#pragma once

#include "../camera/camera_types.h"
#include "calibrated_fisheye_geometry.h"

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace insight {
namespace sfm {

struct CalibratedFeatureRay {
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  Eigen::Vector3d bearing = Eigen::Vector3d::Zero();
  Eigen::Vector2d normalized = Eigen::Vector2d::Zero();
  /// Derivative of the unit bearing with respect to original image pixels.
  Eigen::Matrix<double, 3, 2> jacobian = Eigen::Matrix<double, 3, 2>::Zero();
  bool valid = false;
};

struct CalibratedPairRays {
  std::vector<CalibratedFeatureRay> first;
  std::vector<CalibratedFeatureRay> second;
};

struct CalibratedCacheStats {
  uint64_t hits = 0;
  uint64_t misses = 0;
  uint64_t invalidations = 0;
};

class CalibratedFeatureCache {
public:
  /// feature < 0 caches by pixel coordinates (legacy match files without indices).
  CalibratedFeatureRay get(uint32_t image, int feature, const Eigen::Vector2d& pixel,
                           const camera::Intrinsics& K);

  /// Rebuild the image's mapping when the camera change moves any sample by more than
  /// kRefreshPixels. Small changes keep the existing mapping.
  void update_camera(uint32_t image, const camera::Intrinsics& K);

  CalibratedPairRays pair(uint32_t image1, uint32_t image2, const std::vector<float>& coords,
                          int num_matches, const std::vector<uint16_t>& indices,
                          const camera::Intrinsics& K1, const camera::Intrinsics& K2);

  CalibratedCacheStats stats() const;

  static constexpr double kRefreshPixels = 0.5;

private:
  struct ImageCache {
    bool initialized = false;
    camera::Intrinsics camera;
    std::unordered_map<uint32_t, CalibratedFeatureRay> features;
    std::unordered_map<uint64_t, CalibratedFeatureRay> coordinates;
  };
  struct Shard {
    mutable std::mutex mutex;
    std::unordered_map<uint32_t, ImageCache> images;
    CalibratedCacheStats stats;
  };
  std::array<Shard, 64> shards_;
};

/// True when every image has a valid Brown/pinhole camera.
bool calibrated_pinhole_cameras_ready(const std::vector<camera::Intrinsics>& cameras,
                                      std::string* reason);

/// True when every image has valid pinhole/Brown or OpenCV fisheye intrinsics.
bool bearing_cameras_ready(const std::vector<camera::Intrinsics>& cameras, std::string* reason);

CalibratedFeatureRay map_calibrated_feature(const camera::Intrinsics& K,
                                            const Eigen::Vector2d& pixel);

/// Sampson residual in original pixels, using cached rays and derivatives.
std::vector<uint8_t> calibrated_pair_mask(const Eigen::Matrix3d& E, const CalibratedPairRays& rays,
                                          double threshold_px);

/// Same tangent-Sampson estimation as the fisheye path, using cached rays.
bool estimate_cached_calibrated_pose(const CalibratedPairRays& rays, float threshold_px,
                                     int iterations, CalibratedFisheyeRelativePose* out);

/// Estimate F on undistorted coordinates, convert it to E, refine and verify E.
bool recover_calibrated_pose_from_fundamental(const CalibratedPairRays& rays,
                                              const camera::Intrinsics& K1,
                                              const camera::Intrinsics& K2, float threshold_px,
                                              int iterations, CalibratedFisheyeRelativePose* out);

Eigen::Matrix3d calibrated_matrix_from_array(const float m[9]);
void calibrated_matrix_to_array(const Eigen::Matrix3d& m, float out[9]);

} // namespace sfm
} // namespace insight
