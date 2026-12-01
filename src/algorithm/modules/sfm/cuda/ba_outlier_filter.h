#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace insight {
namespace sfm { class TrackStore; }
namespace cuda {

struct BAFilterImage {
  double rotation[9];
  double center[3];
  double fx, fy, cx, cy, k1, k2, k3, p1, p2;
  bool registered;
  bool distorted;
};

struct BAFilterStatistics {
  size_t count = 0;
  double median = 0.0;
  double mad = 0.0;
};

struct BAFilterDeletion {
  int observation;
  bool restorable;
};

struct BAProjectionSample {
  float xyz[3];
  float u, v;
  int image;
};

// Uses the same projection as the scene filter, with compact inputs for local BA.
// Errors are in pixels, with the local BA sentinel for non-positive depth.
bool project_ba_samples(const std::vector<BAProjectionSample>& samples,
                        const std::vector<BAFilterImage>& images, std::vector<double>* errors);

// Owns the device copies for one incremental reconstruction. Geometry is valid
// until the next project call. Only observation and track flags change between
// the reprojection, angle and depth passes.
class BAOutlierFilter {
public:
  BAOutlierFilter();
  ~BAOutlierFilter();
  BAOutlierFilter(const BAOutlierFilter&) = delete;
  BAOutlierFilter& operator=(const BAOutlierFilter&) = delete;

  // Pass nullptr when the caller uses a fixed reprojection threshold.
  bool project(const sfm::TrackStore& store, const std::vector<BAFilterImage>& images,
               BAFilterStatistics* stats);
  bool reprojection(double threshold_px, std::vector<BAFilterDeletion>* deletions);
  bool angle(const sfm::TrackStore& store, double cos_min, double cos_max,
             std::vector<BAFilterDeletion>* deletions);
  bool depth(const sfm::TrackStore& store, double max_depth_factor,
             std::vector<BAFilterDeletion>* deletions);

private:
  struct Device;
  Device* device_;
};

} // namespace cuda
} // namespace insight
