#pragma once

#include "track_store.h"
#include "verified_matches.h"
#include <cstdint>
#include <vector>

namespace insight {
namespace sfm {

/// Immutable feature measurements, independent of track membership.
class FeatureCatalog {
public:
  /// Extract valid features from existing tracks, ignoring their track membership.
  bool extract(const TrackStore& store);
  bool build(int num_images, const std::vector<Observation>& observations);

  int num_images() const { return static_cast<int>(offsets_.size()) - (offsets_.empty() ? 0 : 1); }
  int size() const { return static_cast<int>(features_.size()); }
  int begin(uint32_t image) const;
  int end(uint32_t image) const;
  int find(uint32_t image, uint32_t feature) const {
    if (image >= dense_.size())
      return -1;
    const auto& d = dense_[image];
    if (!d.empty())
      return feature < d.size() ? d[feature] : -1;
    return find_sparse(image, feature);
  }
  Observation observation(int catalog_id) const;
  uint32_t image(int catalog_id) const { return images_[static_cast<size_t>(catalog_id)]; }

  int observation_id(int catalog_id) const {
    return observation_ids_[static_cast<size_t>(catalog_id)];
  }
  void set_observation_id(int catalog_id, int obs_id) {
    observation_ids_[static_cast<size_t>(catalog_id)] = obs_id;
  }

  /// Count directed match edges whose endpoints are absent from the catalog.
  uint64_t count_missing_match_endpoints(const VerifiedMatchIndex& matches) const;

private:
  int find_sparse(uint32_t image, uint32_t feature) const;
  std::vector<int> offsets_;
  std::vector<uint32_t> images_;
  std::vector<uint32_t> features_;
  std::vector<float> u_, v_, scale_;
  std::vector<int> observation_ids_;
  std::vector<std::vector<int>> dense_;
};

} // namespace sfm
} // namespace insight
