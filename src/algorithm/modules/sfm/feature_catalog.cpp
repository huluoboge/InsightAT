#include "feature_catalog.h"

#include <algorithm>
#include <glog/logging.h>

namespace insight {
namespace sfm {

bool FeatureCatalog::extract(const TrackStore& store) {
  std::vector<Observation> observations;
  observations.reserve(store.num_observations());
  for (int im = 0; im < store.num_images(); ++im) {
    for (int oid : store.image_all_obs_ids_view(im)) {
      if (!store.is_obs_valid(oid))
        continue;
      Observation o;
      store.get_obs(oid, &o);
      observations.push_back(o);
    }
  }
  return build(store.num_images(), observations);
}

bool FeatureCatalog::build(int num_images, const std::vector<Observation>& input) {
  if (num_images < 0)
    return false;
  std::vector<Observation> obs = input;
  for (const auto& o : obs)
    if (o.image_index >= static_cast<uint32_t>(num_images))
      return false;
  std::stable_sort(obs.begin(), obs.end(), [](const Observation& a, const Observation& b) {
    return a.image_index != b.image_index ? a.image_index < b.image_index
                                          : a.feature_id < b.feature_id;
  });
  *this = FeatureCatalog{};
  offsets_.assign(static_cast<size_t>(num_images) + 1, 0);
  dense_.resize(static_cast<size_t>(num_images));
  int duplicates = 0;
  int conflicting = 0;
  size_t k = 0;
  for (int im = 0; im < num_images; ++im) {
    offsets_[static_cast<size_t>(im)] = static_cast<int>(features_.size());
    while (k < obs.size() && obs[k].image_index == static_cast<uint32_t>(im)) {
      const Observation& o = obs[k++];
      const int start = offsets_[static_cast<size_t>(im)];
      if (static_cast<int>(features_.size()) > start && features_.back() == o.feature_id) {
        ++duplicates;
        if (u_.back() != o.u || v_.back() != o.v)
          ++conflicting;
        continue;
      }
      images_.push_back(o.image_index);
      features_.push_back(o.feature_id);
      u_.push_back(o.u);
      v_.push_back(o.v);
      scale_.push_back(o.scale);
    }
    offsets_[static_cast<size_t>(im) + 1] = static_cast<int>(features_.size());
    const int b = offsets_[static_cast<size_t>(im)];
    const int e = offsets_[static_cast<size_t>(im) + 1];
    if (e > b) {
      const uint64_t slots = static_cast<uint64_t>(features_[static_cast<size_t>(e - 1)]) + 1;
      if (slots <= 4 * static_cast<uint64_t>(e - b) + 1024) {
        auto& d = dense_[static_cast<size_t>(im)];
        d.assign(static_cast<size_t>(slots), -1);
        for (int i = b; i < e; ++i)
          d[features_[static_cast<size_t>(i)]] = i;
      }
    }
  }
  observation_ids_.assign(features_.size(), -1);
  if (duplicates > 0)
    LOG(WARNING) << "Feature catalog: ignored " << duplicates << " duplicate features ("
                 << conflicting << " with different coordinates)";
  return conflicting == 0;
}

int FeatureCatalog::begin(uint32_t image) const {
  return image + 1 < offsets_.size() ? offsets_[image] : 0;
}

int FeatureCatalog::end(uint32_t image) const {
  return image + 1 < offsets_.size() ? offsets_[image + 1] : 0;
}

int FeatureCatalog::find(uint32_t image, uint32_t feature) const {
  if (image >= dense_.size())
    return -1;
  const auto& d = dense_[image];
  if (!d.empty())
    return feature < d.size() ? d[feature] : -1;
  const auto first = features_.begin() + begin(image);
  const auto last = features_.begin() + end(image);
  const auto it = std::lower_bound(first, last, feature);
  if (it == last || *it != feature)
    return -1;
  return static_cast<int>(it - features_.begin());
}

Observation FeatureCatalog::observation(int id) const {
  const size_t i = static_cast<size_t>(id);
  Observation o;
  o.image_index = images_[i];
  o.feature_id = features_[i];
  o.u = u_[i];
  o.v = v_[i];
  o.scale = scale_[i];
  return o;
}

uint64_t FeatureCatalog::count_missing_match_endpoints(const VerifiedMatchIndex& matches) const {
  uint64_t missing = 0;
  std::vector<VerifiedMatchEdge> edges;
  for (int im = 0; im < matches.num_images(); ++im) {
    matches.for_each_image_edge(
        static_cast<uint32_t>(im), [&](uint32_t f, const VerifiedMatchEdge& e) {
          if (find(static_cast<uint32_t>(im), f) < 0 || find(e.other_image, e.other_feature) < 0)
            ++missing;
        });
  }
  return missing;
}

} // namespace sfm
} // namespace insight
