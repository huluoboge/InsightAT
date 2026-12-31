#include "direct_match_support.h"

#include <algorithm>
#include <glog/logging.h>
#include <unordered_map>

namespace insight {
namespace sfm {

bool DirectMatchSupport::init(const TrackStore& store, VerifiedMatchIndex* index) {
  index_ = index;
  if (!index_ || !index_->is_open() || index_->num_images() != store.num_images())
    return false;
  const int n_images = store.num_images();
  feature_obs_.assign(static_cast<size_t>(n_images), {});
  feature_support_.assign(static_cast<size_t>(n_images), {});
  image_visible_.assign(static_cast<size_t>(n_images), 0);
  obs_attached_track_.assign(store.num_observations(), -1);
  was_registered_.assign(static_cast<size_t>(n_images), 0);
  for (int im = 0; im < n_images; ++im) {
    uint32_t max_feat = 0;
    for (int oid : store.image_all_obs_ids_view(im))
      max_feat = std::max(max_feat, store.obs_feature_id(oid));
    feature_obs_[static_cast<size_t>(im)].assign(static_cast<size_t>(max_feat) + 1, -1);
    feature_support_[static_cast<size_t>(im)].assign(static_cast<size_t>(max_feat) + 1, 0);
    for (int oid : store.image_all_obs_ids_view(im)) {
      const uint32_t fid = store.obs_feature_id(oid);
      feature_obs_[static_cast<size_t>(im)][fid] = oid;
    }
  }
  return true;
}

int DirectMatchSupport::find_obs(uint32_t image, uint32_t feature) const {
  if (image >= feature_obs_.size() || feature >= feature_obs_[image].size())
    return -1;
  return feature_obs_[image][feature];
}

int DirectMatchSupport::attached_track(const TrackStore& store, int obs_id,
                                       const std::vector<bool>& registered) const {
  if (!store.is_obs_valid(obs_id))
    return -1;
  const uint32_t im = store.obs_image_index(obs_id);
  if (im >= registered.size() || !registered[im])
    return -1;
  const int tid = store.obs_track_id(obs_id);
  if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
    return -1;
  return tid;
}

void DirectMatchSupport::add_support(const TrackStore& store, int /*obs_id*/, int delta,
                                     const std::vector<bool>& registered,
                                     const std::vector<VerifiedMatchEdge>& neighbors) {
  if (delta == 0)
    return;
  for (const auto& e : neighbors) {
    if (e.other_image >= registered.size() || registered[e.other_image])
      continue;
    const int other = find_obs(e.other_image, e.other_feature);
    if (other < 0 || !store.is_obs_valid(other))
      continue;
    auto& counts = feature_support_[e.other_image];
    if (e.other_feature >= counts.size())
      continue;
    uint16_t& c = counts[e.other_feature];
    const bool was = c > 0;
    if (delta > 0) {
      if (c < 65535)
        ++c;
    } else if (c > 0) {
      --c;
    }
    const bool now = c > 0;
    if (!was && now)
      ++image_visible_[e.other_image];
    else if (was && !now && image_visible_[e.other_image] > 0)
      --image_visible_[e.other_image];
  }
}

void DirectMatchSupport::sync(const TrackStore& store, const std::vector<bool>& registered) {
  if (!ready())
    return;
  if (obs_attached_track_.size() < store.num_observations())
    obs_attached_track_.resize(store.num_observations(), -1);
  const int n_images = store.num_images();
  std::vector<std::vector<VerifiedMatchEdge>> feats;
  for (int im = 0; im < n_images; ++im) {
    bool dirty = false;
    for (int oid : store.image_all_obs_ids_view(im)) {
      const int now = attached_track(store, oid, registered);
      if (now != obs_attached_track_[static_cast<size_t>(oid)]) {
        dirty = true;
        break;
      }
    }
    if (!dirty)
      continue;
    if (!index_->load_image(static_cast<uint32_t>(im), &feats))
      feats.clear();
    for (int oid : store.image_all_obs_ids_view(im)) {
      const int now = attached_track(store, oid, registered);
      const int prev = obs_attached_track_[static_cast<size_t>(oid)];
      if (now == prev)
        continue;
      const uint32_t feature = store.obs_feature_id(oid);
      static const std::vector<VerifiedMatchEdge> kEmpty;
      const auto& nbrs = feature < feats.size() ? feats[feature] : kEmpty;
      if (prev >= 0)
        add_support(store, oid, -1, registered, nbrs);
      if (now >= 0)
        add_support(store, oid, +1, registered, nbrs);
      obs_attached_track_[static_cast<size_t>(oid)] = now;
    }
  }
  // Newly registered images keep their feature support unused; candidate selection skips them.
  for (size_t im = 0; im < registered.size() && im < was_registered_.size(); ++im)
    was_registered_[im] = registered[im] ? 1 : 0;
}

int DirectMatchSupport::visible_count(const TrackStore& store, int image) const {
  std::vector<int> obs;
  visible_observations(store, image, &obs);
  return static_cast<int>(obs.size());
}

void DirectMatchSupport::visible_observations(const TrackStore& store, int image,
                                              std::vector<int>* obs_ids) const {
  if (!obs_ids)
    return;
  obs_ids->clear();
  if (image < 0 || static_cast<size_t>(image) >= feature_support_.size())
    return;
  const auto& counts = feature_support_[static_cast<size_t>(image)];
  const auto& obs = feature_obs_[static_cast<size_t>(image)];
  for (size_t f = 0; f < counts.size() && f < obs.size(); ++f) {
    if (counts[f] == 0 || obs[f] < 0 || !store.is_obs_valid(obs[f]))
      continue;
    obs_ids->push_back(obs[f]);
  }
}

int DirectMatchSupport::collect_correspondences(const TrackStore& store, int image,
                                                const std::vector<bool>& registered,
                                                std::vector<DirectMatchCorrespondence>* out) const {
  if (!out)
    return 0;
  out->clear();
  if (!ready() || image < 0 || image >= store.num_images())
    return 0;

  std::vector<std::vector<VerifiedMatchEdge>> feats;
  if (!index_->load_image(static_cast<uint32_t>(image), &feats))
    return 0;

  struct Vote {
    int index = -1;
    int count = 0;
  };
  std::unordered_map<int, Vote> best_for_track;
  for (int oid : store.image_all_obs_ids_view(image)) {
    if (!store.is_obs_valid(oid))
      continue;
    const uint32_t fid = store.obs_feature_id(oid);
    if (fid >= feats.size())
      continue;
    std::unordered_map<int, int> votes;
    for (const auto& e : feats[fid]) {
      if (e.other_image >= registered.size() || !registered[e.other_image])
        continue;
      const int other = find_obs(e.other_image, e.other_feature);
      if (other < 0)
        continue;
      const int tid = attached_track(store, other, registered);
      if (tid < 0)
        continue;
      ++votes[tid];
    }
    if (votes.empty())
      continue;
    int best_tid = -1;
    int best_n = 0;
    for (const auto& kv : votes) {
      if (kv.second > best_n || (kv.second == best_n && (best_tid < 0 || kv.first < best_tid))) {
        best_n = kv.second;
        best_tid = kv.first;
      }
    }
    DirectMatchCorrespondence c;
    c.obs_id = oid;
    c.track_id = best_tid;
    auto found = best_for_track.find(best_tid);
    if (found == best_for_track.end()) {
      best_for_track[best_tid] = Vote{static_cast<int>(out->size()), best_n};
      out->push_back(c);
    } else if (best_n > found->second.count) {
      (*out)[static_cast<size_t>(found->second.index)] = c;
      found->second.count = best_n;
    }
  }
  return static_cast<int>(out->size());
}

static bool track_seen_by_registered(const TrackStore& store, int tid,
                                     const std::vector<bool>& registered) {
  if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
    return false;
  for (int other : store.track_all_obs_ids_view(tid)) {
    if (!store.is_obs_valid(other))
      continue;
    const uint32_t im = store.obs_image_index(other);
    if (im < registered.size() && registered[im])
      return true;
  }
  return false;
}

int DirectMatchSupport::visible_count_with_tracks(const TrackStore& store, int image,
                                                  const std::vector<bool>& registered) const {
  std::vector<int> obs;
  visible_observations_with_tracks(store, image, registered, &obs);
  return static_cast<int>(obs.size());
}

void DirectMatchSupport::visible_observations_with_tracks(const TrackStore& store, int image,
                                                          const std::vector<bool>& registered,
                                                          std::vector<int>* obs_ids) const {
  visible_observations(store, image, obs_ids);
  if (!obs_ids || image < 0 || image >= store.num_images())
    return;
  std::vector<char> seen(store.num_observations(), 0);
  for (int oid : *obs_ids)
    if (oid >= 0 && static_cast<size_t>(oid) < seen.size())
      seen[static_cast<size_t>(oid)] = 1;
  for (int oid : store.image_all_obs_ids_view(image)) {
    if (oid < 0 || static_cast<size_t>(oid) >= seen.size() || seen[static_cast<size_t>(oid)])
      continue;
    if (!store.is_obs_valid(oid))
      continue;
    if (!track_seen_by_registered(store, store.obs_track_id(oid), registered))
      continue;
    seen[static_cast<size_t>(oid)] = 1;
    obs_ids->push_back(oid);
  }
}

int DirectMatchSupport::collect_correspondences_with_tracks(
    const TrackStore& store, int image, const std::vector<bool>& registered,
    std::vector<DirectMatchCorrespondence>* out) const {
  collect_correspondences(store, image, registered, out);
  if (!out)
    return 0;
  std::vector<char> used_track(store.num_tracks(), 0);
  std::vector<char> used_obs(store.num_observations(), 0);
  for (const auto& c : *out) {
    if (c.track_id >= 0 && static_cast<size_t>(c.track_id) < used_track.size())
      used_track[static_cast<size_t>(c.track_id)] = 1;
    if (c.obs_id >= 0 && static_cast<size_t>(c.obs_id) < used_obs.size())
      used_obs[static_cast<size_t>(c.obs_id)] = 1;
  }
  for (int oid : store.image_all_obs_ids_view(image)) {
    if (oid < 0 || static_cast<size_t>(oid) >= used_obs.size() ||
        used_obs[static_cast<size_t>(oid)])
      continue;
    if (!store.is_obs_valid(oid))
      continue;
    const int tid = store.obs_track_id(oid);
    if (tid < 0 || static_cast<size_t>(tid) >= used_track.size() ||
        used_track[static_cast<size_t>(tid)])
      continue;
    if (!track_seen_by_registered(store, tid, registered))
      continue;
    DirectMatchCorrespondence c;
    c.obs_id = oid;
    c.track_id = tid;
    out->push_back(c);
    used_track[static_cast<size_t>(tid)] = 1;
    used_obs[static_cast<size_t>(oid)] = 1;
  }
  return static_cast<int>(out->size());
}

bool attach_observation_to_track(TrackStore* store, int obs_id, int track_id) {
  if (!store || obs_id < 0 || track_id < 0)
    return false;
  if (!store->is_obs_valid(obs_id) || !store->is_track_valid(track_id))
    return false;
  if (store->obs_track_id(obs_id) == track_id)
    return true;
  const uint32_t image = store->obs_image_index(obs_id);
  for (int other : store->track_all_obs_ids_view(track_id)) {
    if (other != obs_id && store->obs_image_index(other) == image)
      return false;
  }
  return store->reassign_observation(obs_id, track_id);
}

} // namespace sfm
} // namespace insight
