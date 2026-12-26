/**
 * @file  track_store.cpp
 * @brief Implementation of TrackStore for incremental SfM.
 */

#include "track_store.h"
#include <algorithm>
#include <cassert>
#include <stdexcept>
#include <unordered_set>

namespace insight {
namespace sfm {

namespace {

const std::vector<int>& empty_obs_id_view() {
  static const std::vector<int> kEmpty;
  return kEmpty;
}

} // namespace

void TrackStore::mark_dirty_image(int image_index) {
  if (image_index < 0 || static_cast<size_t>(image_index) >= dirty_image_mark_.size())
    return;
  auto& m = dirty_image_mark_[static_cast<size_t>(image_index)];
  if (!m) {
    m = 1;
    dirty_images_.push_back(image_index);
  }
}

void TrackStore::mark_dirty_track(int track_id) {
  if (track_id < 0 || static_cast<size_t>(track_id) >= dirty_track_mark_.size())
    return;
  auto& m = dirty_track_mark_[static_cast<size_t>(track_id)];
  if (!m) {
    m = 1;
    dirty_tracks_.push_back(track_id);
  }
}

void TrackStore::mark_track_observation_images_dirty(int track_id) {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_obs_ids_.size())
    return;
  const auto& obs_ids = track_obs_ids_[static_cast<size_t>(track_id)];
  for (int obs_id : obs_ids) {
    if (!is_obs_valid(obs_id))
      continue;
    const int image_index = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
    mark_dirty_image(image_index);
  }
}

void TrackStore::set_num_images(int n) {
  assert(n >= 0);
  num_images_ = n;
  image_obs_ids_.resize(static_cast<size_t>(n));
  dirty_image_mark_.assign(static_cast<size_t>(n), 0u);
  dirty_images_.clear();
  image_n_tri_.assign(static_cast<size_t>(n), 0);
}

void TrackStore::reserve_tracks(size_t cap) {
  track_xyz_.reserve(cap * 3);
  track_flags_.reserve(cap);
  track_obs_ids_.reserve(cap);
  dirty_track_mark_.reserve(cap);
  retri_pending_mark_.reserve(cap);
  track_last_tri_epoch_.reserve(cap);
}

void TrackStore::reserve_observations(size_t cap) {
  obs_track_id_.reserve(cap);
  obs_image_id_.reserve(cap);
  obs_feature_id_.reserve(cap);
  obs_u_.reserve(cap);
  obs_v_.reserve(cap);
  obs_scale_.reserve(cap);
  obs_flags_.reserve(cap);
}

int TrackStore::add_track(float x, float y, float z) {
  const int track_id = static_cast<int>(num_tracks());
  track_xyz_.push_back(x);
  track_xyz_.push_back(y);
  track_xyz_.push_back(z);
  track_flags_.push_back(track_flags::kAlive);
  track_obs_ids_.emplace_back();
  if (!group_ids_.empty())
    group_ids_.push_back(track_id);
  dirty_track_mark_.push_back(0u);
  retri_pending_mark_.push_back(0u);
  track_last_tri_epoch_.push_back(0u); // 0 < global_pose_epoch_(=1) → stale by default
  mark_dirty_track(track_id);
  ++registration_epoch_;
  return track_id;
}

int TrackStore::add_observation(int track_id, uint32_t image_index, uint32_t feature_id, float u,
                                float v, float scale) {
  assert(track_id >= 0 && static_cast<size_t>(track_id) < num_tracks());
  assert(static_cast<int>(image_index) < num_images_);

  const int obs_id = static_cast<int>(num_observations());
  obs_track_id_.push_back(track_id);
  obs_image_id_.push_back(image_index);
  obs_feature_id_.push_back(feature_id);
  obs_u_.push_back(u);
  obs_v_.push_back(v);
  obs_scale_.push_back(scale);
  obs_flags_.push_back(obs_flags::kAlive);
  if (has_components())
    components_.clear(); // invalidate labels on structural append
  ++n_valid_obs_;

  track_obs_ids_[static_cast<size_t>(track_id)].push_back(obs_id);
  if (static_cast<size_t>(image_index) < image_obs_ids_.size())
    image_obs_ids_[image_index].push_back(obs_id);

  // If the parent track already has XYZ, this new observation immediately contributes to n_tri.
  if (static_cast<size_t>(image_index) < image_n_tri_.size() &&
      track_has_triangulated_xyz(track_id))
    image_n_tri_[image_index]++;

  mark_dirty_track(track_id);
  mark_dirty_image(static_cast<int>(image_index));
  ++obs_epoch_;
  ++registration_epoch_;

  return obs_id;
}

bool TrackStore::is_track_valid(int track_id) const {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return false;
  return (track_flags_[static_cast<size_t>(track_id)] & track_flags::kAlive) != 0;
}

bool TrackStore::track_has_triangulated_xyz(int track_id) const {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return false;
  return (track_flags_[static_cast<size_t>(track_id)] & track_flags::kHasTriangulated) != 0;
}

bool TrackStore::is_track_skip_ba(int track_id) const {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return false;
  return (track_flags_[static_cast<size_t>(track_id)] & track_flags::kSkipFromBA) != 0;
}

void TrackStore::set_track_skip_ba(int track_id, bool skip) {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return;
  if (skip)
    track_flags_[static_cast<size_t>(track_id)] |= track_flags::kSkipFromBA;
  else
    track_flags_[static_cast<size_t>(track_id)] &= static_cast<uint8_t>(~track_flags::kSkipFromBA);
}

void TrackStore::clear_all_skip_ba_flags() {
  for (auto& f : track_flags_)
    f &= static_cast<uint8_t>(~track_flags::kSkipFromBA);
}

void TrackStore::get_track_xyz(int track_id, float* x, float* y, float* z) const {
  assert(track_id >= 0 && static_cast<size_t>(track_id) < num_tracks());
  const size_t i = static_cast<size_t>(track_id) * 3u;
  *x = track_xyz_[i];
  *y = track_xyz_[i + 1];
  *z = track_xyz_[i + 2];
}

void TrackStore::set_track_xyz(int track_id, float x, float y, float z) {
  assert(track_id >= 0 && static_cast<size_t>(track_id) < num_tracks());
  const size_t i = static_cast<size_t>(track_id) * 3u;
  const bool xyz_changed = (track_xyz_[i] != x) || (track_xyz_[i + 1] != y) || (track_xyz_[i + 2] != z);
  track_xyz_[i] = x;
  track_xyz_[i + 1] = y;
  track_xyz_[i + 2] = z;
  auto& f = track_flags_[static_cast<size_t>(track_id)];
  bool tri_flag_changed = false;
  if (!(f & track_flags::kHasTriangulated)) {
    // First time this track gets a 3D point; maintain the O(1) counter.
    f |= track_flags::kHasTriangulated;
    ++num_triangulated_;
    tri_flag_changed = true;
  }
  if (xyz_changed || tri_flag_changed) {
    ++xyz_epoch_;
    mark_dirty_track(track_id);
    if (tri_flag_changed) {
      // Only propagate image-dirty and update image_n_tri_ when tri status actually changed.
      // Pure XYZ value updates (BA refinement) do NOT alter the pyramid score.
      ++tri_status_epoch_;
      mark_track_observation_images_dirty(track_id);
      for (int obs_id : track_obs_ids_[static_cast<size_t>(track_id)]) {
        if (!is_obs_valid(obs_id))
          continue;
        const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
        if (im >= 0 && static_cast<size_t>(im) < image_n_tri_.size())
          image_n_tri_[static_cast<size_t>(im)]++;
      }
    }
  }
  // Update per-track triangulation epoch so full-scan can skip stable tracks.
  if (static_cast<size_t>(track_id) < track_last_tri_epoch_.size())
    track_last_tri_epoch_[static_cast<size_t>(track_id)] = global_pose_epoch_;
}

void TrackStore::clear_track_xyz(int track_id) {
  if (track_id < 0 || static_cast<size_t>(track_id) >= num_tracks())
    return;
  auto& f = track_flags_[static_cast<size_t>(track_id)];
  bool changed = false;
  if (f & track_flags::kHasTriangulated) {
    f &= ~track_flags::kHasTriangulated;
    --num_triangulated_;
    changed = true;
  }
  if (changed) {
    if (unique_features_)
      feature_changes_.cleared_tracks.push_back(track_id);
    ++xyz_epoch_;
    ++tri_status_epoch_;
    mark_dirty_track(track_id);
    mark_track_observation_images_dirty(track_id);
    // Decrement image_n_tri_ for all valid observers of this track.
    for (int obs_id : track_obs_ids_[static_cast<size_t>(track_id)]) {
      if (!is_obs_valid(obs_id))
        continue;
      const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
      if (im >= 0 && static_cast<size_t>(im) < image_n_tri_.size() && image_n_tri_[static_cast<size_t>(im)] > 0)
        image_n_tri_[static_cast<size_t>(im)]--;
    }
    // Reset per-track epoch so full-scan will re-process this track.
    if (static_cast<size_t>(track_id) < track_last_tri_epoch_.size())
      track_last_tri_epoch_[static_cast<size_t>(track_id)] = 0;
  }
  // run_retriangulation only drains retri_pending_ids_.  Many call sites (angle/depth/resection
  // rejection, etc.) clear XYZ without going through set_track_retriangulation_flag — enqueue here
  // so Branch B can re-triangulate.  Duplicates in the queue are OK (drain is periodic).
  set_track_retriangulation_flag(track_id, true);
}

void TrackStore::set_track_retriangulation_flag(int track_id, bool value) {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return;
  auto& f = track_flags_[static_cast<size_t>(track_id)];
  if (value) {
    f |= track_flags::kNeedsRetriangulation;
    auto& pending_m = retri_pending_mark_[static_cast<size_t>(track_id)];
    if (!pending_m) {
      pending_m = 1;
      retri_pending_ids_.push_back(track_id);
    }
  } else {
    f &= ~track_flags::kNeedsRetriangulation;
    retri_pending_mark_[static_cast<size_t>(track_id)] = 0;
  }
}

void TrackStore::drain_retriangulation_pending(std::vector<int>* out) {
  for (int tid : retri_pending_ids_) {
    if (tid >= 0 && static_cast<size_t>(tid) < retri_pending_mark_.size())
      retri_pending_mark_[static_cast<size_t>(tid)] = 0;
  }
  if (out)
    *out = std::move(retri_pending_ids_);
  // After move, retri_pending_ids_ is valid-but-unspecified; reset to empty.
  retri_pending_ids_.clear();
}

int TrackStore::consume_dirty_images(std::vector<int>* out) {
  for (int im : dirty_images_) {
    if (im >= 0 && static_cast<size_t>(im) < dirty_image_mark_.size())
      dirty_image_mark_[static_cast<size_t>(im)] = 0;
  }
  const int n = static_cast<int>(dirty_images_.size());
  if (out)
    *out = std::move(dirty_images_);
  dirty_images_.clear();
  return n;
}

int TrackStore::consume_dirty_tracks(std::vector<int>* out) {
  for (int tid : dirty_tracks_) {
    if (tid >= 0 && static_cast<size_t>(tid) < dirty_track_mark_.size())
      dirty_track_mark_[static_cast<size_t>(tid)] = 0;
  }
  const int n = static_cast<int>(dirty_tracks_.size());
  if (out)
    *out = std::move(dirty_tracks_);
  dirty_tracks_.clear();
  return n;
}

void TrackStore::clear_dirty_sets() {
  for (int im : dirty_images_) {
    if (im >= 0 && static_cast<size_t>(im) < dirty_image_mark_.size())
      dirty_image_mark_[static_cast<size_t>(im)] = 0;
  }
  for (int tid : dirty_tracks_) {
    if (tid >= 0 && static_cast<size_t>(tid) < dirty_track_mark_.size())
      dirty_track_mark_[static_cast<size_t>(tid)] = 0;
  }
  dirty_images_.clear();
  dirty_tracks_.clear();
}

const std::vector<int>& TrackStore::track_all_obs_ids_view(int track_id) const {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_obs_ids_.size())
    return empty_obs_id_view();
  return track_obs_ids_[static_cast<size_t>(track_id)];
}

const std::vector<int>& TrackStore::image_all_obs_ids_view(int image_index) const {
  if (image_index < 0 || static_cast<size_t>(image_index) >= image_obs_ids_.size())
    return empty_obs_id_view();
  return image_obs_ids_[static_cast<size_t>(image_index)];
}

uint32_t TrackStore::obs_image_index(int obs_id) const {
  assert(obs_id >= 0 && static_cast<size_t>(obs_id) < obs_image_id_.size());
  return obs_image_id_[static_cast<size_t>(obs_id)];
}

uint32_t TrackStore::obs_feature_id(int obs_id) const {
  assert(obs_id >= 0 && static_cast<size_t>(obs_id) < obs_feature_id_.size());
  return obs_feature_id_[static_cast<size_t>(obs_id)];
}

float TrackStore::obs_u(int obs_id) const {
  assert(obs_id >= 0 && static_cast<size_t>(obs_id) < obs_u_.size());
  return obs_u_[static_cast<size_t>(obs_id)];
}

float TrackStore::obs_v(int obs_id) const {
  assert(obs_id >= 0 && static_cast<size_t>(obs_id) < obs_v_.size());
  return obs_v_[static_cast<size_t>(obs_id)];
}

float TrackStore::obs_scale(int obs_id) const {
  assert(obs_id >= 0 && static_cast<size_t>(obs_id) < obs_scale_.size());
  return obs_scale_[static_cast<size_t>(obs_id)];
}

bool TrackStore::track_needs_retriangulation(int track_id) const {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return false;
  return (track_flags_[static_cast<size_t>(track_id)] & track_flags::kNeedsRetriangulation) != 0;
}

int TrackStore::get_track_observations(int track_id, std::vector<Observation>* obs_out) const {
  assert(obs_out);
  obs_out->clear();
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_obs_ids_.size())
    return 0;
  if (!is_track_valid(track_id))
    return 0;
  const std::vector<int>& ids = track_obs_ids_[static_cast<size_t>(track_id)];
  for (int obs_id : ids) {
    if (!is_obs_valid(obs_id))
      continue;
    Observation o;
    get_obs(obs_id, &o);
    obs_out->push_back(o);
  }
  return static_cast<int>(obs_out->size());
}

int TrackStore::get_track_obs_ids(int track_id, std::vector<int>* obs_ids_out) const {
  assert(obs_ids_out);
  obs_ids_out->clear();
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_obs_ids_.size())
    return 0;
  if (!is_track_valid(track_id))
    return 0;
  const std::vector<int>& ids = track_obs_ids_[static_cast<size_t>(track_id)];
  for (int obs_id : ids) {
    if (is_obs_valid(obs_id))
      obs_ids_out->push_back(obs_id);
  }
  return static_cast<int>(obs_ids_out->size());
}

int TrackStore::get_track_all_obs_ids(int track_id, std::vector<int>* obs_ids_out) const {
  assert(obs_ids_out);
  obs_ids_out->clear();
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_obs_ids_.size())
    return 0;
  // Structural access: return every obs id for this track (alive + deleted).
  // Callers that must ignore mark_track_deleted tracks should check is_track_valid() first.
  // (mark_observation_deleted does NOT clear track kAlive — only mark_track_deleted does.)
  *obs_ids_out = track_obs_ids_[static_cast<size_t>(track_id)];
  return static_cast<int>(obs_ids_out->size());
}

int TrackStore::get_image_observation_indices(int image_index,
                                              std::vector<int>* obs_indices_out) const {
  assert(obs_indices_out);
  obs_indices_out->clear();
  if (image_index < 0 || static_cast<size_t>(image_index) >= image_obs_ids_.size())
    return 0;
  const std::vector<int>& ids = image_obs_ids_[static_cast<size_t>(image_index)];
  for (int obs_id : ids) {
    if (is_obs_valid(obs_id))
      obs_indices_out->push_back(obs_id);
  }
  return static_cast<int>(obs_indices_out->size());
}

int TrackStore::get_image_all_obs_ids(int image_index, std::vector<int>* obs_ids_out) const {
  assert(obs_ids_out);
  obs_ids_out->clear();
  if (image_index < 0 || static_cast<size_t>(image_index) >= image_obs_ids_.size())
    return 0;
  *obs_ids_out = image_obs_ids_[static_cast<size_t>(image_index)];
  return static_cast<int>(obs_ids_out->size());
}

int TrackStore::get_image_track_observations(int image_index, std::vector<int>* track_ids_out,
                                             std::vector<Observation>* obs_out) const {
  if (track_ids_out)
    track_ids_out->clear();
  if (obs_out)
    obs_out->clear();
  std::vector<int> obs_ids;
  const int n = get_image_observation_indices(image_index, &obs_ids);
  if (n == 0)
    return 0;
  if (track_ids_out)
    track_ids_out->reserve(static_cast<size_t>(n));
  if (obs_out)
    obs_out->reserve(static_cast<size_t>(n));
  for (int obs_id : obs_ids) {
    if (track_ids_out)
      track_ids_out->push_back(obs_track_id_[static_cast<size_t>(obs_id)]);
    if (obs_out) {
      Observation o;
      get_obs(obs_id, &o);
      obs_out->push_back(o);
    }
  }
  return n;
}

bool TrackStore::is_obs_valid(int obs_id) const {
  if (obs_id < 0 || static_cast<size_t>(obs_id) >= obs_flags_.size())
    return false;
  return (obs_flags_[static_cast<size_t>(obs_id)] & obs_flags::kAlive) != 0;
}

int TrackStore::obs_track_id(int obs_id) const {
  assert(obs_id >= 0 && static_cast<size_t>(obs_id) < obs_track_id_.size());
  return obs_track_id_[static_cast<size_t>(obs_id)];
}

int TrackStore::group_of(int tid) const { return group_ids_.empty() ? tid : group_ids_.at(tid); }

int TrackStore::split_members(int source, const std::vector<int>& moved) {
  if (!has_components() || !is_track_valid(source) || moved.empty() ||
      moved.size() >= track_obs_ids_[source].size())
    return -1;
  int prev = -1;
  for (int oid : moved) {
    if (oid <= prev || size_t(oid) >= num_observations() || obs_track_id_[oid] != source)
      return -1;
    prev = oid;
  }
  if (group_ids_.empty()) {
    group_ids_.resize(num_tracks());
    for (size_t i = 0; i < num_tracks(); ++i)
      group_ids_[i] = static_cast<int>(i);
  }
  int child;
  if (free_tracks_.empty()) {
    child = add_track(0, 0, 0);
  } else {
    child = free_tracks_.back();
    free_tracks_.pop_back();
    track_flags_[child] = track_flags::kAlive;
    track_last_tri_epoch_[child] = 0;
    mark_dirty_track(child);
  }
  group_ids_[child] = group_ids_[source];
  track_obs_ids_[child] = moved;
  auto& ids = track_obs_ids_[source];
  size_t write = 0, next = 0;
  for (int oid : ids) {
    if (next < moved.size() && moved[next] == oid)
      ++next;
    else
      ids[write++] = oid;
  }
  ids.resize(write);
  for (int oid : moved) {
    int im = obs_image_id_[oid];
    if (is_obs_valid(oid) && track_has_triangulated_xyz(source))
      --image_n_tri_[im];
    obs_track_id_[oid] = child;
    mark_dirty_image(im);
  }
  ++obs_epoch_;
  ++registration_epoch_;
  mark_dirty_track(source);
  return child;
}

bool TrackStore::merge_members(int keep, int release) {
  if (keep == release || !is_track_valid(keep) || !is_track_valid(release) ||
      group_of(keep) != group_of(release) || group_of(release) == release)
    return false;
  auto& dst = track_obs_ids_[keep];
  auto& src = track_obs_ids_[release];
  const size_t old = dst.size();
  dst.insert(dst.end(), src.begin(), src.end());
  std::inplace_merge(dst.begin(), dst.begin() + old, dst.end());
  mark_track_deleted(release);
  set_track_retriangulation_flag(release, false);
  track_flags_[release] = 0;
  for (int oid : src) {
    const int im = obs_image_id_[oid];
    obs_track_id_[oid] = keep;
    if (is_obs_valid(oid) && track_has_triangulated_xyz(keep))
      ++image_n_tri_[im];
    mark_dirty_image(im);
  }
  src.clear();
  free_tracks_.push_back(release);
  ++obs_epoch_;
  mark_dirty_track(keep);
  return true;
}

bool TrackStore::reassign_observation(int obs_id, int new_track) {
  if (obs_id < 0 || static_cast<size_t>(obs_id) >= num_observations())
    return false;
  if (!is_track_valid(new_track))
    return false;
  const int old_track = obs_track_id_[static_cast<size_t>(obs_id)];
  if (old_track == new_track)
    return true;
  if (old_track < 0 || static_cast<size_t>(old_track) >= track_obs_ids_.size())
    return false;
  auto& src = track_obs_ids_[static_cast<size_t>(old_track)];
  auto it = std::find(src.begin(), src.end(), obs_id);
  if (it == src.end())
    return false;
  src.erase(it);
  track_obs_ids_[static_cast<size_t>(new_track)].push_back(obs_id);
  obs_track_id_[static_cast<size_t>(obs_id)] = new_track;
  const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
  if (is_obs_valid(obs_id) && im >= 0 && static_cast<size_t>(im) < image_n_tri_.size()) {
    if (track_has_triangulated_xyz(old_track) && image_n_tri_[static_cast<size_t>(im)] > 0)
      --image_n_tri_[static_cast<size_t>(im)];
    if (track_has_triangulated_xyz(new_track))
      ++image_n_tri_[static_cast<size_t>(im)];
  }
  mark_dirty_image(im);
  mark_dirty_track(old_track);
  mark_dirty_track(new_track);
  ++obs_epoch_;
  ++registration_epoch_;
  return true;
}

void TrackStore::set_twoview_neighbors(ImageNeighbors edges) {
  for (auto& row : edges) {
    std::sort(row.begin(), row.end());
    row.erase(std::unique(row.begin(), row.end()), row.end());
  }
  twoview_ = std::move(edges);
}

bool TrackStore::twoview_supported(uint32_t a, uint32_t b) const {
  if (a >= twoview_.size())
    return false;
  const auto& row = twoview_[a];
  return std::binary_search(row.begin(), row.end(), b);
}

void TrackStore::set_components(std::vector<uint16_t> labels) {
  if (labels.size() != num_observations())
    throw std::invalid_argument("component count mismatch");
  components_ = std::move(labels);
}

void TrackStore::get_obs(int obs_id, Observation* out) const {
  assert(out && obs_id >= 0 && static_cast<size_t>(obs_id) < obs_track_id_.size());
  const size_t i = static_cast<size_t>(obs_id);
  out->image_index = obs_image_id_[i];
  out->feature_id = obs_feature_id_[i];
  out->u = obs_u_[i];
  out->v = obs_v_[i];
  out->scale = obs_scale_[i];
}

void TrackStore::mark_track_deleted(int track_id) {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_flags_.size())
    return;
  auto& f = track_flags_[static_cast<size_t>(track_id)];
  if (f & track_flags::kAlive) {
    // If this track had a triangulated 3D point, decrement the counter.
    if (f & track_flags::kHasTriangulated) {
      --num_triangulated_;
      ++tri_status_epoch_;
      // Decrement image_n_tri_ for all valid observers.
      for (int obs_id : track_obs_ids_[static_cast<size_t>(track_id)]) {
        if (!is_obs_valid(obs_id))
          continue;
        const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
        if (im >= 0 && static_cast<size_t>(im) < image_n_tri_.size() && image_n_tri_[static_cast<size_t>(im)] > 0)
          image_n_tri_[static_cast<size_t>(im)]--;
      }
    }
    f &= ~track_flags::kAlive;
    if (unique_features_)
      feature_changes_.cleared_tracks.push_back(track_id);
    ++registration_epoch_;
    mark_dirty_track(track_id);
    mark_track_observation_images_dirty(track_id);
  }
}

void TrackStore::mark_observation_deleted(int obs_id) {
  if (obs_id < 0 || static_cast<size_t>(obs_id) >= obs_flags_.size())
    return;
  if (!(obs_flags_[static_cast<size_t>(obs_id)] & obs_flags::kAlive))
    return;
  obs_flags_[static_cast<size_t>(obs_id)] &= ~obs_flags::kAlive;
  if (n_valid_obs_ > 0) --n_valid_obs_;
  const int tid = obs_track_id_[static_cast<size_t>(obs_id)];
  // If the parent track has XYZ, this observation was contributing to image_n_tri_.
  if (track_has_triangulated_xyz(tid)) {
    const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
    if (im >= 0 && static_cast<size_t>(im) < image_n_tri_.size() && image_n_tri_[static_cast<size_t>(im)] > 0)
      image_n_tri_[static_cast<size_t>(im)]--;
  }
  if (unique_features_)
    feature_changes_.deleted_observations.push_back(obs_id);
  mark_dirty_track(tid);
  mark_dirty_image(static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]));
  ++obs_epoch_;
  ++registration_epoch_;
  set_track_retriangulation_flag(tid, true);
}

void TrackStore::mark_observation_deleted_restorable(int obs_id) {
  if (obs_id < 0 || static_cast<size_t>(obs_id) >= obs_flags_.size())
    return;
  if (!(obs_flags_[static_cast<size_t>(obs_id)] & obs_flags::kAlive) &&
      (obs_flags_[static_cast<size_t>(obs_id)] & obs_flags::kRestorable)) {
    return;
  }
  // If alive and parent track has XYZ, this was contributing to image_n_tri_.
  if ((obs_flags_[static_cast<size_t>(obs_id)] & obs_flags::kAlive)) {
    if (n_valid_obs_ > 0) --n_valid_obs_;
    const int tid2 = obs_track_id_[static_cast<size_t>(obs_id)];
    if (track_has_triangulated_xyz(tid2)) {
      const int im2 = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
      if (im2 >= 0 && static_cast<size_t>(im2) < image_n_tri_.size() && image_n_tri_[static_cast<size_t>(im2)] > 0)
        image_n_tri_[static_cast<size_t>(im2)]--;
    }
  }
  obs_flags_[static_cast<size_t>(obs_id)] =
      (obs_flags_[static_cast<size_t>(obs_id)] & ~obs_flags::kAlive) | obs_flags::kRestorable;
  const int tid = obs_track_id_[static_cast<size_t>(obs_id)];
  if (unique_features_)
    feature_changes_.deleted_observations.push_back(obs_id);
  mark_dirty_track(tid);
  mark_dirty_image(static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]));
  ++obs_epoch_;
  ++registration_epoch_;
  set_track_retriangulation_flag(tid, true);
}

void TrackStore::mark_observation_restored(int obs_id) {
  if (obs_id < 0 || static_cast<size_t>(obs_id) >= obs_flags_.size())
    return;
  if (obs_flags_[static_cast<size_t>(obs_id)] & obs_flags::kAlive)
    return;
  obs_flags_[static_cast<size_t>(obs_id)] |= obs_flags::kAlive;
  ++n_valid_obs_;
  const int tid = obs_track_id_[static_cast<size_t>(obs_id)];
  // Observation is alive again and parent track may have XYZ → restore image_n_tri_.
  if (track_has_triangulated_xyz(tid)) {
    const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
    if (im >= 0 && static_cast<size_t>(im) < image_n_tri_.size())
      image_n_tri_[static_cast<size_t>(im)]++;
  }
  mark_dirty_track(tid);
  mark_dirty_image(static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]));
  ++obs_epoch_;
  ++registration_epoch_;
  // kRestorable is left in place; it is harmless on an alive observation and avoids
  // the need to track "was this previously restorable" after restoration.
}

bool TrackStore::is_obs_restorable(int obs_id) const {
  if (obs_id < 0 || static_cast<size_t>(obs_id) >= obs_flags_.size())
    return false;
  const uint8_t f = obs_flags_[static_cast<size_t>(obs_id)];
  return !(f & obs_flags::kAlive) && (f & obs_flags::kRestorable);
}

int TrackStore::image_tri_count(int image_index) const {
  if (image_index < 0 || static_cast<size_t>(image_index) >= image_n_tri_.size())
    return 0;
  return image_n_tri_[static_cast<size_t>(image_index)];
}

void TrackStore::rebuild_image_n_tri() {
  image_n_tri_.assign(static_cast<size_t>(num_images_), 0);
  n_valid_obs_ = 0;
  for (size_t oi = 0; oi < obs_flags_.size(); ++oi) {
    if (obs_flags_[oi] & obs_flags::kAlive)
      ++n_valid_obs_;
  }
  for (size_t t = 0; t < num_tracks(); ++t) {
    const int tid = static_cast<int>(t);
    if (!is_track_valid(tid) || !track_has_triangulated_xyz(tid))
      continue;
    for (int obs_id : track_obs_ids_[t]) {
      if (!is_obs_valid(obs_id))
        continue;
      const int im = static_cast<int>(obs_image_id_[static_cast<size_t>(obs_id)]);
      if (im >= 0 && im < num_images_)
        image_n_tri_[static_cast<size_t>(im)]++;
    }
  }
}

bool TrackStore::is_track_tri_stale(int track_id) const {
  if (track_id < 0 || static_cast<size_t>(track_id) >= track_last_tri_epoch_.size())
    return true;
  return track_last_tri_epoch_[static_cast<size_t>(track_id)] != global_pose_epoch_;
}

namespace {
uint64_t unique_feature_key(uint32_t image, uint32_t feature) {
  return (static_cast<uint64_t>(image) << 32) | feature;
}
void erase_id(std::vector<int>& ids, int id) {
  auto it = std::find(ids.begin(), ids.end(), id);
  if (it != ids.end())
    ids.erase(it);
}
} // namespace

bool TrackStore::enable_unique_features() {
  if (num_tracks() != 0 || num_observations() != 0)
    return false;
  unique_features_ = true;
  unique_obs_.clear();
  feature_changes_ = FeatureChanges{};
  return true;
}

int TrackStore::feature_observation(uint32_t image, uint32_t feature) const {
  const auto it = unique_obs_.find(unique_feature_key(image, feature));
  return it == unique_obs_.end() ? -1 : it->second;
}

int TrackStore::create_triangulated_track(float x, float y, float z) {
  const int tid = add_track(x, y, z);
  set_track_xyz(tid, x, y, z);
  return tid;
}

bool TrackStore::can_attach_feature(int track_id, const Observation& obs) const {
  if (!unique_features_ || !is_track_valid(track_id) || !track_has_triangulated_xyz(track_id) ||
      obs.image_index >= static_cast<uint32_t>(num_images_))
    return false;
  const int existing = feature_observation(obs.image_index, obs.feature_id);
  if (existing >= 0 && obs_track_id_[static_cast<size_t>(existing)] >= 0)
    return false;
  for (int oid : track_obs_ids_[static_cast<size_t>(track_id)])
    if (obs_image_id_[static_cast<size_t>(oid)] == obs.image_index)
      return false;
  return true;
}

int TrackStore::attach_feature(int track_id, const Observation& obs) {
  if (!can_attach_feature(track_id, obs))
    return -1;
  const uint64_t key = unique_feature_key(obs.image_index, obs.feature_id);
  const int existing = feature_observation(obs.image_index, obs.feature_id);
  if (existing < 0) {
    const int oid =
        add_observation(track_id, obs.image_index, obs.feature_id, obs.u, obs.v, obs.scale);
    unique_obs_.emplace(key, oid);
    return oid;
  }
  const size_t i = static_cast<size_t>(existing);
  obs_track_id_[i] = track_id;
  obs_flags_[i] = obs_flags::kAlive;
  ++n_valid_obs_;
  track_obs_ids_[static_cast<size_t>(track_id)].push_back(existing);
  image_obs_ids_[obs.image_index].push_back(existing);
  ++image_n_tri_[obs.image_index];
  mark_dirty_track(track_id);
  mark_dirty_image(static_cast<int>(obs.image_index));
  ++obs_epoch_;
  ++registration_epoch_;
  return existing;
}

bool TrackStore::detach_observation(int obs_id) {
  if (!unique_features_ || obs_id < 0 || static_cast<size_t>(obs_id) >= num_observations())
    return false;
  const size_t i = static_cast<size_t>(obs_id);
  const int tid = obs_track_id_[i];
  if (tid < 0)
    return false;
  const int im = static_cast<int>(obs_image_id_[i]);
  if (obs_flags_[i] & obs_flags::kAlive) {
    --n_valid_obs_;
    if (is_track_valid(tid) && track_has_triangulated_xyz(tid))
      --image_n_tri_[static_cast<size_t>(im)];
  }
  obs_flags_[i] = 0;
  erase_id(track_obs_ids_[static_cast<size_t>(tid)], obs_id);
  erase_id(image_obs_ids_[static_cast<size_t>(im)], obs_id);
  obs_track_id_[i] = -1;
  mark_dirty_track(tid);
  mark_dirty_image(im);
  ++obs_epoch_;
  ++registration_epoch_;
  return true;
}

bool TrackStore::merge_triangulated_tracks(int keep, int release, float x, float y, float z) {
  if (!unique_features_ || keep == release || !is_track_valid(keep) || !is_track_valid(release) ||
      !track_has_triangulated_xyz(keep) || !track_has_triangulated_xyz(release))
    return false;
  std::unordered_set<uint32_t> images;
  for (int tid : {keep, release}) {
    for (int oid : track_obs_ids_[static_cast<size_t>(tid)]) {
      if (!is_obs_valid(oid))
        return false;
      if (!images.insert(obs_image_id_[static_cast<size_t>(oid)]).second)
        return false;
    }
  }
  auto& dst = track_obs_ids_[static_cast<size_t>(keep)];
  auto& src = track_obs_ids_[static_cast<size_t>(release)];
  for (int oid : src) {
    dst.push_back(oid);
    obs_track_id_[static_cast<size_t>(oid)] = keep;
    mark_dirty_image(static_cast<int>(obs_image_id_[static_cast<size_t>(oid)]));
  }
  src.clear();
  mark_track_deleted(release);
  set_track_retriangulation_flag(release, false);
  set_track_xyz(keep, x, y, z);
  set_track_skip_ba(keep, false);
  mark_dirty_track(keep);
  ++obs_epoch_;
  ++registration_epoch_;
  return true;
}

bool TrackStore::delete_triangulated_track(int track_id) {
  if (!unique_features_ || track_id < 0 || static_cast<size_t>(track_id) >= num_tracks())
    return false;
  const std::vector<int> ids = track_obs_ids_[static_cast<size_t>(track_id)];
  for (int oid : ids)
    detach_observation(oid);
  mark_track_deleted(track_id);
  set_track_retriangulation_flag(track_id, false);
  return true;
}

TrackStore::FeatureChanges TrackStore::take_feature_changes() {
  FeatureChanges out;
  out.deleted_observations.swap(feature_changes_.deleted_observations);
  out.cleared_tracks.swap(feature_changes_.cleared_tracks);
  return out;
}

bool TrackStore::validate_unique_features(std::string* error) const {
  const auto fail = [&](const std::string& message) {
    if (error)
      *error = message;
    return false;
  };
  std::unordered_set<uint64_t> features;
  std::vector<int> counts(static_cast<size_t>(num_images_), 0);
  int valid = 0;
  for (size_t t = 0; t < num_tracks(); ++t) {
    std::unordered_set<uint32_t> images;
    const int tid = static_cast<int>(t);
    for (int oid : track_obs_ids_[t]) {
      if (oid < 0 || static_cast<size_t>(oid) >= num_observations() ||
          obs_track_id_[static_cast<size_t>(oid)] != tid)
        return fail("track/observation index mismatch at track " + std::to_string(t));
      if (!is_obs_valid(oid))
        return fail("deleted observation remains in track " + std::to_string(t));
      const size_t i = static_cast<size_t>(oid);
      if (!is_track_valid(tid) || !track_has_triangulated_xyz(tid))
        return fail("observation belongs to an invalid track " + std::to_string(t));
      if (!images.insert(obs_image_id_[i]).second)
        return fail("track has multiple observations in one image: " + std::to_string(t));
      if (!features.insert(unique_feature_key(obs_image_id_[i], obs_feature_id_[i])).second)
        return fail("feature has multiple observations: " + std::to_string(oid));
      ++counts[obs_image_id_[i]];
      ++valid;
    }
  }
  int image_entries = 0;
  for (size_t im = 0; im < image_obs_ids_.size(); ++im) {
    for (int oid : image_obs_ids_[im]) {
      if (!is_obs_valid(oid) || obs_image_id_[static_cast<size_t>(oid)] != im ||
          obs_track_id_[static_cast<size_t>(oid)] < 0)
        return fail("image/observation index mismatch at image " + std::to_string(im));
      ++image_entries;
    }
    if (counts[im] != image_n_tri_[im])
      return fail("triangulated observation count mismatch at image " + std::to_string(im));
  }
  if (valid != n_valid_obs_ || valid != image_entries)
    return fail("valid observation count mismatch");
  return true;
}

} // namespace sfm
} // namespace insight
