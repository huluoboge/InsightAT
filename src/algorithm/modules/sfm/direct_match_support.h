/**
 * @file  direct_match_support.h
 * @brief Fisheye next-view support and PnP correspondences from verified matches.
 *
 * An unregistered feature sees a 3D point only when it has a verified match to a
 * registered observation that is currently attached to that logical track.
 */

#pragma once

#include "track_store.h"
#include "verified_matches.h"
#include <cstdint>
#include <vector>

namespace insight {
namespace sfm {

struct DirectMatchCorrespondence {
  int obs_id = -1;
  int track_id = -1;
};

class DirectMatchSupport {
public:
  bool init(const TrackStore& store, VerifiedMatchIndex* index);
  bool ready() const { return index_ != nullptr && index_->is_open(); }

  /// Diff current registered attachments and update unregistered support counts.
  void sync(const TrackStore& store, const std::vector<bool>& registered);

  int visible_count(const TrackStore& store, int image) const;
  void visible_observations(const TrackStore& store, int image, std::vector<int>* obs_ids) const;

  /// Recompute PnP correspondences for one unregistered image from its match block.
  int collect_correspondences(const TrackStore& store, int image,
                              const std::vector<bool>& registered,
                              std::vector<DirectMatchCorrespondence>* out) const;

  /// Direct-match support plus observations already sitting on a triangulated track.
  int visible_count_with_tracks(const TrackStore& store, int image,
                                const std::vector<bool>& registered) const;
  void visible_observations_with_tracks(const TrackStore& store, int image,
                                        const std::vector<bool>& registered,
                                        std::vector<int>* obs_ids) const;
  int collect_correspondences_with_tracks(const TrackStore& store, int image,
                                          const std::vector<bool>& registered,
                                          std::vector<DirectMatchCorrespondence>* out) const;

private:
  int attached_track(const TrackStore& store, int obs_id, const std::vector<bool>& registered) const;
  void add_support(const TrackStore& store, int obs_id, int delta,
                   const std::vector<bool>& registered,
                   const std::vector<VerifiedMatchEdge>& neighbors);
  int find_obs(uint32_t image, uint32_t feature) const;

  VerifiedMatchIndex* index_ = nullptr;
  std::vector<std::vector<int>> feature_obs_;
  std::vector<std::vector<uint16_t>> feature_support_;
  std::vector<int> image_visible_;
  std::vector<int> obs_attached_track_;
  std::vector<char> was_registered_;
};

/// Move an observation onto \p track_id if that track has no observation from the same image.
bool attach_observation_to_track(TrackStore* store, int obs_id, int track_id);

} // namespace sfm
} // namespace insight
