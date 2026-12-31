/**
 * @file  test_resection_candidate_cache.cpp
 * @brief Focused unit tests for choose_resection_candidates cache behavior.
 */

#include "resection_batch.h"

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

using insight::camera::Intrinsics;
using insight::sfm::choose_fisheye_twoview_resection_candidates;
using insight::sfm::choose_resection_candidates;
using insight::sfm::collect_twoview_supported_observations;
using insight::sfm::ResectionCandidate;
using insight::sfm::ResectionScoreCache;
using insight::sfm::TrackStore;

namespace {

int fail(const std::string& msg) {
  std::cerr << "  FAIL: " << msg << "\n";
  return 1;
}

Intrinsics make_test_intrinsics() {
  Intrinsics K;
  K.fx = 1000.0;
  K.fy = 1000.0;
  K.cx = 500.0;
  K.cy = 400.0;
  K.width = 1000;
  K.height = 800;
  return K;
}

void add_triangulated_obs(TrackStore* store, int image_index, uint32_t feature_id, float u, float v,
                          std::vector<int>* obs_ids_out) {
  const int tid = store->add_track(0.0f, 0.0f, 0.0f);
  const int obs_id =
      store->add_observation(tid, static_cast<uint32_t>(image_index), feature_id, u, v, 1.0f);
  store->set_track_xyz(tid, static_cast<float>(feature_id), 1.0f, 5.0f);
  if (obs_ids_out)
    obs_ids_out->push_back(obs_id);
}

bool same_candidates(const std::vector<ResectionCandidate>& a,
                     const std::vector<ResectionCandidate>& b) {
  if (a.size() != b.size())
    return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (a[i].image_index != b[i].image_index || a[i].num_3d2d != b[i].num_3d2d ||
        a[i].coverage != b[i].coverage) {
      return false;
    }
  }
  return true;
}

int test_snapshot_hit_and_partial_refresh() {
  std::cout << "[test1] snapshot hit + dirty-image partial refresh\n";

  TrackStore store;
  store.set_num_images(3);
  std::vector<int> image1_obs_ids;

  add_triangulated_obs(&store, 1, 10u, 100.0f, 100.0f, &image1_obs_ids);
  add_triangulated_obs(&store, 1, 11u, 900.0f, 100.0f, &image1_obs_ids);
  add_triangulated_obs(&store, 1, 12u, 100.0f, 700.0f, &image1_obs_ids);
  add_triangulated_obs(&store, 1, 13u, 900.0f, 700.0f, &image1_obs_ids);
  add_triangulated_obs(&store, 1, 14u, 500.0f, 400.0f, &image1_obs_ids);
  add_triangulated_obs(&store, 1, 15u, 250.0f, 300.0f, &image1_obs_ids);

  add_triangulated_obs(&store, 2, 20u, 120.0f, 120.0f, nullptr);
  add_triangulated_obs(&store, 2, 21u, 880.0f, 120.0f, nullptr);
  add_triangulated_obs(&store, 2, 22u, 120.0f, 680.0f, nullptr);
  add_triangulated_obs(&store, 2, 23u, 880.0f, 680.0f, nullptr);

  store.clear_dirty_sets();

  std::vector<bool> registered = {true, false, false};
  std::vector<Intrinsics> cameras = {make_test_intrinsics()};
  std::vector<int> image_to_camera_index = {0, 0, 0};
  ResectionScoreCache cache;

  const auto first = choose_resection_candidates(store, registered, cameras, image_to_camera_index,
                                                 4, 10, 0.0f, 4, &cache);
  if (first.size() != 2)
    return fail("first choose_resection_candidates call must return two candidates");
  if (first[0].image_index != 1 || first[0].num_3d2d != 6)
    return fail("image 1 should be the best initial candidate with 6 correspondences");

  const auto second = choose_resection_candidates(store, registered, cameras, image_to_camera_index,
                                                  4, 10, 0.0f, 4, &cache);
  if (!same_candidates(first, second))
    return fail("snapshot cache hit must return the same candidate snapshot");

  const int image1_n_tri_before = cache.entries[1].n_tri;
  const int image2_n_tri_before = cache.entries[2].n_tri;
  store.mark_observation_deleted(image1_obs_ids.front());

  const auto third = choose_resection_candidates(store, registered, cameras, image_to_camera_index,
                                                 4, 10, 0.0f, 4, &cache);
  if (third.size() != 2)
    return fail("dirty-image refresh must still produce two candidates");
  if (cache.entries[1].n_tri != image1_n_tri_before - 1)
    return fail("dirty-image refresh must update only the modified image count");
  if (cache.entries[2].n_tri != image2_n_tri_before)
    return fail("dirty-image refresh must preserve untouched image cache entries");

  std::vector<int> dirty_images;
  if (store.consume_dirty_images(&dirty_images) != 0)
    return fail("choose_resection_candidates must consume dirty image ids during partial refresh");

  std::cout << "  PASS\n";
  return 0;
}

int test_parameter_only_rerank() {
  std::cout << "[test2] parameter-only rerank reuses per-image cache\n";

  TrackStore store;
  store.set_num_images(3);
  add_triangulated_obs(&store, 1, 30u, 100.0f, 100.0f, nullptr);
  add_triangulated_obs(&store, 1, 31u, 900.0f, 100.0f, nullptr);
  add_triangulated_obs(&store, 1, 32u, 100.0f, 700.0f, nullptr);
  add_triangulated_obs(&store, 1, 33u, 900.0f, 700.0f, nullptr);
  add_triangulated_obs(&store, 1, 34u, 500.0f, 400.0f, nullptr);

  add_triangulated_obs(&store, 2, 40u, 150.0f, 150.0f, nullptr);
  add_triangulated_obs(&store, 2, 41u, 850.0f, 150.0f, nullptr);
  add_triangulated_obs(&store, 2, 42u, 150.0f, 650.0f, nullptr);
  add_triangulated_obs(&store, 2, 43u, 850.0f, 650.0f, nullptr);

  store.clear_dirty_sets();

  std::vector<bool> registered = {true, false, false};
  std::vector<Intrinsics> cameras = {make_test_intrinsics()};
  std::vector<int> image_to_camera_index = {0, 0, 0};
  ResectionScoreCache cache;

  const auto full = choose_resection_candidates(store, registered, cameras, image_to_camera_index,
                                                4, 10, 0.0f, 4, &cache);
  if (full.size() != 2)
    return fail("parameter rerank setup must produce two candidates");
  const int image1_n_tri = cache.entries[1].n_tri;
  const int image2_n_tri = cache.entries[2].n_tri;
  const float image1_cov = cache.entries[1].score;
  const float image2_cov = cache.entries[2].score;

  const auto limited = choose_resection_candidates(store, registered, cameras,
                                                   image_to_camera_index, 4, 1, 0.0f, 4, &cache);
  if (limited.size() != 1)
    return fail("max_candidates change must rerank down to one candidate");
  if (limited[0].image_index != full[0].image_index)
    return fail("parameter-only rerank must preserve best candidate ordering");
  if (cache.entries[1].n_tri != image1_n_tri || cache.entries[2].n_tri != image2_n_tri ||
      cache.entries[1].score != image1_cov || cache.entries[2].score != image2_cov) {
    return fail("parameter-only rerank must reuse cached per-image entries");
  }

  std::cout << "  PASS\n";
  return 0;
}

} // namespace

void add_track_observation(TrackStore* store, int track_id, int image_index, uint32_t feature_id,
                           float u, float v) {
  store->add_observation(track_id, static_cast<uint32_t>(image_index), feature_id, u, v, 1.0f);
}

int test_twoview_support_ignores_non_ok_track_extension() {
  std::cout << "[test3] twoview support ignores observations joined without a twoview_ok edge\n";

  TrackStore store;
  store.set_num_images(3);
  // Image 0 is registered. This track reaches image 1, and pair (0, 1) is twoview_ok.
  const int supported = store.add_track(0.0f, 0.0f, 0.0f);
  add_track_observation(&store, supported, 0, 1, 10.0f, 10.0f);
  add_track_observation(&store, supported, 1, 2, 20.0f, 20.0f);
  store.set_track_xyz(supported, 1.0f, 2.0f, 5.0f);
  // This track also reaches registered image 0, but pair (0, 2) is not twoview_ok.
  const int extended = store.add_track(0.0f, 0.0f, 0.0f);
  add_track_observation(&store, extended, 0, 3, 30.0f, 30.0f);
  add_track_observation(&store, extended, 2, 5, 50.0f, 50.0f);
  store.set_track_xyz(extended, 3.0f, 4.0f, 5.0f);

  std::vector<bool> registered = {true, false, false};
  std::vector<std::vector<uint32_t>> neighbors(3);
  neighbors[0].push_back(1);
  neighbors[1].push_back(0);
  std::vector<int> supported_obs;
  const int n1 =
      collect_twoview_supported_observations(store, 1, registered, neighbors, &supported_obs);
  if (n1 != 1 || supported_obs.size() != 1)
    return fail(
        "image 1 must keep the observation whose track meets a twoview_ok registered image");
  if (store.obs_track_id(supported_obs[0]) != supported)
    return fail("supported observation must belong to the twoview_ok track");

  const int n2 =
      collect_twoview_supported_observations(store, 2, registered, neighbors, &supported_obs);
  if (n2 != 0)
    return fail(
        "an observation whose only registered co-observer is not twoview_ok must not count");

  store.set_components({0, 0, 451, 451});
  if (collect_twoview_supported_observations(store, 2, registered, neighbors, &supported_obs) != 1)
    return fail("same component must support pure rotation without a two-view edge");
  store.set_components({0, 0, 451, 195});
  if (collect_twoview_supported_observations(store, 2, registered, neighbors, &supported_obs) != 0)
    return fail("component IDs must not truncate to eight bits");
  std::cout << "  PASS\n";
  return 0;
}

int test_fisheye_chooser_ranks_by_twoview_support() {
  std::cout << "[test4] fisheye chooser ranks by twoview_ok-supported observations\n";

  TrackStore store;
  store.set_num_images(3);
  // Image 1 has fewer raw correspondences, all supported by a twoview_ok edge to image 0.
  for (uint32_t fid = 0; fid < 5; ++fid) {
    const int tid = store.add_track(0.0f, 0.0f, 0.0f);
    add_track_observation(&store, tid, 0, fid, 100.0f + static_cast<float>(fid), 110.0f);
    add_track_observation(&store, tid, 1, fid + 100, 200.0f + static_cast<float>(fid), 210.0f);
    store.set_track_xyz(tid, static_cast<float>(fid), 1.0f, 5.0f);
  }
  // Image 2 has more raw correspondences, but none of its tracks has a twoview_ok edge to image 0.
  for (uint32_t fid = 0; fid < 8; ++fid) {
    const int tid = store.add_track(0.0f, 0.0f, 0.0f);
    add_track_observation(&store, tid, 0, fid + 200, 120.0f + static_cast<float>(fid), 130.0f);
    add_track_observation(&store, tid, 2, fid + 300, 300.0f + static_cast<float>(fid), 310.0f);
    store.set_track_xyz(tid, static_cast<float>(fid), 2.0f, 6.0f);
  }
  store.clear_dirty_sets();

  std::vector<bool> registered = {true, false, false};
  std::vector<Intrinsics> cameras = {make_test_intrinsics()};
  std::vector<int> image_to_camera_index = {0, 0, 0};
  const auto raw = choose_resection_candidates(store, registered, cameras, image_to_camera_index, 4,
                                               10, 0.0f, 4, nullptr);
  if (raw.empty() || raw[0].image_index != 2)
    return fail("raw 3D-2D ranking must still prefer the image with more correspondences");

  std::vector<std::vector<uint32_t>> neighbors(3);
  neighbors[0].push_back(1);
  neighbors[1].push_back(0);
  const auto supported = choose_fisheye_twoview_resection_candidates(
      store, registered, cameras, image_to_camera_index, neighbors, 4, 10, 0.0f, 4);
  if (supported.size() != 1 || supported[0].image_index != 1)
    return fail(
        "fisheye chooser must keep the twoview_ok-supported image and drop the extended one");
  if (supported[0].num_3d2d != 5)
    return fail("fisheye chooser must score the supported observation count");

  std::cout << "  PASS\n";
  return 0;
}

int test_pinhole_prefers_expandable_candidate() {
  std::cout << "[test5] default pinhole ranking prefers a candidate that can still grow\n";

  TrackStore store;
  store.set_num_images(4);
  // Image 0 is registered. Image 1 has more local 3D-2D, but those tracks do not reach image 3.
  for (uint32_t fid = 0; fid < 8; ++fid) {
    const int tid = store.add_track(0.0f, 0.0f, 0.0f);
    add_track_observation(&store, tid, 0, fid, 80.0f + static_cast<float>(fid) * 40.0f,
                          90.0f + static_cast<float>(fid) * 20.0f);
    add_track_observation(&store, tid, 1, fid + 20, 100.0f + static_cast<float>(fid) * 30.0f,
                          120.0f + static_cast<float>(fid) * 25.0f);
    store.set_track_xyz(tid, static_cast<float>(fid), 1.0f, 5.0f);
  }
  // Image 2 has fewer current 3D-2D, but its tracks also observe unregistered image 3.
  for (uint32_t fid = 0; fid < 5; ++fid) {
    const int tid = store.add_track(0.0f, 0.0f, 0.0f);
    add_track_observation(&store, tid, 0, fid + 40, 140.0f + static_cast<float>(fid) * 50.0f,
                          160.0f + static_cast<float>(fid) * 30.0f);
    add_track_observation(&store, tid, 2, fid + 60, 180.0f + static_cast<float>(fid) * 40.0f,
                          200.0f + static_cast<float>(fid) * 20.0f);
    add_track_observation(&store, tid, 3, fid + 80, 220.0f + static_cast<float>(fid) * 35.0f,
                          240.0f + static_cast<float>(fid) * 15.0f);
    store.set_track_xyz(tid, static_cast<float>(fid), 2.0f, 6.0f);
  }
  store.clear_dirty_sets();

  std::vector<bool> registered = {true, false, false, false};
  std::vector<Intrinsics> cameras = {make_test_intrinsics()};
  std::vector<int> image_to_camera_index = {0, 0, 0, 0};
  const auto ranked = choose_resection_candidates(store, registered, cameras, image_to_camera_index,
                                                  4, 10, 0.0f, 4, nullptr);
  if (ranked.size() < 2)
    return fail("expansion ranking setup must produce at least two candidates");
  if (ranked[0].image_index != 2)
    return fail("default pinhole ranking must prefer the candidate that reaches another image");
  if (ranked[0].expansion < 1)
    return fail("expandable candidate must report remaining unregistered support");
  bool saw_local = false;
  for (const auto& cand : ranked) {
    if (cand.image_index == 1)
      saw_local = true;
  }
  if (!saw_local)
    return fail("the locally dense image should remain eligible");
  if (ranked.back().image_index != 1)
    return fail("the locally dense image should rank after expandable candidates");

  std::cout << "  PASS\n";
  return 0;
}

int main() {
  int failures = 0;
  failures += test_snapshot_hit_and_partial_refresh();
  failures += test_parameter_only_rerank();
  failures += test_twoview_support_ignores_non_ok_track_extension();
  failures += test_fisheye_chooser_ranks_by_twoview_support();
  failures += test_pinhole_prefers_expandable_candidate();
  if (failures == 0)
    std::cout << "\nAll tests PASSED.\n";
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}