#include "direct_match_support.h"
#include "resection_batch.h"
#include "verified_matches.h"

#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

using insight::camera::Intrinsics;
using insight::sfm::attach_observation_to_track;
using insight::sfm::choose_fisheye_direct_match_resection_candidates;
using insight::sfm::choose_resection_candidates;
using insight::sfm::DirectMatchCorrespondence;
using insight::sfm::DirectMatchSupport;
using insight::sfm::TrackStore;
using insight::sfm::VerifiedMatchIndex;
using insight::sfm::VerifiedMatchWriter;

namespace {

int fail(const std::string& msg) {
  std::cerr << "  FAIL: " << msg << "\n";
  return 1;
}

Intrinsics make_k() {
  Intrinsics K;
  K.fx = 1000;
  K.fy = 1000;
  K.cx = 500;
  K.cy = 400;
  K.width = 1000;
  K.height = 800;
  return K;
}

int add_obs(TrackStore* store, int tid, int image, uint32_t feat, float u, float v) {
  return store->add_observation(tid, static_cast<uint32_t>(image), feat, u, v, 1.0f);
}

} // namespace

static int test_direct_match_ignores_union_find_track_impl(const std::string& path) {
  std::cout << "[test] direct match uses registered logical track, not UF track\n";
  TrackStore store;
  store.set_num_images(3);
  const int registered_track = store.add_track(0, 0, 0);
  add_obs(&store, registered_track, 0, 1, 10, 10);
  store.set_track_xyz(registered_track, 1, 2, 5);

  // Unregistered feature 7 sits on a different UF track that also has XYZ.
  const int wrong = store.add_track(0, 0, 0);
  add_obs(&store, wrong, 1, 7, 20, 20);
  add_obs(&store, wrong, 2, 9, 30, 30);
  store.set_track_xyz(wrong, 9, 9, 9);

  VerifiedMatchWriter writer(3);
  writer.add_match(0, 1, 1, 7); // registered feature 1 matches unregistered feature 7
  if (!writer.finish(path))
    return fail("failed to write match graph");

  VerifiedMatchIndex index;
  if (!index.open(path))
    return fail("failed to open match graph");
  DirectMatchSupport support;
  if (!support.init(store, &index))
    return fail("support init failed");
  std::vector<bool> registered = {true, false, false};
  support.sync(store, registered);
  if (support.visible_count(store, 1) != 1)
    return fail("unregistered feature with a direct match must count as visible");
  if (support.visible_count(store, 2) != 0)
    return fail("feature without a direct match must not count, even on a triangulated UF track");

  std::vector<DirectMatchCorrespondence> corrs;
  if (support.collect_correspondences(store, 1, registered, &corrs) != 1)
    return fail("expected one PnP correspondence");
  if (corrs[0].track_id != registered_track)
    return fail("PnP 3D point must come from the registered observation logical track");

  store.mark_observation_deleted(0);
  support.sync(store, registered);
  if (support.visible_count(store, 1) != 0)
    return fail("culling the registered observation must drop unregistered support");

  return 0;
}

int test_direct_match_ignores_union_find_track() {
  const auto path =
      (std::filesystem::temp_directory_path() / "isat-direct-match-test.isat_cg").string();
  const int result = test_direct_match_ignores_union_find_track_impl(path);
  // The index is destroyed when the test body returns. Windows cannot delete an open file.
  std::error_code ec;
  std::filesystem::remove(path, ec);
  if (ec && result == 0)
    return fail("failed to remove match graph: " + ec.message());
  if (result == 0)
    std::cout << "  PASS\n";
  return result;
}

int test_attach_after_pnp() {
  std::cout << "[test] attach moves the observation onto the correspondence track\n";
  TrackStore store;
  store.set_num_images(2);
  const int dst = store.add_track(0, 0, 0);
  const int src = store.add_track(0, 0, 0);
  add_obs(&store, dst, 0, 1, 10, 10);
  const int oid = add_obs(&store, src, 1, 2, 20, 20);
  store.set_track_xyz(dst, 1, 2, 5);
  if (!attach_observation_to_track(&store, oid, dst))
    return fail("attach should succeed");
  if (store.obs_track_id(oid) != dst)
    return fail("observation must move to the correspondence track");
  std::cout << "  PASS\n";
  return 0;
}

static int test_chooser_uses_direct_support_impl(const std::string& path) {
  std::cout << "[test] fisheye chooser ranks by direct-match support\n";
  TrackStore store;
  store.set_num_images(3);
  for (uint32_t fid = 0; fid < 5; ++fid) {
    const int tid = store.add_track(0, 0, 0);
    add_obs(&store, tid, 0, fid, 100.f + fid, 110.f);
    add_obs(&store, tid, 1, fid + 100, 200.f + fid, 210.f);
    store.set_track_xyz(tid, static_cast<float>(fid), 1.f, 5.f);
  }
  for (uint32_t fid = 0; fid < 8; ++fid) {
    const int tid = store.add_track(0, 0, 0);
    add_obs(&store, tid, 0, fid + 200, 120.f + fid, 130.f);
    add_obs(&store, tid, 2, fid + 300, 300.f + fid, 310.f);
    store.set_track_xyz(tid, static_cast<float>(fid), 2.f, 6.f);
  }

  VerifiedMatchWriter writer(3);
  for (uint32_t fid = 0; fid < 5; ++fid)
    writer.add_match(0, fid, 1, fid + 100);
  if (!writer.finish(path))
    return fail("failed to write chooser graph");
  VerifiedMatchIndex index;
  if (!index.open(path))
    return fail("failed to open chooser graph");
  DirectMatchSupport support;
  support.init(store, &index);

  std::vector<bool> registered = {true, false, false};
  std::vector<Intrinsics> cameras = {make_k()};
  std::vector<int> image_to_camera = {0, 0, 0};
  const auto raw = choose_resection_candidates(store, registered, cameras, image_to_camera, 4, 10,
                                               0.0f, 4, nullptr);
  if (raw.empty() || raw[0].image_index != 2)
    return fail("raw ranking should still prefer the image with more UF correspondences");
  const auto picked = choose_fisheye_direct_match_resection_candidates(
      store, support, registered, cameras, image_to_camera, 4, 10, 0.0f, 4);
  if (picked.size() != 1 || picked[0].image_index != 1 || picked[0].num_3d2d != 5)
    return fail("direct-match chooser must keep only the image with verified matches");
  return 0;
}

static int test_pinhole_keeps_track_correspondence_impl(const std::string& path) {
  std::cout << "[test] pinhole union keeps a triangulated track without a direct edge\n";
  TrackStore store;
  store.set_num_images(3);
  const int tid = store.add_track(0, 0, 0);
  add_obs(&store, tid, 0, 1, 10, 10);
  add_obs(&store, tid, 2, 9, 30, 30);
  store.set_track_xyz(tid, 1, 2, 5);

  VerifiedMatchWriter writer(3);
  writer.add_match(0, 1, 1, 7);
  if (!writer.finish(path))
    return fail("failed to write union graph");
  VerifiedMatchIndex index;
  if (!index.open(path))
    return fail("failed to open union graph");
  DirectMatchSupport support;
  if (!support.init(store, &index))
    return fail("union support init failed");
  std::vector<bool> registered = {true, false, false};
  support.sync(store, registered);
  if (support.visible_count(store, 2) != 0)
    return fail("image 2 has no direct match to the registered observation");
  if (support.visible_count_with_tracks(store, 2, registered) != 1)
    return fail("pinhole union must keep the observation already on the triangulated track");
  std::vector<DirectMatchCorrespondence> corrs;
  if (support.collect_correspondences_with_tracks(store, 2, registered, &corrs) != 1)
    return fail("pinhole PnP must keep the triangulated track correspondence");
  if (corrs[0].track_id != tid)
    return fail("union correspondence must use the current logical track");
  return 0;
}

int test_pinhole_keeps_track_correspondence() {
  const auto path =
      (std::filesystem::temp_directory_path() / "isat-direct-match-union.isat_cg").string();
  const int result = test_pinhole_keeps_track_correspondence_impl(path);
  std::error_code ec;
  std::filesystem::remove(path, ec);
  if (ec && result == 0)
    return fail("failed to remove union match graph: " + ec.message());
  if (result == 0)
    std::cout << "  PASS\n";
  return result;
}

int test_chooser_uses_direct_support() {
  const auto path =
      (std::filesystem::temp_directory_path() / "isat-direct-match-chooser.isat_cg").string();
  const int result = test_chooser_uses_direct_support_impl(path);
  // The index is destroyed when the test body returns. Windows cannot delete an open file.
  std::error_code ec;
  std::filesystem::remove(path, ec);
  if (ec && result == 0)
    return fail("failed to remove match graph: " + ec.message());
  if (result == 0)
    std::cout << "  PASS\n";
  return result;
}

int main() {
  int failures = 0;
  failures += test_direct_match_ignores_union_find_track();
  failures += test_attach_after_pnp();
  failures += test_chooser_uses_direct_support();
  failures += test_pinhole_keeps_track_correspondence();
  if (failures == 0)
    std::cout << "\nAll tests PASSED.\n";
  return failures == 0 ? 0 : 1;
}
