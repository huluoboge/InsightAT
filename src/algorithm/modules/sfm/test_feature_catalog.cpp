#include "feature_catalog.h"
#include "track_mode.h"
#include "track_store.h"
#include "verified_matches.h"

#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

using namespace insight::sfm;

namespace {
int failures = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::cerr << "FAIL line " << __LINE__ << ": " #cond "\n";                                    \
      ++failures;                                                                                  \
    }                                                                                              \
  } while (0)

Observation obs(uint32_t image, uint32_t feature) {
  Observation o;
  o.image_index = image;
  o.feature_id = feature;
  o.u = static_cast<float>(10 * image + feature);
  o.v = static_cast<float>(20 + feature);
  o.scale = 1.5f;
  return o;
}

void check_store(const TrackStore& s) {
  std::string error;
  if (!s.validate_unique_features(&error)) {
    std::cerr << "FAIL: " << error << "\n";
    ++failures;
  }
}
} // namespace

int main() {
  const std::vector<Observation> input = {obs(0, 3), obs(0, 5), obs(1, 0),     obs(1, 2),
                                          obs(2, 1), obs(2, 4), obs(3, 100000)};
  TrackStore initial;
  initial.set_num_images(4);
  const int t0 = initial.add_track(0, 0, 0);
  for (const auto& o : input)
    initial.add_observation(t0, o.image_index, o.feature_id, o.u, o.v, o.scale);
  initial.add_observation(t0, 0, 3, input[0].u, input[0].v, 1.5f);

  FeatureCatalog catalog;
  CHECK(catalog.extract(initial));
  CHECK(catalog.size() == static_cast<int>(input.size()));
  CHECK(catalog.num_images() == 4);
  for (const auto& o : input) {
    const int id = catalog.find(o.image_index, o.feature_id);
    CHECK(id >= 0);
    if (id >= 0) {
      CHECK(catalog.observation(id).u == o.u);
      CHECK(catalog.observation(id).scale == 1.5f);
      CHECK(catalog.observation_id(id) == -1);
    }
  }
  CHECK(catalog.find(0, 4) == -1);
  CHECK(catalog.find(9, 0) == -1);

  const auto path =
      (std::filesystem::temp_directory_path() / "isat-feature-catalog-test.isat_cg").string();
  {
    VerifiedMatchWriter writer(4);
    writer.add_match(0, 3, 1, 0);
    writer.add_match(0, 5, 1, 2);
    writer.add_match(2, 1, 2 + 1, 7);
    CHECK(writer.finish(path));
  }
  {
    VerifiedMatchIndex index;
    CHECK(index.open(path));
    for (uint64_t limit : {uint64_t(0), uint64_t(1), uint64_t(1 << 20)}) {
      index.set_cache_bytes(limit);
      std::vector<VerifiedMatchEdge> edges;
      CHECK(index.feature_neighbors(0, 3, &edges));
      CHECK(edges.size() == 1 && edges[0].other_image == 1 && edges[0].other_feature == 0);
      CHECK(index.feature_neighbors(0, 4, &edges) && edges.empty());
      CHECK(catalog.count_missing_match_endpoints(index) == 2);
    }
  }
  {
    // More than 2 MiB of edges exercises eviction from a small mapped cache.
    const auto large =
        (std::filesystem::temp_directory_path() / "isat-mapped-matches-test.isat_cg").string();
    constexpr uint32_t count = 150000;
    {
      VerifiedMatchWriter writer(2);
      for (uint32_t i = 0; i < count; ++i)
        writer.add_match(0, i, 1, i);
      CHECK(writer.finish(large));
    }
    {
      VerifiedMatchIndex index;
      index.set_cache_bytes(1u << 20);
      CHECK(index.open(large));
      CHECK(index.enable_mapped_reads());
      for (int pass = 0; pass < 2; ++pass) {
        for (uint32_t i = 0; i < count; i += 997) {
          std::vector<VerifiedMatchEdge> edges;
          CHECK(index.feature_neighbors(0, i, &edges));
          CHECK(edges.size() == 1 && edges[0].other_image == 1 && edges[0].other_feature == i);
        }
      }
      std::vector<VerifiedMatchEdge> edges;
      CHECK(index.feature_neighbors(0, count, &edges) && edges.empty());
      CHECK(!index.feature_neighbors(2, 0, &edges));
      uint32_t visited = 0;
      bool consistent = true;
      CHECK(index.for_each_image_edge(1, [&](uint32_t f, const VerifiedMatchEdge& e) {
        consistent = consistent && f == visited && e.other_image == 0 && e.other_feature == f;
        ++visited;
      }));
      CHECK(consistent && visited == count);
      CHECK(index.open(path));
      CHECK(index.feature_neighbors(0, 3, &edges));
      CHECK(edges.size() == 1 && edges[0].other_image == 1 && edges[0].other_feature == 0);
    }
    std::filesystem::remove(large);
  }
  std::filesystem::remove(path);

  TrackStore s;
  s.set_num_images(4);
  CHECK(s.enable_unique_features());
  const int a = s.create_triangulated_track(0, 0, 1);
  const int b = s.create_triangulated_track(0, 0, 2);
  const int c = s.create_triangulated_track(1, 0, 2);
  const int o0 = s.attach_feature(a, input[0]);
  CHECK(o0 >= 0);
  CHECK(s.attach_feature(a, input[2]) >= 0);
  CHECK(s.attach_feature(b, input[0]) == -1); // feature already assigned
  CHECK(s.attach_feature(a, input[1]) == -1); // same image in one track
  CHECK(s.attach_feature(b, input[4]) >= 0);
  CHECK(s.attach_feature(b, input[6]) >= 0);
  CHECK(s.attach_feature(c, input[1]) >= 0);
  CHECK(s.attach_feature(c, input[3]) >= 0);
  check_store(s);

  CHECK(!s.merge_triangulated_tracks(a, c, 0, 0, 3));
  CHECK(s.is_track_valid(c) && s.track_all_obs_ids_view(c).size() == 2);
  CHECK(s.track_all_obs_ids_view(a).size() == 2);
  check_store(s);

  CHECK(s.merge_triangulated_tracks(a, b, 0, 0, 1.5f));
  CHECK(!s.is_track_valid(b));
  CHECK(s.track_all_obs_ids_view(a).size() == 4);
  check_store(s);
  s.take_feature_changes();

  s.mark_observation_deleted_restorable(o0);
  auto changes = s.take_feature_changes();
  CHECK(changes.deleted_observations.size() == 1 && changes.deleted_observations[0] == o0);
  CHECK(s.detach_observation(o0));
  CHECK(s.obs_track_id(o0) == -1);
  CHECK(s.attach_feature(c, input[0]) == -1); // c already observes image 0
  const int d = s.create_triangulated_track(2, 0, 1);
  CHECK(d > c);
  CHECK(s.attach_feature(d, input[0]) == o0); // stable observation id
  CHECK(s.attach_feature(d, input[5]) >= 0);
  check_store(s);

  s.clear_track_xyz(d);
  changes = s.take_feature_changes();
  CHECK(changes.cleared_tracks.size() == 1 && changes.cleared_tracks[0] == d);
  CHECK(s.delete_triangulated_track(d));
  CHECK(s.delete_triangulated_track(a));
  CHECK(s.delete_triangulated_track(c));
  CHECK(s.num_valid_observations() == 0);
  CHECK(s.num_triangulated_tracks() == 0);
  check_store(s);

  int i = -1, j = -1;
  CHECK(parse_initial_pair("2114,2324", &i, &j) && i == 2114 && j == 2324);
  CHECK(!parse_initial_pair("2,2", &i, &j));
  CHECK(!parse_initial_pair("-1,2", &i, &j));
  CHECK(!parse_initial_pair("1,2,3", &i, &j));

  const auto pose_path =
      (std::filesystem::temp_directory_path() / "isat-initial-poses-test.json").string();
  InitialPoses pose;
  pose.image0 = 2;
  pose.image1 = 3;
  pose.C1 = Eigen::Vector3d(1, 0, 0);
  CHECK(save_initial_poses(pose_path, pose));
  InitialPoses loaded;
  std::string error;
  CHECK(load_initial_poses(pose_path, &loaded, &error));
  CHECK(loaded.image0 == 2 && loaded.image1 == 3 && (loaded.C1 - pose.C1).norm() == 0);
  std::filesystem::remove(pose_path);

  if (failures == 0)
    std::cout << "PASS\n";
  return failures == 0 ? 0 : 1;
}
