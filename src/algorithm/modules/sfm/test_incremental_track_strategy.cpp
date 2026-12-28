#include "../../io/track_store_idc.h"
#include "../camera/camera_utils.h"
#include "incremental_track_strategy.h"
#include "view_graph.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <vector>

using namespace insight;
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

using Edge = std::array<uint32_t, 4>;

struct Scene {
  static constexpr int kImages = 6;
  static constexpr int kBase = 30;
  std::vector<Eigen::Vector3d> points;
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> image_to_camera = std::vector<int>(kImages, 0);
  std::vector<Eigen::Matrix3d> R =
      std::vector<Eigen::Matrix3d>(kImages, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> C;
  std::vector<bool> registered = std::vector<bool>(kImages, false);
  std::vector<Observation> observations;
  std::vector<Edge> edges;
  TrackStore store;
  VerifiedMatchIndex matches;
  TrackModeOptions options;
  std::unique_ptr<IncrementalTrackStrategy> strategy;
  std::unique_ptr<TrackContext> ctx;
  std::string path;

  explicit Scene(const std::string& name) {
    camera::Intrinsics K;
    K.model = camera::CameraModelType::kOpenCVFisheye;
    K.fx = 191;
    K.fy = 191;
    K.cx = 256;
    K.cy = 256;
    K.width = 512;
    K.height = 512;
    K.theta_max = 1.9;
    cameras.push_back(K);
    C = {{0, 0, 0}, {1, 0, 0}, {0.3, 0.2, 0}, {0.7, -0.2, 0.1}, {-0.4, 0.1, 0}, {1.3, 0.1, -0.1}};
    for (int i = 0; i < kBase; ++i)
      points.emplace_back(-1.5 + 0.6 * (i % 6), -1.0 + 0.5 * (i / 6), 3.0 + 0.2 * (i % 4));
    points.emplace_back(4.6, 0.15, -0.7); // hyper-hemispheric ray
    points.emplace_back(0.4, 0.3, 4.0);
    points.emplace_back(-0.8, 0.7, 5.0);
    for (int im = 0; im < kImages; ++im) {
      for (size_t p = 0; p < points.size(); ++p) {
        Eigen::Vector2d pixel;
        CHECK(camera::project_camera_point(K, points[p] - C[im], &pixel));
        Observation o;
        o.image_index = static_cast<uint32_t>(im);
        o.feature_id = static_cast<uint32_t>(p);
        o.u = static_cast<float>(pixel.x());
        o.v = static_cast<float>(pixel.y());
        observations.push_back(o);
      }
    }
    for (uint32_t p = 0; p <= kBase; ++p) {
      edges.push_back({0, p, 1, p});
      edges.push_back({0, p, 2, p});
      edges.push_back({1, p, 2, p});
      edges.push_back({2, p, 3, p});
    }
    path = (std::filesystem::temp_directory_path() /
            ("isat-incremental-strategy-" + name + ".isat_cg"))
               .string();
  }

  ~Scene() {
    strategy.reset();
    std::error_code ec;
    std::filesystem::remove(path, ec);
    std::filesystem::remove(path + ".tracks", ec);
  }

  bool start() {
    {
      VerifiedMatchWriter writer(kImages);
      for (const auto& e : edges)
        writer.add_match(e[0], e[1], e[2], e[3]);
      if (!writer.finish(path))
        return false;
    }
    if (!matches.open(path))
      return false;
    FeatureCatalog catalog;
    if (!catalog.build(kImages, observations))
      return false;
    options.mode = TrackMode::kIncremental;
    options.has_initial_poses = true;
    options.initial_poses.image0 = 0;
    options.initial_poses.image1 = 1;
    options.initial_poses.C1 = C[1];
    IncrementalInitializationOptions init;
    init.min_tracks = 10;
    init.min_num_inliers = 10;
    init.min_median_angle_deg = 2;
    ctx = std::make_unique<TrackContext>(
        TrackContext{&store, &R, &C, &registered, &cameras, &image_to_camera});
    strategy =
        std::make_unique<IncrementalTrackStrategy>(std::move(catalog), &matches, options, init);
    ViewGraph graph;
    InitialState state;
    return strategy->initialize(*ctx, graph, &state);
  }

  int feature(int image, int point) const {
    return strategy->catalog().find(static_cast<uint32_t>(image), static_cast<uint32_t>(point));
  }
  int observation(int image, int point) const {
    return strategy->catalog().observation_id(feature(image, point));
  }
  int track(int image, int point) const {
    const int oid = observation(image, point);
    return oid >= 0 && store.is_obs_valid(oid) ? store.obs_track_id(oid) : -1;
  }
  void check() const { CHECK(strategy->validate(*ctx)); }
};

void test_registration_and_recovery() {
  Scene s("registration");
  // Image 2 feature 0 also matches a different 3D point.
  s.edges.push_back({2, 0, 0, 1});
  CHECK(s.start());
  CHECK(s.store.num_triangulated_tracks() == Scene::kBase + 1);
  CHECK(s.track(0, Scene::kBase) >= 0);
  CHECK(s.observation(2, 0) == -1); // unregistered features are not stored
  s.check();

  CandidateOptions candidates;
  candidates.min_3d2d = 10;
  const auto chosen = s.strategy->choose_candidates(*s.ctx, candidates);
  CHECK(!chosen.empty());

  PoseTrial trial;
  trial.min_inliers = 10;
  CHECK(s.strategy->trial_pose(*s.ctx, 2, &trial));
  CHECK(trial.inliers >= Scene::kBase);
  CHECK(trial.collected == Scene::kBase + 2);
  CHECK(trial.correspondences.size() == static_cast<size_t>(Scene::kBase + 1));
  CHECK((s.C[2] + trial.R.transpose() * trial.t).norm() < 1e-3);
  TrackUpdate update;
  CHECK(s.strategy->commit_pose(*s.ctx, 2, trial, &update));
  CHECK(s.registered[2]);
  CHECK(s.track(2, 0) == s.track(0, 0));
  CHECK(!s.strategy->commit_pose(*s.ctx, 2, trial, &update)); // already registered
  s.check();

  // Completion follows 0/1 -> 2 -> 3.
  s.registered[3] = true;
  s.strategy->refine_after_global_ba(*s.ctx);
  CHECK(s.track(3, 4) >= 0 && s.track(3, 4) == s.track(0, 4));
  s.check();

  const int oid = s.observation(2, 5);
  const int original = s.track(2, 5);
  s.store.mark_observation_deleted(oid);
  s.strategy->after_ba(*s.ctx, true, true);
  CHECK(s.track(2, 5) == -1);
  CHECK(s.store.obs_track_id(oid) == -1);
  s.check();

  RefineRequest pending;
  pending.scope = RefineScope::kPending;
  pending.min_tri_angle_deg = 1.5;
  s.strategy->refine(*s.ctx, pending);
  CHECK(s.track(2, 5) == original);
  CHECK(s.observation(2, 5) == oid);
  s.check();

  s.strategy->release_image(*s.ctx, 2);
  CHECK(!s.registered[2]);
  CHECK(s.store.image_tri_count(2) == 0);
  s.check();
  PoseTrial again;
  again.min_inliers = 10;
  CHECK(s.strategy->trial_pose(*s.ctx, 2, &again));
  CHECK(s.strategy->commit_pose(*s.ctx, 2, again, &update));
  CHECK(s.registered[2] && s.store.image_tri_count(2) >= Scene::kBase);
  s.check();

  // Serialization keeps valid triangulated tracks and optional mode metadata.
  const std::vector<uint32_t> indices = {0, 1, 2, 3, 4, 5};
  const std::string out = s.path + ".tracks";
  const int deleted = s.store.create_triangulated_track(0, 0, 1);
  s.store.mark_track_deleted(deleted);
  TrackSaveOptions save;
  save.is_sfm_result = true;
  SfMResultData poses;
  poses.pose_R.assign(Scene::kImages * 9, 0);
  poses.pose_C.assign(Scene::kImages * 3, 0);
  poses.registered.assign(Scene::kImages, 0);
  poses.cam_idx.assign(Scene::kImages, 0);
  save.sfm_pose = &poses;
  save.track_mode = "incremental";
  save.track_mode_metadata = R"({"random_seed":7})";
  save.only_valid_triangulated = true;
  CHECK(save_track_store_to_idc(s.store, indices, out, nullptr, &save));
  TrackStore loaded;
  CHECK(load_track_store_from_idc(out, &loaded));
  CHECK(static_cast<int>(loaded.num_tracks()) == s.store.num_triangulated_tracks());
  CHECK(loaded.num_valid_observations() == s.store.num_valid_observations());
  std::string metadata;
  CHECK(load_track_mode_metadata(out, &metadata));
  CHECK(metadata.find("\"incremental\"") != std::string::npos);
  CHECK(metadata.find("\"random_seed\":7") != std::string::npos);

  CHECK(save_track_store_to_idc(loaded, indices, out));
  CHECK(load_track_mode_metadata(out, &metadata));
  CHECK(metadata.find("\"prebuilt\"") != std::string::npos);
}

void test_conflicting_matches() {
  Scene s("conflicts");
  const uint32_t a = Scene::kBase + 1;
  const uint32_t b = Scene::kBase + 2;
  // Point a is seen by images 2, 3 and 4; point b by images 0, 1 and 5.
  s.edges.push_back({2, a, 3, a});
  s.edges.push_back({2, a, 4, a});
  s.edges.push_back({3, a, 4, a});
  // False matches connect the two different points.
  s.edges.push_back({2, a, 4, b});
  s.edges.push_back({2, a, 5, b});
  s.edges.push_back({2, a, 3, b});
  s.edges.push_back({4, b, 5, b});
  s.edges.push_back({4, b, 3, b});
  s.edges.push_back({3, b, 5, b});
  CHECK(s.start());
  for (int im : {2, 3, 4, 5})
    s.registered[static_cast<size_t>(im)] = true;
  s.strategy->triangulate(*s.ctx, {2});
  const int ta = s.track(2, a);
  const int tb = s.track(4, b);
  CHECK(ta >= 0 && tb >= 0 && ta != tb);
  CHECK(s.track(3, a) == ta && s.track(4, a) == ta);
  CHECK(s.track(3, b) == tb && s.track(5, b) == tb);
  s.strategy->refine_after_global_ba(*s.ctx);
  CHECK(s.track(2, a) != s.track(4, b)); // conflicting images prevent merging
  s.check();
}

void test_merge() {
  Scene s("merge");
  const uint32_t p = Scene::kBase + 1;
  s.edges.push_back({0, p, 1, p});
  s.edges.push_back({2, p, 3, p});
  s.edges.push_back({3, p, 1, p});
  CHECK(s.start());
  const int first = s.track(0, static_cast<int>(p));
  CHECK(first >= 0);
  s.registered[2] = true;
  s.registered[3] = true;
  s.strategy->triangulate(*s.ctx, {2});
  const int second = s.track(2, static_cast<int>(p));
  CHECK(second >= 0 && second != first);
  s.strategy->refine_after_global_ba(*s.ctx);
  CHECK(s.strategy->stats().merged_tracks >= 1);
  for (int im = 0; im < 4; ++im)
    CHECK(s.track(im, static_cast<int>(p)) == first);
  s.check();

  // A failed global BA only filters; it must not restore rejected observations.
  const int oid = s.observation(2, 3);
  s.store.mark_observation_deleted(oid);
  s.strategy->after_ba(*s.ctx, true, false);
  RefineRequest full;
  full.scope = RefineScope::kFullScan;
  full.min_tri_angle_deg = 1.5;
  s.strategy->refine(*s.ctx, full);
  CHECK(s.track(2, 3) == -1);
  s.check();
}

void test_direct_initial_pose() {
  Scene s("initial");
  CHECK(s.start());
  InitialPoses pose;
  int inliers = 0;
  CHECK(estimate_direct_initial_pose(s.strategy->catalog(), s.matches, s.cameras, s.image_to_camera,
                                     0, 1, &pose, &inliers));
  CHECK(inliers >= Scene::kBase);
  CHECK(pose.C1.normalized().x() > 0.99);
}
} // namespace

int main() {
  test_registration_and_recovery();
  test_conflicting_matches();
  test_merge();
  test_direct_initial_pose();
  if (failures == 0)
    std::cout << "PASS\n";
  return failures == 0 ? 0 : 1;
}
