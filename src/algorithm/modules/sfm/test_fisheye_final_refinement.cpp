#include "../camera/camera_utils.h"
#include "fisheye_final_refinement.h"
#include "verified_matches.h"

#include <Eigen/Geometry>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

using namespace insight;
using namespace insight::sfm;

namespace {

void require(bool condition, const std::string& message) {
  if (!condition)
    throw std::runtime_error(message);
}

struct Scene {
  std::filesystem::path dir;
  TrackStore store;
  std::vector<Eigen::Matrix3d> R, true_R;
  std::vector<Eigen::Vector3d> C, true_C;
  std::vector<bool> registered;
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> mapping;
  FisheyeInitialTracks initial;
  FisheyeSupportHistory history;
  int n = 8;
  int points = 100;

  explicit Scene(bool split_sources = false) {
    std::string pattern =
        (std::filesystem::temp_directory_path() / "isat-final-refinement-XXXXXX").string();
    std::vector<char> name(pattern.begin(), pattern.end());
    name.push_back('\0');
    require(mkdtemp(name.data()) != nullptr, "cannot create temporary directory");
    dir = name.data();

    camera::Intrinsics k;
    k.model = camera::CameraModelType::kOpenCVFisheye;
    k.source = camera::IntrinsicsSource::kUser;
    k.fx = k.fy = 190;
    k.cx = k.cy = 256;
    k.width = k.height = 512;
    cameras.push_back(k);

    std::mt19937 rng(7);
    std::uniform_real_distribution<double> xy(-2.5, 2.5), z(3.5, 6.5);
    std::vector<Eigen::Vector3d> X;
    for (int p = 0; p < points; ++p)
      X.emplace_back(xy(rng), xy(rng), z(rng));

    for (int i = 0; i < n; ++i) {
      Eigen::Vector3d c(-1.2 + 0.4 * i, 0.15 * (i % 2), 0.05 * (i % 3));
      Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
      if (i >= 5) {
        // Three cameras of a rig share one centre but have different orientations.
        c = Eigen::Vector3d(1.4, 0.1, 0.0);
        r = Eigen::AngleAxisd(0.04 * (i - 5), Eigen::Vector3d::UnitY()).toRotationMatrix();
      }
      C.push_back(c);
      R.push_back(r);
      registered.push_back(true);
      mapping.push_back(0);
    }
    true_R = R;
    true_C = C;

    store.set_num_images(n);
    VerifiedMatchWriter writer(n);
    for (int p = 0; p < points; ++p) {
      int first = -1, second = -1;
      for (int i = 0; i < n; ++i) {
        Eigen::Vector2d uv;
        require(camera::project_camera_point(k, R[i] * (X[p] - C[i]), &uv), "projection failed");
        int& tid = split_sources && i >= 4 ? second : first;
        if (tid < 0)
          tid = store.create_triangulated_track(static_cast<float>(X[p].x()),
                                                static_cast<float>(X[p].y()),
                                                static_cast<float>(X[p].z()));
        store.add_observation(tid, static_cast<uint32_t>(i), static_cast<uint32_t>(p),
                              static_cast<float>(uv.x()), static_cast<float>(uv.y()));
      }
      for (int a = 0; a < n; ++a)
        for (int b = a + 1; b < n; ++b)
          writer.add_match(static_cast<uint32_t>(a), static_cast<uint32_t>(p),
                           static_cast<uint32_t>(b), static_cast<uint32_t>(p));
    }
    require(writer.finish((dir / "matches.isat_cg").string()), "cannot write matches");
    initial.capture(store);
    history.init(n);
  }

  ~Scene() {
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
  }

  FisheyeRefinementContext context() {
    FisheyeRefinementContext c;
    c.store = &store;
    c.R = &R;
    c.C = &C;
    c.registered = &registered;
    c.cameras = &cameras;
    c.image_to_camera = &mapping;
    c.matches_path = (dir / "matches.isat_cg").string();
    c.initial0 = 0;
    c.initial1 = 1;
    c.threads = 2;
    c.ba_threads = 2;
    c.initial_tracks = &initial;
    c.history = &history;
    return c;
  }

  FisheyeFinalRefinementOptions options() {
    FisheyeFinalRefinementOptions o;
    o.output_dir = (dir / "out").string();
    return o;
  }

  nlohmann::json report() const {
    std::ifstream in(dir / "out" / "report.json");
    require(static_cast<bool>(in), "missing refinement report");
    return nlohmann::json::parse(in);
  }

  void corrupt(int i) {
    C[i] += Eigen::Vector3d(0.8, -0.5, 0.3);
    R[i] = Eigen::AngleAxisd(0.18, Eigen::Vector3d::UnitY()).toRotationMatrix() * R[i];
  }

  void check_poses(double tolerance = 0.03) const {
    // Compare relative to camera 1, which is never corrupted in these tests.
    const Eigen::Matrix3d a = R[1];
    const Eigen::Matrix3d b = true_R[1];
    double num = 0, den = 0;
    std::vector<Eigen::Vector3d> x(n), y(n);
    for (int i = 0; i < n; ++i) {
      x[i] = a * (C[i] - C[1]);
      y[i] = b * (true_C[i] - true_C[1]);
      num += x[i].dot(y[i]);
      den += x[i].dot(x[i]);
    }
    const double scale = den > 0 ? num / den : 1.0;
    for (int i = 0; i < n; ++i) {
      const double e = (scale * x[i] - y[i]).norm();
      const Eigen::Matrix3d dr = (R[i] * a.transpose()) * (true_R[i] * b.transpose()).transpose();
      const double angle = Eigen::AngleAxisd(dr).angle();
      require(e < tolerance && angle < 0.02, "incorrect pose for image " + std::to_string(i) +
                                                 ": " + std::to_string(e) + ", angle " +
                                                 std::to_string(angle));
    }
  }
};

void test_coincident_rig() {
  Scene s;
  auto c = s.context();
  auto o = s.options();
  o.reregistration = "record";
  std::vector<FisheyeConfidence> d;
  require(detect_fisheye_low_confidence(o, c, &d), "detection failed");
  for (int i = 0; i < s.n; ++i)
    require(!d[i].marked, "correct camera marked: " + std::to_string(i));
  require(d[5].coincident && d[6].coincident && d[7].coincident,
          "coincident centres were not recorded");
  o.criterion = "coincident";
  require(detect_fisheye_low_confidence(o, c, &d), "control detection failed");
  require(d[5].marked && d[6].marked && d[7].marked, "control criterion did not mark centres");

  o.criterion = "pnp";
  const size_t before = s.store.num_observations();
  require(run_fisheye_final_refinement(o, c), "record mode failed");
  require(s.store.num_observations() == before, "record mode changed tracks");
  s.check_poses(1e-9);
}

void test_group_reregistration() {
  Scene s;
  // Initial camera and two other cameras are wrong together.
  s.corrupt(0);
  s.corrupt(3);
  s.R[6] = Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitX()).toRotationMatrix() * s.R[6];
  auto c = s.context();
  auto o = s.options();
  o.reregistration = "on";
  std::vector<FisheyeConfidence> d;
  require(detect_fisheye_low_confidence(o, c, &d), "detection failed");
  require(d[0].marked && d[3].marked && d[6].marked, "incorrect poses were not detected");
  require(!d[1].marked && !d[2].marked, "correct pose was detected as incorrect");
  const auto k = s.cameras[0];
  require(run_fisheye_final_refinement(o, c), "re-registration failed");
  s.check_poses();
  const auto r = s.report();
  require(r["reregistration"][0]["accepted"].get<int>() >= 3, "images were not re-registered");
  require(s.cameras[0].fx == k.fx && s.cameras[0].k1 == k.k1, "intrinsics changed");
  std::string error;
  require(validate_fisheye_final_tracks(s.store, &error), error);
}

void test_failed_reregistration() {
  Scene s;
  // Remove all matches of image 3 and most of its observations.
  VerifiedMatchWriter writer(s.n);
  for (int p = 0; p < s.points; ++p)
    for (int a = 0; a < s.n; ++a)
      for (int b = a + 1; b < s.n; ++b)
        if (a != 3 && b != 3)
          writer.add_match(a, p, b, p);
  require(writer.finish((s.dir / "matches.isat_cg").string()), "cannot write matches");
  int removed = 0;
  for (int o : s.store.image_all_obs_ids_view(3))
    if (removed++ < 80)
      s.store.mark_observation_deleted(o);
  auto c = s.context();
  auto o = s.options();
  o.reregistration = "on";
  const Eigen::Vector3d before = s.C[3];
  require(run_fisheye_final_refinement(o, c), "failed re-registration aborted the run");
  const auto r = s.report();
  require(r["reregistration"][0]["failed"].get<int>() == 1, "failure was not recorded");
  require((s.C[3] - before).norm() < 1e-12, "original pose was not restored");
  require(s.store.image_tri_count(3) == 20, "original observations were not restored");
  require(s.registered[3], "image lost registration");
}

void test_rebuild() {
  Scene s(true);
  // Delete observations and add a duplicate record.
  int deleted = 0;
  for (size_t o = 0; o < s.store.num_observations(); ++o) {
    if (s.store.obs_image_index(static_cast<int>(o)) == 2 &&
        s.store.obs_feature_id(static_cast<int>(o)) < 30) {
      s.store.mark_observation_deleted(static_cast<int>(o));
      ++deleted;
    }
  }
  require(deleted == 30, "test setup failed");
  Observation dup;
  s.store.get_obs(1, &dup);
  s.store.add_observation(s.store.obs_track_id(0), dup.image_index, dup.feature_id, dup.u, dup.v);

  auto c = s.context();
  const auto checkpoint = (s.dir / "checkpoint").string();
  require(save_fisheye_refinement_checkpoint(checkpoint, c), "cannot save checkpoint");
  s.C[2] += Eigen::Vector3d(1, 1, 1);
  require(load_fisheye_refinement_checkpoint(checkpoint, c), "cannot load checkpoint");
  require((s.C[2] - s.true_C[2]).norm() < 1e-12, "checkpoint did not restore pose");

  auto o = s.options();
  o.high_precision = "on";
  o.reregistration = "on";
  const auto k = s.cameras[0];
  require(run_fisheye_final_refinement(o, c), "high-precision refinement failed");
  std::string error;
  require(validate_fisheye_final_tracks(s.store, &error), error);
  require(s.store.image_tri_count(2) == s.points, "deleted observations were not recovered");
  require(s.store.num_triangulated_tracks() <= s.points + 5,
          "tracks from different sources were not merged");
  require(s.store.num_triangulated_tracks() >= s.points - 5, "too many tracks were lost");
  s.check_poses();
  require(s.cameras[0].fx == k.fx && s.cameras[0].fy == k.fy && s.cameras[0].cx == k.cx &&
              s.cameras[0].cy == k.cy && s.cameras[0].k4 == k.k4,
          "fixed intrinsics changed");
  VerifiedMatchIndex filtered;
  require(filtered.open((s.dir / "out" / "verified_matches.isat_cg").string()),
          "filtered match graph cannot be read");
  require(s.report()["intrinsics_unchanged"].get<bool>(), "intrinsics report is incorrect");
}

void test_rollback() {
  Scene s;
  // A reconstruction with inconsistent geometry cannot satisfy the acceptance checks
  // if refinement removes most observations. Use a non-finite point to force rejection.
  // The importer drops non-finite points, so instead make most current points inconsistent
  // with their observations while retaining them as the previous state.
  for (size_t t = 0; t < s.store.num_tracks(); ++t) {
    float x, y, z;
    s.store.get_track_xyz(static_cast<int>(t), &x, &y, &z);
    if (t % 2 == 0)
      s.store.set_track_xyz(static_cast<int>(t), x, y, -z);
  }
  // Disconnect the direct-match graph so removed observations cannot be rebuilt.
  VerifiedMatchWriter writer(s.n);
  writer.add_match(0, 0, 1, 0);
  require(writer.finish((s.dir / "matches.isat_cg").string()), "cannot write matches");

  // Make the remaining half untriangulable by placing all cameras at the same centre.
  for (int i = 0; i < s.n; ++i)
    s.C[i] = Eigen::Vector3d::Zero();
  auto c = s.context();
  auto o = s.options();
  o.high_precision = "on";
  const int before = s.store.num_triangulated_tracks();
  require(run_fisheye_final_refinement(o, c), "rollback run failed");
  const auto r = s.report();
  require(!r["high_precision_rounds"].empty() &&
              !r["high_precision_rounds"][0]["accepted"].get<bool>(),
          "degenerate refinement was accepted");
  require(s.store.num_triangulated_tracks() == before, "rollback did not restore tracks");
}

void test_options() {
  FisheyeFinalRefinementOptions o;
  std::string error;
  require(!o.enabled(), "refinement must be disabled by default");
  require(set_fisheye_refinement_option(&o, "final-reregistration", "on", &error) && o.enabled(),
          "valid option rejected");
  require(!set_fisheye_refinement_option(&o, "final-reregistration", "invalid", &error),
          "invalid option accepted");
  require(!set_fisheye_refinement_option(&o, "reregistration-gain", "2", &error),
          "invalid gain accepted");
  Scene s;
  require(check_fisheye_final_refinement(s.cameras, true, &error), error);
  require(!check_fisheye_final_refinement(s.cameras, false, &error), "on-demand mode accepted");
  auto pinhole = s.cameras;
  pinhole[0].model = camera::CameraModelType::kBrownConrady;
  require(!check_fisheye_final_refinement(pinhole, true, &error), "pinhole camera accepted");
}

} // namespace

int main() {
  try {
    test_coincident_rig();
    test_group_reregistration();
    test_failed_reregistration();
    test_rebuild();
    test_rollback();
    test_options();
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << "\n";
    return 1;
  }
  std::cout << "All tests PASSED.\n";
  return 0;
}
