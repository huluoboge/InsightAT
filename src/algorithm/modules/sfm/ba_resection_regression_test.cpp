#include "../../io/idc_reader.h"
#include "../camera/camera_utils.h"
#include "ba_snapshot.h"
#include "bundle_adjustment_analytic.h"
#include "incremental_sfm_pipeline.h"
#include "poselib_camera.h"
#include "resection.h"
#include "resection_batch.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif
#include <vector>

using namespace insight;
using namespace insight::sfm;

namespace {

int test_process_id() {
#if defined(_WIN32)
  return _getpid();
#else
  return static_cast<int>(getpid());
#endif
}

camera::Intrinsics brown_camera() {
  camera::Intrinsics K;
  K.fx = 800.0;
  K.fy = 800.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.width = 640;
  K.height = 480;
  return K;
}

BAInput make_ba(double noise = 0.2) {
  BAInput in;
  in.cameras = {brown_camera()};
  in.poses_R.assign(3, Eigen::Matrix3d::Identity());
  in.poses_C = {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0.3, 1, 0)};
  in.image_camera_index = {0, 0, 0};
  in.fix_pose = {true, true, true};
  for (int p = 0; p < 30; ++p) {
    in.points3d.emplace_back(-1.0 + 0.08 * p, -0.6 + 0.2 * (p % 7), 5.0 + 0.15 * (p % 5));
  }
  for (int im = 0; im < 3; ++im) {
    for (int p = 0; p < static_cast<int>(in.points3d.size()); ++p) {
      Eigen::Vector2d pixel;
      EXPECT_TRUE(camera::project_camera_point(
          in.cameras[0], in.poses_R[im] * (in.points3d[p] - in.poses_C[im]), &pixel));
      BAObservation o;
      o.image_index = im;
      o.point_index = p;
      o.u = pixel.x() + noise * std::sin(p + 2 * im);
      o.v = pixel.y() + noise * std::cos(2 * p + im);
      in.observations.push_back(o);
    }
  }
  in.fix_point.assign(in.points3d.size(), false);
  in.num_threads = 1;
  return in;
}

double raw_rmse(const BAInput& in, const BAResult& result) {
  double sum = 0.0;
  int count = 0;
  for (size_t i = 0; i < in.observations.size(); ++i) {
    if (std::find(result.excluded_observation_indices.begin(),
                  result.excluded_observation_indices.end(),
                  static_cast<int>(i)) != result.excluded_observation_indices.end())
      continue;
    const auto& o = in.observations[i];
    Eigen::Vector2d pixel;
    const auto& K = result.cameras[in.image_camera_index[o.image_index]];
    if (camera::project_camera_point(
            K,
            result.poses_R[o.image_index] *
                (result.points3d[o.point_index] - result.poses_C[o.image_index]),
            &pixel)) {
      sum += (pixel - Eigen::Vector2d(o.u, o.v)).squaredNorm();
      ++count;
    }
  }
  return count ? std::sqrt(sum / (2.0 * count)) : 0.0;
}

class SnapshotDir {
public:
  SnapshotDir() {
    static int counter = 0;
    path = std::filesystem::temp_directory_path() /
           ("isat_ba_resection_regression_" + std::to_string(test_process_id()) + "_" +
            std::to_string(counter++));
    std::filesystem::remove_all(path);
    std::filesystem::create_directories(path);
  }
  ~SnapshotDir() {
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
  }
  std::filesystem::path file() const { return path / "problem.isat_ba"; }
  std::filesystem::path path;
};

void rewrite_descriptor(const std::filesystem::path& file,
                        const std::function<void(nlohmann::json&)>& edit) {
  nlohmann::json descriptor;
  std::vector<uint8_t> payload;
  {
    io::IDCReader reader(file.string());
    ASSERT_TRUE(reader.is_valid());
    descriptor = reader.get_metadata();
    payload = reader.read_full_payload();
  }
  edit(descriptor);
  std::ifstream input(file, std::ios::binary);
  char header[8];
  input.read(header, 8);
  input.close();
  const std::string text = descriptor.dump();
  const uint64_t size = text.size();
  std::ofstream out(file, std::ios::binary | std::ios::trunc);
  out.write(header, 8);
  out.write(reinterpret_cast<const char*>(&size), sizeof(size));
  out.write(text.data(), static_cast<std::streamsize>(text.size()));
  const size_t end = 16 + text.size();
  const size_t padding = (8 - end % 8) % 8;
  for (size_t i = 0; i < padding; ++i)
    out.put(0);
  out.write(reinterpret_cast<const char*>(payload.data()),
            static_cast<std::streamsize>(payload.size()));
}

BAInput focal_scene() {
  BAInput in = make_ba(0.0);
  in.optimize_intrinsics = true;
  in.fix_intrinsics_flags = {static_cast<uint32_t>(kFixIntrAll & ~kFixIntrFx)};
  // Fix the geometry so only the focal length can explain the observations.
  in.fix_point.assign(in.points3d.size(), true);
  in.cameras[0].fx = 810.0;
  in.cameras[0].fy = 810.0;
  // Keep the aspect ratio consistent while optimizing only fx.
  in.focal_prior_weight = 100.0;
  return in;
}

} // namespace

TEST(BAResectionRegression, B2DefaultFocalPriorUsesPixelsAndRelativePriorIsExplicit) {
  BAInput in = focal_scene();
  ASSERT_EQ(in.focal_prior_mode, BAFocalPriorMode::kPixels);
  BAResult pixels, relative, equivalent;
  ASSERT_TRUE(global_bundle_ceres(in, &pixels, 100));

  BAInput rel = in;
  rel.focal_prior_mode = BAFocalPriorMode::kRelative;
  ASSERT_TRUE(global_bundle_ceres(rel, &relative, 100));

  BAInput eq = in;
  eq.focal_prior_weight = in.focal_prior_weight / (810.0 * 810.0);
  ASSERT_TRUE(global_bundle_ceres(eq, &equivalent, 100));

  EXPECT_GT(pixels.cameras[0].fx, 809.0);
  EXPECT_LT(relative.cameras[0].fx, 802.0);
  EXPECT_NEAR(relative.cameras[0].fx, equivalent.cameras[0].fx, 1e-3);

  SnapshotDir dir;
  BASnapshotMetadata metadata;
  for (BAFocalPriorMode mode : {BAFocalPriorMode::kPixels, BAFocalPriorMode::kRelative}) {
    BAInput saved = in;
    saved.focal_prior_mode = mode;
    ASSERT_TRUE(write_ba_snapshot(dir.path, saved, nullptr, metadata));
    {
      io::IDCReader reader(dir.file().string());
      ASSERT_TRUE(reader.is_valid());
      const auto& focal = reader.get_metadata()["factors"]["focal_prior"];
      if (mode == BAFocalPriorMode::kRelative) {
        EXPECT_EQ(focal.value("version", 0), 1);
        EXPECT_EQ(focal.value("mode", ""), "relative");
      } else {
        EXPECT_EQ(focal.value("residual", ""), "sqrt(weight) * (fx - target_fx)");
      }
    }
    BAInput decoded;
    ASSERT_TRUE(read_ba_snapshot(dir.path, &decoded, nullptr, &metadata));
    EXPECT_EQ(decoded.focal_prior_mode, mode);
    BAFactorGraph graph;
    ASSERT_TRUE(read_ba_factor_graph(dir.path, &graph, nullptr, &metadata));
    ASSERT_EQ(graph.focal_priors.size(), 1u);
    double weight = 0.0;
    ASSERT_TRUE(ba_focal_prior_pixel_weight(graph, graph.focal_priors[0], &weight));
    const double expected = mode == BAFocalPriorMode::kRelative ? 100.0 / (810.0 * 810.0) : 100.0;
    EXPECT_NEAR(weight, expected, 1e-12);

    BAResult replay;
    ASSERT_TRUE(global_bundle_ceres(decoded, &replay, 100));
    EXPECT_NEAR(replay.cameras[0].fx,
                mode == BAFocalPriorMode::kRelative ? relative.cameras[0].fx : pixels.cameras[0].fx,
                1e-3);
  }

  // Snapshots written before the option existed contain no mode and use pixel units.
  rewrite_descriptor(dir.file(), [](nlohmann::json& d) {
    auto& focal = d["factors"]["focal_prior"];
    focal.erase("version");
    focal.erase("mode");
    focal["residual"] = "sqrt(weight) * (fx - target_fx)";
    d.erase("result_mode");
  });
  BAInput legacy;
  ASSERT_TRUE(read_ba_snapshot(dir.path, &legacy, nullptr, &metadata));
  EXPECT_EQ(legacy.focal_prior_mode, BAFocalPriorMode::kPixels);
  EXPECT_EQ(legacy.result_mode, BAResultMode::kAuto);

  rewrite_descriptor(dir.file(), [](nlohmann::json& d) {
    d["factors"]["focal_prior"]["version"] = 99;
    d["factors"]["focal_prior"]["mode"] = "relative";
  });
  EXPECT_FALSE(read_ba_snapshot(dir.path, &legacy, nullptr, &metadata));
}

TEST(BAResectionRegression, B3FactorGraphFixesCalibrationsAndPreservesCameraMetadata) {
  BAInput in = make_ba();
  in.cameras.assign(3, brown_camera());
  in.image_camera_index = {0, 1, 2};
  in.cameras[0].source = camera::IntrinsicsSource::kUser;
  in.cameras[1].source = camera::IntrinsicsSource::kImported;
  in.cameras[2].source = camera::IntrinsicsSource::kUser;
  in.cameras[2].allow_refinement = true;
  in.cameras[0].fov_deg = 70.0;
  in.cameras[1].image_circle_cx = 321.0;
  in.cameras[1].image_circle_cy = 239.0;
  in.cameras[1].image_circle_radius = 300.0;
  in.optimize_intrinsics = true;
  in.fix_intrinsics_flags = {0u, 0u, static_cast<uint32_t>(kFixIntrCx)};
  in.focal_prior_weight = 1.0;

  BAFactorGraph graph;
  std::string error;
  ASSERT_TRUE(build_ba_factor_graph(in, &graph, &error)) << error;
  ASSERT_EQ(graph.intrinsics_fixed_mask.size(), 3u);
  EXPECT_EQ(graph.intrinsics_fixed_mask[0], static_cast<uint32_t>(kFixIntrAll));
  EXPECT_EQ(graph.intrinsics_fixed_mask[1], static_cast<uint32_t>(kFixIntrAll));
  EXPECT_EQ(graph.intrinsics_fixed_mask[2], static_cast<uint32_t>(kFixIntrCx));
  ASSERT_EQ(graph.focal_priors.size(), 1u);
  EXPECT_EQ(graph.focal_priors[0].intrinsics, 2);
  EXPECT_TRUE(std::isinf(graph.intrinsics_upper[0][kFx]));

  BAFactorGraph from_problem;
  ASSERT_TRUE(build_ba_factor_graph(make_ba_problem(in), &from_problem, &error)) << error;
  EXPECT_EQ(from_problem.intrinsics_fixed_mask, graph.intrinsics_fixed_mask);

  // Simulate a backend result that changed every camera.
  auto solved = graph.intrinsics;
  for (auto& block : solved) {
    block[kFx] += 20.0;
    block[kCx] += 3.0;
    block[kK1] = 0.01;
  }
  std::vector<camera::Intrinsics> cameras;
  ASSERT_TRUE(ba_factor_graph_result_cameras(graph, solved, &cameras, &error)) << error;
  ASSERT_EQ(cameras.size(), 3u);
  for (int c = 0; c < 3; ++c) {
    EXPECT_EQ(cameras[c].source, in.cameras[c].source);
    EXPECT_EQ(cameras[c].allow_refinement, in.cameras[c].allow_refinement);
    EXPECT_EQ(cameras[c].width, in.cameras[c].width);
    EXPECT_EQ(cameras[c].height, in.cameras[c].height);
  }
  EXPECT_DOUBLE_EQ(cameras[0].fx, in.cameras[0].fx);
  EXPECT_DOUBLE_EQ(cameras[1].fx, in.cameras[1].fx);
  EXPECT_DOUBLE_EQ(cameras[0].fov_deg, 70.0);
  EXPECT_DOUBLE_EQ(cameras[1].image_circle_radius, 300.0);
  EXPECT_DOUBLE_EQ(cameras[2].fx, 820.0);
  EXPECT_DOUBLE_EQ(cameras[2].cx, in.cameras[2].cx);
  EXPECT_DOUBLE_EQ(cameras[2].k1, 0.01);

  BAResult cpu;
  ASSERT_TRUE(global_bundle_ceres(in, &cpu, 50));
  EXPECT_DOUBLE_EQ(cpu.cameras[0].fx, in.cameras[0].fx);
  EXPECT_DOUBLE_EQ(cpu.cameras[1].fx, in.cameras[1].fx);

  SnapshotDir dir;
  BASnapshotMetadata metadata;
  ASSERT_TRUE(write_ba_snapshot(dir.path, in, &cpu, metadata));
  BAInput decoded;
  BAResult reference;
  ASSERT_TRUE(read_ba_snapshot(dir.path, &decoded, &reference, &metadata));
  ASSERT_EQ(decoded.cameras.size(), 3u);
  ASSERT_EQ(reference.cameras.size(), 3u);
  for (int c = 0; c < 3; ++c) {
    EXPECT_EQ(decoded.cameras[c].source, in.cameras[c].source);
    EXPECT_EQ(decoded.cameras[c].allow_refinement, in.cameras[c].allow_refinement);
    EXPECT_EQ(reference.cameras[c].source, in.cameras[c].source);
  }
  EXPECT_EQ(decoded.fix_intrinsics_flags[0], static_cast<uint32_t>(kFixIntrAll));

  // Reusing a graph must not retain metadata from the previous problem.
  BAInput plain = make_ba();
  ASSERT_TRUE(build_ba_factor_graph(plain, &graph, &error));
  ASSERT_EQ(graph.original_cameras.size(), 1u);
  EXPECT_EQ(graph.original_cameras[0].source, camera::IntrinsicsSource::kDefault);
}

namespace {

struct PnpScene {
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector2d> pixels;
  Eigen::Matrix3d R =
      Eigen::AngleAxisd(0.06, Eigen::Vector3d(0.2, 1.0, 0.1).normalized()).toRotationMatrix();
  Eigen::Vector3d t = Eigen::Vector3d(0.2, -0.1, 0.1);

  PnpScene(const camera::Intrinsics& K, double noise) {
    for (int i = 0; i < 80; ++i) {
      const Eigen::Vector3d X(-2.0 + 4.0 * ((i * 17) % 80) / 79.0,
                              -1.3 + 2.6 * ((i * 31) % 80) / 79.0, 4.0 + 0.08 * (i % 13));
      Eigen::Vector2d pixel;
      EXPECT_TRUE(camera::project_camera_point(K, R * X + t, &pixel));
      pixel.x() += noise * std::sin(1.7 * i);
      pixel.y() += noise * std::cos(2.3 * i);
      points.push_back(X);
      pixels.push_back(pixel);
    }
  }

  void fill(TrackStore* store, const std::vector<Eigen::Vector2d>& observations) const {
    store->set_num_images(1);
    for (size_t i = 0; i < points.size(); ++i) {
      const auto& X = points[i];
      const int track = store->add_track(static_cast<float>(X.x()), static_cast<float>(X.y()),
                                         static_cast<float>(X.z()));
      store->set_track_xyz(track, static_cast<float>(X.x()), static_cast<float>(X.y()),
                           static_cast<float>(X.z()));
      store->add_observation(track, 0, static_cast<uint32_t>(i),
                             static_cast<float>(observations[i].x()),
                             static_cast<float>(observations[i].y()));
    }
  }
};

class PoseLibBackend : public ::testing::Test {
protected:
  void SetUp() override {
    previous_ = get_resection_backend();
    previous_seed_ = sfm_random_seed();
    set_resection_backend(ResectionBackend::kPoseLib);
    set_sfm_random_seed(7);
  }
  void TearDown() override {
    set_resection_backend(previous_);
    set_sfm_random_seed(previous_seed_);
  }
  ResectionBackend previous_ = ResectionBackend::kPoseLib;
  int previous_seed_ = -1;
};

double pose_rmse(const camera::Intrinsics& K, const PnpScene& scene, const Eigen::Matrix3d& R,
                 const Eigen::Vector3d& t, const std::vector<char>& mask) {
  double sum = 0.0;
  int count = 0;
  for (size_t i = 0; i < mask.size(); ++i) {
    if (!mask[i])
      continue;
    Eigen::Vector2d pixel;
    EXPECT_TRUE(camera::project_camera_point(K, R * scene.points[i] + t, &pixel));
    sum += (pixel - scene.pixels[i]).squaredNorm();
    ++count;
  }
  return count ? std::sqrt(sum / count) : 0.0;
}

} // namespace

TEST_F(PoseLibBackend, B6DefaultBrownResectionUndistortsBeforePinholeSolve) {
  camera::Intrinsics K = brown_camera();
  K.k1 = -0.18;
  K.k2 = 0.04;
  K.p1 = 0.001;
  K.p2 = -0.0007;
  const PnpScene scene(K, 1.0);
  TrackStore raw, undistorted;
  scene.fill(&raw, scene.pixels);

  std::vector<float> u(scene.pixels.size()), v(scene.pixels.size());
  std::vector<float> uu(u.size()), vu(v.size());
  for (size_t i = 0; i < scene.pixels.size(); ++i) {
    u[i] = static_cast<float>(scene.pixels[i].x());
    v[i] = static_cast<float>(scene.pixels[i].y());
  }
  camera::undistort_points(K, u.data(), v.data(), uu.data(), vu.data(), static_cast<int>(u.size()));
  std::vector<Eigen::Vector2d> ideal;
  for (size_t i = 0; i < u.size(); ++i)
    ideal.emplace_back(uu[i], vu[i]);
  scene.fill(&undistorted, ideal);

  Eigen::Matrix3d R0, R1, R2;
  Eigen::Vector3d t0, t1, t2;
  int n0 = 0, n1 = 0, n2 = 0;
  double e0 = 0, e1 = 0, e2 = 0;
  std::vector<int> ids0, ids1;
  std::vector<char> mask0, mask1, mask2;
  ASSERT_TRUE(
      resection_single_image(K, raw, 0, &R0, &t0, 20, 8.0, &n0, &e0, 0.1, false, &ids0, &mask0));
  ASSERT_TRUE(resection_single_image(undistorted, 0, K.fx, K.fy, K.cx, K.cy, &R1, &t1, 20, 8.0, &n1,
                                     &e1, 0.1, false, &ids1, &mask1));
  EXPECT_EQ(n0, n1);
  EXPECT_EQ(mask0, mask1);
  EXPECT_NEAR(e0, e1, 1e-10);
  EXPECT_LT((R0 - R1).norm(), 1e-10);
  EXPECT_LT((t0 - t1).norm(), 1e-10);

  // The explicit camera-aware path refines in the original distorted pixel domain.
  ASSERT_TRUE(resection_single_image_camera_aware(K, raw, 0, &R2, &t2, 20, 8.0, &n2, &e2, 0.1,
                                                  false, nullptr, &mask2));
  EXPECT_GE(n2, 70);
  EXPECT_NEAR(e2, pose_rmse(K, scene, R2, t2, mask2), 1e-6);
  EXPECT_GT((R2 - R0).norm() + (t2 - t0).norm(), 1e-12);

  // Batch resection follows the same default.
  std::vector<Eigen::Matrix3d> batch_R(1, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> batch_C(1, Eigen::Vector3d::Zero());
  std::vector<bool> registered(1, false);
  TrackStore batch_store;
  scene.fill(&batch_store, scene.pixels);
  ASSERT_EQ(run_batch_resection(batch_store, {0}, {K}, {0}, &batch_R, &batch_C, &registered, 20),
            1);
  EXPECT_LT((batch_R[0] - scene.R).norm(), 0.01);
}

TEST_F(PoseLibBackend, B7CameraAwareRmseMatchesPinholeDefinition) {
  const camera::Intrinsics K = brown_camera();
  PnpScene scene(K, 1.5);
  // Add observations that cannot be projected; they must not become inliers.
  scene.points.emplace_back(0.2, 0.1, -4.0);
  scene.pixels.emplace_back(300.0, 220.0);

  TrackStore store;
  scene.fill(&store, scene.pixels);
  Eigen::Matrix3d R0, R1;
  Eigen::Vector3d t0, t1;
  int n0 = 0, n1 = 0;
  double e0 = 0, e1 = 0;
  std::vector<char> mask0, mask1;
  ASSERT_TRUE(resection_single_image(store, 0, K.fx, K.fy, K.cx, K.cy, &R0, &t0, 20, 8.0, &n0, &e0,
                                     0.1, false, nullptr, &mask0));
  ASSERT_TRUE(
      resection_fisheye_points(K, scene.points, scene.pixels, 20, 8.0, &R1, &t1, &n1, &e1, &mask1));
  ASSERT_EQ(mask1.size(), scene.points.size());
  EXPECT_EQ(mask1.back(), 0);
  EXPECT_EQ(n1, std::count(mask1.begin(), mask1.end(), char{1}));
  EXPECT_GT(e1, 0.5);
  EXPECT_NEAR(e1, pose_rmse(K, scene, R1, t1, mask1), 1e-6);
  EXPECT_NEAR(e0, pose_rmse(K, scene, R0, t0, mask0), 1e-5);
  EXPECT_NEAR(e0, e1, 0.15);
}

TEST_F(PoseLibBackend, B8PoseLibConversionPreservesBrownK3AndTangentialDistortion) {
  camera::Intrinsics K = brown_camera();
  EXPECT_EQ(to_poselib_camera(K).model_id, poselib::CameraModelId::PINHOLE);
  K.k1 = -0.08;
  EXPECT_EQ(to_poselib_camera(K).model_id, poselib::CameraModelId::OPENCV);

  K.k1 = 0.0;
  K.k3 = 0.25;
  EXPECT_EQ(to_poselib_camera(K).model_id, poselib::CameraModelId::FULL_OPENCV);
  K.k1 = -0.08;
  K.k2 = 0.03;
  K.p1 = 0.002;
  K.p2 = -0.003;
  const poselib::Camera converted = to_poselib_camera(K);
  ASSERT_EQ(converted.model_id, poselib::CameraModelId::FULL_OPENCV);
  ASSERT_EQ(converted.params.size(), 12u);
  EXPECT_DOUBLE_EQ(converted.params[8], K.k3);
  for (const Eigen::Vector3d& X :
       {Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(0.35, -0.25, 1), Eigen::Vector3d(-0.4, 0.3, 1)}) {
    Eigen::Vector2d expected, actual;
    ASSERT_TRUE(camera::project_camera_point(K, X, &expected));
    converted.project(X, &actual);
    EXPECT_LT((expected - actual).norm(), 1e-9);
  }

  camera::Intrinsics fisheye = brown_camera();
  fisheye.model = camera::CameraModelType::kOpenCVFisheye;
  fisheye.k1 = -0.02;
  fisheye.k4 = 0.001;
  EXPECT_EQ(to_poselib_camera(fisheye).model_id, poselib::CameraModelId::OPENCV_FISHEYE);
  camera::Intrinsics panorama = brown_camera();
  panorama.model = camera::CameraModelType::kEquirectangular;
  panorama.width = 800;
  panorama.height = 400;
  EXPECT_EQ(to_poselib_camera(panorama).model_id, poselib::CameraModelId::SPHERICAL);

  // Strong k3 displacement: camera-aware PnP must accept the correctly projected points.
  K.k1 = K.k2 = K.p1 = K.p2 = 0.0;
  K.k3 = 0.8;
  const PnpScene scene(K, 0.0);
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  int inliers = 0;
  double rmse = 0;
  ASSERT_TRUE(resection_fisheye_points(K, scene.points, scene.pixels, 60, 1.0, &R, &t, &inliers,
                                       &rmse, nullptr));
  EXPECT_GE(inliers, 75);
  EXPECT_LT((R - scene.R).norm(), 1e-3);
}

TEST(BAResectionRegression, B17DefaultAcceptanceAndCameraAwareRetry) {
  BAInput in = make_ba(0.5);
  // Add a large but projectable outlier so robust and raw errors differ.
  in.observations[0].u += 30.0;
  in.fix_point[0] = true;

  BAResult legacy, aware;
  ASSERT_TRUE(global_bundle_analytic(in, &legacy, 100));
  BAInput explicit_aware = in;
  explicit_aware.result_mode = BAResultMode::kCameraAware;
  ASSERT_TRUE(global_bundle_analytic(explicit_aware, &aware, 100));
  EXPECT_NEAR(aware.rmse_px, raw_rmse(in, aware), 1e-8);
  EXPECT_LT(legacy.rmse_px, aware.rmse_px - 0.1);

  // A fixed point behind every camera remains unprojectable.
  BAInput invalid = in;
  const int bad_point = static_cast<int>(invalid.points3d.size());
  invalid.points3d.emplace_back(0.1, 0.2, -5.0);
  invalid.fix_point.push_back(true);
  for (int im = 0; im < 3; ++im) {
    BAObservation o;
    o.image_index = im;
    o.point_index = bad_point;
    o.u = 320.0;
    o.v = 240.0;
    invalid.observations.push_back(o);
  }
  BAResult default_result;
  ASSERT_TRUE(global_bundle_analytic(invalid, &default_result, 100));
  EXPECT_TRUE(default_result.excluded_observation_indices.empty());
  EXPECT_TRUE(default_result.invalid_observation_indices.empty());
  EXPECT_GT(default_result.rmse_px, legacy.rmse_px);

  BAInput retry = invalid;
  retry.result_mode = BAResultMode::kCameraAware;
  BAResult retried;
  ASSERT_TRUE(global_bundle_analytic(retry, &retried, 100));
  const int first_bad = static_cast<int>(in.observations.size());
  EXPECT_EQ(retried.excluded_observation_indices,
            (std::vector<int>{first_bad, first_bad + 1, first_bad + 2}));
  EXPECT_NEAR(retried.rmse_px, aware.rmse_px, 1e-5);

  // A single strict solve still reports invalid observations to callers that manage retries.
  BAResult strict;
  EXPECT_FALSE(global_bundle_ceres(retry, &strict, 100));
  EXPECT_EQ(strict.invalid_observation_indices, retried.excluded_observation_indices);

  SnapshotDir dir;
  BASnapshotMetadata metadata;
  ASSERT_TRUE(write_ba_snapshot(dir.path, retry, &retried, metadata));
  BAInput decoded;
  ASSERT_TRUE(read_ba_snapshot(dir.path, &decoded, nullptr, &metadata));
  EXPECT_EQ(decoded.result_mode, BAResultMode::kCameraAware);
}

namespace {

struct PipelineScene {
  TrackStore store;
  std::vector<Eigen::Matrix3d> R;
  std::vector<Eigen::Vector3d> C;
  std::vector<bool> registered;
  std::vector<int> mapping;
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> bad_observations;

  explicit PipelineScene(bool add_bad) {
    const BAInput in = make_ba(0.3);
    store.set_num_images(3);
    R = in.poses_R;
    C = in.poses_C;
    registered.assign(3, true);
    mapping = in.image_camera_index;
    cameras = in.cameras;
    std::vector<int> tracks;
    for (const auto& X : in.points3d)
      tracks.push_back(store.create_triangulated_track(
          static_cast<float>(X.x()), static_cast<float>(X.y()), static_cast<float>(X.z())));
    for (size_t i = 0; i < in.observations.size(); ++i) {
      const auto& o = in.observations[i];
      store.add_observation(tracks[o.point_index], static_cast<uint32_t>(o.image_index),
                            static_cast<uint32_t>(o.point_index), static_cast<float>(o.u),
                            static_cast<float>(o.v));
    }
    if (add_bad) {
      const int bad = store.create_triangulated_track(0.1f, 0.2f, -5.0f);
      for (int im = 0; im < 3; ++im)
        bad_observations.push_back(
            store.add_observation(bad, static_cast<uint32_t>(im), 100u, 320.0f, 240.0f));
    }
    store.rebuild_image_n_tri();
  }
};

} // namespace

TEST(BAResectionRegression, B17PipelineRetryRemovesOnlyUnprojectableObservations) {
  for (bool calibrated : {false, true}) {
    PipelineScene scene(true);
    IncrementalSfMOptions opts;
    opts.calibrated_tracks = calibrated;
    opts.global_ba.optimize_intrinsics = false;
    opts.global_ba.max_iterations = 50;
    opts.global_ba.solver_overrides.num_threads = 1;
    opts.outlier.min_registered_images = 1000;
    double rmse = 0.0;
    ASSERT_TRUE(run_ba_with_outlier_detection(&scene.store, &scene.R, &scene.C, scene.registered,
                                              scene.mapping, &scene.cameras, 0, 3, opts, &rmse));
    for (int id : scene.bad_observations) {
      if (calibrated)
        EXPECT_FALSE(scene.store.is_obs_valid(id));
      else
        EXPECT_TRUE(scene.store.is_obs_valid(id));
    }
    int valid = 0;
    for (int im = 0; im < 3; ++im) {
      std::vector<int> ids;
      scene.store.get_image_observation_indices(im, &ids);
      for (int id : ids)
        if (scene.store.is_obs_valid(id) &&
            std::find(scene.bad_observations.begin(), scene.bad_observations.end(), id) ==
                scene.bad_observations.end())
          ++valid;
    }
    EXPECT_EQ(valid, 90);
  }
}

TEST(BAResectionRegression, B3PipelineWritebackPreservesFixedCalibration) {
  PipelineScene scene(false);
  scene.cameras[0].source = camera::IntrinsicsSource::kImported;
  scene.cameras[0].allow_refinement = false;
  const camera::Intrinsics original = scene.cameras[0];
  std::vector<uint32_t> masks = {0u};
  double rmse = 0.0;
  ASSERT_TRUE(run_global_ba(&scene.store, &scene.R, &scene.C, scene.registered, scene.mapping,
                            scene.cameras, &scene.cameras, true, 30, &rmse, 0, 0, 1.0, {}, &masks));
  EXPECT_EQ(scene.cameras[0].source, original.source);
  EXPECT_FALSE(scene.cameras[0].allow_refinement);
  EXPECT_DOUBLE_EQ(scene.cameras[0].fx, original.fx);
}
