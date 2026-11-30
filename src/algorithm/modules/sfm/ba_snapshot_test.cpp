#include "ba_snapshot.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <tuple>

using namespace insight::sfm;

namespace {

bool nearly_equal(double a, double b, double tol = 1e-12) { return std::abs(a - b) < tol; }

int g_failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAILED: " << message << "\n";
    ++g_failures;
  }
}

/// Two cameras looking at a small synthetic scene; observations are exact projections plus
/// small offsets so the solve has work to do.
BAInput make_scene() {
  BAInput input;
  insight::camera::Intrinsics camera;
  camera.fx = 800.0;
  camera.fy = 801.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.width = 640;
  camera.height = 480;
  input.cameras = {camera};
  input.poses_R = {Eigen::Matrix3d::Identity(),
                   Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()).toRotationMatrix(),
                   Eigen::AngleAxisd(-0.04, Eigen::Vector3d::UnitX()).toRotationMatrix()};
  input.poses_C = {Eigen::Vector3d::Zero(), Eigen::Vector3d(1.0, 0.0, 0.0),
                   Eigen::Vector3d(0.5, 0.8, 0.0)};
  input.image_camera_index = {0, 0, 0};
  for (int i = 0; i < 30; ++i) {
    input.points3d.emplace_back(-1.0 + 0.07 * i, 0.5 - 0.03 * i, 5.0 + 0.1 * (i % 7));
  }
  int obs_id = 0;
  for (int img = 0; img < 3; ++img) {
    for (int p = 0; p < static_cast<int>(input.points3d.size()); ++p) {
      const Eigen::Vector3d xc = input.poses_R[img] * (input.points3d[p] - input.poses_C[img]);
      BAObservation obs;
      obs.image_index = img;
      obs.point_index = p;
      obs.observation_id = obs_id++;
      obs.u = camera.fx * xc.x() / xc.z() + camera.cx + 0.3 * std::sin(p + img);
      obs.v = camera.fy * xc.y() / xc.z() + camera.cy + 0.3 * std::cos(p * img);
      obs.std_sigma_obs_px = 1.0 + 0.2 * (p % 3);
      input.observations.push_back(obs);
    }
  }
  input.fix_pose = {false, false, false};
  input.fix_point.assign(input.points3d.size(), false);
  input.fix_point[3] = true;
  input.optimize_intrinsics = true;
  input.fix_intrinsics_flags = {kFixIntrCx | kFixIntrCy};
  input.focal_prior_weight = 2.5;
  input.camera_distance_priors = {{0, 1, 1.0, 10.0}, {1, 1, 1.0, 10.0}};
  input.tikhonov_lambda = 1e-4;
  input.camera_total_obs = {120000};
  input.relax_intrinsics_obs_threshold = 50000;
  input.huber_loss_delta = 2.0;
  return input;
}

bool same_graph(const BAFactorGraph& a, const BAFactorGraph& b) {
  if (a.intrinsics != b.intrinsics || a.intrinsics_image_size != b.intrinsics_image_size ||
      a.intrinsics_fixed_mask != b.intrinsics_fixed_mask ||
      a.intrinsics_lower != b.intrinsics_lower || a.intrinsics_upper != b.intrinsics_upper ||
      a.pose_R != b.pose_R || a.pose_C != b.pose_C || a.pose_camera != b.pose_camera ||
      a.pose_fixed != b.pose_fixed || a.gauge_anchor_added != b.gauge_anchor_added ||
      a.points != b.points || a.point_fixed != b.point_fixed || a.huber_delta != b.huber_delta ||
      a.tikhonov_lambda != b.tikhonov_lambda || a.tikhonov_poses != b.tikhonov_poses ||
      a.tikhonov_intrinsics != b.tikhonov_intrinsics ||
      a.reprojection.size() != b.reprojection.size() ||
      a.focal_priors.size() != b.focal_priors.size() ||
      a.center_distance_priors.size() != b.center_distance_priors.size()) return false;
  for (size_t i=0;i<a.reprojection.size();++i) {
    const auto& x=a.reprojection[i]; const auto& y=b.reprojection[i];
    if (std::tie(x.intrinsics,x.pose,x.point,x.observation_id,x.u,x.v,x.sigma_px,x.source_sigma_px) !=
        std::tie(y.intrinsics,y.pose,y.point,y.observation_id,y.u,y.v,y.sigma_px,y.source_sigma_px))
      return false;
  }
  for (size_t i=0;i<a.focal_priors.size();++i) {
    const auto& x=a.focal_priors[i]; const auto& y=b.focal_priors[i];
    if (std::tie(x.intrinsics,x.target_fx,x.weight) != std::tie(y.intrinsics,y.target_fx,y.weight))
      return false;
  }
  for (size_t i=0;i<a.center_distance_priors.size();++i) {
    const auto& x=a.center_distance_priors[i]; const auto& y=b.center_distance_priors[i];
    if (std::tie(x.pose_a,x.pose_b,x.distance,x.weight) != std::tie(y.pose_a,y.pose_b,y.distance,y.weight))
      return false;
  }
  return true;
}

void test_direct_input_and_workspace_reuse() {
  BAFactorGraph reused;
  for (int variant=0;variant<8;++variant) {
    BAInput input=make_scene();
    if (variant==1) input.fix_intrinsics_flags.clear();
    if (variant==2) input.fix_intrinsics_flags={0u,0u};
    if (variant==3) {
      input.focal_prior_weight=0; input.tikhonov_lambda=0; input.camera_distance_priors.clear();
      input.fix_pose={true,true,true}; input.optimize_intrinsics=false;
    }
    if (variant==4) { input.camera_total_obs.clear(); input.relax_intrinsics_obs_threshold=100; }
    if (variant==5) { input.observations.push_back({-1,0}); input.observations.push_back({0,-1}); }
    if (variant==6) { input.huber_loss_delta=0; input.fix_point.clear(); input.fix_pose.clear(); }
    BAFactorGraph reference;
    std::string error;
    check(build_ba_factor_graph(make_ba_problem(input),&reference,&error),"reference graph");
    const auto* previous_data=reused.reprojection.data();
    const size_t previous_capacity=reused.reprojection.capacity();
    check(build_ba_factor_graph(input,&reused,&error),"direct input graph");
    check(same_graph(reference,reused),"direct BAInput and BAProblem graphs match, including reused priors");
    if (previous_capacity>=input.observations.size())
      check(reused.reprojection.data()==previous_data,"reuse reprojection storage");
  }
}

void test_factor_graph_is_explicit() {
  const BAProblem problem = make_ba_problem(make_scene());
  BAFactorGraph graph;
  std::string error;
  check(build_ba_factor_graph(problem, &graph, &error), "build graph: " + error);
  check(graph.gauge_anchor_added && graph.pose_fixed[0] == 1 && graph.pose_fixed[1] == 0,
        "implicit pose-0 gauge must become an explicit fixed pose");
  check(graph.intrinsics_fixed_mask[0] == (kFixIntrCx | kFixIntrCy), "intrinsics mask");
  check(nearly_equal(graph.intrinsics[0][kSigma], 801.0 / 800.0), "aspect = fy / fx");
  check(nearly_equal(graph.intrinsics_upper[0][kK1], 0.8) &&
            nearly_equal(graph.intrinsics_lower[0][kSigma], 0.95) &&
            std::isinf(graph.intrinsics_upper[0][kFx]),
        "relaxed bounds must be stored explicitly");
  check(graph.focal_priors.size() == 1 && nearly_equal(graph.focal_priors[0].target_fx, 800.0),
        "one focal prior centred on the initial fx");
  check(graph.center_distance_priors.size() == 1,
        "invalid distance prior (a == b) is not a factor");
  check(graph.tikhonov_poses == std::vector<int>({1, 2}) &&
            graph.tikhonov_intrinsics == std::vector<int>({0}),
        "Tikhonov covers exactly the free blocks");
  check(graph.reprojection.size() == problem.observations.size(), "reprojection count");
  check(nearly_equal(graph.reprojection[1].source_sigma_px, 1.2) &&
            nearly_equal(graph.reprojection[1].sigma_px,
                         kAnalyticWeightsObservationsBySigma ? 1.2 : 1.0),
        "sigma_px is the applied noise, source sigma is preserved");
  check(nearly_equal(graph.huber_delta, 2.0), "huber delta");

  BAProblem fixed_intrinsics = problem;
  fixed_intrinsics.optimize_intrinsics = false;
  fixed_intrinsics.fix_intrinsics_flags = {0u};
  BAFactorGraph fixed_graph;
  check(build_ba_factor_graph(fixed_intrinsics, &fixed_graph, &error), "build fixed graph");
  check(fixed_graph.intrinsics_fixed_mask[0] == kFixIntrAll && fixed_graph.focal_priors.empty() &&
            fixed_graph.tikhonov_intrinsics.empty() &&
            std::isinf(fixed_graph.intrinsics_upper[0][kK1]),
        "optimize_intrinsics=false folds into an all-fixed mask without bounds");

  BAFactorGraph bad = graph;
  bad.intrinsics_upper[0][kK1] = 0.4;
  BAProblem unused;
  check(!ba_factor_graph_to_problem(bad, &unused, &error), "unrepresentable bounds rejected");
  bad = graph;
  bad.pose_fixed[0] = 0;
  check(!ba_factor_graph_to_problem(bad, &unused, &error), "gauge-free graph rejected");
}

void test_ceres_equivalence_after_round_trip() {
  const BAInput input = make_scene();
  BAResult reference;
  check(global_bundle_ceres(input, &reference, 50) && reference.success, "reference solve");

  BASnapshotMetadata metadata;
  metadata.snapshot_id = "fixture";
  metadata.run_id = "run_fixture";
  metadata.problem_kind = "synthetic";
  metadata.pipeline_stage = "unit_test";
  metadata.sfm_iteration = 3;
  metadata.tags["purpose"] = "round_trip";
  const std::filesystem::path directory =
      std::filesystem::temp_directory_path() / "isat_ba_snapshot_fixture";
  std::error_code fs_error;
  std::filesystem::remove_all(directory, fs_error);
  check(write_ba_snapshot(directory, input, &reference, metadata), "write snapshot");

  BAInput decoded;
  BAResult decoded_reference;
  BASnapshotMetadata decoded_metadata;
  check(read_ba_snapshot(directory, &decoded, &decoded_reference, &decoded_metadata),
        "read snapshot");
  check(decoded_metadata.snapshot_id == "fixture" && decoded_metadata.run_id == "run_fixture" &&
            decoded_metadata.tags["purpose"] == "round_trip",
        "metadata round trip");
  check(decoded.observations.size() == input.observations.size() &&
            decoded.observations[1].observation_id == 1 &&
            nearly_equal(decoded.observations[1].std_sigma_obs_px, 1.2),
        "observation round trip");
  check(nearly_equal(decoded_reference.rmse_px, reference.rmse_px) &&
            decoded_reference.num_residuals == reference.num_residuals &&
            nearly_equal(decoded_reference.cameras[0].fy, reference.cameras[0].fy, 1e-9),
        "reference round trip");
  check(decoded.solver_max_num_iterations == 0 && decoded.num_threads == 0,
        "solver options must not leak into the snapshot");

  BAResult replay;
  check(global_bundle_ceres(decoded, &replay, 50) && replay.success, "replay solve");
  check(nearly_equal(replay.rmse_px, reference.rmse_px, 1e-9) &&
            replay.num_residuals == reference.num_residuals,
        "Ceres on the decoded graph must reproduce the reference objective");

  BAFactorGraph graph;
  check(read_ba_factor_graph(directory, &graph, &decoded_reference, &decoded_metadata) &&
            graph.gauge_anchor_added && graph.focal_priors.size() == 1,
        "read_ba_factor_graph");

  {
    std::ofstream corrupted(directory / "problem.isat_ba", std::ios::binary | std::ios::trunc);
    corrupted.put('\x7f');
  }
  check(!read_ba_snapshot(directory, &decoded, &decoded_reference, &decoded_metadata),
        "corrupted file must be rejected");
  std::filesystem::remove_all(directory, fs_error);
}

void test_session_numbering() {
  const std::filesystem::path run_root =
      std::filesystem::temp_directory_path() / "isat_ba_snapshot_runs";
  std::error_code error;
  std::filesystem::remove_all(run_root, error);
  std::string run_id_a;
  std::string run_id_b;
  const auto run_a = create_ba_snapshot_run_directory(run_root, &run_id_a);
  const auto run_b = create_ba_snapshot_run_directory(run_root, &run_id_b);
  check(!run_a.empty() && !run_b.empty() && run_a != run_b && run_id_a != run_id_b,
        "snapshot run directories are unique");
  BASnapshotSession session;
  session.directory = run_a;
  session.run_id = run_id_a;
  BASnapshotMetadata first;
  BASnapshotMetadata second;
  const auto first_case = session.allocate(&first);
  const auto second_case = session.allocate(&second);
  check(first_case.filename() == "ba_000001" && second_case.filename() == "ba_000002" &&
            first.run_id == run_id_a && second.ba_call == 2,
        "snapshot session numbering");
  std::filesystem::remove_all(run_root, error);
}

} // namespace

int main() {
  test_direct_input_and_workspace_reuse();
  test_factor_graph_is_explicit();
  test_ceres_equivalence_after_round_trip();
  test_session_numbering();
  if (g_failures > 0)
    return 1;
  std::cout << "BA snapshot tests passed\n";
  return 0;
}
