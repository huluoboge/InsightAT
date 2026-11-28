#include "ba_snapshot.h"

#include <Eigen/Core>

#include <filesystem>
#include <fstream>
#include <iostream>

using namespace insight::sfm;

namespace {

bool nearly_equal(double a, double b) { return std::abs(a - b) < 1e-12; }

} // namespace

int main() {
  BAInput input;
  input.cameras.push_back(insight::camera::Intrinsics{});
  input.cameras[0].fx = 800.0;
  input.cameras[0].fy = 801.0;
  input.cameras[0].cx = 320.0;
  input.cameras[0].cy = 240.0;
  input.poses_R = {Eigen::Matrix3d::Identity()};
  input.poses_C = {Eigen::Vector3d::Zero()};
  input.points3d = {Eigen::Vector3d(0.1, -0.2, 2.0)};
  input.image_camera_index = {0};
  input.fix_pose = {true};
  input.fix_intrinsics_flags = {kFixIntrAll};
  input.fix_point = {false};
  input.optimize_intrinsics = false;
  BAObservation observation;
  observation.image_index = 0;
  observation.point_index = 0;
  observation.observation_id = 17;
  observation.u = 360.0;
  observation.v = 160.0;
  observation.std_sigma_obs_px = 1.4;
  input.observations.push_back(observation);
  input.camera_distance_priors.push_back({0, 0, 1.0, 100.0});
  input.tikhonov_lambda = 1e-4;
  input.solver_max_num_iterations = 7;
  input.num_threads = 99;

  BAResult reference;
  reference.success = true;
  reference.poses_R = input.poses_R;
  reference.poses_C = input.poses_C;
  reference.points3d = input.points3d;
  reference.cameras = input.cameras;
  reference.rmse_px = 0.25;
  reference.num_residuals = 2;

  BASnapshotMetadata metadata;
  metadata.snapshot_id = "fixture";
  metadata.run_id = "run_fixture";
  metadata.problem_kind = "synthetic";
  metadata.pipeline_stage = "unit_test";
  metadata.sfm_iteration = 3;
  metadata.tags["purpose"] = "round_trip";

  const std::filesystem::path directory =
      std::filesystem::temp_directory_path() / "isat_ba_snapshot_fixture";
  std::error_code error;
  std::filesystem::remove_all(directory, error);
  if (!write_ba_snapshot(directory, input, &reference, metadata)) {
    std::cerr << "write_ba_snapshot failed\n";
    return 1;
  }

  BAProblem decoded_problem;
  BAInput decoded;
  BAResult decoded_reference;
  BASnapshotMetadata decoded_metadata;
  if (!read_ba_snapshot(directory, &decoded_problem, &decoded_reference, &decoded_metadata)) {
    std::cerr << "read_ba_snapshot failed\n";
    return 1;
  }
  apply_ba_problem(decoded_problem, &decoded);
  if (decoded_problem.cameras.size() != 1 || decoded_problem.observations.size() != 1 ||
      decoded_problem.fix_pose.size() != 1 || !decoded_problem.fix_pose[0] ||
      decoded_problem.observations[0].observation_id != 17 ||
      !nearly_equal(decoded_problem.observations[0].std_sigma_obs_px, 1.4) ||
      decoded_problem.camera_distance_priors.size() != 1 ||
      decoded_metadata.snapshot_id != "fixture" ||
      decoded_metadata.run_id != "run_fixture" ||
      decoded_metadata.tags["purpose"] != "round_trip" ||
      !nearly_equal(decoded_reference.rmse_px, reference.rmse_px) ||
      decoded_reference.num_residuals != reference.num_residuals) {
    std::cerr << "snapshot round-trip mismatch\n";
    return 1;
  }
  if (decoded.solver_max_num_iterations != 0 || decoded.num_threads != 0) {
    std::cerr << "solver options leaked into problem snapshot\n";
    return 1;
  }

  const std::filesystem::path run_root =
      std::filesystem::temp_directory_path() / "isat_ba_snapshot_runs";
  std::filesystem::remove_all(run_root, error);
  std::string run_id_a;
  std::string run_id_b;
  const auto run_a = create_ba_snapshot_run_directory(run_root, &run_id_a);
  const auto run_b = create_ba_snapshot_run_directory(run_root, &run_id_b);
  if (run_a.empty() || run_b.empty() || run_a == run_b || run_id_a == run_id_b) {
    std::cerr << "snapshot run directories are not unique\n";
    return 1;
  }
  BASnapshotSession session;
  session.directory = run_a;
  session.run_id = run_id_a;
  BASnapshotMetadata first_metadata;
  first_metadata.problem_kind = "global";
  first_metadata.pipeline_stage = "unit_test";
  BASnapshotMetadata second_metadata;
  second_metadata.problem_kind = "local";
  second_metadata.pipeline_stage = "unit_test";
  const auto first_case = session.allocate(&first_metadata);
  const auto second_case = session.allocate(&second_metadata);
  if (first_case.filename() != "ba_000001" || second_case.filename() != "ba_000002" ||
      first_metadata.run_id != run_id_a || second_metadata.ba_call != 2) {
    std::cerr << "snapshot session numbering mismatch\n";
    return 1;
  }

  {
    std::ofstream corrupted(directory / "problem.isat_ba", std::ios::binary | std::ios::trunc);
    corrupted.put('\x7f');
  }
  if (read_ba_snapshot(directory, &decoded, &decoded_reference, &decoded_metadata)) {
    std::cerr << "snapshot hash validation failed\n";
    return 1;
  }

  std::filesystem::remove_all(directory, error);
  std::filesystem::remove_all(run_root, error);
  std::cout << "BA snapshot round-trip test passed\n";
  return 0;
}
