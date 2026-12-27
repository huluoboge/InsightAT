#include "algorithm/modules/sfm/ba_snapshot.h"
#include "algorithm/modules/sfm/bundle_adjustment_analytic.h"
#include "cli_events.h"
#include "cli_logging.h"
#include "cmdLine/cmdLine.h"

#include <Eigen/Core>
#include <glog/logging.h>

#include <cmath>
#include <algorithm>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

using namespace insight::sfm;

namespace {

double vector_error(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  return (a - b).norm();
}

bool check_fixed_blocks(const BAInput& input, const BAResult& result) {
  constexpr double kTol = 1e-10;
  for (size_t i = 0; i < input.fix_pose.size() && i < result.poses_C.size(); ++i) {
    if (input.fix_pose[i] &&
        (vector_error(input.poses_C[i], result.poses_C[i]) > kTol ||
         (input.poses_R[i] - result.poses_R[i]).norm() > kTol))
      return false;
  }
  for (size_t i = 0; i < input.fix_point.size() && i < result.points3d.size(); ++i) {
    if (input.fix_point[i] && vector_error(input.points3d[i], result.points3d[i]) > kTol)
      return false;
  }
  for (size_t i = 0; i < input.cameras.size() && i < result.cameras.size(); ++i) {
    uint32_t mask = input.optimize_intrinsics && i < input.fix_intrinsics_flags.size()
                        ? input.fix_intrinsics_flags[i]
                        : kFixIntrAll;
    const auto& before = input.cameras[i];
    const auto& after = result.cameras[i];
    const double values_before[] = {before.fx, before.fx != 0 ? before.fy / before.fx : 1.0,
                                    before.cx, before.cy, before.k1,
                                    before.k2, before.k3, before.p1, before.p2};
    const double values_after[] = {after.fx, after.fx != 0 ? after.fy / after.fx : 1.0,
                                   after.cx, after.cy, after.k1,
                                   after.k2, after.k3, after.p1, after.p2};
    const uint32_t masks[] = {kFixIntrFx, kFixIntrSigma, kFixIntrCx, kFixIntrCy, kFixIntrK1,
                              kFixIntrK2, kFixIntrK3, kFixIntrP1, kFixIntrP2};
    for (int j = 0; j < 9; ++j) {
      if ((mask & masks[j]) && std::abs(values_before[j] - values_after[j]) > kTol)
        return false;
    }
  }
  return true;
}

} // namespace

int main(int argc, char** argv) {
  std::string snapshot_dir;
  std::string snapshot_root;
  std::string log_level;
  int max_iterations = 500;
  CmdLine cmd("Replay one serialized BA snapshot with Ceres");
  cmd.add(make_option(0, snapshot_dir, "snapshot").doc("Snapshot directory"));
  cmd.add(make_option(0, snapshot_root, "snapshot-root")
              .doc("Replay every snapshot recursively below this root"));
  cmd.add(make_option(0, max_iterations, "max-iterations").doc("Maximum solver iterations"));
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_switch(0, "refresh-reference")
              .doc("After a successful Ceres replay, rewrite reference data in problem.isat_ba"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& error) {
    std::cerr << "Error: " << error << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (cmd.checkHelp(argv[0]))
    return 0;
  const bool refresh_reference = cmd.used("refresh-reference");
  if ((snapshot_dir.empty() == snapshot_root.empty()) || max_iterations <= 0) {
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  insight::tools::apply_log_level(false, false, log_level);

  std::vector<std::filesystem::path> snapshots;
  if (!snapshot_root.empty()) {
    std::error_code error;
    for (const auto& entry :
         std::filesystem::recursive_directory_iterator(snapshot_root, error)) {
      if (entry.is_regular_file() && entry.path().filename() == "problem.isat_ba")
        snapshots.push_back(entry.path().parent_path());
    }
    std::sort(snapshots.begin(), snapshots.end());
    if (error || snapshots.empty()) {
      std::cerr << "No BA snapshots found below: " << snapshot_root << "\n";
      return 1;
    }
  } else {
    snapshots.emplace_back(snapshot_dir);
  }

  int failures = 0;
  for (const auto& snapshot : snapshots) {
    BAProblem problem;
    BAInput input;
    BAResult reference;
    BASnapshotMetadata metadata;
    if (!read_ba_snapshot(snapshot, &problem, &reference, &metadata)) {
      std::cerr << "Cannot read BA snapshot: " << snapshot << "\n";
      ++failures;
      continue;
    }
    apply_ba_problem(problem, &input);

    BAResult result;
    if (!global_bundle_analytic(input, &result, max_iterations) || !result.success) {
      std::cerr << "BA replay failed: " << metadata.snapshot_id << "\n";
      ++failures;
      continue;
    }
    if (!check_fixed_blocks(input, result)) {
      std::cerr << "BA replay changed a fixed pose or point: " << metadata.snapshot_id << "\n";
      ++failures;
      continue;
    }
    const double reference_rmse = reference.success ? reference.rmse_px : 0.0;
    insight::tools::print_event(insight::tools::make_event(
        "ba_replay.snapshot", true,
        {{"snapshot", metadata.snapshot_id},
         {"backend", result.backend.empty() ? "unknown" : result.backend},
         {"rmse_px", result.rmse_px},
         {"reference_rmse_px", reference_rmse},
         {"residuals", result.num_residuals}}));
    if (refresh_reference) {
      metadata.reference_is_ceres = true;
      if (!write_ba_snapshot(snapshot, problem, &result, metadata)) {
        std::cerr << "Cannot refresh Ceres reference: " << metadata.snapshot_id << "\n";
        ++failures;
      }
    }
  }
  insight::tools::print_event(insight::tools::make_event(
      "ba_replay.complete", failures == 0,
      {{"snapshots", static_cast<int>(snapshots.size())}, {"failures", failures}},
      failures == 0 ? "" : "one or more snapshots failed", failures == 0 ? "" : "replay_failed"));
  return failures == 0 ? 0 : 1;
}
