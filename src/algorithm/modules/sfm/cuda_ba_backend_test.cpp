#include "cuda_ba_backend.h"

#include <cuda_runtime_api.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

using namespace insight::sfm;

namespace {

BAFactorGraph make_problem() {
  BAFactorGraph graph;
  graph.intrinsics.push_back({100.0, 1.1, 50.0, 40.0, 0.01, -0.002, 0.0001, 0.0003, -0.0004});
  graph.intrinsics_image_size.push_back({100, 80});
  graph.intrinsics_fixed_mask.push_back(kFixIntrSigma | kFixIntrK2 | kFixIntrK3 | kFixIntrP1 |
                                        kFixIntrP2);
  graph.intrinsics_lower.push_back({-1e100, -1e100, -1e100, -1e100, -0.3, -0.25, -0.2,
                                    -1e100, -1e100});
  graph.intrinsics_upper.push_back({1e100, 1e100, 1e100, 1e100, 0.3, 0.25, 0.2, 1e100, 1e100});

  graph.pose_R.resize(2, Eigen::Matrix3d::Identity());
  graph.pose_C = {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)};
  graph.pose_camera = {0, 0};
  graph.pose_fixed = {1, 0};
  graph.points = {Eigen::Vector3d(0.2, -0.1, 4.0)};
  graph.point_fixed = {0};
  graph.reprojection = {{0, 0, 0, -1, 51.0, 37.0, 1.5},
                        {0, 1, 0, -1, 26.0, 37.0, 1.0}};
  graph.huber_delta = 4.0;
  graph.focal_priors.push_back({0, 100.0, 0.25});
  graph.center_distance_priors.push_back({0, 1, 1.0, 2.0});
  graph.tikhonov_lambda = 1e-4;
  graph.tikhonov_poses = {1};
  graph.tikhonov_intrinsics = {0};
  return graph;
}

bool check_mapping() {
  BAFactorGraph graph = make_problem();
  cba::Problem problem;
  std::string error;
  if (!make_cuda_ba_problem(graph, &problem, &error)) {
    std::cerr << "problem mapping failed: " << error << '\n';
    return false;
  }
  if (problem.calibrations.size() != 1 || problem.poses.size() != 2 || problem.points.size() != 1 ||
      problem.observations.size() != 2 || problem.focal_priors.size() != 1 ||
      problem.center_distance_priors.size() != 1 || problem.pose_regularization.size() != 1 ||
      problem.calibration_regularization.size() != 1)
    return false;
  const auto& calibration = problem.calibrations[0];
  if (calibration.values[cba::Fx] != 100.0 || calibration.values[cba::Aspect] != 1.1 ||
      calibration.fixed != (graph.intrinsics_fixed_mask[0] & 0x1ffu) ||
      problem.poses[0].rotation[0] != 1.0 || problem.poses[1].center[0] != 1.0 ||
      !problem.poses[0].fixed || problem.poses[1].fixed || problem.points[0].fixed ||
      problem.observations[0].scale != 1.5 || problem.observations[1].u != 26.0 ||
      problem.focal_priors[0].weight != 0.25 ||
      problem.center_distance_priors[0].target != 1.0 ||
      problem.calibration_bounds[0].lower[cba::K1] != -0.3 ||
      problem.calibration_bounds[0].upper[cba::K2] != 0.25)
    return false;
  const auto* observations=problem.observations.data();
  graph.focal_priors.clear(); graph.center_distance_priors.clear();
  graph.tikhonov_poses.clear(); graph.tikhonov_intrinsics.clear(); graph.tikhonov_lambda=0;
  graph.pose_fixed={0,1}; graph.point_fixed={1}; graph.reprojection.resize(1);
  if (!make_cuda_ba_problem(graph,&problem,&error) ||
      problem.observations.data()!=observations || problem.observations.size()!=1 ||
      !problem.focal_priors.empty() || !problem.center_distance_priors.empty() ||
      !problem.pose_regularization.empty() || !problem.calibration_regularization.empty() ||
      problem.poses[0].fixed || !problem.poses[1].fixed || !problem.points[0].fixed)
    return false;
  graph.intrinsics_fixed_mask[0] = kFixIntrAll;
  if (!make_cuda_ba_problem(graph, &problem, &error) ||
      problem.calibrations[0].fixed != 0x1ffu)
    return false;
  graph.intrinsics_fixed_mask[0] = 0xffffffffu;
  if (make_cuda_ba_problem(graph, &problem, &error))
    return false;
  graph=make_problem();
  if (!make_cuda_ba_problem(graph,&problem,&error) || problem.observations.size()!=2 ||
      problem.pose_regularization.size()!=1 || problem.calibration_regularization.size()!=1 ||
      problem.points[0].fixed) return false;
  return true;
}

BAFactorGraph make_point_refinement_problem() {
  BAFactorGraph graph;
  graph.intrinsics.push_back({800.0, 1.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  graph.intrinsics_image_size.push_back({640, 480});
  graph.intrinsics_fixed_mask.push_back(kFixIntrAll);
  BAFactorGraph::IntrinsicsBlock unbounded;
  unbounded.fill(-std::numeric_limits<double>::infinity());
  graph.intrinsics_lower.push_back(unbounded);
  unbounded.fill(std::numeric_limits<double>::infinity());
  graph.intrinsics_upper.push_back(unbounded);
  graph.pose_R.resize(3, Eigen::Matrix3d::Identity());
  graph.pose_C = {Eigen::Vector3d(-1.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0),
                  Eigen::Vector3d(1.0, 0.0, 0.0)};
  graph.pose_camera = {0, 0, 0};
  graph.pose_fixed = {1, 1, 1};
  graph.points = {Eigen::Vector3d(0.25, -0.1, 4.2)};
  graph.point_fixed = {0};
  for (int i = 0; i < 3; ++i) {
    const double cx = graph.pose_C[static_cast<size_t>(i)].x();
    graph.reprojection.push_back(
        {0, i, 0, -1, 800.0 * (0.0 - cx) / 5.0 + 320.0, 240.0, 1.0});
  }
  graph.huber_delta = 4.0;
  return graph;
}

int check_gpu_solve(double target_x) {
  int device_count = 0;
  const cudaError_t status = cudaGetDeviceCount(&device_count);
  if (status != cudaSuccess || device_count == 0) {
    std::cout << "SKIP: no CUDA device available for cuda-ba solve\n";
    return 77;
  }
  BAFactorGraph graph = make_point_refinement_problem();
  for (auto& observation : graph.reprojection) observation.u += 800.0 * target_x / 5.0;
  BAResult result;
  std::string error;
  if (!solve_cuda_ba(graph, &result, 40, &error)) {
    std::cerr << "cuda-ba solve failed: " << error << '\n';
    return 1;
  }
  if (!result.success || result.backend != "cuda-ba(fp32,graph)" || result.num_residuals != 6 ||
      !std::isfinite(result.rmse_px) || result.rmse_px >= 0.1 ||
      (result.points3d[0] - Eigen::Vector3d(target_x, 0.0, 5.0)).norm() >= 1e-2)
    return 1;
  for (size_t i = 0; i < graph.pose_C.size(); ++i)
    if ((result.poses_C[i] - graph.pose_C[i]).norm() != 0.0 ||
        (result.poses_R[i] - graph.pose_R[i]).norm() != 0.0)
      return 1;
  if (result.cameras[0].fx != graph.intrinsics[0][kFx] ||
      result.cameras[0].fy != graph.intrinsics[0][kSigma] * graph.intrinsics[0][kFx])
    return 1;
  return 0;
}

} // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "--solve") {
    const int first=check_gpu_solve(0.0);
    return first ? first : check_gpu_solve(0.5);
  }
  if (!check_mapping()) {
    std::cerr << "cuda-ba problem mapping assertion failed\n";
    return 1;
  }
  return 0;
}
