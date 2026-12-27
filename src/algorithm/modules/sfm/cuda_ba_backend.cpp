#include "cuda_ba_backend.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <utility>

#include <cuda_runtime_api.h>
#include <glog/logging.h>

namespace insight {
namespace sfm {
namespace {

bool fail(std::string* error, const std::string& message) {
  if (error)
    *error = message;
  return false;
}

bool finite_block(const BAFactorGraph::IntrinsicsBlock& block) {
  for (double value : block)
    if (!std::isfinite(value))
      return false;
  return true;
}

} // namespace

bool make_cuda_ba_problem(const BAFactorGraph& graph, cba::Problem* problem, std::string* error) {
  if (!problem)
    return fail(error, "null cuda-ba problem output");
  const size_t n_intrinsics = graph.intrinsics.size();
  const size_t n_poses = graph.pose_R.size();
  const size_t n_points = graph.points.size();
  if (n_intrinsics == 0 || n_poses == 0 || n_points == 0 ||
      graph.intrinsics_image_size.size() != n_intrinsics ||
      graph.intrinsics_fixed_mask.size() != n_intrinsics ||
      graph.intrinsics_lower.size() != n_intrinsics ||
      graph.intrinsics_upper.size() != n_intrinsics || graph.pose_C.size() != n_poses ||
      graph.pose_camera.size() != n_poses || graph.pose_fixed.size() != n_poses ||
      graph.point_fixed.size() != n_points || graph.reprojection.empty())
    return fail(error, "invalid BA factor-graph array sizes");
  for (uint8_t model : graph.intrinsics_camera_model) {
    if (model != static_cast<uint8_t>(camera::CameraModelType::kBrownConrady))
      return fail(error, "cuda-ba currently supports Brown cameras only");
  }

  auto& converted = *problem;
  converted.observations.clear();
  converted.focal_priors.clear();
  converted.center_distance_priors.clear();
  converted.pose_regularization.clear();
  converted.calibration_regularization.clear();
  converted.pose_regularization.reserve(graph.tikhonov_poses.size());
  converted.calibration_regularization.reserve(graph.tikhonov_intrinsics.size());
  converted.calibrations.resize(n_intrinsics);
  converted.calibration_bounds.resize(n_intrinsics);
  for (size_t i = 0; i < n_intrinsics; ++i) {
    if (!finite_block(graph.intrinsics[i]))
      return fail(error, "non-finite intrinsic value");
    // cuda-ba still uses the 9-parameter Brown layout. InsightAT's 10th bit
    // only freezes k4, which Brown keeps inactive, so it is dropped here.
    constexpr uint32_t kCudaBaIntrMask = 0x1ffu;
    if (graph.intrinsics_fixed_mask[i] & ~static_cast<uint32_t>(kFixIntrAll))
      return fail(error, "invalid intrinsic fixed mask");
    auto& calibration = converted.calibrations[i];
    for (int k = 0; k < 9; ++k) {
      calibration.values[k] = graph.intrinsics[i][static_cast<size_t>(k)];
      converted.calibration_bounds[i].lower[k] = graph.intrinsics_lower[i][static_cast<size_t>(k)];
      converted.calibration_bounds[i].upper[k] = graph.intrinsics_upper[i][static_cast<size_t>(k)];
      if (std::isnan(converted.calibration_bounds[i].lower[k]) ||
          std::isnan(converted.calibration_bounds[i].upper[k]) ||
          converted.calibration_bounds[i].lower[k] > converted.calibration_bounds[i].upper[k])
        return fail(error, "invalid intrinsic bounds");
    }
    uint32_t fixed = graph.intrinsics_fixed_mask[i];
    if (!graph.original_cameras.empty()) {
      if (graph.original_cameras.size() != n_intrinsics)
        return fail(error, "invalid original camera array size");
      fixed |= explicit_intrinsics_fix_mask(graph.original_cameras[i]);
    }
    calibration.fixed = fixed & kCudaBaIntrMask;
  }

  converted.poses.resize(n_poses);
  for (size_t i = 0; i < n_poses; ++i) {
    if (graph.pose_camera[i] < 0 || static_cast<size_t>(graph.pose_camera[i]) >= n_intrinsics ||
        !graph.pose_R[i].allFinite() || !graph.pose_C[i].allFinite())
      return fail(error, "invalid pose state or calibration index");
    auto& pose = converted.poses[i];
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        pose.rotation[row * 3 + col] = graph.pose_R[i](row, col);
    for (int k = 0; k < 3; ++k)
      pose.center[k] = graph.pose_C[i][k];
    pose.calibration = static_cast<uint32_t>(graph.pose_camera[i]);
    pose.fixed = graph.pose_fixed[i] != 0;
  }

  converted.points.resize(n_points);
  for (size_t i = 0; i < n_points; ++i) {
    if (!graph.points[i].allFinite())
      return fail(error, "non-finite point state");
    for (int k = 0; k < 3; ++k)
      converted.points[i].xyz[k] = graph.points[i][k];
    converted.points[i].fixed = graph.point_fixed[i] != 0;
  }

  converted.observations.reserve(graph.reprojection.size());
  for (const auto& factor : graph.reprojection) {
    if (factor.intrinsics < 0 || static_cast<size_t>(factor.intrinsics) >= n_intrinsics ||
        factor.pose < 0 || static_cast<size_t>(factor.pose) >= n_poses || factor.point < 0 ||
        static_cast<size_t>(factor.point) >= n_points ||
        graph.pose_camera[static_cast<size_t>(factor.pose)] != factor.intrinsics ||
        !std::isfinite(factor.u) || !std::isfinite(factor.v) || !(factor.sigma_px > 0.0) ||
        !std::isfinite(factor.sigma_px))
      return fail(error, "invalid reprojection factor");
    converted.observations.push_back({static_cast<uint32_t>(factor.pose),
                                      static_cast<uint32_t>(factor.point), factor.u, factor.v,
                                      factor.sigma_px});
  }

  converted.scale_gauge = {-1, -1};
  converted.focal_priors.reserve(graph.focal_priors.size());
  for (const auto& factor : graph.focal_priors) {
    if (factor.intrinsics < 0 || static_cast<size_t>(factor.intrinsics) >= n_intrinsics ||
        !std::isfinite(factor.target_fx) || !(factor.weight >= 0.0) ||
        !std::isfinite(factor.weight))
      return fail(error, "invalid focal prior");
    double weight = 0.0;
    if (!ba_focal_prior_pixel_weight(graph, factor, &weight))
      return fail(error, "invalid focal prior");
    converted.focal_priors.push_back(
        {static_cast<uint32_t>(factor.intrinsics), factor.target_fx, weight});
  }
  converted.center_distance_priors.reserve(graph.center_distance_priors.size());
  for (const auto& factor : graph.center_distance_priors) {
    if (factor.pose_a < 0 || factor.pose_b < 0 || factor.pose_a == factor.pose_b ||
        static_cast<size_t>(factor.pose_a) >= n_poses ||
        static_cast<size_t>(factor.pose_b) >= n_poses || !(factor.distance > 0.0) ||
        !std::isfinite(factor.distance) || !(factor.weight >= 0.0) || !std::isfinite(factor.weight))
      return fail(error, "invalid center-distance prior");
    converted.center_distance_priors.push_back({static_cast<uint32_t>(factor.pose_a),
                                                static_cast<uint32_t>(factor.pose_b),
                                                factor.distance, factor.weight});
  }

  if ((!graph.tikhonov_poses.empty() || !graph.tikhonov_intrinsics.empty()) &&
      !(graph.tikhonov_lambda > 0.0))
    return fail(error, "Tikhonov factors require a positive lambda");
  for (int pose : graph.tikhonov_poses) {
    if (pose < 0 || static_cast<size_t>(pose) >= n_poses)
      return fail(error, "invalid Tikhonov pose index");
    converted.pose_regularization.push_back({static_cast<uint32_t>(pose), graph.tikhonov_lambda});
  }
  for (int calibration : graph.tikhonov_intrinsics) {
    if (calibration < 0 || static_cast<size_t>(calibration) >= n_intrinsics)
      return fail(error, "invalid Tikhonov intrinsic index");
    converted.calibration_regularization.push_back(
        {static_cast<uint32_t>(calibration), graph.tikhonov_lambda});
  }

  if (error)
    error->clear();
  return true;
}

bool solve_cuda_ba(const BAFactorGraph& graph, BAResult* result, int max_iterations,
                   std::string* error) {
  if (!result)
    return fail(error, "null BA result output");
  if (max_iterations <= 0)
    return fail(error, "max_iterations must be positive");

  int device_count = 0;
  if (cudaGetDeviceCount(&device_count) != cudaSuccess || device_count == 0)
    return fail(error, "no CUDA-capable device is detected");

  // Keep freed BA buffers in CUDA's pool across solves. The default release
  // threshold is zero, which returns them to the driver at every synchronize.
  thread_local int configured_pool_device = -1;
  thread_local bool pool_ready = false;
  int device = -1;
  if (cudaGetDevice(&device) == cudaSuccess && device != configured_pool_device) {
    configured_pool_device = device;
    pool_ready = false;
    cudaMemPool_t pool = nullptr;
    size_t free_bytes = 0, total_bytes = 0;
    if (cudaDeviceGetDefaultMemPool(&pool, device) == cudaSuccess &&
        cudaMemGetInfo(&free_bytes, &total_bytes) == cudaSuccess) {
      uint64_t release_threshold =
          std::min<uint64_t>(uint64_t{4} << 30, static_cast<uint64_t>(total_bytes) / 4);
      pool_ready = cudaMemPoolSetAttribute(pool, cudaMemPoolAttrReleaseThreshold,
                                           &release_threshold) == cudaSuccess;
    }
    if (!pool_ready)
      LOG(WARNING) << "CUDA BA memory pool unavailable; using synchronous allocation";
  }

  // The solver mutates state, so refill every field on each call while retaining capacity.
  thread_local cba::Problem problem;
  const auto convert_start = std::chrono::steady_clock::now();
  if (!make_cuda_ba_problem(graph, &problem, error))
    return false;

  const auto solve_start = std::chrono::steady_clock::now();
  cba::Options options;
  options.max_steps = max_iterations;
  options.linear_solver = cba::LinearSolver::SchurPCG;
  options.linear_precision = cba::LinearPrecision::Float32;
  options.execution_mode = cba::ExecutionMode::AsyncStream;
  options.allocation_mode =
      pool_ready ? cba::AllocationMode::CudaAsyncPool : cba::AllocationMode::Synchronous;
  options.cg_control = cba::CgControl::DeviceGraph;
  options.huber_pixels = graph.huber_delta;

  cba::Summary summary;
  if (!cba::solveCuda(problem, options, summary))
    return fail(error, summary.error.empty() ? "cuda-ba solveCuda returned false" : summary.error);
  if (!std::isfinite(summary.initial_cost) || !std::isfinite(summary.final_cost) ||
      summary.final_cost > summary.initial_cost + 1e-8 * std::max(1.0, summary.initial_cost))
    return fail(error, "cuda-ba returned invalid or increased objective");

  const auto writeback_start = std::chrono::steady_clock::now();
  BAResult solved;
  solved.poses_R.resize(problem.poses.size());
  solved.poses_C.resize(problem.poses.size());
  for (size_t i = 0; i < problem.poses.size(); ++i) {
    Eigen::Matrix3d rotation;
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        rotation(row, col) = problem.poses[i].rotation[row * 3 + col];
    solved.poses_R[i] = rotation;
    solved.poses_C[i] = Eigen::Vector3d(problem.poses[i].center[0], problem.poses[i].center[1],
                                        problem.poses[i].center[2]);
    if (!solved.poses_R[i].allFinite() || !solved.poses_C[i].allFinite())
      return fail(error, "cuda-ba returned non-finite pose values");
  }
  solved.points3d.resize(problem.points.size());
  for (size_t i = 0; i < problem.points.size(); ++i)
    solved.points3d[i] = Eigen::Vector3d(problem.points[i].xyz[0], problem.points[i].xyz[1],
                                         problem.points[i].xyz[2]);
  for (const auto& point : solved.points3d)
    if (!point.allFinite())
      return fail(error, "cuda-ba returned non-finite point values");
  std::vector<BAFactorGraph::IntrinsicsBlock> solved_intrinsics(problem.calibrations.size());
  for (size_t i = 0; i < problem.calibrations.size(); ++i) {
    const double* values = problem.calibrations[i].values;
    auto& block = solved_intrinsics[i];
    block[kFx] = values[cba::Fx];
    block[kSigma] = values[cba::Aspect];
    block[kCx] = values[cba::Cx];
    block[kCy] = values[cba::Cy];
    block[kK1] = values[cba::K1];
    block[kK2] = values[cba::K2];
    block[kK3] = values[cba::K3];
    block[kP1] = values[cba::P1];
    block[kP2] = values[cba::P2];
    block[kK4] = graph.intrinsics[i][kK4];
  }
  if (!ba_factor_graph_result_cameras(graph, solved_intrinsics, &solved.cameras, error))
    return false;

  const size_t residual_dimensions = graph.reprojection.size() * 2 + graph.focal_priors.size() +
                                     graph.center_distance_priors.size() +
                                     graph.tikhonov_poses.size() * 7 +
                                     graph.tikhonov_intrinsics.size() * 9;
  solved.num_residuals = static_cast<int>(residual_dimensions);
  solved.rmse_px =
      residual_dimensions ? std::sqrt(2.0 * summary.final_cost / residual_dimensions) : 0.0;
  if (!std::isfinite(solved.rmse_px))
    return fail(error, "cuda-ba returned non-finite RMSE");
  solved.success = true;
  solved.backend = "cuda-ba(fp32,graph)";
  *result = std::move(solved);
  if (error)
    error->clear();
  const auto finish = std::chrono::steady_clock::now();
  LOG(INFO) << "  [cuda_ba][detail_ms] input_convert="
            << std::chrono::duration<double, std::milli>(solve_start - convert_start).count()
            << " solve="
            << std::chrono::duration<double, std::milli>(writeback_start - solve_start).count()
            << " writeback="
            << std::chrono::duration<double, std::milli>(finish - writeback_start).count();
  LOG(INFO) << "global_bundle_analytic: cuda-ba FP32 + CUDA Graph; cost " << summary.initial_cost
            << " -> " << summary.final_cost << ", accepted steps=" << summary.accepted_steps
            << ", CG iterations=" << summary.cg_iterations;
  return true;
}

} // namespace sfm
} // namespace insight
