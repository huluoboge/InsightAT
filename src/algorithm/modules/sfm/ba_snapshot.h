#pragma once

#include "bundle_adjustment_analytic.h"

#include <array>
#include <filesystem>
#include <map>
#include <string>

namespace insight {
namespace sfm {

/// Metadata attached to one BA invocation. The numeric BA state lives in the
/// binary payload; these fields make a corpus searchable without loading it.
struct BASnapshotMetadata {
  std::string snapshot_id;
  std::string run_id;
  std::string problem_kind; ///< global, local, two_view, fixed_pose_points, alternating
  std::string pipeline_stage;
  int sfm_iteration = -1;
  int registered_images = -1;
  int ba_call = -1;
  int outlier_round = -1;
  bool reference_is_ceres = false;
  std::map<std::string, std::string> tags;
};

/// Per-pipeline capture state.
///
/// A run owns one session, so snapshot numbering is monotonic across all
/// global/local/two-view/fixed-pose solves in that run. The session directory
/// is also unique, which prevents a later invocation from overwriting an
/// earlier corpus.
struct BASnapshotSession {
  std::filesystem::path directory;
  std::string run_id;
  int max_cases = 0; ///< 0 = unlimited.
  bool capture_failures = false;
  int next_case = 0;

  bool enabled() const { return !directory.empty(); }

  /// Reserve the next case directory and fill its common metadata.
  /// Returns an empty path after max_cases has been reached or when disabled.
  std::filesystem::path allocate(BASnapshotMetadata* metadata);
};

/// Create a unique run directory below `root`, e.g. `root/run_YYYYMMDD_HHMMSS_pid`.
/// Existing runs are never reused.
std::filesystem::path create_ba_snapshot_run_directory(const std::filesystem::path& root,
                                                       std::string* run_id_out = nullptr);

/// Solver-independent BA problem description.
///
/// This is the serialized contract.  It contains the state, observation
/// model, explicit fixed blocks, and explicit priors supplied by the caller.
/// It deliberately does not contain a backend choice, CUDA gauge policy, or
/// solver iteration/thread settings.  Those belong to the replay/runner.
struct BAProblem {
  std::vector<camera::Intrinsics> cameras;
  std::vector<Eigen::Matrix3d> poses_R;
  std::vector<Eigen::Vector3d> poses_C;
  std::vector<Eigen::Vector3d> points3d;
  std::vector<BAObservation> observations;
  std::vector<int> image_camera_index;
  std::vector<bool> fix_pose;
  std::vector<uint32_t> fix_intrinsics_flags;
  std::vector<bool> fix_point;
  std::vector<int> camera_total_obs;
  std::vector<BACameraDistancePrior> camera_distance_priors;
  bool optimize_intrinsics = false;
  double focal_prior_weight = 0.0;
  BAFocalPriorMode focal_prior_mode = BAFocalPriorMode::kPixels;
  BAResultMode result_mode = BAResultMode::kAuto;
  double huber_loss_delta = 4.0;
  double tikhonov_lambda = 0.0;
  int relax_intrinsics_obs_threshold = 50000;
};

/// Convert the in-memory solver input to/from the serialized problem model.
/// The conversion intentionally drops solver execution options and backend
/// selection.
BAProblem make_ba_problem(const BAInput& input);
void apply_ba_problem(const BAProblem& problem, BAInput* input);

/// Explicit factor-graph form of a BA problem (schema v2 on disk).
///
/// Every term of the objective is an explicit factor and every constraint on a
/// variable (fixed flag, per-parameter mask, box bounds, gauge anchor) is stored
/// on the variable, so a consumer needs no knowledge of the Ceres
/// implementation.  Objective:
///   0.5 * sum rho(||r_reproj||^2) + 0.5 * sum ||r_prior||^2.
struct BAFactorGraph {
  using IntrinsicsBlock = std::array<double, kAnalyticIntrCount>;

  // Intrinsics variables, layout [fx, aspect=fy/fx, cx, cy, k1, k2, k3, p1, p2, k4].
  std::vector<IntrinsicsBlock> intrinsics;
  std::vector<std::array<int, 2>> intrinsics_image_size; ///< width, height (not optimized)
  std::vector<uint8_t> intrinsics_camera_model;          ///< CameraModelType
  std::vector<double> intrinsics_theta_max;              ///< 0 = default front hemisphere
  std::vector<uint32_t> intrinsics_fixed_mask;           ///< FixIntrinsicsMask bits
  std::vector<IntrinsicsBlock> intrinsics_lower;         ///< -inf = unbounded
  std::vector<IntrinsicsBlock> intrinsics_upper;         ///< +inf = unbounded
  /// Original cameras, retaining calibration source and other non-optimized metadata.
  std::vector<camera::Intrinsics> original_cameras;
  BAResultMode result_mode = BAResultMode::kAuto;

  // Pose variables: x_cam = R * (X - C).
  std::vector<Eigen::Matrix3d> pose_R;
  std::vector<Eigen::Vector3d> pose_C;
  std::vector<int> pose_camera;
  std::vector<uint8_t> pose_fixed;
  bool gauge_anchor_added = false; ///< pose 0 was fixed because the input fixed none

  std::vector<Eigen::Vector3d> points;
  std::vector<uint8_t> point_fixed;

  /// r = (project(intrinsics, pose, point) - [u, v]) / sigma_px, robust loss Huber(huber_delta).
  struct Reprojection {
    int intrinsics = 0;
    int pose = 0;
    int point = 0;
    int observation_id = -1;
    double u = 0.0;
    double v = 0.0;
    double sigma_px = 1.0;        ///< noise applied by the objective
    double source_sigma_px = 1.0; ///< pipeline-estimated noise, informational
  };
  std::vector<Reprojection> reprojection;
  double huber_delta = 4.0;

  /// r = sqrt(weight) * (fx - target_fx), or divided by target_fx in relative mode.
  /// No robust loss.
  struct FocalPrior {
    int intrinsics = 0;
    double target_fx = 0.0;
    double weight = 0.0;
  };
  std::vector<FocalPrior> focal_priors;
  BAFocalPriorMode focal_prior_mode = BAFocalPriorMode::kPixels;

  /// r = sqrt(weight) * (||C_a - C_b|| - distance) / distance, no robust loss.
  struct CenterDistancePrior {
    int pose_a = 0;
    int pose_b = 0;
    double distance = 0.0;
    double weight = 0.0;
  };
  std::vector<CenterDistancePrior> center_distance_priors;

  /// r = sqrt(lambda) * (x - x_initial) on the listed blocks, no robust loss. Pose blocks use
  /// [qx, qy, qz, qw, Cx, Cy, Cz]; intrinsics blocks use the intrinsics layout above.
  double tikhonov_lambda = 0.0;
  std::vector<int> tikhonov_poses;
  std::vector<int> tikhonov_intrinsics;
};

/// Make every implicit Ceres rule explicit. Fails on structurally invalid input.
bool build_ba_factor_graph(const BAProblem& problem, BAFactorGraph* graph,
                           std::string* error = nullptr);
// Runtime path: read BAInput directly, retaining the same normalization as make_ba_problem.
// Existing graph buffers are reused; the graph is only valid when this returns true.
bool build_ba_factor_graph(const BAInput& input, BAFactorGraph* graph,
                           std::string* error = nullptr);

/// Convert a solved set of intrinsic blocks back to cameras while preserving original metadata
/// and enforcing fixed intrinsic parameters. Available without the CUDA backend.
bool ba_factor_graph_result_cameras(const BAFactorGraph& graph,
                                    const std::vector<BAFactorGraph::IntrinsicsBlock>& solved,
                                    std::vector<camera::Intrinsics>* cameras,
                                    std::string* error = nullptr);

/// Effective pixel-unit weight for a solver whose focal prior is sqrt(weight)*(fx-target_fx).
bool ba_focal_prior_pixel_weight(const BAFactorGraph& graph, const BAFactorGraph::FocalPrior& prior,
                                 double* weight);

/// Inverse of build_ba_factor_graph for graphs global_bundle_analytic can express.
/// Fails (with a reason) for graphs using constraints Ceres replay cannot represent.
bool ba_factor_graph_to_problem(const BAFactorGraph& graph, BAProblem* problem,
                                std::string* error = nullptr);

/// Write one self-contained, versioned BA case:
///   <directory>/problem.isat_ba
///
/// The file is an IDC container (format isat_ba_problem, schema_version 2).
/// Its JSON descriptor contains searchable snapshot metadata and the factor
/// table definitions; typed binary blobs contain variables, factors and the
/// optional reference result. See docs/design/ba-snapshot.md.
///
/// The payload uses named IDC blobs and does not dump C++ object memory, so
/// padding/ABI changes cannot silently corrupt a corpus.
bool write_ba_snapshot(const std::filesystem::path& directory, const BAProblem& problem,
                       const BAResult* reference, const BASnapshotMetadata& metadata);

/// Convenience overload for pipeline call sites that still own BAInput.
bool write_ba_snapshot(const std::filesystem::path& directory, const BAInput& input,
                       const BAResult* reference, const BASnapshotMetadata& metadata);

/// Read a solver-independent snapshot.
bool read_ba_snapshot(const std::filesystem::path& directory, BAProblem* problem,
                      BAResult* reference, BASnapshotMetadata* metadata);

/// Convenience overload for replay call sites that need BAInput.
bool read_ba_snapshot(const std::filesystem::path& directory, BAInput* input, BAResult* reference,
                      BASnapshotMetadata* metadata);

/// Read any supported snapshot version as an explicit factor graph.
bool read_ba_factor_graph(const std::filesystem::path& directory, BAFactorGraph* graph,
                          BAResult* reference, BASnapshotMetadata* metadata);

} // namespace sfm
} // namespace insight
