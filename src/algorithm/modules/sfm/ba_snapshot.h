#pragma once

#include "bundle_adjustment_analytic.h"

#include <filesystem>
#include <map>
#include <string>

namespace insight {
namespace sfm {

/// Metadata attached to one BA invocation. The numeric BA state lives in the
/// binary payload; these fields make a corpus searchable without loading it.
struct BASnapshotMetadata {
  std::string snapshot_id;
  std::string problem_kind; ///< global, local, two_view, fixed_pose_points, alternating
  std::string pipeline_stage;
  int sfm_iteration = -1;
  int registered_images = -1;
  int ba_call = -1;
  int outlier_round = -1;
  bool reference_is_ceres = false;
  std::map<std::string, std::string> tags;
};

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
  double huber_loss_delta = 4.0;
  double tikhonov_lambda = 0.0;
  int relax_intrinsics_obs_threshold = 50000;
};

/// Convert the in-memory solver input to/from the serialized problem model.
/// The conversion intentionally drops solver execution options and backend
/// selection.
BAProblem make_ba_problem(const BAInput& input);
void apply_ba_problem(const BAProblem& problem, BAInput* input);

/// Write one self-contained, versioned BA case:
///   <directory>/problem.isat_ba
///
/// The file is an IDC container. Its JSON descriptor contains searchable
/// snapshot metadata and scalar problem/result fields; typed binary blobs
/// contain the state arrays and optional reference result.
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

} // namespace sfm
} // namespace insight
