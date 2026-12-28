/**
 * @file  bundle_adjustment_analytic.h
 * @brief Analytic-Jacobian BA with quaternion rotation and sigma focal-ratio.
 *
 * Camera model
 * ─────────────
 *  Intrinsics: fx, sigma (fy = sigma * fx), cx, cy,
 *              Brown-Conrady distortion (k1, k2, k3, p1, p2) or OpenCV
 *              fisheye theta-domain distortion (k1, k2, k3, k4).
 *
 *  Tangential distortion follows the Bentley convention (camera_utils.cpp):
 *    tang_x = 2·p2·xu·yu + p1·(r² + 2·xu²)
 *    tang_y = 2·p1·xu·yu + p2·(r² + 2·yu²)
 *
 *  For Brown cameras, the full projection (world → pixel) is:
 *    Xw  = X − C
 *    Xc  = R(q) · Xw          (q = unit quaternion [qx,qy,qz,qw])
 *    xu  = xc / zc ,  yu = yc / zc
 *    r²  = xu² + yu²
 *    dx  = xu·(1+k1·r²+k2·r⁴+k3·r⁶) + tang_x
 *    dy  = yu·(1+k1·r²+k2·r⁴+k3·r⁶) + tang_y
 *    u   = fx · dx + cx
 *    v   = sigma · fx · dy + cy
 *
 *  Fisheye cameras use the OpenCV theta polynomial instead:
 *    theta = atan2(hypot(xc, yc), zc)
 *    theta_d = theta · (1+k1·theta²+k2·theta⁴+k3·theta⁶+k4·theta⁸)
 *    x = xc/zc, y = yc/zc, rho = hypot(x,y)
 *    u = fx · (theta_d/rho) · x + cx
 *    v = fy · (theta_d/rho) · y + cy
 *
 * Parameter blocks per residual
 * ──────────────────────────────
 *  intr[10] = [fx, sigma, cx, cy, k1, k2, k3, p1, p2, k4]
 *  pose[7] = [qx, qy, qz, qw, Cx, Cy, Cz]
 *  pt[3]   = [X, Y, Z]
 *
 * When sigma is fixed to 1, the model degenerates to a single focal length.
 */

#pragma once

#include "../camera/camera_types.h"
#include <Eigen/Core>
#include <ceres/ceres.h>
#include <cstdint>
#include <string>
#include <vector>

namespace insight {
namespace sfm {

// ─── BA types (compact input/result for analytic BA) ────────────────────────

/// Soft prior on distance between two camera centres (BA image indices).
/// Residual = sqrt(weight) · (‖C_a − C_b‖ − d₀) / d₀  (dimensionless). d₀ may be 1.0 for a unit
/// baseline (gauge) when the anchor pose is fixed.
/// With one pose fixed via fix_pose (anchor), this adds a weak constraint on metric scale drift
/// along the baseline; it does not replace a full similarity gauge fix by itself.
struct BACameraDistancePrior {
  int image_index_a = 0; ///< BA image index (same convention as BAObservation.image_index).
  int image_index_b = 0;
  double distance_m = 0.0; ///< Target ‖C_a − C_b‖ (metres or same unit as poses_C).
  double weight = 0.0; ///< If ≤ 0, ignored. Quadratic cost uses weight as σ⁻² scale (see impl).
};

/// Single observation for BA: image index, point index, 2D pixel, optional observation stddev.
/// std_sigma_obs_px is the pixel-domain observation standard deviation used for weighting.
struct BAObservation {
  // Keep this type non-aggregate so adding a field cannot silently reorder positional
  // initializers. Construct with the default constructor and assign fields explicitly.
  BAObservation() = default;

  int image_index = 0;
  int point_index = 0;
  int observation_id = -1; ///< Optional TrackStore observation ID for cache synchronization.
  double u = 0.0;
  double v = 0.0;
  double std_sigma_obs_px = 1.0; ///< Pixel-domain observation stddev consumed by BA weighting.
};

inline double sigma_to_ba_stddev(double sigma_feat) {
  if (sigma_feat < 2.0)
    return 1.0;
  if (sigma_feat < 4.0)
    return 1.2;
  if (sigma_feat < 8.0)
    return 1.4;
  return 1.6;
}

/// Bitmask for per-parameter fix of intrinsics (matches the fixed 10-value layout).
enum FixIntrinsicsMask : uint32_t {
  kFixIntrFx = 1u << 0,
  kFixIntrSigma = 1u << 1,
  kFixIntrCx = 1u << 2,
  kFixIntrCy = 1u << 3,
  kFixIntrK1 = 1u << 4,
  kFixIntrK2 = 1u << 5,
  kFixIntrK3 = 1u << 6,
  kFixIntrP1 = 1u << 7,
  kFixIntrP2 = 1u << 8,
  kFixIntrK4 = 1u << 9,
  kFixIntrAll = (1u << 10) - 1u
};

/// Definition of the focal-length prior. Pixel units are the original default.
enum class BAFocalPriorMode : uint8_t {
  kPixels = 0,   ///< sqrt(weight) * (fx - fx0)
  kRelative = 1, ///< sqrt(weight) * (fx - fx0) / fx0
};

/// Acceptance and error reporting after bundle adjustment.
enum class BAResultMode : uint8_t {
  kAuto = 0,        ///< Legacy for Brown-only input; camera-aware for fisheye or panorama.
  kLegacy = 1,      ///< Accept usable solver results and return the robust solver-cost RMSE.
  kCameraAware = 2, ///< Check every projection and return the raw pixel-domain RMSE.
};

enum class BAControlType : int {
  kFull = 0,        ///< Constrain X, Y and Z.
  kHorizontal = 1,  ///< Constrain X and Y only.
  kVertical = 2,    ///< Constrain Z only.
  kCheck = 3        ///< Not used in the solve; residuals reported by the caller.
};

/// Soft 3D constraint from a surveyed control point onto an existing BA point.
struct BAControlConstraint {
  int point_index = -1;
  BAControlType type = BAControlType::kFull;
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero(); ///< If near zero, default_sigma is used.
  double default_sigma = 1.0;
};

/// BA input: N images (poses), M points, multi-camera intrinsics. Compact layout.
/// Gauge: set fix_pose[i]=true on exactly one (or more for local BA constants) camera(s).
/// Optional camera_distance_priors (see BACameraDistancePrior) can stabilise scale with a fixed
/// anchor. image_camera_index[i] = camera index for image i.
struct BAInput {
  std::vector<Eigen::Matrix3d> poses_R;
  std::vector<Eigen::Vector3d> poses_C; ///< Camera centres in world coords (C = -Rᵀ·t)
  std::vector<Eigen::Vector3d> points3d;
  std::vector<BAObservation> observations;

  std::vector<int> image_camera_index;
  std::vector<camera::Intrinsics> cameras;
  bool optimize_intrinsics = false;

  std::vector<bool> fix_pose;
  std::vector<uint32_t> fix_intrinsics_flags;
  std::vector<bool> fix_point;
  double focal_prior_weight = 0.0; ///< If > 0, adds a prior on fx: residual = sqrt(w)·(fx−fx₀) px
                                   ///< per camera (not normalized by fx₀).
  BAFocalPriorMode focal_prior_mode = BAFocalPriorMode::kPixels;
  BAResultMode result_mode = BAResultMode::kAuto;

  /// Optional final-refinement priors anchored to these cameras. Empty disables them.
  std::vector<camera::Intrinsics> intrinsics_prior;

  /// Optional: soft priors ‖C_a−C_b‖ = distance_m (see BACameraDistancePrior). Empty = none.
  std::vector<BACameraDistancePrior> camera_distance_priors;

  /// Optional surveyed control-point constraints. Check-type entries are ignored by the solver.
  std::vector<BAControlConstraint> control_constraints;

  // ── Optional Ceres solver overrides (0 / 0.0 = use built-in defaults) ──────
  double huber_loss_delta =
      4.0; ///< Huber loss δ (px). Applied to all residual blocks via ceres::HuberLoss(δ).
  int solver_max_num_iterations =
      0; ///< Override max_num_iterations; 0 = use the parameter passed to global_bundle_analytic.
  double solver_gradient_tolerance = 0.0;  ///< Ceres gradient_tolerance.  0 = Ceres default.
  double solver_function_tolerance = 0.0;  ///< Ceres function_tolerance.  0 = Ceres default.
  double solver_parameter_tolerance = 0.0; ///< Ceres parameter_tolerance. 0 = Ceres default.
  int solver_dense_schur_max_variable_cams =
      0;               ///< DENSE↔SPARSE Schur threshold. 0 = built-in default (30).
  int num_threads = 0; ///< Ceres num_threads. 0 = auto-select based on hardware_concurrency.
  /// Tikhonov regularization lambda. 0 = disabled (default, backward-compatible).
  /// When > 0, adds L2 penalty residuals sqrt(lambda)*(x-x0) for each non-fixed pose and
  /// intrinsics parameter block, ensuring Hessian positive-definiteness for CHOLMOD.
  /// Passed from BASolverOverrides::tikhonov_lambda via run_global_ba.
  double tikhonov_lambda = 0.0;

  /// Per distinct camera: total observation count from the **full scene graph**, not the BA
  /// subset. Index matches cameras[]. When provided, this is used to decide whether to apply
  /// relaxed distortion bounds (see relax_intrinsics_obs_threshold).
  /// If empty and threshold > 0, the count is computed from input.observations — which may
  /// vary between BA calls when using subsets, causing strategy oscillation. Prefer setting
  /// this explicitly from the caller.
  std::vector<int> camera_total_obs;

  /// When camera_total_obs[c] >= this threshold and threshold > 0, wider distortion bounds
  /// are applied for camera c (k1 ±0.8, k2 ±0.5, k3 ±0.3) instead of the default tight
  /// bounds (k1 ±0.3, k2 ±0.25, k3 ±0.2). 0 = always use tight bounds (default=50000).
  int relax_intrinsics_obs_threshold = 50000;
};

struct BAResult {
  bool success = false;
  std::string backend;
  std::vector<Eigen::Matrix3d> poses_R;
  std::vector<Eigen::Vector3d> poses_C;
  std::vector<Eigen::Vector3d> points3d;
  std::vector<camera::Intrinsics> cameras;
  /// Indices into BAInput::observations whose solved pixel projection was
  /// outside the valid camera domain.  They are reported even on failure so a
  /// caller can remove the offending TrackStore observations and retry without
  /// accepting the rolled-back solution.
  std::vector<int> invalid_observation_indices;
  /// Indices into the original observations excluded from a successful retry.
  std::vector<int> excluded_observation_indices;
  /// Legacy mode: robust solver-cost RMSE. Camera-aware mode: unweighted RMSE in the original
  /// image-pixel domain, excluding priors and robust loss.
  double rmse_px = 0.0;
  /// Number of scalar residuals used for rmse_px.
  int num_residuals = 0;
};

// ─── Analytic cost and solver ───────────────────────────────────────────────

inline constexpr int kAnalyticIntrCount = camera::kCameraParameterCount;

enum AnalyticIntrIdx : int {
  kFx = 0,
  kSigma = 1,
  kCx = 2,
  kCy = 3,
  kK1 = 4,
  kK2 = 5,
  kK3 = 6,
  kP1 = 7,
  kP2 = 8,
  kK4 = 9,
};

/// Fix every intrinsic of a user-supplied or imported calibration unless refinement is allowed.
inline uint32_t explicit_intrinsics_fix_mask(const camera::Intrinsics& K) {
  // A user-supplied or imported calibration is authoritative unless the caller
  // explicitly opted into refinement.  `--from-k` writes imported initials, so
  // the freeze cannot be limited to source=user.  This guard is intentionally
  // inside BA rather than relying on every pipeline caller to construct the
  // same fix mask.
  const bool explicit_initials = K.source == camera::IntrinsicsSource::kUser ||
                                 K.source == camera::IntrinsicsSource::kImported;
  if (explicit_initials && !K.allow_refinement)
    return static_cast<uint32_t>(FixIntrinsicsMask::kFixIntrAll);
  return 0u;
}

inline bool ba_uses_camera_aware_result(BAResultMode mode,
                                        const std::vector<camera::Intrinsics>& cameras) {
  if (mode != BAResultMode::kAuto)
    return mode == BAResultMode::kCameraAware;
  for (const auto& K : cameras)
    if (K.is_fisheye() || K.is_equirectangular())
      return true;
  return false;
}

/// Whether an observation of this input can be projected with the given camera state.
bool ba_observation_projectable(const BAInput& input, int observation_index);

/// Validate a solved result and set its raw pixel-domain RMSE.
bool apply_camera_aware_ba_result(const BAInput& input, BAResult* result);

/// Whether global_bundle_analytic divides reprojection residuals by
/// BAObservation::std_sigma_obs_px. BA snapshots record the noise actually applied, so they read
/// this flag too.
inline constexpr bool kAnalyticWeightsObservationsBySigma = false;

/// Box bounds global_bundle_analytic applies to a camera whose intrinsics are not fully fixed,
/// in the analytic layout [fx, sigma, cx, cy, k1, k2, k3, p1, p2, k4]. Unbounded entries are ±inf.
/// `relaxed` selects the wide distortion bounds (see relax_intrinsics_obs_threshold).
void analytic_intrinsics_bounds(bool relaxed, double* lower, double* upper);

/**
 * Analytic reprojection cost: 2 residuals, parameter blocks intr(9) / pose(7) / pt(3).
 *
 * All Jacobians (intrinsics, pose, point) are hand-derived from the projection chain.
 * The rotation matrix is computed with the q²-form so that the Sola quaternion
 * Jacobian is consistent with the forward pass even for non-unit perturbations.
 */
class ReprojectionCostAnalytic : public ceres::SizedCostFunction<2, kAnalyticIntrCount, 7, 3> {
public:
  ReprojectionCostAnalytic(double u_obs, double v_obs,
                           camera::CameraModelType model = camera::CameraModelType::kBrownConrady,
                           int width = 0, int height = 0, double theta_max = 0.0)
      : u_obs_(u_obs), v_obs_(v_obs), model_(model), width_(width), height_(height),
        theta_max_(theta_max) {}

  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override;

private:
  double u_obs_;
  double v_obs_;
  camera::CameraModelType model_;
  int width_;
  int height_;
  double theta_max_;
};

/**
 * Same as ReprojectionCostAnalytic but residuals and Jacobians are scaled by 1/std_sigma_obs_px.
 * std_sigma_obs_px must be > 0 and represents pixel-domain observation noise.
 */
class ReprojectionCostAnalyticWeighted
    : public ceres::SizedCostFunction<2, kAnalyticIntrCount, 7, 3> {
public:
  ReprojectionCostAnalyticWeighted(
      double u_obs, double v_obs, double std_sigma_obs_px,
      camera::CameraModelType model = camera::CameraModelType::kBrownConrady, int width = 0,
      int height = 0, double theta_max = 0.0)
      : u_obs_(u_obs), v_obs_(v_obs),
        weight_(std_sigma_obs_px > 1e-12 ? 1.0 / std_sigma_obs_px : 1.0), model_(model),
        width_(width), height_(height), theta_max_(theta_max) {}

  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override;

private:
  double u_obs_;
  double v_obs_;
  double weight_;
  camera::CameraModelType model_;
  int width_;
  int height_;
  double theta_max_;
};

/**
 * BA with analytic Jacobians and quaternion rotation parameterization.
 *
 * Multi-camera path only: requires image_camera_index + cameras to be set.
 *
 * Intrinsics mapping:
 *   camera::Intrinsics{fx, fy, …} → intr[kFx] = fx, intr[kSigma] = fy/fx.
 *   After BA: result.cameras[c].fx = optimised fx, .fy = sigma * fx.
 *   The model is selected per camera; inactive entries remain fixed in the
 *   same continuous block (Brown fixes k4, fisheye fixes p1/p2).
 *
 * Per-parameter fix: use input.fix_intrinsics_flags[c] (FixIntrinsicsMask bitmask).
 * Bit set = that parameter fixed. Empty fix_intrinsics_flags = optimise all when
 * optimize_intrinsics.
 *
 * @param input          BA inputs (poses, points, observations, cameras, fix_*).
 * @param result         Output: optimised poses, points, cameras, RMSE.
 * @param max_iterations Ceres solver iteration limit.
 * @return true if Ceres reports a usable solution.
 */
bool global_bundle_analytic(const BAInput& input, BAResult* result, int max_iterations = 500);

/// Explicit Ceres implementation for reference comparisons and deterministic replay.
bool global_bundle_ceres(const BAInput& input, BAResult* result, int max_iterations = 500);

// ─── Tikhonov regularization cost functions (exposed for unit testing) ───────

/**
 * Diagonal L2 regularization for a 7-DOF pose block.
 *
 *   residual[i] = sqrt(lambda) * (pose[i] - pose0[i]),  i = 0..6
 *
 * Jacobian: 7×7 diagonal matrix with sqrt(lambda) on the diagonal.
 * Ensures the Hessian diagonal is positive-definite for CHOLMOD when the scene
 * geometry is near-degenerate (collinear cameras, planar scenes, small baseline).
 */
class TikhonovPoseCost : public ceres::SizedCostFunction<7, 7> {
public:
  TikhonovPoseCost(const double* pose_snapshot, double lambda);
  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override;

private:
  double pose0_[7];
  double sqrt_lambda_;
};

/**
 * Diagonal L2 regularization for a kAnalyticIntrCount-DOF intrinsics block.
 *
 *   residual[i] = sqrt(lambda) * (intr[i] - intr0[i]),  i = 0..9
 *
 * Jacobian: 10×10 diagonal matrix with sqrt(lambda) on the diagonal.
 */
class TikhonovIntrCost : public ceres::SizedCostFunction<kAnalyticIntrCount, kAnalyticIntrCount> {
public:
  TikhonovIntrCost(const double* intr_snapshot, double lambda);
  bool Evaluate(double const* const* params, double* residuals, double** jacobians) const override;

private:
  double intr0_[kAnalyticIntrCount];
  double sqrt_lambda_;
};

} // namespace sfm
} // namespace insight
