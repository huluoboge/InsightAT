#pragma once

#include "algorithm/modules/camera/camera_types.h"

#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace insight {
namespace tools {

using StrategyJson = nlohmann::json;

struct PipelineImageGroup {
  std::string relative; ///< Relative directory, "." for the input root.
  std::filesystem::path path;
  std::vector<std::filesystem::path> images;
};

/// Throw std::invalid_argument with a field path when a configuration is invalid.
StrategyJson read_json_strict(const std::filesystem::path& path);
StrategyJson read_json_optional(const std::filesystem::path& path);
void write_json_atomic(const std::filesystem::path& path, const StrategyJson& value);
std::string json_sha256(const StrategyJson& value);

std::string normalize_relative_directory(const std::string& value, const std::string& field);
bool image_dimensions(const std::filesystem::path& path, int* width, int* height);
std::vector<PipelineImageGroup> scan_pipeline_images(const std::filesystem::path& root,
                                                     const std::string& extensions);

/// Validate and normalize a versioned camera document. Distortion remains in OpenCV order.
StrategyJson validate_camera_document(const StrategyJson& document);
camera::Intrinsics camera_from_public_json(const StrategyJson& camera);
StrategyJson camera_to_public_json(const camera::Intrinsics& camera);
camera::Intrinsics camera_from_project_json(const StrategyJson& camera);
StrategyJson camera_to_project_json(const camera::Intrinsics& camera);

/// Map each input directory to a camera index. Throws if a group is missing or duplicated.
std::map<std::string, int> map_camera_groups(const StrategyJson& document,
                                             const std::vector<PipelineImageGroup>& groups);
StrategyJson validate_camera_for_input(const StrategyJson& document,
                                       const std::filesystem::path& input,
                                       const std::string& extensions);
/// Apply a camera document to an existing images_all.json object.
StrategyJson apply_camera_to_project(const StrategyJson& project, const StrategyJson& document,
                                     const std::filesystem::path& input,
                                     const std::string& extensions);
std::vector<std::string> camera_project_arguments(const StrategyJson& camera);

StrategyJson camera_schema();
StrategyJson pipeline_capabilities();
bool camera_model_supports(const std::string& model, const std::string& capability);
void check_strategy_cameras(const std::string& strategy,
                            const std::vector<camera::Intrinsics>& cameras, bool postprocess);

bool cuda_runtime_available(std::string* reason);

struct PipelineStrategy {
  bool managed = false; ///< New strategy, camera file, refinement switch, or saved configuration.
  std::string strategy = "default";
  std::string geometry_backend; ///< bearing-cuda, cpu, legacy-cuda, or legacy default routing.
  std::string requested_geometry_backend = "auto";
  std::string backend_reason;
  std::string reregistration = "off";
  std::string high_precision = "off";
  bool fix_intrinsics = false;
  bool any_refinement = false;
  StrategyJson camera_document;          ///< Effective public camera document, or null.
  StrategyJson original_camera_document; ///< Public camera document before overrides, or null.
  std::string camera_source;
  std::map<std::string, std::string> sources;

  bool calibrated() const { return strategy == "calibrated"; }
  bool postprocess() const { return reregistration != "off" || high_precision != "off"; }
  StrategyJson describe() const;
  std::vector<std::string> track_arguments() const;
  std::vector<std::string> reconstruction_arguments(bool seed_evaluation) const;
  std::vector<std::string> refinement_arguments() const;
};

/// Set both postprocessing stages from --refine.
void apply_refine_mode(const std::string& mode, std::string* reregistration,
                       std::string* high_precision);

/// Fingerprints of effective project cameras and the ordered image-to-camera mapping.
StrategyJson project_camera_fingerprints(const std::filesystem::path& project_path,
                                         const StrategyJson& pending_project);
StrategyJson project_camera_fingerprints(const StrategyJson& project);

/// Persistent record of stages invalidated by rerunning an upstream stage.
std::set<std::string> stale_pipeline_steps(const std::filesystem::path& work);
void write_stale_pipeline_steps(const std::filesystem::path& work,
                                const std::set<std::string>& stale);
bool reconstruction_is_stale(const std::set<std::string>& stale);

std::optional<int> read_colmap_point_count(const std::filesystem::path& sfm_out);

std::filesystem::path reconstruction_directory(const std::filesystem::path& work);
StrategyJson postprocessing_summary(const StrategyJson& report);
StrategyJson build_pipeline_result(const std::filesystem::path& work,
                                   const std::filesystem::path& sfm_out, const StrategyJson& config,
                                   const std::string& run_id, const std::string& status,
                                   const std::string& code, const std::string& error,
                                   const StrategyJson& warnings);

} // namespace tools
} // namespace insight
