/**
 * @file  project_loader.h
 * @brief Load project JSON (images + cameras) for index-only incremental SfM.
 *
 * Single JSON format (isat_project export): images[] with camera_index, cameras[].
 * Output: cameras and image_to_camera_index for intrinsics access as
 *   cameras[image_to_camera_index[image_index]]. No IdMapping.
 */

#pragma once

#include "algorithm/modules/camera/camera_types.h"
#include <fstream>
#include <glog/logging.h>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace insight {
namespace tools {

/**
 * Project data for incremental SfM: cameras and per-image camera index.
 * image_index = array position (0..n_images-1); intrinsics = cameras[image_to_camera_index[i]].
 */
struct ProjectData {
  std::vector<camera::Intrinsics> cameras;
  std::vector<int> image_to_camera_index;
  std::vector<std::string> image_paths;

  int num_images() const { return static_cast<int>(image_to_camera_index.size()); }
  int num_cameras() const { return static_cast<int>(cameras.size()); }
};

/**
 * Load project from a single JSON (images + cameras).
 * Expected format: { "images": [ { "camera_index": 0, "path": "..." }, ... ],
 *                    "cameras": [ { "camera_model": "brown",
 *                                   "fx", "fy", "cx", "cy", "width", "height",
 *                                   "k1", "k2", "k3", "k4", "p1", "p2",
 *                                   "fov_deg", "theta_max",
 *                                   "image_circle_cx", "image_circle_cy",
 *                                   "image_circle_radius", ... }, ... ] }
 * width/height come from isat_project extract (camera model resolution).
 * @return true if loaded successfully and at least one image; false on error.
 */
inline bool load_project_data(const std::string& path, ProjectData* out) {
  if (!out || path.empty())
    return false;
  out->cameras.clear();
  out->image_to_camera_index.clear();
  out->image_paths.clear();

  std::ifstream f(path);
  if (!f.is_open()) {
    LOG(ERROR) << "project_loader: cannot open " << path;
    return false;
  }
  nlohmann::json j;
  try {
    f >> j;
  } catch (const std::exception& e) {
    LOG(ERROR) << "project_loader: failed to parse JSON: " << e.what();
    return false;
  }
  if (!j.contains("images") || !j["images"].is_array()) {
    LOG(ERROR) << "project_loader: missing or invalid 'images' array";
    return false;
  }
  if (!j.contains("cameras") || !j["cameras"].is_array()) {
    LOG(ERROR) << "project_loader: missing or invalid 'cameras' array";
    return false;
  }

  const auto& cameras_arr = j["cameras"];
  for (const auto& cam : cameras_arr) {
    camera::Intrinsics K;
    const std::string model_name = cam.value("camera_model", "brown");
    if (!camera::camera_model_from_string(model_name, &K.model)) {
      LOG(ERROR) << "project_loader: unsupported camera_model '" << model_name << "'";
      return false;
    }
    const std::string source_name = cam.value("parameter_source", "default");
    if (!camera::intrinsics_source_from_string(source_name, &K.source)) {
      LOG(ERROR) << "project_loader: unsupported parameter_source '" << source_name << "'";
      return false;
    }
    K.fx = cam.value("fx", 0.0);
    K.fy = cam.value("fy", 0.0);
    K.cx = cam.value("cx", 0.0);
    K.cy = cam.value("cy", 0.0);
    K.k1 = cam.value("k1", 0.0);
    K.k2 = cam.value("k2", 0.0);
    K.k3 = cam.value("k3", 0.0);
    K.k4 = cam.value("k4", 0.0);
    K.p1 = cam.value("p1", 0.0);
    K.p2 = cam.value("p2", 0.0);
    K.allow_refinement = cam.value("allow_refinement", false);
    K.width = cam.value("width", 0);
    K.height = cam.value("height", 0);
    K.theta_max = cam.value("theta_max", 0.0);
    K.fov_deg = cam.value("fov_deg", 0.0);
    K.image_circle_cx = cam.value("image_circle_cx", 0.0);
    K.image_circle_cy = cam.value("image_circle_cy", 0.0);
    K.image_circle_radius = cam.value("image_circle_radius", 0.0);
    if (K.is_equirectangular()) {
      if (!K.is_valid()) {
        LOG(ERROR) << "project_loader: equirectangular camera requires valid "
                      "width/height and no distortion";
        return false;
      }
      // Angular pixel scales are kept in the common intrinsics block for
      // reporting and threshold conversion. Projection uses width/height.
      constexpr double pi = 3.14159265358979323846;
      K.fx = static_cast<double>(K.width) / (2.0 * pi);
      K.fy = static_cast<double>(K.height) / pi;
      K.cx = 0.5 * K.width;
      K.cy = 0.5 * K.height;
      K.allow_refinement = false;
    }
    out->cameras.push_back(K);
  }

  const size_t n_images = j["images"].size();
  out->image_to_camera_index.reserve(n_images);
  out->image_paths.reserve(n_images);
  for (size_t i = 0; i < n_images; ++i) {
    const auto& img = j["images"][i];
    int cidx = img.value("camera_index", 0);
    if (cidx < 0 || static_cast<size_t>(cidx) >= out->cameras.size())
      cidx = 0;
    out->image_to_camera_index.push_back(cidx);
    out->image_paths.push_back(img.value("path", std::string()));
  }
  LOG(INFO) << "project_loader: " << out->num_images() << " images, " << out->num_cameras()
            << " cameras from " << path;
  return !out->image_to_camera_index.empty();
}

} // namespace tools
} // namespace insight
