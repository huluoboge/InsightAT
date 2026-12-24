#pragma once

#include "algorithm/modules/extraction/fisheye_feature_mask.h"
#include "project_loader.h"

#include <glog/logging.h>
#include <string>
#include <vector>

namespace insight {
namespace tools {

inline const camera::Intrinsics* camera_for_image(const ProjectData& project, int image_index) {
  if (image_index < 0 || image_index >= project.num_images())
    return nullptr;
  const int cidx = project.image_to_camera_index[static_cast<size_t>(image_index)];
  if (cidx < 0 || cidx >= project.num_cameras())
    return nullptr;
  return &project.cameras[static_cast<size_t>(cidx)];
}

inline bool load_mask_project(const std::string& image_list, ProjectData* project) {
  if (image_list.empty())
    return false;
  if (!load_project_data(image_list, project)) {
    LOG(ERROR) << "Failed to load camera mask list: " << image_list;
    return false;
  }
  bool logged_estimated = false;
  for (const auto& K : project->cameras) {
    if (modules::fisheye_mask_is_estimated(K) && !logged_estimated) {
      LOG(WARNING) << "Fisheye imaging circle is unset; using estimated valid domain "
                      "(image bounds and successful unprojection)";
      logged_estimated = true;
    }
  }
  return true;
}

inline void mask_loaded_features(algorithm::matching::FeatureData* features, int image_index,
                                 const ProjectData* project, std::vector<uint16_t>* orig_indices) {
  if (!features || !project)
    return;
  const camera::Intrinsics* K = camera_for_image(*project, image_index);
  if (!K)
    return;
  modules::filter_feature_data(features, *K, orig_indices);
}

inline void finish_masked_matches(algorithm::matching::MatchResult* matches, int image1, int image2,
                                  const ProjectData* project,
                                  const std::vector<uint16_t>& left_orig,
                                  const std::vector<uint16_t>& right_orig,
                                  std::vector<float>* scales = nullptr) {
  if (!matches || !project)
    return;
  modules::remap_match_indices(matches, left_orig, right_orig);
  const camera::Intrinsics* left = camera_for_image(*project, image1);
  const camera::Intrinsics* right = camera_for_image(*project, image2);
  if (!left || !right)
    return;

  algorithm::matching::MatchResult kept;
  kept.reserve(matches->num_matches);
  std::vector<float> kept_scales;
  const bool has_scales = scales && scales->size() == matches->num_matches * 2;
  for (size_t i = 0; i < matches->num_matches; ++i) {
    const auto& c = matches->coords_pixel[i];
    if (!modules::fisheye_pixel_kept(*left, c.x(), c.y(), left->width, left->height))
      continue;
    if (!modules::fisheye_pixel_kept(*right, c.z(), c.w(), right->width, right->height))
      continue;
    kept.indices.push_back(matches->indices[i]);
    kept.coords_pixel.push_back(c);
    if (i < matches->distances.size())
      kept.distances.push_back(matches->distances[i]);
    if (has_scales) {
      kept_scales.push_back((*scales)[i * 2]);
      kept_scales.push_back((*scales)[i * 2 + 1]);
    }
  }
  kept.num_matches = kept.indices.size();
  *matches = std::move(kept);
  if (has_scales)
    *scales = std::move(kept_scales);
}

} // namespace tools
} // namespace insight
