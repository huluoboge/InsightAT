#include "algorithm/modules/extraction/fisheye_feature_mask.h"

#include "algorithm/modules/camera/camera_utils.h"

#include <algorithm>
#include <cmath>

namespace insight {
namespace modules {
namespace {

int resolved_width(const camera::Intrinsics& K, int image_width) {
  return image_width > 0 ? image_width : K.width;
}

int resolved_height(const camera::Intrinsics& K, int image_height) {
  return image_height > 0 ? image_height : K.height;
}

template <typename T>
void compact_rows(std::vector<T>* data, const std::vector<int>& keep, int stride) {
  if (!data || data->empty() || stride <= 0)
    return;
  std::vector<T> kept;
  kept.reserve(keep.size() * static_cast<size_t>(stride));
  for (int idx : keep) {
    const size_t begin = static_cast<size_t>(idx) * static_cast<size_t>(stride);
    if (begin + static_cast<size_t>(stride) > data->size())
      continue;
    kept.insert(kept.end(), data->begin() + static_cast<std::ptrdiff_t>(begin),
                data->begin() + static_cast<std::ptrdiff_t>(begin + stride));
  }
  *data = std::move(kept);
}

} // namespace

bool camera_uses_fisheye_mask(const camera::Intrinsics& K) { return K.is_fisheye(); }

bool fisheye_mask_is_estimated(const camera::Intrinsics& K) {
  return K.is_fisheye() && !K.has_image_circle();
}

bool fisheye_pixel_kept(const camera::Intrinsics& K, double x, double y, int image_width,
                        int image_height) {
  if (!K.is_fisheye())
    return true;
  if (!std::isfinite(x) || !std::isfinite(y))
    return false;
  const int width = resolved_width(K, image_width);
  const int height = resolved_height(K, image_height);
  if (width > 0 && height > 0 && (x < 0.0 || y < 0.0 || x >= width || y >= height))
    return false;
  if (K.has_image_circle()) {
    const double dx = x - K.image_circle_cx;
    const double dy = y - K.image_circle_cy;
    if (std::hypot(dx, dy) > K.image_circle_radius)
      return false;
  }
  return camera::is_pixel_in_valid_domain(K, Eigen::Vector2d(x, y));
}

void filter_sift_features(std::vector<SiftGPU::SiftKeypoint>* keypoints,
                          std::vector<float>* descriptors,
                          std::vector<unsigned char>* descriptors_uchar,
                          std::vector<uint8_t>* colors, const camera::Intrinsics& K,
                          int image_width, int image_height) {
  if (!keypoints || !camera_uses_fisheye_mask(K))
    return;
  std::vector<int> keep;
  keep.reserve(keypoints->size());
  for (size_t i = 0; i < keypoints->size(); ++i) {
    const auto& kp = (*keypoints)[i];
    if (fisheye_pixel_kept(K, kp.x, kp.y, image_width, image_height))
      keep.push_back(static_cast<int>(i));
  }
  if (keep.size() == keypoints->size())
    return;

  std::vector<SiftGPU::SiftKeypoint> kept_kpts;
  kept_kpts.reserve(keep.size());
  for (int idx : keep)
    kept_kpts.push_back((*keypoints)[static_cast<size_t>(idx)]);
  *keypoints = std::move(kept_kpts);
  compact_rows(descriptors, keep, 128);
  compact_rows(descriptors_uchar, keep, 128);
  compact_rows(colors, keep, 3);
}

void filter_feature_data(algorithm::matching::FeatureData* features, const camera::Intrinsics& K,
                         std::vector<uint16_t>* orig_indices) {
  if (!features)
    return;
  if (orig_indices)
    orig_indices->clear();
  if (!camera_uses_fisheye_mask(K) || features->num_features == 0) {
    if (orig_indices) {
      orig_indices->resize(features->num_features);
      for (size_t i = 0; i < features->num_features; ++i)
        (*orig_indices)[i] = static_cast<uint16_t>(i);
    }
    return;
  }

  std::vector<int> keep;
  keep.reserve(features->num_features);
  for (size_t i = 0; i < features->num_features; ++i) {
    const auto& kp = features->keypoints[i];
    if (fisheye_pixel_kept(K, kp.x(), kp.y(), K.width, K.height))
      keep.push_back(static_cast<int>(i));
  }
  if (orig_indices) {
    orig_indices->reserve(keep.size());
    for (int idx : keep)
      orig_indices->push_back(static_cast<uint16_t>(idx));
  }
  if (keep.size() == features->num_features)
    return;

  algorithm::matching::FeatureData kept(keep.size(), features->descriptor_type);
  const bool has_colors = features->colors.size() == features->num_features * 3;
  if (has_colors)
    kept.colors.resize(keep.size() * 3);
  for (size_t n = 0; n < keep.size(); ++n) {
    const size_t src = static_cast<size_t>(keep[n]);
    kept.keypoints[n] = features->keypoints[src];
    if (features->descriptor_type == algorithm::matching::DescriptorType::kUInt8) {
      std::copy(features->descriptors_uint8.begin() + static_cast<std::ptrdiff_t>(src * 128),
                features->descriptors_uint8.begin() + static_cast<std::ptrdiff_t>(src * 128 + 128),
                kept.descriptors_uint8.begin() + static_cast<std::ptrdiff_t>(n * 128));
    } else {
      std::copy(features->descriptors_float.begin() + static_cast<std::ptrdiff_t>(src * 128),
                features->descriptors_float.begin() + static_cast<std::ptrdiff_t>(src * 128 + 128),
                kept.descriptors_float.begin() + static_cast<std::ptrdiff_t>(n * 128));
    }
    if (has_colors) {
      kept.colors[n * 3 + 0] = features->colors[src * 3 + 0];
      kept.colors[n * 3 + 1] = features->colors[src * 3 + 1];
      kept.colors[n * 3 + 2] = features->colors[src * 3 + 2];
    }
  }
  *features = std::move(kept);
}

void remap_match_indices(algorithm::matching::MatchResult* matches,
                         const std::vector<uint16_t>& left_orig,
                         const std::vector<uint16_t>& right_orig) {
  if (!matches)
    return;
  for (auto& idx : matches->indices) {
    if (!left_orig.empty() && idx.first < left_orig.size())
      idx.first = left_orig[idx.first];
    if (!right_orig.empty() && idx.second < right_orig.size())
      idx.second = right_orig[idx.second];
  }
}

void drop_matches_outside_fisheye_mask(algorithm::matching::MatchResult* matches,
                                       const camera::Intrinsics& left,
                                       const camera::Intrinsics& right) {
  if (!matches)
    return;
  if (!camera_uses_fisheye_mask(left) && !camera_uses_fisheye_mask(right))
    return;

  algorithm::matching::MatchResult kept;
  kept.reserve(matches->num_matches);
  for (size_t i = 0; i < matches->num_matches; ++i) {
    const auto& c = matches->coords_pixel[i];
    if (!fisheye_pixel_kept(left, c.x(), c.y(), left.width, left.height))
      continue;
    if (!fisheye_pixel_kept(right, c.z(), c.w(), right.width, right.height))
      continue;
    kept.indices.push_back(matches->indices[i]);
    kept.coords_pixel.push_back(c);
    if (i < matches->distances.size())
      kept.distances.push_back(matches->distances[i]);
  }
  kept.num_matches = kept.indices.size();
  *matches = std::move(kept);
}

} // namespace modules
} // namespace insight
