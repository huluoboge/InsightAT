/**
 * @file  fisheye_feature_mask.h
 * @brief Keep fisheye SIFT features inside the imaging circle and invertible domain.
 */

#pragma once

#include "algorithm/modules/camera/camera_types.h"
#include "algorithm/modules/matching/match_types.h"

#include "SiftGPU/SiftGPU.h"

#include <cstdint>
#include <vector>

namespace insight {
namespace modules {

/// Brown and equirectangular cameras skip the fisheye mask.
bool camera_uses_fisheye_mask(const camera::Intrinsics& K);

/// True when the fisheye mask is estimated from image bounds and unprojection
/// because the user did not supply an imaging circle.
bool fisheye_mask_is_estimated(const camera::Intrinsics& K);

/// Pixel is inside image bounds, optional imaging circle, and inverse-maps.
bool fisheye_pixel_kept(const camera::Intrinsics& K, double x, double y, int image_width,
                        int image_height);

/// Compact SIFT arrays in place.  Descriptor layout is N * 128.
void filter_sift_features(std::vector<SiftGPU::SiftKeypoint>* keypoints,
                          std::vector<float>* descriptors,
                          std::vector<unsigned char>* descriptors_uchar,
                          std::vector<uint8_t>* colors, const camera::Intrinsics& K,
                          int image_width, int image_height);

/// Compact FeatureData.  If orig_indices is set, it maps kept rows to original indices.
void filter_feature_data(algorithm::matching::FeatureData* features, const camera::Intrinsics& K,
                         std::vector<uint16_t>* orig_indices);

/// Restore match indices to the original feature numbering after compaction.
void remap_match_indices(algorithm::matching::MatchResult* matches,
                         const std::vector<uint16_t>& left_orig,
                         const std::vector<uint16_t>& right_orig);

/// Drop matches whose pixel endpoints fall outside the fisheye mask.
void drop_matches_outside_fisheye_mask(algorithm::matching::MatchResult* matches,
                                       const camera::Intrinsics& left,
                                       const camera::Intrinsics& right);

} // namespace modules
} // namespace insight
