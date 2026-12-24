/**
 * @file colmap_camera_model.h
 * @brief COLMAP camera model IDs, parameter packing, and cameras.bin I/O.
 */

#pragma once

#include "algorithm/modules/camera/camera_types.h"

#include <cstdint>
#include <string>
#include <vector>

namespace insight {
namespace algorithm {

constexpr int32_t kColmapOpenCV = 4;
constexpr int32_t kColmapOpenCVFisheye = 5;
constexpr int32_t kColmapFullOpenCV = 6;
constexpr int32_t kColmapEquirectangular = 17;

struct ColmapCameraRecord {
  uint32_t camera_id = 0;
  int32_t model_id = kColmapOpenCV;
  uint64_t width = 0;
  uint64_t height = 0;
  std::vector<double> params;
};

struct ColmapCameraExport {
  uint32_t camera_id = 0;
  camera::Intrinsics K;
};

int32_t colmap_camera_model_id(const camera::Intrinsics& K);
const char* colmap_camera_model_name(const camera::Intrinsics& K);
std::vector<double> colmap_camera_params(const camera::Intrinsics& K);

bool write_colmap_cameras_txt(const std::string& path,
                              const std::vector<ColmapCameraExport>& cameras);
bool write_colmap_cameras_bin(const std::string& path,
                              const std::vector<ColmapCameraExport>& cameras);
bool read_colmap_cameras_bin(const std::string& path, std::vector<ColmapCameraRecord>* cameras);

/// Bundler cannot represent fisheye or equirectangular cameras.
bool bundler_supports_cameras(const std::vector<camera::Intrinsics>& cameras, std::string* reason);

} // namespace algorithm
} // namespace insight
