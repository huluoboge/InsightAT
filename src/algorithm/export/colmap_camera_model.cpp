#include "algorithm/export/colmap_camera_model.h"

#include <cmath>
#include <fstream>
#include <glog/logging.h>
#include <iomanip>

namespace insight {
namespace algorithm {
namespace {

template <typename T> bool write_pod(std::ofstream* file, const T& value) {
  file->write(reinterpret_cast<const char*>(&value), sizeof(T));
  return static_cast<bool>(*file);
}

template <typename T> bool read_pod(std::ifstream* file, T* value) {
  file->read(reinterpret_cast<char*>(value), sizeof(T));
  return static_cast<bool>(*file);
}

int32_t param_count_for_model(int32_t model_id) {
  switch (model_id) {
  case kColmapOpenCV:
  case kColmapOpenCVFisheye:
    return 8;
  case kColmapFullOpenCV:
    return 12;
  case kColmapEquirectangular:
    return 2;
  default:
    return -1;
  }
}

} // namespace

int32_t colmap_camera_model_id(const camera::Intrinsics& K) {
  if (K.is_equirectangular())
    return kColmapEquirectangular;
  if (K.is_fisheye())
    return kColmapOpenCVFisheye;
  return std::abs(K.k3) > 1e-12 ? kColmapFullOpenCV : kColmapOpenCV;
}

const char* colmap_camera_model_name(const camera::Intrinsics& K) {
  switch (colmap_camera_model_id(K)) {
  case kColmapEquirectangular:
    return "EQUIRECTANGULAR";
  case kColmapOpenCVFisheye:
    return "OPENCV_FISHEYE";
  case kColmapFullOpenCV:
    return "FULL_OPENCV";
  default:
    return "OPENCV";
  }
}

std::vector<double> colmap_camera_params(const camera::Intrinsics& K) {
  if (K.is_equirectangular())
    return {static_cast<double>(K.width), static_cast<double>(K.height)};
  if (K.is_fisheye())
    return {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.k3, K.k4};
  // OpenCV tangential order differs from internal ContextCapture: OpenCV p1 = K.p2, p2 = K.p1.
  std::vector<double> params = {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p2, K.p1};
  if (std::abs(K.k3) > 1e-12) {
    params.push_back(K.k3);
    params.push_back(0.0);
    params.push_back(0.0);
    params.push_back(0.0);
  }
  return params;
}

bool write_colmap_cameras_txt(const std::string& path,
                              const std::vector<ColmapCameraExport>& cameras) {
  std::ofstream file(path);
  if (!file.is_open()) {
    LOG(ERROR) << "Cannot write " << path;
    return false;
  }
  file << "# Camera list with one line of data per camera:\n"
       << "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n"
       << "# Number of cameras: " << cameras.size() << "\n";
  file << std::fixed << std::setprecision(6);
  for (const auto& camera : cameras) {
    file << camera.camera_id << " " << colmap_camera_model_name(camera.K) << " " << camera.K.width
         << " " << camera.K.height;
    if (camera.K.is_equirectangular()) {
      file << " " << camera.K.width << " " << camera.K.height << "\n";
      continue;
    }
    for (double param : colmap_camera_params(camera.K))
      file << " " << param;
    file << "\n";
  }
  return static_cast<bool>(file);
}

bool write_colmap_cameras_bin(const std::string& path,
                              const std::vector<ColmapCameraExport>& cameras) {
  std::ofstream file(path, std::ios::binary);
  if (!file.is_open()) {
    LOG(ERROR) << "Cannot write " << path;
    return false;
  }
  const uint64_t count = static_cast<uint64_t>(cameras.size());
  if (!write_pod(&file, count))
    return false;
  for (const auto& camera : cameras) {
    const int32_t model_id = colmap_camera_model_id(camera.K);
    const uint64_t width = static_cast<uint64_t>(camera.K.width);
    const uint64_t height = static_cast<uint64_t>(camera.K.height);
    if (!write_pod(&file, camera.camera_id) || !write_pod(&file, model_id) ||
        !write_pod(&file, width) || !write_pod(&file, height))
      return false;
    for (double param : colmap_camera_params(camera.K)) {
      if (!write_pod(&file, param))
        return false;
    }
  }
  return true;
}

bool read_colmap_cameras_bin(const std::string& path, std::vector<ColmapCameraRecord>* cameras) {
  if (!cameras)
    return false;
  cameras->clear();
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    LOG(ERROR) << "Cannot read " << path;
    return false;
  }
  uint64_t count = 0;
  if (!read_pod(&file, &count))
    return false;
  cameras->reserve(static_cast<size_t>(count));
  for (uint64_t i = 0; i < count; ++i) {
    ColmapCameraRecord record;
    if (!read_pod(&file, &record.camera_id) || !read_pod(&file, &record.model_id) ||
        !read_pod(&file, &record.width) || !read_pod(&file, &record.height))
      return false;
    const int32_t n_params = param_count_for_model(record.model_id);
    if (n_params < 0)
      return false;
    record.params.resize(static_cast<size_t>(n_params));
    for (double& param : record.params) {
      if (!read_pod(&file, &param))
        return false;
    }
    cameras->push_back(std::move(record));
  }
  return true;
}

bool bundler_supports_cameras(const std::vector<camera::Intrinsics>& cameras, std::string* reason) {
  for (const auto& K : cameras) {
    if (K.is_fisheye()) {
      if (reason)
        *reason = "Bundler export skipped: Bundler cameras cannot represent OpenCV fisheye";
      return false;
    }
    if (K.is_equirectangular()) {
      if (reason)
        *reason = "Bundler export skipped: Bundler cameras cannot represent a full panorama";
      return false;
    }
  }
  return true;
}

} // namespace algorithm
} // namespace insight
