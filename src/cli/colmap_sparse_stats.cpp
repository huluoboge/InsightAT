#include "colmap_sparse_stats.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace insight {
namespace tools {
namespace {

template <typename T> bool read_le(std::istream& in, T* value) {
  in.read(reinterpret_cast<char*>(value), sizeof(T));
  return static_cast<bool>(in);
}

int camera_model_num_params(int model_id) {
  switch (model_id) {
  case 0:
    return 3; // SIMPLE_PINHOLE
  case 1:
    return 4; // PINHOLE
  case 2:
    return 4; // SIMPLE_RADIAL
  case 3:
    return 5; // RADIAL
  case 4:
    return 8; // OPENCV
  case 5:
    return 8; // OPENCV_FISHEYE
  case 6:
    return 12; // FULL_OPENCV
  case 7:
    return 5; // FOV
  case 8:
    return 4; // SIMPLE_RADIAL_FISHEYE
  case 9:
    return 5; // RADIAL_FISHEYE
  case 10:
    return 12; // THIN_PRISM_FISHEYE
  case 17:
    return 2; // EQUIRECTANGULAR
  default:
    return -1;
  }
}

bool skip_bytes(std::istream& in, std::streamoff n) {
  in.seekg(n, std::ios::cur);
  return static_cast<bool>(in);
}

ColmapSparseStats read_bin(const fs::path& dir) {
  ColmapSparseStats stats;
  stats.model_dir = dir.string();
  stats.format = "bin";

  {
    std::ifstream in(dir / "cameras.bin", std::ios::binary);
    if (!in) {
      stats.error = "cannot open cameras.bin";
      return stats;
    }
    uint64_t n = 0;
    if (!read_le(in, &n)) {
      stats.error = "truncated cameras.bin";
      return stats;
    }
    stats.cameras = static_cast<int>(n);
    for (uint64_t i = 0; i < n; ++i) {
      uint32_t camera_id = 0;
      int32_t model_id = 0;
      uint64_t width = 0, height = 0;
      if (!read_le(in, &camera_id) || !read_le(in, &model_id) || !read_le(in, &width) ||
          !read_le(in, &height)) {
        stats.error = "truncated cameras.bin record";
        return stats;
      }
      const int nparams = camera_model_num_params(model_id);
      if (nparams < 0 || !skip_bytes(in, static_cast<std::streamoff>(nparams) * 8)) {
        stats.error = "unsupported or truncated camera model";
        return stats;
      }
    }
  }

  {
    std::ifstream in(dir / "images.bin", std::ios::binary);
    if (!in) {
      stats.error = "cannot open images.bin";
      return stats;
    }
    uint64_t n = 0;
    if (!read_le(in, &n)) {
      stats.error = "truncated images.bin";
      return stats;
    }
    stats.registered_images = static_cast<int>(n);
    stats.image_names.reserve(static_cast<size_t>(n));
    for (uint64_t i = 0; i < n; ++i) {
      uint32_t image_id = 0, camera_id = 0;
      double skip = 0;
      if (!read_le(in, &image_id)) {
        stats.error = "truncated images.bin id";
        return stats;
      }
      for (int k = 0; k < 7; ++k) {
        if (!read_le(in, &skip)) {
          stats.error = "truncated images.bin pose";
          return stats;
        }
      }
      if (!read_le(in, &camera_id)) {
        stats.error = "truncated images.bin camera";
        return stats;
      }
      std::string name;
      char ch = 0;
      while (in.get(ch)) {
        if (ch == '\0')
          break;
        name.push_back(ch);
      }
      if (!in) {
        stats.error = "truncated images.bin name";
        return stats;
      }
      uint64_t npts = 0;
      if (!read_le(in, &npts) || !skip_bytes(in, static_cast<std::streamoff>(npts) * (8 + 8 + 8))) {
        stats.error = "truncated images.bin points";
        return stats;
      }
      stats.image_names.push_back(std::move(name));
      stats.image_ids.push_back(static_cast<int>(image_id));
    }
  }

  {
    std::ifstream in(dir / "points3D.bin", std::ios::binary);
    if (!in) {
      stats.error = "cannot open points3D.bin";
      return stats;
    }
    uint64_t n = 0;
    if (!read_le(in, &n)) {
      stats.error = "truncated points3D.bin";
      return stats;
    }
    stats.points3d = static_cast<int>(n);
  }

  stats.ok = true;
  return stats;
}

ColmapSparseStats read_txt(const fs::path& dir) {
  ColmapSparseStats stats;
  stats.model_dir = dir.string();
  stats.format = "txt";

  auto count_data_lines = [](const fs::path& path, int* count, std::string* error) -> bool {
    std::ifstream in(path);
    if (!in) {
      *error = "cannot open " + path.filename().string();
      return false;
    }
    std::string line;
    int n = 0;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#')
        continue;
      ++n;
    }
    *count = n;
    return true;
  };

  std::string error;
  if (!count_data_lines(dir / "cameras.txt", &stats.cameras, &error)) {
    stats.error = error;
    return stats;
  }

  {
    std::ifstream in(dir / "images.txt");
    if (!in) {
      stats.error = "cannot open images.txt";
      return stats;
    }
    std::string line;
    bool expect_image = true;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#')
        continue;
      if (!expect_image) {
        expect_image = true;
        continue;
      }
      std::istringstream ss(line);
      int image_id = 0, camera_id = 0;
      double q[4], t[3];
      std::string name;
      if (!(ss >> image_id >> q[0] >> q[1] >> q[2] >> q[3] >> t[0] >> t[1] >> t[2] >> camera_id >>
            name)) {
        stats.error = "invalid images.txt pose line";
        return stats;
      }
      stats.image_names.push_back(name);
      stats.image_ids.push_back(image_id);
      ++stats.registered_images;
      expect_image = false;
    }
  }

  if (!count_data_lines(dir / "points3D.txt", &stats.points3d, &error)) {
    stats.error = error;
    return stats;
  }
  stats.ok = true;
  return stats;
}

} // namespace

ColmapSparseStats read_colmap_sparse_stats(const std::string& model_dir) {
  const fs::path dir(model_dir);
  ColmapSparseStats stats;
  stats.model_dir = model_dir;
  if (!fs::is_directory(dir)) {
    stats.error = "model directory does not exist";
    return stats;
  }
  if (fs::exists(dir / "images.bin") || fs::exists(dir / "cameras.bin") ||
      fs::exists(dir / "points3D.bin")) {
    return read_bin(dir);
  }
  if (fs::exists(dir / "images.txt") || fs::exists(dir / "cameras.txt") ||
      fs::exists(dir / "points3D.txt")) {
    return read_txt(dir);
  }
  stats.error = "no COLMAP cameras/images/points3D files";
  return stats;
}

} // namespace tools
} // namespace insight
