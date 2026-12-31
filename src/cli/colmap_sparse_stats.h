#pragma once

#include <string>
#include <vector>

namespace insight {
namespace tools {

struct ColmapSparseStats {
  bool ok = false;
  std::string format; // bin | txt
  std::string model_dir;
  int cameras = 0;
  int registered_images = 0;
  int points3d = 0;
  std::vector<std::string> image_names;
  std::vector<int> image_ids;
  std::string error;
};

/// Read COLMAP sparse counts from cameras/images/points3D (.bin preferred, else .txt).
ColmapSparseStats read_colmap_sparse_stats(const std::string& model_dir);

} // namespace tools
} // namespace insight
