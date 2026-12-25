#pragma once

#include "algorithm/modules/camera/camera_types.h"

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct ColmapCamera {
  int id = 0;
  std::string model;
  int width = 0;
  int height = 0;
  std::vector<double> params;
  insight::camera::Intrinsics K;
};

struct ColmapObservation {
  double u = 0.0;
  double v = 0.0;
  int64_t point3d_id = -1;
};

struct ColmapImage {
  int id = 0;
  int camera_id = 0;
  std::string name;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  Eigen::Vector3d C = Eigen::Vector3d::Zero();
  std::vector<ColmapObservation> points2d;
};

struct ColmapTrackElement {
  int image_id = 0;
  uint32_t point2d_idx = 0;
};

struct ColmapPoint3D {
  int64_t id = 0;
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  uint8_t r = 128, g = 128, b = 128;
  double error = 0.0;
  std::vector<ColmapTrackElement> track;
};

struct ColmapSparseModel {
  std::string root;
  std::unordered_map<int, ColmapCamera> cameras;
  std::vector<ColmapImage> images;
  std::vector<ColmapPoint3D> points;
};

bool detect_colmap_sparse(const std::string& dir, bool* binary);
bool load_colmap_sparse(const std::string& dir, ColmapSparseModel* model, std::string* error);
bool write_colmap_sparse_text(const std::string& dir, const ColmapSparseModel& model,
                              std::string* error);
insight::camera::Intrinsics colmap_camera_to_intrinsics(const ColmapCamera& camera);
