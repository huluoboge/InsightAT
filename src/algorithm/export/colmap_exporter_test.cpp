#include "ColmapExporter.h"

#include "database/database_types.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <cmath>
#include <fstream>
#include <string>

TEST(ColmapExporter, WritesOpenCvFisheyeCameraModel) {
  insight::database::Project project;
  insight::database::ImageGroup group;
  group.group_id = 1;
  group.camera_mode = insight::database::ImageGroup::CameraMode::kGroupLevel;

  insight::database::CameraModel camera;
  camera.type = insight::database::CameraModel::Type::kOpenCVFisheye;
  camera.width = 1280;
  camera.height = 720;
  camera.focal_length = 720.0;
  camera.aspect_ratio = 715.0 / 720.0;
  camera.principal_point_x = 640.0;
  camera.principal_point_y = 360.0;
  camera.k1 = -0.08;
  camera.k2 = 0.012;
  camera.k3 = -0.001;
  camera.k4 = 0.0002;
  group.group_camera = camera;
  project.image_groups.push_back(group);

  const std::filesystem::path root =
      std::filesystem::temp_directory_path() / "insightat_colmap_fisheye_test";
  std::filesystem::remove_all(root);
  insight::algorithm::ColmapExporter exporter;
  ASSERT_TRUE(exporter.export_project(project, root.string(),
                                      {{"copy_images", "false"}, {"link_images", "false"}}))
      << exporter.get_last_error();

  std::ifstream cameras(root / "sparse/0/cameras.txt");
  ASSERT_TRUE(cameras.is_open());
  std::string line;
  ASSERT_TRUE(std::getline(cameras, line));
  EXPECT_NE(line.find("OPENCV_FISHEYE 1280 720"), std::string::npos);
  EXPECT_NE(line.find("0.0002"), std::string::npos);
  std::filesystem::remove_all(root);
}

TEST(ColmapExporter, WritesEquirectangularDimensionsAsParams) {
  insight::database::Project project;
  insight::database::ImageGroup group;
  group.group_id = 1;
  group.camera_mode = insight::database::ImageGroup::CameraMode::kGroupLevel;
  insight::database::CameraModel camera;
  camera.type = insight::database::CameraModel::Type::kEquirectangular;
  camera.width = 1600;
  camera.height = 800;
  camera.focal_length = 1600.0 / (2.0 * std::acos(-1.0));
  camera.aspect_ratio = 1.0;
  camera.principal_point_x = 800.0;
  camera.principal_point_y = 400.0;
  group.group_camera = camera;
  project.image_groups.push_back(group);
  const std::filesystem::path root =
      std::filesystem::temp_directory_path() / "insightat_colmap_spherical_test";
  std::filesystem::remove_all(root);
  insight::algorithm::ColmapExporter exporter;
  ASSERT_TRUE(exporter.export_project(project, root.string(),
                                      {{"copy_images", "false"}, {"link_images", "false"}}))
      << exporter.get_last_error();
  std::ifstream cameras(root / "sparse/0/cameras.txt");
  ASSERT_TRUE(cameras.is_open());
  std::string all((std::istreambuf_iterator<char>(cameras)), {});
  EXPECT_NE(all.find("EQUIRECTANGULAR 1600 800 1600 800"), std::string::npos);
  std::filesystem::remove_all(root);
}
