#include "ColmapExporter.h"

#include "algorithm/export/colmap_camera_model.h"
#include "algorithm/modules/camera/camera_types.h"
#include "database/database_types.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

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
  bool found = false;
  while (std::getline(cameras, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    found = true;
    EXPECT_NE(line.find("OPENCV_FISHEYE 1280 720"), std::string::npos);
    EXPECT_NE(line.find("0.0002"), std::string::npos);
    break;
  }
  EXPECT_TRUE(found);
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

namespace {

insight::camera::Intrinsics make_fisheye() {
  insight::camera::Intrinsics K;
  K.model = insight::camera::CameraModelType::kOpenCVFisheye;
  K.width = 1280;
  K.height = 720;
  K.fx = 720.0;
  K.fy = 715.0;
  K.cx = 640.0;
  K.cy = 360.0;
  K.k1 = -0.08;
  K.k2 = 0.012;
  K.k3 = -0.001;
  K.k4 = 0.0002;
  return K;
}

insight::camera::Intrinsics make_brown(double k3) {
  insight::camera::Intrinsics K;
  K.model = insight::camera::CameraModelType::kBrownConrady;
  K.width = 640;
  K.height = 480;
  K.fx = 400.0;
  K.fy = 410.0;
  K.cx = 320.0;
  K.cy = 240.0;
  K.k1 = 0.01;
  K.k2 = -0.02;
  K.k3 = k3;
  K.p1 = 0.001;
  K.p2 = -0.002;
  return K;
}

} // namespace

TEST(ColmapExporter, BinaryFisheyeModelIdAndEightParams) {
  const std::filesystem::path root =
      std::filesystem::temp_directory_path() / "insightat_colmap_fisheye_bin_test";
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  insight::algorithm::ColmapCameraExport camera;
  camera.camera_id = 1;
  camera.K = make_fisheye();
  const std::string bin_path = (root / "cameras.bin").string();
  ASSERT_TRUE(insight::algorithm::write_colmap_cameras_bin(bin_path, {camera}));
  ASSERT_TRUE(
      insight::algorithm::write_colmap_cameras_txt((root / "cameras.txt").string(), {camera}));

  std::vector<insight::algorithm::ColmapCameraRecord> records;
  ASSERT_TRUE(insight::algorithm::read_colmap_cameras_bin(bin_path, &records));
  ASSERT_EQ(records.size(), 1u);
  EXPECT_EQ(records[0].model_id, insight::algorithm::kColmapOpenCVFisheye);
  ASSERT_EQ(records[0].params.size(), 8u);
  EXPECT_DOUBLE_EQ(records[0].params[0], 720.0);
  EXPECT_DOUBLE_EQ(records[0].params[1], 715.0);
  EXPECT_DOUBLE_EQ(records[0].params[2], 640.0);
  EXPECT_DOUBLE_EQ(records[0].params[3], 360.0);
  EXPECT_DOUBLE_EQ(records[0].params[4], -0.08);
  EXPECT_DOUBLE_EQ(records[0].params[5], 0.012);
  EXPECT_DOUBLE_EQ(records[0].params[6], -0.001);
  EXPECT_DOUBLE_EQ(records[0].params[7], 0.0002);

  std::ifstream text(root / "cameras.txt");
  std::string all((std::istreambuf_iterator<char>(text)), {});
  EXPECT_NE(all.find("OPENCV_FISHEYE"), std::string::npos);
  EXPECT_NE(all.find("0.000200"), std::string::npos);
  std::filesystem::remove_all(root);
}

TEST(ColmapExporter, BinaryEquirectangularModelId) {
  const std::filesystem::path root =
      std::filesystem::temp_directory_path() / "insightat_colmap_spherical_bin_test";
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  insight::algorithm::ColmapCameraExport camera;
  camera.camera_id = 1;
  camera.K.model = insight::camera::CameraModelType::kEquirectangular;
  camera.K.width = 1600;
  camera.K.height = 800;
  ASSERT_TRUE(
      insight::algorithm::write_colmap_cameras_bin((root / "cameras.bin").string(), {camera}));
  std::vector<insight::algorithm::ColmapCameraRecord> records;
  ASSERT_TRUE(
      insight::algorithm::read_colmap_cameras_bin((root / "cameras.bin").string(), &records));
  ASSERT_EQ(records.size(), 1u);
  EXPECT_EQ(records[0].model_id, insight::algorithm::kColmapEquirectangular);
  ASSERT_EQ(records[0].params.size(), 2u);
  EXPECT_DOUBLE_EQ(records[0].params[0], 1600.0);
  EXPECT_DOUBLE_EQ(records[0].params[1], 800.0);
  std::filesystem::remove_all(root);
}

TEST(ColmapExporter, BrownBinaryKeepsOpenCvModelsAndTangentialSwap) {
  const std::filesystem::path root =
      std::filesystem::temp_directory_path() / "insightat_colmap_brown_bin_test";
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);

  insight::algorithm::ColmapCameraExport opencv;
  opencv.camera_id = 1;
  opencv.K = make_brown(0.0);
  insight::algorithm::ColmapCameraExport full;
  full.camera_id = 2;
  full.K = make_brown(0.003);
  ASSERT_TRUE(insight::algorithm::write_colmap_cameras_bin((root / "cameras.bin").string(),
                                                           {opencv, full}));
  ASSERT_TRUE(insight::algorithm::write_colmap_cameras_txt((root / "cameras.txt").string(),
                                                           {opencv, full}));

  std::vector<insight::algorithm::ColmapCameraRecord> records;
  ASSERT_TRUE(
      insight::algorithm::read_colmap_cameras_bin((root / "cameras.bin").string(), &records));
  ASSERT_EQ(records.size(), 2u);
  EXPECT_EQ(records[0].model_id, insight::algorithm::kColmapOpenCV);
  ASSERT_EQ(records[0].params.size(), 8u);
  EXPECT_DOUBLE_EQ(records[0].params[6], opencv.K.p2);
  EXPECT_DOUBLE_EQ(records[0].params[7], opencv.K.p1);
  EXPECT_EQ(records[1].model_id, insight::algorithm::kColmapFullOpenCV);
  ASSERT_EQ(records[1].params.size(), 12u);
  EXPECT_DOUBLE_EQ(records[1].params[8], 0.003);

  std::ifstream text(root / "cameras.txt");
  std::string all((std::istreambuf_iterator<char>(text)), {});
  EXPECT_NE(all.find("OPENCV 640 480"), std::string::npos);
  EXPECT_NE(all.find("FULL_OPENCV 640 480"), std::string::npos);
  std::filesystem::remove_all(root);
}

TEST(ColmapExporter, BundlerSkipsFisheyeAndPanorama) {
  std::string reason;
  EXPECT_TRUE(insight::algorithm::bundler_supports_cameras({make_brown(0.0)}, &reason));
  EXPECT_FALSE(insight::algorithm::bundler_supports_cameras({make_fisheye()}, &reason));
  EXPECT_NE(reason.find("fisheye"), std::string::npos);

  insight::camera::Intrinsics panorama;
  panorama.model = insight::camera::CameraModelType::kEquirectangular;
  EXPECT_FALSE(insight::algorithm::bundler_supports_cameras({make_brown(0.0), panorama}, &reason));
  EXPECT_NE(reason.find("panorama"), std::string::npos);
}
