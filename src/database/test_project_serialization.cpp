/**
 * @file  test_project_serialization.cpp
 * @brief 项目序列化集成测试（Project / ImageGroup / Cereal 等）。
 */

#include "cli/project_loader.h"
#include "database/database_types.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <cereal/archives/binary.hpp>
#include <cereal/archives/json.hpp>
#include <cereal/cereal.hpp>
#include <cereal/types/map.hpp>
#include <cereal/types/optional.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/vector.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

using namespace insight::database;

/**
 * 测试基础 Project 序列化
 */
TEST(ProjectSerialization, BasicProjectSerialization) {
  // 创建临时文件
  char tmpfile[] = "/tmp/test_project_basic_XXXXXX.db";
  FILE* fp = fopen(tmpfile, "w");
  ASSERT_TRUE(fp != nullptr);
  fclose(fp);

  // 创建项目
  Project original;
  original.name = "Test Project";
  original.author = "Test Author";
  original.description = "Test Description";

  // 保存
  {
    std::ofstream ofs(tmpfile, std::ios::binary);
    ASSERT_TRUE(ofs.is_open());
    cereal::BinaryOutputArchive ar(ofs);
    ar(original);
  }

  // 加载
  Project loaded;
  {
    std::ifstream ifs(tmpfile, std::ios::binary);
    ASSERT_TRUE(ifs.is_open());
    cereal::BinaryInputArchive ar(ifs);
    ar(loaded);
  }

  // 验证
  EXPECT_EQ(loaded.name, original.name);
  EXPECT_EQ(loaded.author, original.author);
  EXPECT_EQ(loaded.description, original.description);

  // 清理
  remove(tmpfile);
}

/**
 * 测试包含 ImageGroup 的 Project 序列化
 */
TEST(ProjectSerialization, ProjectWithImageGroups) {
  char tmpfile[] = "/tmp/test_project_groups_XXXXXX.db";
  FILE* fp = fopen(tmpfile, "w");
  ASSERT_TRUE(fp != nullptr);
  fclose(fp);

  // 创建项目并添加 ImageGroup
  Project original;
  original.name = "Project with Groups";

  ImageGroup group1;
  group1.group_id = 1;
  group1.group_name = "Group 1";
  group1.camera_mode = ImageGroup::CameraMode::kGroupLevel;
  original.image_groups.push_back(group1);

  // 保存
  {
    std::ofstream ofs(tmpfile, std::ios::binary);
    cereal::BinaryOutputArchive ar(ofs);
    ar(original);
  }

  // 加载
  Project loaded;
  {
    std::ifstream ifs(tmpfile, std::ios::binary);
    cereal::BinaryInputArchive ar(ifs);
    ar(loaded);
  }

  // 验证
  EXPECT_EQ(loaded.name, original.name);
  EXPECT_EQ(loaded.image_groups.size(), 1);
  EXPECT_EQ(loaded.image_groups[0].group_name, "Group 1");
  EXPECT_EQ(loaded.image_groups[0].camera_mode, ImageGroup::CameraMode::kGroupLevel);

  // 清理
  remove(tmpfile);
}

/**
 * 测试包含可选值的 Project 序列化
 */
TEST(ProjectSerialization, ProjectWithOptionalCamera) {
  char tmpfile[] = "/tmp/test_project_optional_XXXXXX.db";
  FILE* fp = fopen(tmpfile, "w");
  ASSERT_TRUE(fp != nullptr);
  fclose(fp);

  // 创建项目
  Project original;
  original.name = "Project with Optional";

  // 创建包含可选相机的 ImageGroup
  ImageGroup group;
  group.group_id = 1;
  group.group_name = "Test Group";
  group.camera_mode = ImageGroup::CameraMode::kGroupLevel;

  // 设置一个相机模型
  CameraModel camera;
  camera.width = 1920;
  camera.height = 1080;
  camera.focal_length = 1000.0;
  camera.principal_point_x = 960.0;
  camera.principal_point_y = 540.0;
  group.group_camera = camera;

  original.image_groups.push_back(group);

  // 保存
  {
    std::ofstream ofs(tmpfile, std::ios::binary);
    cereal::BinaryOutputArchive ar(ofs);
    ar(original);
  }

  // 加载
  Project loaded;
  {
    std::ifstream ifs(tmpfile, std::ios::binary);
    cereal::BinaryInputArchive ar(ifs);
    ar(loaded);
  }

  // 验证
  EXPECT_EQ(loaded.name, original.name);
  EXPECT_EQ(loaded.image_groups.size(), 1);
  EXPECT_TRUE(loaded.image_groups[0].group_camera.has_value());
  EXPECT_EQ(loaded.image_groups[0].group_camera.value().width, 1920);
  EXPECT_EQ(loaded.image_groups[0].group_camera.value().height, 1080);
  EXPECT_EQ(loaded.image_groups[0].group_camera.value().focal_length, 1000.0);

  // 清理
  remove(tmpfile);
}

TEST(ProjectSerialization, OpenCVFisheyeCameraRoundTrip) {
  std::stringstream ss;
  Project original;
  original.name = "Fisheye project";
  original.author = "test";

  ImageGroup group;
  group.group_id = 1;
  group.group_name = "fisheye";
  group.camera_mode = ImageGroup::CameraMode::kGroupLevel;
  CameraModel camera;
  camera.type = CameraModel::Type::kOpenCVFisheye;
  camera.width = 1920;
  camera.height = 1080;
  camera.focal_length = 720.0;
  camera.aspect_ratio = 0.998;
  camera.principal_point_x = 960.0;
  camera.principal_point_y = 540.0;
  camera.k1 = -0.01;
  camera.k2 = 0.001;
  camera.k3 = -0.0001;
  camera.k4 = 0.00001;
  camera.parameter_source = CameraParameterSource::kUser;
  camera.allow_refinement = true;
  camera.fov_deg = 180.0;
  camera.image_circle_cx = 960.0;
  camera.image_circle_cy = 540.0;
  camera.image_circle_radius = 800.0;
  camera.theta_max = 1.6;
  camera.optimization_flags.k1 = true;
  camera.optimization_flags.k4 = true;
  group.group_camera = camera;
  original.image_groups.push_back(group);

  {
    cereal::BinaryOutputArchive ar(ss);
    ar(original);
  }
  Project loaded;
  {
    ss.seekg(0);
    cereal::BinaryInputArchive ar(ss);
    ar(loaded);
  }

  ASSERT_TRUE(loaded.image_groups[0].group_camera.has_value());
  const CameraModel& actual = *loaded.image_groups[0].group_camera;
  EXPECT_EQ(actual.type, CameraModel::Type::kOpenCVFisheye);
  EXPECT_DOUBLE_EQ(actual.k4, camera.k4);
  EXPECT_EQ(actual.parameter_source, CameraParameterSource::kUser);
  EXPECT_TRUE(actual.allow_refinement);
  EXPECT_DOUBLE_EQ(actual.fov_deg, camera.fov_deg);
  EXPECT_DOUBLE_EQ(actual.image_circle_cx, camera.image_circle_cx);
  EXPECT_DOUBLE_EQ(actual.image_circle_cy, camera.image_circle_cy);
  EXPECT_DOUBLE_EQ(actual.image_circle_radius, camera.image_circle_radius);
  EXPECT_DOUBLE_EQ(actual.theta_max, camera.theta_max);
  EXPECT_TRUE(actual.optimization_flags.k4);
  EXPECT_DOUBLE_EQ(actual.focal_length, camera.focal_length);
  EXPECT_DOUBLE_EQ(actual.aspect_ratio, camera.aspect_ratio);
  EXPECT_DOUBLE_EQ(actual.p1, 0.0);
  EXPECT_DOUBLE_EQ(actual.p2, 0.0);
  EXPECT_DOUBLE_EQ(actual.skew, 0.0);
  EXPECT_NE(actual.width, 0u);
  EXPECT_NE(actual.height, 0u);
  EXPECT_GT(actual.focal_length, 0.0);
  EXPECT_GE(actual.focal_length / actual.width, 0.3);
  EXPECT_LE(actual.focal_length / actual.width, 10.0);
  EXPECT_GE(actual.principal_point_x, -static_cast<double>(actual.width));
  EXPECT_LE(actual.principal_point_x, 2.0 * actual.width);
  EXPECT_GE(actual.principal_point_y, -static_cast<double>(actual.height));
  EXPECT_LE(actual.principal_point_y, 2.0 * actual.height);
  EXPECT_GT(actual.aspect_ratio, 0.0);
  EXPECT_LE(actual.aspect_ratio, 5.0);
  EXPECT_TRUE(actual.is_valid()) << actual.to_string();
}

TEST(ProjectSerialization, EquirectangularCameraRoundTrip) {
  std::stringstream ss;
  Project original;
  original.name = "Panorama project";

  ImageGroup group;
  group.group_id = 1;
  group.group_name = "panorama";
  group.camera_mode = ImageGroup::CameraMode::kGroupLevel;
  CameraModel camera;
  camera.type = CameraModel::Type::kEquirectangular;
  camera.width = 4000;
  camera.height = 2000;
  camera.focal_length = 4000.0 / (2.0 * 3.14159265358979323846);
  camera.principal_point_x = 2000.0;
  camera.principal_point_y = 1000.0;
  camera.parameter_source = CameraParameterSource::kUser;
  camera.allow_refinement = false;
  group.group_camera = camera;
  original.image_groups.push_back(group);

  {
    cereal::BinaryOutputArchive ar(ss);
    ar(original);
  }
  Project loaded;
  {
    ss.seekg(0);
    cereal::BinaryInputArchive ar(ss);
    ar(loaded);
  }

  ASSERT_EQ(loaded.image_groups.size(), 1u);
  ASSERT_TRUE(loaded.image_groups[0].group_camera.has_value());
  const CameraModel& actual = *loaded.image_groups[0].group_camera;
  EXPECT_EQ(actual.type, CameraModel::Type::kEquirectangular);
  EXPECT_EQ(actual.width, 4000u);
  EXPECT_EQ(actual.height, 2000u);
  EXPECT_DOUBLE_EQ(actual.focal_length, camera.focal_length);
  EXPECT_FALSE(actual.allow_refinement);
  EXPECT_TRUE(actual.is_valid()) << actual.to_string();
}

namespace {

CameraModel MakeBrownCamera() {
  CameraModel camera;
  camera.type = CameraModel::Type::kBrownConrady;
  camera.width = 1920;
  camera.height = 1080;
  camera.focal_length = 1400.0;
  camera.aspect_ratio = 1.0;
  camera.principal_point_x = 960.0;
  camera.principal_point_y = 540.0;
  camera.k1 = -0.02;
  camera.k2 = 0.004;
  camera.k3 = -0.0003;
  camera.p1 = 0.0001;
  camera.p2 = -0.0002;
  camera.parameter_source = CameraParameterSource::kUser;
  camera.allow_refinement = true;
  return camera;
}

CameraModel MakeFisheyeCamera() {
  CameraModel camera;
  camera.type = CameraModel::Type::kOpenCVFisheye;
  camera.width = 1920;
  camera.height = 1080;
  camera.focal_length = 720.0;
  camera.aspect_ratio = 0.998;
  camera.principal_point_x = 960.0;
  camera.principal_point_y = 540.0;
  camera.k1 = -0.01;
  camera.k2 = 0.001;
  camera.k3 = -0.0001;
  camera.k4 = 0.00001;
  camera.parameter_source = CameraParameterSource::kUser;
  camera.allow_refinement = true;
  camera.fov_deg = 180.0;
  camera.image_circle_cx = 960.0;
  camera.image_circle_cy = 540.0;
  camera.image_circle_radius = 800.0;
  camera.theta_max = 1.6;
  return camera;
}

CameraModel MakeEquirectangularCamera() {
  CameraModel camera;
  camera.type = CameraModel::Type::kEquirectangular;
  camera.width = 4000;
  camera.height = 2000;
  camera.focal_length = 4000.0 / (2.0 * 3.14159265358979323846);
  camera.principal_point_x = 2000.0;
  camera.principal_point_y = 1000.0;
  camera.parameter_source = CameraParameterSource::kUser;
  camera.allow_refinement = false;
  return camera;
}

ImageGroup MakeGroup(uint32_t group_id, const std::string& name, const CameraModel& camera) {
  ImageGroup group;
  group.group_id = group_id;
  group.group_name = name;
  group.camera_mode = ImageGroup::CameraMode::kGroupLevel;
  group.group_camera = camera;
  return group;
}

const char* ModelName(CameraModel::Type type) {
  if (type == CameraModel::Type::kEquirectangular)
    return "equirectangular";
  if (type == CameraModel::Type::kOpenCVFisheye)
    return "opencv_fisheye";
  return "brown";
}

} // namespace

TEST(ProjectSerialization, TaskSnapshotJsonRoundTripKeepsThreeCameraModels) {
  Project original;
  original.name = "Snapshot project";
  original.image_groups.push_back(MakeGroup(1, "brown", MakeBrownCamera()));
  original.image_groups.push_back(MakeGroup(2, "fisheye", MakeFisheyeCamera()));
  original.image_groups.push_back(MakeGroup(3, "panorama", MakeEquirectangularCamera()));

  ATTask task;
  task.id = "task-uuid";
  task.task_id = 7;
  task.task_name = "AT_7";
  task.working_directory = "/tmp/task_7";
  task.input_snapshot.image_groups = original.image_groups;
  original.at_tasks.push_back(task);

  std::stringstream ss;
  {
    cereal::JSONOutputArchive ar(ss);
    ar(original);
  }
  Project loaded;
  {
    cereal::JSONInputArchive ar(ss);
    ar(loaded);
  }

  ASSERT_EQ(loaded.at_tasks.size(), 1u);
  ASSERT_EQ(loaded.at_tasks[0].input_snapshot.image_groups.size(), 3u);
  const CameraModel& brown = *loaded.at_tasks[0].input_snapshot.image_groups[0].group_camera;
  const CameraModel& fisheye = *loaded.at_tasks[0].input_snapshot.image_groups[1].group_camera;
  const CameraModel& panorama = *loaded.at_tasks[0].input_snapshot.image_groups[2].group_camera;

  EXPECT_EQ(brown.type, CameraModel::Type::kBrownConrady);
  EXPECT_DOUBLE_EQ(brown.k1, -0.02);
  EXPECT_DOUBLE_EQ(brown.p1, 0.0001);
  EXPECT_DOUBLE_EQ(brown.p2, -0.0002);
  EXPECT_DOUBLE_EQ(brown.k4, 0.0);

  EXPECT_EQ(fisheye.type, CameraModel::Type::kOpenCVFisheye);
  EXPECT_DOUBLE_EQ(fisheye.k4, 0.00001);
  EXPECT_DOUBLE_EQ(fisheye.fov_deg, 180.0);
  EXPECT_DOUBLE_EQ(fisheye.image_circle_radius, 800.0);
  EXPECT_DOUBLE_EQ(fisheye.theta_max, 1.6);

  EXPECT_EQ(panorama.type, CameraModel::Type::kEquirectangular);
  EXPECT_EQ(panorama.width, 4000u);
  EXPECT_EQ(panorama.height, 2000u);
}

TEST(ProjectSerialization, ImagesAllJsonRoundTripKeepsThreeCameraModels) {
  const std::vector<CameraModel> cameras = {MakeBrownCamera(), MakeFisheyeCamera(),
                                            MakeEquirectangularCamera()};
  nlohmann::json root;
  root["cameras"] = nlohmann::json::array();
  root["images"] = nlohmann::json::array();
  for (size_t i = 0; i < cameras.size(); ++i) {
    const CameraModel& cam = cameras[i];
    nlohmann::json cam_obj;
    cam_obj["fx"] = cam.focal_length;
    cam_obj["fy"] = cam.focal_length * cam.aspect_ratio;
    cam_obj["cx"] = cam.principal_point_x;
    cam_obj["cy"] = cam.principal_point_y;
    cam_obj["width"] = cam.width;
    cam_obj["height"] = cam.height;
    cam_obj["camera_model"] = ModelName(cam.type);
    cam_obj["k1"] = cam.k1;
    cam_obj["k2"] = cam.k2;
    cam_obj["k3"] = cam.k3;
    cam_obj["k4"] = cam.k4;
    cam_obj["p1"] = cam.p1;
    cam_obj["p2"] = cam.p2;
    cam_obj["allow_refinement"] = cam.allow_refinement;
    cam_obj["parameter_source"] = "user";
    if (cam.fov_deg > 0.0)
      cam_obj["fov_deg"] = cam.fov_deg;
    if (cam.image_circle_radius > 0.0) {
      cam_obj["image_circle_cx"] = cam.image_circle_cx;
      cam_obj["image_circle_cy"] = cam.image_circle_cy;
      cam_obj["image_circle_radius"] = cam.image_circle_radius;
    }
    if (cam.theta_max > 0.0)
      cam_obj["theta_max"] = cam.theta_max;
    root["cameras"].push_back(cam_obj);
    root["images"].push_back(
        {{"camera_index", static_cast<int>(i)}, {"path", "image_" + std::to_string(i) + ".jpg"}});
  }

  const std::string path =
      (std::filesystem::temp_directory_path() / "insightat_images_all_roundtrip.json").string();
  {
    std::ofstream ofs(path);
    ASSERT_TRUE(ofs.is_open());
    ofs << root.dump(2);
  }

  insight::tools::ProjectData loaded;
  ASSERT_TRUE(insight::tools::load_project_data(path, &loaded));
  ASSERT_EQ(loaded.num_cameras(), 3);
  ASSERT_EQ(loaded.num_images(), 3);

  EXPECT_EQ(loaded.cameras[0].model, insight::camera::CameraModelType::kBrownConrady);
  EXPECT_DOUBLE_EQ(loaded.cameras[0].k1, -0.02);
  EXPECT_DOUBLE_EQ(loaded.cameras[0].p1, 0.0001);
  EXPECT_DOUBLE_EQ(loaded.cameras[0].k4, 0.0);

  EXPECT_EQ(loaded.cameras[1].model, insight::camera::CameraModelType::kOpenCVFisheye);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].fx, 720.0);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].k4, 0.00001);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].fov_deg, 180.0);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].image_circle_cx, 960.0);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].image_circle_cy, 540.0);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].image_circle_radius, 800.0);
  EXPECT_DOUBLE_EQ(loaded.cameras[1].theta_max, 1.6);

  EXPECT_EQ(loaded.cameras[2].model, insight::camera::CameraModelType::kEquirectangular);
  EXPECT_EQ(loaded.cameras[2].width, 4000);
  EXPECT_EQ(loaded.cameras[2].height, 2000);
  EXPECT_DOUBLE_EQ(loaded.cameras[2].k4, 0.0);
  std::remove(path.c_str());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
