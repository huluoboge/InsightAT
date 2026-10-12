/**
 * @file  test_project_serialization.cpp
 * @brief 项目序列化集成测试（Project / ImageGroup / Cereal 等）。
 */

#include "database/database_types.h"

#include <cstdio>
#include <fstream>
#include <sstream>

#include <cereal/archives/binary.hpp>
#include <cereal/cereal.hpp>
#include <cereal/types/map.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/vector.hpp>
#include <gtest/gtest.h>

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

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
