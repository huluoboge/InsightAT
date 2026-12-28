/**
 * @file  isat_export_pinhole_tiles.cpp
 * @brief Export overlapping PINHOLE tiles for fisheye / ultra-wide downstream tools.
 *
 * Native COLMAP export stays OPENCV_FISHEYE.  This tool writes a separate
 * PINHOLE sparse model and resampled tile images for MVS / 3DGS.
 *
 * Usage:
 *   isat_export_pinhole_tiles -p images_all.json -j poses.json -t tracks.isat_tracks
 *       -o tiles/ --tile-fov-deg 90 --overlap 0.2
 */

#include "cli_logging.h"
#include "cmdLine/cmdLine.h"
#include "project_loader.h"

#include "algorithm/export/point_color_utils.h"
#include "algorithm/io/track_store_idc.h"
#include "algorithm/modules/camera/camera_utils.h"
#include "algorithm/modules/camera/pinhole_tiles.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <glog/logging.h>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {

struct PoseRecord {
  int image_index = -1;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d C = Eigen::Vector3d::Zero();
};

struct VirtualImage {
  int colmap_image_id = 0;
  int source_image_index = -1;
  int camera_index = 0;
  int tile_index = 0;
  bool fisheye_tile = false;
  insight::camera::VirtualPinholeTile tile;
  insight::camera::Intrinsics source_K;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d C = Eigen::Vector3d::Zero();
  std::string name;
};

struct Obs2D {
  double u = 0.0;
  double v = 0.0;
  uint64_t point3d_id = 0;
};

struct Point3D {
  uint64_t id = 0;
  double x = 0, y = 0, z = 0;
  double error = 0.0;
  uint8_t r = 128, g = 128, b = 128;
  std::vector<std::pair<uint32_t, uint32_t>> track;
};

bool load_poses_json(const std::string& path, std::vector<PoseRecord>* poses,
                     std::vector<insight::camera::Intrinsics>* cameras) {
  std::ifstream f(path);
  if (!f.is_open()) {
    LOG(ERROR) << "Cannot open " << path;
    return false;
  }
  json j;
  try {
    f >> j;
  } catch (...) {
    LOG(ERROR) << "Failed to parse " << path;
    return false;
  }
  if (!j.contains("poses") || !j["poses"].is_array() || !j.contains("cameras") ||
      !j["cameras"].is_array()) {
    LOG(ERROR) << path << ": missing poses/cameras";
    return false;
  }
  cameras->clear();
  for (const auto& cam : j["cameras"]) {
    insight::camera::Intrinsics K;
    const std::string model_name = cam.value("camera_model", "brown");
    if (!insight::camera::camera_model_from_string(model_name, &K.model)) {
      LOG(ERROR) << path << ": unsupported camera_model '" << model_name << "'";
      return false;
    }
    K.fx = cam.value("fx", 0.0);
    K.fy = cam.value("fy", 0.0);
    K.cx = cam.value("cx", 0.0);
    K.cy = cam.value("cy", 0.0);
    K.width = cam.value("width", 0);
    K.height = cam.value("height", 0);
    K.k1 = cam.value("k1", 0.0);
    K.k2 = cam.value("k2", 0.0);
    K.k3 = cam.value("k3", 0.0);
    K.k4 = cam.value("k4", 0.0);
    K.p1 = cam.value("p1", 0.0);
    K.p2 = cam.value("p2", 0.0);
    K.theta_max = cam.value("theta_max", 0.0);
    K.fov_deg = cam.value("fov_deg", 0.0);
    K.image_circle_cx = cam.value("image_circle_cx", 0.0);
    K.image_circle_cy = cam.value("image_circle_cy", 0.0);
    K.image_circle_radius = cam.value("image_circle_radius", 0.0);
    cameras->push_back(K);
  }
  poses->clear();
  for (const auto& pose : j["poses"]) {
    PoseRecord rec;
    rec.image_index = pose.value("image_index", -1);
    const auto& rarr = pose["R"];
    if (rarr.is_array() && rarr.size() >= 9) {
      rec.R << rarr[0].get<double>(), rarr[1].get<double>(), rarr[2].get<double>(),
          rarr[3].get<double>(), rarr[4].get<double>(), rarr[5].get<double>(),
          rarr[6].get<double>(), rarr[7].get<double>(), rarr[8].get<double>();
    }
    const auto& carr = pose["C"];
    if (carr.is_array() && carr.size() >= 3)
      rec.C << carr[0].get<double>(), carr[1].get<double>(), carr[2].get<double>();
    poses->push_back(rec);
  }
  return !poses->empty() && !cameras->empty();
}

void merge_project_camera_extras(const insight::tools::ProjectData& project,
                                 std::vector<insight::camera::Intrinsics>* cameras) {
  const size_t n = std::min(project.cameras.size(), cameras->size());
  for (size_t i = 0; i < n; ++i) {
    auto& dst = (*cameras)[i];
    const auto& src = project.cameras[i];
    if (dst.theta_max <= 0.0)
      dst.theta_max = src.theta_max;
    if (dst.fov_deg <= 0.0)
      dst.fov_deg = src.fov_deg;
    if (!dst.has_image_circle() && src.has_image_circle()) {
      dst.image_circle_cx = src.image_circle_cx;
      dst.image_circle_cy = src.image_circle_cy;
      dst.image_circle_radius = src.image_circle_radius;
    }
    if (dst.width <= 0)
      dst.width = src.width;
    if (dst.height <= 0)
      dst.height = src.height;
  }
}

cv::Mat brown_undistort_maps_ready(const insight::camera::Intrinsics& K, cv::Mat* map1,
                                   cv::Mat* map2) {
  cv::Mat cam_mat = (cv::Mat_<double>(3, 3) << K.fx, 0.0, K.cx, 0.0, K.fy, K.cy, 0.0, 0.0, 1.0);
  cv::Mat dist = (cv::Mat_<double>(5, 1) << K.k1, K.k2, K.p2, K.p1, K.k3);
  cv::initUndistortRectifyMap(cam_mat, dist, cv::Mat(), cam_mat, cv::Size(K.width, K.height),
                              CV_32FC1, *map1, *map2);
  return cam_mat;
}

bool render_fisheye_tile(const cv::Mat& src, const insight::camera::Intrinsics& K,
                         const insight::camera::VirtualPinholeTile& tile, cv::Mat* out) {
  cv::Mat map_x(tile.height, tile.width, CV_32FC1);
  cv::Mat map_y(tile.height, tile.width, CV_32FC1);
  for (int y = 0; y < tile.height; ++y) {
    for (int x = 0; x < tile.width; ++x) {
      Eigen::Vector2d source_pixel;
      if (insight::camera::tile_pixel_to_source_pixel(
              K, tile, Eigen::Vector2d(static_cast<double>(x), static_cast<double>(y)),
              &source_pixel)) {
        map_x.at<float>(y, x) = static_cast<float>(source_pixel.x());
        map_y.at<float>(y, x) = static_cast<float>(source_pixel.y());
      } else {
        map_x.at<float>(y, x) = -1.0f;
        map_y.at<float>(y, x) = -1.0f;
      }
    }
  }
  cv::remap(src, *out, map_x, map_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  return !out->empty();
}

bool write_cameras_txt(const fs::path& path, const std::vector<VirtualImage>& images) {
  std::ofstream f(path);
  if (!f)
    return false;
  f << "# Camera list with one line of data per camera:\n"
    << "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n"
    << "# Number of cameras: " << images.size() << "\n";
  f << std::fixed << std::setprecision(6);
  for (const auto& im : images) {
    f << im.colmap_image_id << " PINHOLE " << im.tile.width << " " << im.tile.height << " "
      << im.tile.fx << " " << im.tile.fy << " " << im.tile.cx << " " << im.tile.cy << "\n";
  }
  return true;
}

bool write_images_txt(const fs::path& path, const std::vector<VirtualImage>& images,
                      const std::vector<std::vector<Obs2D>>& observations) {
  std::ofstream f(path);
  if (!f)
    return false;
  f << "# Image list with two lines of data per image:\n"
    << "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n"
    << "#   POINTS2D[] as (X, Y, POINT3D_ID)\n"
    << "# Number of images: " << images.size() << "\n";
  f << std::fixed << std::setprecision(9);
  for (size_t i = 0; i < images.size(); ++i) {
    const auto& im = images[i];
    const Eigen::Quaterniond q(im.R);
    const Eigen::Vector3d t = im.R * (-im.C);
    f << im.colmap_image_id << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << " "
      << t(0) << " " << t(1) << " " << t(2) << " " << im.colmap_image_id << " " << im.name << "\n";
    const auto& obs = observations[i];
    if (obs.empty()) {
      f << "\n";
      continue;
    }
    f << std::setprecision(2);
    for (size_t oi = 0; oi < obs.size(); ++oi) {
      if (oi)
        f << " ";
      f << obs[oi].u << " " << obs[oi].v << " " << obs[oi].point3d_id;
    }
    f << "\n" << std::setprecision(9);
  }
  return true;
}

bool write_points_txt(const fs::path& path, const std::vector<Point3D>& points) {
  std::ofstream f(path);
  if (!f)
    return false;
  f << "# 3D point list with one line of data per point:\n"
    << "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[]\n"
    << "# Number of points: " << points.size() << "\n";
  f << std::fixed << std::setprecision(6);
  for (const auto& pt : points) {
    f << pt.id << " " << pt.x << " " << pt.y << " " << pt.z << " " << static_cast<int>(pt.r) << " "
      << static_cast<int>(pt.g) << " " << static_cast<int>(pt.b) << " " << pt.error;
    for (const auto& [img_id, pt2d] : pt.track)
      f << " " << img_id << " " << pt2d;
    f << "\n";
  }
  return true;
}

bool write_cameras_bin(const fs::path& path, const std::vector<VirtualImage>& images) {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f)
    return false;
  const uint64_t n = static_cast<uint64_t>(images.size());
  f.write(reinterpret_cast<const char*>(&n), sizeof(uint64_t));
  for (const auto& im : images) {
    const uint32_t cam_id = static_cast<uint32_t>(im.colmap_image_id);
    const int32_t model_id = 1; // PINHOLE
    const uint64_t w = static_cast<uint64_t>(im.tile.width);
    const uint64_t h = static_cast<uint64_t>(im.tile.height);
    const double params[4] = {im.tile.fx, im.tile.fy, im.tile.cx, im.tile.cy};
    f.write(reinterpret_cast<const char*>(&cam_id), sizeof(uint32_t));
    f.write(reinterpret_cast<const char*>(&model_id), sizeof(int32_t));
    f.write(reinterpret_cast<const char*>(&w), sizeof(uint64_t));
    f.write(reinterpret_cast<const char*>(&h), sizeof(uint64_t));
    f.write(reinterpret_cast<const char*>(params), 4 * sizeof(double));
  }
  return static_cast<bool>(f);
}

bool write_images_bin(const fs::path& path, const std::vector<VirtualImage>& images,
                      const std::vector<std::vector<Obs2D>>& observations) {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f)
    return false;
  const uint64_t n = static_cast<uint64_t>(images.size());
  f.write(reinterpret_cast<const char*>(&n), sizeof(uint64_t));
  for (size_t i = 0; i < images.size(); ++i) {
    const auto& im = images[i];
    const Eigen::Quaterniond q(im.R);
    const Eigen::Vector3d t = im.R * (-im.C);
    const uint32_t img_id = static_cast<uint32_t>(im.colmap_image_id);
    const double qvec[4] = {q.w(), q.x(), q.y(), q.z()};
    const double tvec[3] = {t(0), t(1), t(2)};
    const uint32_t cam_id = img_id;
    f.write(reinterpret_cast<const char*>(&img_id), sizeof(uint32_t));
    f.write(reinterpret_cast<const char*>(qvec), 4 * sizeof(double));
    f.write(reinterpret_cast<const char*>(tvec), 3 * sizeof(double));
    f.write(reinterpret_cast<const char*>(&cam_id), sizeof(uint32_t));
    f.write(im.name.c_str(), im.name.size() + 1);
    const uint64_t n_pts = static_cast<uint64_t>(observations[i].size());
    f.write(reinterpret_cast<const char*>(&n_pts), sizeof(uint64_t));
    for (const auto& p2 : observations[i]) {
      const double xy[2] = {p2.u, p2.v};
      f.write(reinterpret_cast<const char*>(xy), 2 * sizeof(double));
      f.write(reinterpret_cast<const char*>(&p2.point3d_id), sizeof(uint64_t));
    }
  }
  return static_cast<bool>(f);
}

bool write_points_bin(const fs::path& path, const std::vector<Point3D>& points) {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f)
    return false;
  const uint64_t n = static_cast<uint64_t>(points.size());
  f.write(reinterpret_cast<const char*>(&n), sizeof(uint64_t));
  for (const auto& pt : points) {
    const double xyz[3] = {pt.x, pt.y, pt.z};
    const uint8_t rgb[3] = {pt.r, pt.g, pt.b};
    const uint64_t track_len = static_cast<uint64_t>(pt.track.size());
    f.write(reinterpret_cast<const char*>(&pt.id), sizeof(uint64_t));
    f.write(reinterpret_cast<const char*>(xyz), 3 * sizeof(double));
    f.write(reinterpret_cast<const char*>(rgb), 3);
    f.write(reinterpret_cast<const char*>(&pt.error), sizeof(double));
    f.write(reinterpret_cast<const char*>(&track_len), sizeof(uint64_t));
    for (const auto& [img_id, pt2d] : pt.track) {
      f.write(reinterpret_cast<const char*>(&img_id), sizeof(uint32_t));
      f.write(reinterpret_cast<const char*>(&pt2d), sizeof(uint32_t));
    }
  }
  return static_cast<bool>(f);
}

} // namespace

int main(int argc, char* argv[]) {
  std::string project_path, poses_path, tracks_path, output_dir, features_dir, log_level;
  double tile_fov_deg = 90.0;
  double overlap = 0.2;
  int tile_size = 0;
  int jpg_quality = 95;

  CmdLine cmd("Export overlapping PINHOLE tiles for fisheye / ultra-wide downstream models");
  cmd.add(
      make_option('p', project_path, "project").doc("images_all.json from isat_project extract"));
  cmd.add(make_option('j', poses_path, "poses").doc("poses.json from incremental SfM"));
  cmd.add(
      make_option('t', tracks_path, "tracks").doc("tracks.isat_tracks with triangulated points"));
  cmd.add(make_option('o', output_dir, "output").doc("Output directory"));
  cmd.add(make_option('f', features_dir, "features").doc("Optional .isat_feat directory for RGB"));
  cmd.add(make_option(0, tile_fov_deg, "tile-fov-deg")
              .doc("Virtual pinhole FOV in degrees (default: 90)"));
  cmd.add(make_option(0, overlap, "overlap").doc("Tile overlap fraction (default: 0.2)"));
  cmd.add(make_option(0, tile_size, "tile-size")
              .doc("Square tile size in pixels (default: min source width/height)"));
  cmd.add(make_option(0, jpg_quality, "jpg-quality").doc("JPEG quality 1-100 (default: 95)"));
  cmd.add(make_switch(0, "binary").doc("Write COLMAP binary (.bin). Default."));
  cmd.add(make_switch(0, "text").doc("Write COLMAP text (.txt) instead of binary."));
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_switch('v', "verbose").doc("Verbose (INFO)"));
  cmd.add(make_switch('q', "quiet").doc("Quiet (ERROR only)"));
  cmd.add(make_switch('h', "help").doc("Show help"));

  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (cmd.checkHelp(argv[0]))
    return 0;
  if (project_path.empty() || poses_path.empty() || output_dir.empty()) {
    std::cerr << "Error: -p, -j and -o are required\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }

  insight::tools::apply_log_level(cmd.used('v'), cmd.used('q'), log_level);

  insight::tools::ProjectData project;
  if (!insight::tools::load_project_data(project_path, &project))
    return 1;
  std::vector<PoseRecord> poses;
  std::vector<insight::camera::Intrinsics> cameras;
  if (!load_poses_json(poses_path, &poses, &cameras))
    return 1;
  merge_project_camera_extras(project, &cameras);

  for (const auto& K : cameras) {
    if (K.is_equirectangular()) {
      LOG(ERROR) << "Pinhole tiles do not support equirectangular panoramas";
      return 1;
    }
  }

  insight::sfm::TrackStore store;
  bool have_tracks = false;
  if (!tracks_path.empty()) {
    if (!insight::sfm::load_track_store_from_idc(tracks_path, &store, nullptr, nullptr, nullptr)) {
      LOG(ERROR) << "Failed to load tracks from " << tracks_path;
      return 1;
    }
    have_tracks = true;
  }

  features_dir = insight::export_util::resolve_features_dir(
      features_dir, {tracks_path, project_path, output_dir, poses_path});

  insight::camera::PinholeTileSpec spec;
  spec.tile_fov_deg = tile_fov_deg;
  spec.overlap = overlap;
  spec.tile_size = tile_size;

  std::map<int, std::vector<insight::camera::VirtualPinholeTile>> tiles_by_camera;
  for (size_t ci = 0; ci < cameras.size(); ++ci) {
    if (!cameras[ci].is_fisheye())
      continue;
    std::string reason;
    if (!insight::camera::generate_pinhole_tiles(cameras[ci], spec,
                                                 &tiles_by_camera[static_cast<int>(ci)], &reason)) {
      LOG(ERROR) << "Failed to tile camera " << ci << ": " << reason;
      return 1;
    }
    LOG(INFO) << "Camera " << ci << " generated " << tiles_by_camera[static_cast<int>(ci)].size()
              << " pinhole tiles";
  }

  std::vector<VirtualImage> images;
  int next_id = 1;
  for (const auto& pose : poses) {
    if (pose.image_index < 0 || pose.image_index >= project.num_images())
      continue;
    const int cam_idx = project.image_to_camera_index[static_cast<size_t>(pose.image_index)];
    if (cam_idx < 0 || static_cast<size_t>(cam_idx) >= cameras.size())
      continue;
    const auto& K = cameras[static_cast<size_t>(cam_idx)];
    if (K.is_fisheye()) {
      for (const auto& tile : tiles_by_camera[cam_idx]) {
        VirtualImage im;
        im.colmap_image_id = next_id++;
        im.source_image_index = pose.image_index;
        im.camera_index = cam_idx;
        im.tile_index = tile.tile_index;
        im.fisheye_tile = true;
        im.tile = tile;
        im.source_K = K;
        im.R = tile.R_physical_to_virtual * pose.R;
        im.C = pose.C;
        std::ostringstream ss;
        ss << std::setw(8) << std::setfill('0') << im.colmap_image_id << ".jpg";
        im.name = ss.str();
        images.push_back(im);
      }
    } else {
      VirtualImage im;
      im.colmap_image_id = next_id++;
      im.source_image_index = pose.image_index;
      im.camera_index = cam_idx;
      im.tile_index = 0;
      im.fisheye_tile = false;
      im.tile.fx = K.fx;
      im.tile.fy = K.fy;
      im.tile.cx = K.cx;
      im.tile.cy = K.cy;
      im.tile.width = K.width;
      im.tile.height = K.height;
      im.source_K = K;
      im.R = pose.R;
      im.C = pose.C;
      std::ostringstream ss;
      ss << std::setw(8) << std::setfill('0') << im.colmap_image_id << ".jpg";
      im.name = ss.str();
      images.push_back(im);
    }
  }
  if (images.empty()) {
    LOG(ERROR) << "No registered images to export";
    return 1;
  }

  const fs::path img_dir = fs::path(output_dir) / "colmap" / "images";
  const fs::path sparse_dir = fs::path(output_dir) / "colmap" / "sparse" / "0";
  fs::create_directories(img_dir);
  fs::create_directories(sparse_dir);

  std::map<int, cv::Mat> loaded;
  std::map<int, std::pair<cv::Mat, cv::Mat>> brown_maps;
  const std::vector<int> encode_params = {cv::IMWRITE_JPEG_QUALITY, jpg_quality};
  json sidecar = json::array();
  for (const auto& im : images) {
    const std::string& src_path = project.image_paths[static_cast<size_t>(im.source_image_index)];
    if (!loaded.count(im.source_image_index)) {
      cv::Mat src = cv::imread(src_path, cv::IMREAD_UNCHANGED);
      if (src.empty()) {
        LOG(ERROR) << "Failed to read " << src_path;
        return 1;
      }
      loaded[im.source_image_index] = src;
    }
    cv::Mat rendered;
    if (im.fisheye_tile) {
      if (!render_fisheye_tile(loaded[im.source_image_index], im.source_K, im.tile, &rendered)) {
        LOG(ERROR) << "Failed to render tile " << im.name;
        return 1;
      }
    } else {
      auto& maps = brown_maps[im.camera_index];
      if (maps.first.empty())
        brown_undistort_maps_ready(im.source_K, &maps.first, &maps.second);
      cv::remap(loaded[im.source_image_index], rendered, maps.first, maps.second, cv::INTER_LINEAR);
    }
    const fs::path dst = img_dir / im.name;
    if (!cv::imwrite(dst.string(), rendered, encode_params)) {
      LOG(ERROR) << "Failed to write " << dst;
      return 1;
    }
    json item;
    item["image_id"] = im.colmap_image_id;
    item["name"] = im.name;
    item["source_image_index"] = im.source_image_index;
    item["camera_index"] = im.camera_index;
    item["tile_index"] = im.tile_index;
    item["fisheye_tile"] = im.fisheye_tile;
    item["yaw_deg"] = im.tile.yaw_deg;
    item["pitch_deg"] = im.tile.pitch_deg;
    item["model"] = "PINHOLE";
    sidecar.push_back(item);
  }

  std::vector<std::vector<Obs2D>> observations(images.size());
  std::vector<Point3D> points;
  if (have_tracks) {
    insight::export_util::FeatureColorCache color_cache(features_dir);
    std::map<int, std::vector<size_t>> images_by_source;
    for (size_t i = 0; i < images.size(); ++i)
      images_by_source[images[i].source_image_index].push_back(i);

    std::vector<insight::sfm::Observation> obs_buf;
    uint64_t next_pt = 1;
    for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
      const int tid = static_cast<int>(ti);
      if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
        continue;
      float px, py, pz;
      store.get_track_xyz(tid, &px, &py, &pz);
      obs_buf.clear();
      store.get_track_observations(tid, &obs_buf);

      Point3D pt;
      pt.id = next_pt;
      pt.x = px;
      pt.y = py;
      pt.z = pz;
      if (auto rgb = insight::export_util::average_track_rgb(obs_buf, color_cache)) {
        pt.r = (*rgb)[0];
        pt.g = (*rgb)[1];
        pt.b = (*rgb)[2];
      }

      double sum_err = 0.0;
      int n_err = 0;
      const Eigen::Vector3d Xw(pt.x, pt.y, pt.z);
      struct PendingObs {
        size_t image_slot = 0;
        Eigen::Vector2d uv = Eigen::Vector2d::Zero();
      };
      std::vector<PendingObs> pending;
      for (const auto& o : obs_buf) {
        auto it = images_by_source.find(static_cast<int>(o.image_index));
        if (it == images_by_source.end())
          continue;
        for (size_t image_slot : it->second) {
          const auto& im = images[image_slot];
          Eigen::Vector2d uv;
          if (im.fisheye_tile) {
            if (!insight::camera::source_pixel_to_tile_pixel(im.source_K, im.tile,
                                                             Eigen::Vector2d(o.u, o.v), &uv))
              continue;
            const Eigen::Vector3d point_physical =
                im.tile.R_physical_to_virtual.transpose() * (im.R * (Xw - im.C));
            Eigen::Vector2d projected;
            if (insight::camera::project_physical_point_to_tile(im.tile, point_physical,
                                                                &projected)) {
              const double du = uv.x() - projected.x();
              const double dv = uv.y() - projected.y();
              sum_err += std::sqrt(du * du + dv * dv);
              ++n_err;
            }
          } else {
            double uu = o.u, vu = o.v;
            insight::camera::undistort_point(im.source_K, o.u, o.v, &uu, &vu);
            uv = Eigen::Vector2d(uu, vu);
            if (uv.x() < 0.0 || uv.y() < 0.0 || uv.x() >= im.tile.width || uv.y() >= im.tile.height)
              continue;
            const Eigen::Vector3d pc = im.R * (Xw - im.C);
            Eigen::Vector2d projected;
            if (insight::camera::project_camera_point(im.source_K, pc, &projected)) {
              double pu = projected.x(), pv = projected.y();
              insight::camera::undistort_point(im.source_K, projected.x(), projected.y(), &pu, &pv);
              const double du = uu - pu;
              const double dv = vu - pv;
              sum_err += std::sqrt(du * du + dv * dv);
              ++n_err;
            }
          }
          uv.x() = std::min(std::max(uv.x(), 0.0), static_cast<double>(im.tile.width) - 1e-9);
          uv.y() = std::min(std::max(uv.y(), 0.0), static_cast<double>(im.tile.height) - 1e-9);
          pending.push_back({image_slot, uv});
        }
      }
      if (pending.size() >= 2) {
        for (const auto& item : pending) {
          const auto& im = images[item.image_slot];
          const uint32_t pt2d = static_cast<uint32_t>(observations[item.image_slot].size());
          observations[item.image_slot].push_back({item.uv.x(), item.uv.y(), next_pt});
          pt.track.emplace_back(static_cast<uint32_t>(im.colmap_image_id), pt2d);
        }
        pt.error = n_err > 0 ? sum_err / n_err : 0.0;
        points.push_back(std::move(pt));
        ++next_pt;
      }
    }
  }

  const bool write_text = cmd.used("text");
  if (write_text) {
    if (!write_cameras_txt(sparse_dir / "cameras.txt", images) ||
        !write_images_txt(sparse_dir / "images.txt", images, observations) ||
        !write_points_txt(sparse_dir / "points3D.txt", points)) {
      LOG(ERROR) << "Failed to write COLMAP text model";
      return 1;
    }
  } else {
    if (!write_cameras_bin(sparse_dir / "cameras.bin", images) ||
        !write_images_bin(sparse_dir / "images.bin", images, observations) ||
        !write_points_bin(sparse_dir / "points3D.bin", points)) {
      LOG(ERROR) << "Failed to write COLMAP binary model";
      return 1;
    }
  }

  std::ofstream meta(fs::path(output_dir) / "tiles.json");
  meta << sidecar.dump(2) << "\n";
  LOG(INFO) << "Wrote " << images.size() << " PINHOLE images and " << points.size() << " points to "
            << output_dir;
  return 0;
}
