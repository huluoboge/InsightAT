/**
 * isat_incremental_sfm.cpp
 * Incremental SfM CLI: load tracks (IDC) + project (JSON), run pipeline, write poses by index.
 *
 * Usage:
 *   isat_incremental_sfm -t tracks.isat_tracks -p project.json -m pairs.json -g geo_dir/ -o
 * output_dir/
 *
 * Options:
 *   -t / --tracks    Path to .isat_tracks IDC
 *   -p / --project   Path to project JSON (images[] + cameras[], camera_index per image)
 *   -m / --pairs     Path to pairs JSON (for view graph)
 *   -g / --geo       Directory of .isat_geo files (index-based: im0_im1.isat_geo)
 *   -o / --output    Output directory; writes poses.json, bundler/{bundle.out,list.txt},
 *                    colmap/sparse/0/ (binary by default), and tracks.isat_tracks
 *   -f / --features  Override .isat_feat dir for point RGB (default: auto-detect work/feat)
 *
 *   --ba-threads N   Ceres solver thread count for bundle adjustment (0 = hardware default).
 *   --text           Write COLMAP text (.txt) instead of binary (.bin).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <glog/logging.h>
#include <nlohmann/json.hpp>

#include "cli_events.h"
#include "cli_logging.h"
#include "incremental_build_version.h"
#include "sha256.h"
#include "cmdLine/cmdLine.h"
#include "project_loader.h"

#include "algorithm/export/colmap_camera_model.h"
#include "algorithm/export/point_color_utils.h"
#include "algorithm/io/track_store_idc.h"
#include "algorithm/modules/camera/camera_utils.h"
#include "algorithm/modules/sfm/calibrated_fisheye_geometry.h"
#include "algorithm/modules/sfm/fisheye_final_refinement_options.h"
#include "algorithm/modules/sfm/incremental_sfm_pipeline.h"
#include "algorithm/modules/sfm/track_store.h"
#include "algorithm/modules/sfm/incremental_track_strategy.h"
#include <thread>

using json = nlohmann::json;
using namespace insight;
using namespace insight::sfm;
using namespace insight::tools;

class ScopedTimer {
public:
  explicit ScopedTimer(std::string label)
      : label_(std::move(label)), t0_(std::chrono::steady_clock::now()) {}
  ~ScopedTimer() {
    const auto t1 = std::chrono::steady_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0_).count();
    LOG(INFO) << "[timing] " << label_ << ": " << ms << " ms";
  }

private:
  std::string label_;
  std::chrono::steady_clock::time_point t0_;
};

static json intrinsics_to_json(const camera::Intrinsics& K) {
  json j;
  j["fx"] = K.fx;
  j["fy"] = K.fy;
  j["cx"] = K.cx;
  j["cy"] = K.cy;
  j["width"] = K.width;
  j["height"] = K.height;
  j["camera_model"] = camera::camera_model_name(K.model);
  j["k1"] = K.k1;
  j["k2"] = K.k2;
  j["k3"] = K.k3;
  j["k4"] = K.k4;
  j["p1"] = K.p1;
  j["p2"] = K.p2;
  j["allow_refinement"] = K.allow_refinement;
  return j;
}

static bool write_poses_json(const std::string& path, const std::vector<Eigen::Matrix3d>& poses_R,
                             const std::vector<Eigen::Vector3d>& poses_C,
                             const std::vector<bool>& registered,
                             const std::vector<camera::Intrinsics>& cameras,
                             const std::vector<int>& image_to_camera_index) {
  json poses = json::array();
  for (size_t i = 0; i < registered.size(); ++i) {
    if (!registered[i])
      continue;
    json pose;
    pose["image_index"] = static_cast<int>(i);
    pose["camera_index"] = image_to_camera_index[i];
    pose["R"] = std::vector<double>{poses_R[i](0, 0), poses_R[i](0, 1), poses_R[i](0, 2),
                                    poses_R[i](1, 0), poses_R[i](1, 1), poses_R[i](1, 2),
                                    poses_R[i](2, 0), poses_R[i](2, 1), poses_R[i](2, 2)};
    pose["C"] = std::vector<double>{poses_C[i](0), poses_C[i](1), poses_C[i](2)};
    poses.push_back(std::move(pose));
  }

  json cameras_json = json::array();
  for (const auto& K : cameras)
    cameras_json.push_back(intrinsics_to_json(K));

  json root;
  root["format"] = "isat_incremental_sfm_pose_bundle_v2";
  root["poses"] = std::move(poses);
  root["cameras"] = std::move(cameras_json);
  root["image_to_camera_index"] = image_to_camera_index;

  std::ofstream f(path);
  if (!f.is_open()) {
    LOG(ERROR) << "Cannot write " << path;
    return false;
  }
  f << root.dump(2);
  return true;
}

// ─── Bundler output (bundle.out + list.txt) for MeshLab visualisation ────────
// Bundler convention: t = R * (-C), y-axis flipped relative to OpenCV.
// We apply diag(1,-1,-1) to R so cameras face the right direction in MeshLab.
//
// bundler_max_cameras: if > 0, uniformly subsample registered cameras to at most this many.
//   Points are filtered to only include observations from the kept cameras (≥2 views required).
static bool write_bundler(const std::string& out_dir, const std::vector<std::string>& image_paths,
                          const std::vector<Eigen::Matrix3d>& poses_R,
                          const std::vector<Eigen::Vector3d>& poses_C,
                          const std::vector<bool>& registered,
                          const std::vector<camera::Intrinsics>& cameras,
                          const std::vector<int>& image_to_camera_index, const TrackStore& store,
                          int bundler_max_cameras = -1, const std::string& features_dir = "",
                          bool nest_under_bundler_subdir = true) {
  std::string bundler_skip_reason;
  if (!algorithm::bundler_supports_cameras(cameras, &bundler_skip_reason)) {
    LOG(WARNING) << bundler_skip_reason;
    const std::string stale_dir = nest_under_bundler_subdir ? (out_dir + "/bundler") : out_dir;
    std::error_code ec;
    std::filesystem::remove(stale_dir + "/bundle.out", ec);
    std::filesystem::remove(stale_dir + "/list.txt", ec);
    return false;
  }
  std::string write_dir = out_dir;
  if (nest_under_bundler_subdir) {
    write_dir = out_dir + "/bundler";
    try {
      std::filesystem::create_directories(write_dir);
    } catch (const std::exception& e) {
      LOG(ERROR) << "write_bundler: cannot create " << write_dir << ": " << e.what();
      return false;
    }
  }

  const int n_images = static_cast<int>(registered.size());

  // Only registered cameras (global image index order).
  std::vector<int> all_reg_indices;
  for (int i = 0; i < n_images; ++i)
    if (registered[static_cast<size_t>(i)])
      all_reg_indices.push_back(i);

  std::vector<int> reg_indices;
  if (bundler_max_cameras > 0 && static_cast<int>(all_reg_indices.size()) > bundler_max_cameras) {
    reg_indices.reserve(static_cast<size_t>(bundler_max_cameras));
    const double step = static_cast<double>(all_reg_indices.size() - 1) / (bundler_max_cameras - 1);
    for (int k = 0; k < bundler_max_cameras; ++k) {
      const int idx = static_cast<int>(std::round(k * step));
      reg_indices.push_back(all_reg_indices[static_cast<size_t>(idx)]);
    }
    LOG(INFO) << "write_bundler: subsampled " << all_reg_indices.size() << " registered cameras → "
              << reg_indices.size() << " for Bundler output";
  } else {
    reg_indices = all_reg_indices;
  }

  // Map global image index → bundler camera index
  std::vector<int> global_to_bundler(static_cast<size_t>(n_images), -1);
  for (int bi = 0; bi < static_cast<int>(reg_indices.size()); ++bi)
    global_to_bundler[static_cast<size_t>(reg_indices[bi])] = bi;

  // Collect valid (triangulated) tracks and their observation lists
  struct BundlerPoint {
    float x, y, z;
    uint8_t r = 128, g = 128, b = 128;
    std::vector<std::tuple<int, int, float, float>> views; // (cam_idx, key_idx, bx, by)
  };
  std::vector<BundlerPoint> points;
  points.reserve(store.num_tracks());

  insight::export_util::FeatureColorCache color_cache(features_dir);

  std::vector<Observation> obs_buf;
  for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
    const int tid = static_cast<int>(ti);
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    float px, py, pz;
    store.get_track_xyz(tid, &px, &py, &pz);

    obs_buf.clear();
    store.get_track_observations(tid, &obs_buf);

    BundlerPoint bp;
    bp.x = px;
    bp.y = py;
    bp.z = pz;
    if (auto rgb = insight::export_util::average_track_rgb(obs_buf, color_cache)) {
      bp.r = (*rgb)[0];
      bp.g = (*rgb)[1];
      bp.b = (*rgb)[2];
    }
    for (const auto& o : obs_buf) {
      const int im = static_cast<int>(o.image_index);
      if (im < 0 || im >= n_images || !registered[static_cast<size_t>(im)])
        continue;
      const int bi = global_to_bundler[static_cast<size_t>(im)];
      if (bi < 0)
        continue;
      const camera::Intrinsics& K =
          cameras[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(im)])];
      // Bundler image coords: origin at principal point, y-axis up
      const float bx = static_cast<float>(o.u) - static_cast<float>(K.cx);
      const float by = -(static_cast<float>(o.v) - static_cast<float>(K.cy));
      bp.views.emplace_back(bi, tid, bx, by);
    }
    if (bp.views.size() >= 2)
      points.push_back(std::move(bp));
  }

  // Write list.txt
  const std::string list_path = write_dir + "/list.txt";
  {
    std::ofstream lf(list_path);
    if (!lf.is_open()) {
      LOG(ERROR) << "Cannot write " << list_path;
      return false;
    }
    for (int gi : reg_indices) {
      const std::string& p = (gi < static_cast<int>(image_paths.size()))
                                 ? image_paths[static_cast<size_t>(gi)]
                                 : "image_" + std::to_string(gi) + ".jpg";
      lf << p << "\n";
    }
  }
  LOG(INFO) << "Wrote " << list_path;

  // Write bundle.out
  const std::string bundle_path = write_dir + "/bundle.out";
  std::ofstream bf(bundle_path);
  if (!bf.is_open()) {
    LOG(ERROR) << "Cannot write " << bundle_path;
    return false;
  }

  bf << "# Bundle file v0.3\n";
  bf << reg_indices.size() << " " << points.size() << "\n";
  bf << std::fixed;

  // Flip matrix: converts OpenCV → Bundler (flip y and z axes)
  const Eigen::Matrix3d flip = Eigen::DiagonalMatrix<double, 3>(1.0, -1.0, -1.0);

  for (int gi : reg_indices) {
    const camera::Intrinsics& K =
        cameras[static_cast<size_t>(image_to_camera_index[static_cast<size_t>(gi)])];
    const double f = (K.fx + K.fy) * 0.5;
    const double k1 = K.k1;
    const double k2 = K.k2;
    bf << f << " " << k1 << " " << k2 << "\n";

    // R_bundler = flip * R_opencv
    const Eigen::Matrix3d Rb = flip * poses_R[static_cast<size_t>(gi)];
    for (int r = 0; r < 3; ++r) {
      bf << Rb(r, 0) << " " << Rb(r, 1) << " " << Rb(r, 2) << "\n";
    }
    // t = R_bundler * (-C_opencv) = flip * R * (-C)
    const Eigen::Vector3d t = Rb * (-poses_C[static_cast<size_t>(gi)]);
    bf << t(0) << " " << t(1) << " " << t(2) << "\n";
  }

  for (const auto& p : points) {
    bf << p.x << " " << p.y << " " << p.z << "\n";
    bf << static_cast<int>(p.r) << " " << static_cast<int>(p.g) << " " << static_cast<int>(p.b)
       << "\n";
    bf << p.views.size();
    for (const auto& [cam_idx, key_idx, bx, by] : p.views)
      bf << " " << cam_idx << " " << key_idx << " " << bx << " " << by;
    bf << "\n";
  }

  LOG(INFO) << "Wrote " << bundle_path << " (" << reg_indices.size() << " cameras, "
            << points.size() << " points)";
  return true;
}

// Mean reprojection error (px) for one track: pipeline-consistent with incremental_sfm_pipeline /
// bundle_adjustment_analytic (distorted pixels, same as collect_reproj_errors).
static double track_mean_reprojection_error_px(
    const std::vector<Observation>& track_obs, const Eigen::Vector3d& X,
    const std::vector<Eigen::Matrix3d>& poses_R, const std::vector<Eigen::Vector3d>& poses_C,
    const std::vector<bool>& registered, const std::vector<camera::Intrinsics>& cameras,
    const std::vector<int>& image_to_camera_index, int n_images) {
  double sum = 0.0;
  int n = 0;
  for (const auto& o : track_obs) {
    const int im = static_cast<int>(o.image_index);
    if (im < 0 || im >= n_images || !registered[static_cast<size_t>(im)])
      continue;
    const int ci = image_to_camera_index[static_cast<size_t>(im)];
    if (ci < 0 || ci >= static_cast<int>(cameras.size()))
      continue;
    const Eigen::Matrix3d& R = poses_R[static_cast<size_t>(im)];
    const Eigen::Vector3d& C = poses_C[static_cast<size_t>(im)];
    Eigen::Vector3d p = R * (X - C);
    const camera::Intrinsics& K = cameras[static_cast<size_t>(ci)];
    if (K.is_fisheye()) {
      Eigen::Vector3d bearing;
      if (!camera::pixel_to_bearing(K, Eigen::Vector2d(o.u, o.v), &bearing) ||
          p.dot(bearing) <= 1e-12)
        continue;
    } else if (!K.is_equirectangular() && p(2) <= 1e-12) {
      continue;
    }
    Eigen::Vector2d predicted;
    if (!camera::project_camera_point(K, p, &predicted))
      continue;
    const double u_pred = predicted.x();
    const double v_pred = predicted.y();
    const double du = camera::horizontal_pixel_residual(K, o.u, u_pred);
    const double dv = static_cast<double>(o.v) - v_pred;
    sum += std::sqrt(du * du + dv * dv);
    ++n;
  }
  return n > 0 ? sum / static_cast<double>(n) : 0.0;
}

// ─── COLMAP sparse output ─────────────────────────────────────────────────────
// Writes three COLMAP model files to <out_dir>/colmap/sparse/0/ (binary by default):
//   cameras.txt  – OPENCV only (OpenCV tangential order; p1/p2 swapped from internal
//   ContextCapture) images.txt   – registered images: pose as quaternion + translation, with
//   per-image 2D points points3D.txt – triangulated 3D points with full track (IMAGE_ID POINT2D_IDX
//   pairs);
//                  ERROR column = mean reprojection error (px) over track observations
//
// COLMAP conventions:
//   rotation: QW QX QY QZ  (Eigen::Quaterniond(R))
//   translation: t = R * (-C)  (same as Bundler but without y-flip)
//   camera IDs and image IDs are 1-indexed
//   POINT2D_IDX: 0-based index into the image's POINTS2D list in images.txt
static bool write_colmap(const std::string& out_dir, const std::vector<std::string>& image_paths,
                         const std::vector<Eigen::Matrix3d>& poses_R,
                         const std::vector<Eigen::Vector3d>& poses_C,
                         const std::vector<bool>& registered,
                         const std::vector<camera::Intrinsics>& cameras,
                         const std::vector<int>& image_to_camera_index, const TrackStore& store,
                         const std::string& features_dir = "", bool text_format = false) {
  ScopedTimer total_timer("write_colmap total");
  namespace fs = std::filesystem;

  const std::string sparse_dir = out_dir + "/colmap/sparse/0";
  try {
    fs::create_directories(sparse_dir);
    const std::vector<const char*> stale_files =
        text_format ? std::vector<const char*>{"cameras.bin", "images.bin", "points3D.bin"}
                    : std::vector<const char*>{"cameras.txt", "images.txt", "points3D.txt"};
    for (const char* name : stale_files) {
      std::error_code ec;
      fs::remove(fs::path(sparse_dir) / name, ec);
      if (ec) {
        LOG(ERROR) << "write_colmap: cannot remove stale " << name << ": " << ec.message();
        return false;
      }
    }
  } catch (const std::exception& e) {
    LOG(ERROR) << "write_colmap: cannot create " << sparse_dir << ": " << e.what();
    return false;
  }

  const int n_images = static_cast<int>(registered.size());

  // ── Map global image index → COLMAP 1-based image ID ─────────────────────
  std::vector<int> global_to_colmap_id(static_cast<size_t>(n_images), 0);
  int next_img_id = 1;
  for (int i = 0; i < n_images; ++i)
    if (registered[static_cast<size_t>(i)])
      global_to_colmap_id[static_cast<size_t>(i)] = next_img_id++;

  // ── Determine unique cameras and assign COLMAP camera IDs ─────────────────
  // We map each camera index in project → COLMAP camera ID (1-based)
  const int n_cams = static_cast<int>(cameras.size());
  std::vector<int> cam_to_colmap_id(static_cast<size_t>(n_cams), 0);
  int next_cam_id = 1;
  // Only emit cameras that are actually used by at least one registered image
  for (int i = 0; i < n_images; ++i) {
    if (!registered[static_cast<size_t>(i)])
      continue;
    const int ci = image_to_camera_index[static_cast<size_t>(i)];
    if (ci >= 0 && ci < n_cams && cam_to_colmap_id[static_cast<size_t>(ci)] == 0)
      cam_to_colmap_id[static_cast<size_t>(ci)] = next_cam_id++;
  }

  // COLMAP binary model IDs: OPENCV=4, OPENCV_FISHEYE=5, FULL_OPENCV=6, EQUIRECTANGULAR=17.
  auto write_binary = [](std::ofstream& f, const auto& value) {
    f.write(reinterpret_cast<const char*>(&value), sizeof(value));
  };

  // ── cameras.bin / cameras.txt ────────────────────────────────────────────
  const std::string cams_path = sparse_dir + (text_format ? "/cameras.txt" : "/cameras.bin");
  std::vector<algorithm::ColmapCameraExport> colmap_cameras;
  colmap_cameras.reserve(static_cast<size_t>(next_cam_id - 1));
  for (int ci = 0; ci < n_cams; ++ci) {
    const uint32_t camera_id = static_cast<uint32_t>(cam_to_colmap_id[static_cast<size_t>(ci)]);
    if (camera_id == 0)
      continue;
    algorithm::ColmapCameraExport exported;
    exported.camera_id = camera_id;
    exported.K = cameras[static_cast<size_t>(ci)];
    colmap_cameras.push_back(exported);
  }
  const bool cameras_ok = text_format
                              ? algorithm::write_colmap_cameras_txt(cams_path, colmap_cameras)
                              : algorithm::write_colmap_cameras_bin(cams_path, colmap_cameras);
  if (!cameras_ok)
    return false;
  LOG(INFO) << "write_colmap: wrote " << cams_path;

  // ── Build per-image 2D → 3D observation lists (for images.txt + points3D.txt) ────
  // obs2d[global_image_index] = list of (u, v, point3d_id_1based, track_id)
  struct Obs2D {
    float u, v;
    int point3d_id;
  };
  std::vector<std::vector<Obs2D>> img_obs(static_cast<size_t>(n_images));

  // Collect valid tracks and assign 1-based COLMAP point3D IDs
  struct ColmapPoint3D {
    float x, y, z;
    int point3d_id; // 1-based
    uint8_t r = 128, g = 128, b = 128;
    double mean_reproj_px;                  ///< COLMAP points3D.txt ERROR field
    std::vector<std::pair<int, int>> track; // (colmap_image_id, point2d_idx)
  };

  std::vector<ColmapPoint3D> colmap_points;
  colmap_points.reserve(store.num_tracks());
  int next_pt_id = 1;

  insight::export_util::FeatureColorCache color_cache(features_dir);

  std::vector<Observation> obs_buf;
  size_t total_obs_for_reproj = 0;
  for (size_t ti = 0; ti < store.num_tracks(); ++ti) {
    const int tid = static_cast<int>(ti);
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    float px, py, pz;
    store.get_track_xyz(tid, &px, &py, &pz);

    obs_buf.clear();
    store.get_track_observations(tid, &obs_buf);

    ColmapPoint3D pt;
    pt.x = px;
    pt.y = py;
    pt.z = pz;
    pt.point3d_id = next_pt_id;
    if (auto rgb = insight::export_util::average_track_rgb(obs_buf, color_cache)) {
      pt.r = (*rgb)[0];
      pt.g = (*rgb)[1];
      pt.b = (*rgb)[2];
    }
    const Eigen::Vector3d Xw(static_cast<double>(px), static_cast<double>(py),
                             static_cast<double>(pz));
    total_obs_for_reproj += obs_buf.size();
    pt.mean_reproj_px = track_mean_reprojection_error_px(obs_buf, Xw, poses_R, poses_C, registered,
                                                         cameras, image_to_camera_index, n_images);

    for (const auto& o : obs_buf) {
      const int im = static_cast<int>(o.image_index);
      if (im < 0 || im >= n_images || !registered[static_cast<size_t>(im)])
        continue;
      const int cmap_img_id = global_to_colmap_id[static_cast<size_t>(im)];
      if (cmap_img_id == 0)
        continue;
      // POINT2D_IDX will be the current size of img_obs[im] before we push
      const int pt2d_idx = static_cast<int>(img_obs[static_cast<size_t>(im)].size());
      const int ci = image_to_camera_index[static_cast<size_t>(im)];
      const bool spherical = ci >= 0 && ci < static_cast<int>(cameras.size()) &&
                             cameras[static_cast<size_t>(ci)].is_equirectangular();
      img_obs[static_cast<size_t>(im)].push_back(
          {static_cast<float>(o.u + (spherical ? 0.5 : 0.0)),
           static_cast<float>(o.v + (spherical ? 0.5 : 0.0)), next_pt_id});
      pt.track.emplace_back(cmap_img_id, pt2d_idx);
    }

    if (pt.track.size() >= 2) {
      colmap_points.push_back(std::move(pt));
      ++next_pt_id;
    }
  }

  // ── images.bin / images.txt ──────────────────────────────────────────────
  const std::string imgs_path = sparse_dir + (text_format ? "/images.txt" : "/images.bin");
  if (text_format) {
    std::ofstream f(imgs_path);
    if (!f.is_open()) {
      LOG(ERROR) << "Cannot write " << imgs_path;
      return false;
    }
    f << "# Image list with two lines of data per image:\n"
      << "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n"
      << "#   POINTS2D[] as (X, Y, POINT3D_ID)\n"
      << "# Number of images: " << (next_img_id - 1) << "\n";
    f << std::fixed << std::setprecision(9);
    for (int i = 0; i < n_images; ++i) {
      if (!registered[static_cast<size_t>(i)])
        continue;
      const int cmap_img_id = global_to_colmap_id[static_cast<size_t>(i)];
      const int ci = image_to_camera_index[static_cast<size_t>(i)];
      const int cmap_cam_id = cam_to_colmap_id[static_cast<size_t>(ci)];

      const Eigen::Quaterniond q(poses_R[static_cast<size_t>(i)]);
      const Eigen::Vector3d t =
          poses_R[static_cast<size_t>(i)] * (-poses_C[static_cast<size_t>(i)]);

      const std::string name =
          (i < static_cast<int>(image_paths.size()))
              ? fs::path(image_paths[static_cast<size_t>(i)]).filename().string()
              : "image_" + std::to_string(i) + ".jpg";

      // Line 1: pose
      f << cmap_img_id << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << " "
        << t(0) << " " << t(1) << " " << t(2) << " " << cmap_cam_id << " " << name << "\n";

      // Line 2: 2D points (X Y POINT3D_ID, -1 if not triangulated)
      const auto& obs = img_obs[static_cast<size_t>(i)];
      if (obs.empty()) {
        f << "\n";
      } else {
        f << std::setprecision(2);
        for (size_t oi = 0; oi < obs.size(); ++oi) {
          if (oi > 0)
            f << " ";
          f << obs[oi].u << " " << obs[oi].v << " " << obs[oi].point3d_id;
        }
        f << "\n";
        f << std::setprecision(9);
      }
    }
  } else {
    std::ofstream f(imgs_path, std::ios::binary);
    if (!f.is_open()) {
      LOG(ERROR) << "Cannot write " << imgs_path;
      return false;
    }
    const uint64_t count = static_cast<uint64_t>(next_img_id - 1);
    write_binary(f, count);
    for (int i = 0; i < n_images; ++i) {
      if (!registered[static_cast<size_t>(i)])
        continue;
      const uint32_t image_id = static_cast<uint32_t>(global_to_colmap_id[static_cast<size_t>(i)]);
      const int ci = image_to_camera_index[static_cast<size_t>(i)];
      const uint32_t camera_id = static_cast<uint32_t>(cam_to_colmap_id[static_cast<size_t>(ci)]);
      const Eigen::Quaterniond q(poses_R[static_cast<size_t>(i)]);
      const Eigen::Vector3d t =
          poses_R[static_cast<size_t>(i)] * (-poses_C[static_cast<size_t>(i)]);
      const std::string name =
          (i < static_cast<int>(image_paths.size()))
              ? fs::path(image_paths[static_cast<size_t>(i)]).filename().string()
              : "image_" + std::to_string(i) + ".jpg";
      write_binary(f, image_id);
      for (double value : {q.w(), q.x(), q.y(), q.z(), t(0), t(1), t(2)})
        write_binary(f, value);
      write_binary(f, camera_id);
      f.write(name.c_str(), static_cast<std::streamsize>(name.size() + 1));
      const auto& obs = img_obs[static_cast<size_t>(i)];
      const uint64_t num_points = static_cast<uint64_t>(obs.size());
      write_binary(f, num_points);
      for (const auto& point : obs) {
        const double x = point.u, y = point.v;
        const uint64_t point3d_id = static_cast<uint64_t>(point.point3d_id);
        write_binary(f, x);
        write_binary(f, y);
        write_binary(f, point3d_id);
      }
    }
    if (!f) {
      LOG(ERROR) << "Write failed for " << imgs_path;
      return false;
    }
  }
  LOG(INFO) << "write_colmap: wrote " << imgs_path;

  // ── points3D.bin / points3D.txt ──────────────────────────────────────────
  const std::string pts_path = sparse_dir + (text_format ? "/points3D.txt" : "/points3D.bin");
  if (text_format) {
    std::ofstream f(pts_path);
    if (!f.is_open()) {
      LOG(ERROR) << "Cannot write " << pts_path;
      return false;
    }
    f << "# 3D point list with one line of data per point:\n"
      << "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[]\n"
      << "# Number of points: " << colmap_points.size() << "\n";
    f << std::fixed << std::setprecision(6);
    for (const auto& pt : colmap_points) {
      f << pt.point3d_id << " " << pt.x << " " << pt.y << " " << pt.z << " "
        << static_cast<int>(pt.r) << " " << static_cast<int>(pt.g) << " " << static_cast<int>(pt.b)
        << " " << pt.mean_reproj_px;
      for (const auto& [img_id, pt2d_idx] : pt.track)
        f << " " << img_id << " " << pt2d_idx;
      f << "\n";
    }
  } else {
    std::ofstream f(pts_path, std::ios::binary);
    if (!f.is_open()) {
      LOG(ERROR) << "Cannot write " << pts_path;
      return false;
    }
    const uint64_t count = static_cast<uint64_t>(colmap_points.size());
    write_binary(f, count);
    for (const auto& pt : colmap_points) {
      const uint64_t point_id = static_cast<uint64_t>(pt.point3d_id);
      const double xyz[] = {pt.x, pt.y, pt.z};
      const uint8_t rgb[] = {pt.r, pt.g, pt.b};
      const uint64_t track_len = static_cast<uint64_t>(pt.track.size());
      write_binary(f, point_id);
      for (double value : xyz)
        write_binary(f, value);
      f.write(reinterpret_cast<const char*>(rgb), sizeof(rgb));
      write_binary(f, pt.mean_reproj_px);
      write_binary(f, track_len);
      for (const auto& [img_id, pt2d_idx] : pt.track) {
        const uint32_t image_id = static_cast<uint32_t>(img_id);
        const uint32_t point2d_idx = static_cast<uint32_t>(pt2d_idx);
        write_binary(f, image_id);
        write_binary(f, point2d_idx);
      }
    }
    if (!f) {
      LOG(ERROR) << "Write failed for " << pts_path;
      return false;
    }
  }
  LOG(INFO) << "write_colmap: wrote " << pts_path << " (" << colmap_points.size() << " points)";
  LOG(INFO) << "[timing] write_colmap reproj_eval observations=" << total_obs_for_reproj;
  return true;
}

int main(int argc, char* argv[]) {
  // The command-line parser removes consumed arguments from argv.
  const std::vector<std::string> original_command(argv, argv + argc);
  // google::InitGoogleLogging(argv[0]);
  std::string tracks_path;
  std::string project_path;
  std::string pairs_path;
  std::string geo_dir;
  std::string output_dir;
  std::string features_dir;
  std::string log_level;
  std::string debug_dir;
  int debug_interval = 1;
  int bundler_max_cameras = -1;
  int ba_grid_target = 1000;
  int ba_threads = 0;
  std::string global_ba_schedule = "growth";
  std::string ba_snapshot_dir;
  int ba_snapshot_max_cases = 0;
  int ba_snapshot_capture_failures = 0;
  bool text_format = false;
  int max_registered_images = 0;
  int init_min_inliers = 100;
  double init_max_forward_motion = 0.95;
  double init_min_angle_deg = 2.0;
  double init_min_median_angle_deg = 30.0;
  int resection_min_inliers = 30;
  CmdLine cmd("Incremental SfM: tracks IDC + project JSON + pairs + geo → poses");
  cmd.add(make_option('t', tracks_path, "tracks").doc("Path to .isat_tracks IDC"));
  cmd.add(make_option('p', project_path, "project").doc("Path to project JSON"));
  cmd.add(make_option('m', pairs_path, "pairs").doc("Path to pairs JSON (view graph)"));
  cmd.add(make_option('g', geo_dir, "geo").doc("Directory of .isat_geo files"));
  cmd.add(make_option('o', output_dir, "output").doc("Output directory"));
  cmd.add(make_option('f', features_dir, "features")
              .doc("Override .isat_feat directory for point RGB (default: auto-detect "
                   "work/feat next to tracks/geo)"));
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_option(0, debug_dir, "debug-dir")
              .doc("Directory for per-iteration Bundler snapshots (debug pose drift)"));
  cmd.add(make_option(0, debug_interval, "debug-interval")
              .doc("Write snapshot every N SfM iterations (default: 1, requires --debug-dir)"));
  cmd.add(make_option(0, bundler_max_cameras, "bundler-max-cameras")
              .doc("Subsample to at most N cameras in Bundler output (default: all)"));
  cmd.add(
      make_switch(0, "logical-tracks")
          .doc("Experimental fisheye split/merge after global BA (requires hierarchical tracks)"));
  cmd.add(make_switch(0, "pinhole-direct-match")
              .doc("Experimental: direct-match prebuilt tracks and final refinement for "
                   "pinhole/Brown cameras."));
  cmd.add(make_switch(0, "use-stored-relative-poses")
              .doc("Use accepted geometry relative poses for initialization and growth."));
  cmd.add(make_switch(0, "pinhole-track-resection")
              .doc("Use prebuilt-track resection for pinhole instead of direct-match PnP."));
  cmd.add(make_switch(0, "calibrated-tracks")
              .doc("Use prebuilt direct-match selection for pinhole/Brown, fisheye or mixed "
                   "projects; supports --logical-tracks."));
  std::string auto_intrinsics = "off";
  cmd.add(make_option(0, auto_intrinsics, "final-refinement-auto-intrinsics")
              .doc("Default-strategy final refinement: optimize automatically estimated "
                   "intrinsics in the last round with priors: on|off (default off)."));
  std::string verified_matches_path;
  cmd.add(make_option(0, verified_matches_path, "verified-matches")
              .doc("Verified-match graph (.isat_cg). Default: sibling of the tracks file."));
  std::string track_mode = "prebuilt";
  std::string initial_pair, initial_poses, save_initial_poses_path, pose_snapshots;
  std::string track_mode_config, weak_image_recovery, estimate_direct_initial;
  int random_seed = -1;
  cmd.add(make_option(0, track_mode, "track-mode")
              .doc("Fisheye track mode: prebuilt (default) or incremental."));
  cmd.add(make_option(0, initial_pair, "initial-pair")
              .doc("Use only the ordered initial image pair i,j (image indices)."));
  cmd.add(make_option(0, initial_poses, "initial-poses")
              .doc("JSON file with a shared initial pair and relative pose."));
  cmd.add(make_option(0, save_initial_poses_path, "save-initial-poses")
              .doc("Save the initial relative pose to a JSON file."));
  cmd.add(make_option(0, estimate_direct_initial, "estimate-direct-initial-poses")
              .doc("Estimate the --initial-pair pose from direct matches, save JSON and exit."));
  cmd.add(make_option(0, random_seed, "random-seed")
              .doc("Nonnegative seed for relative pose, PnP and triangulation sampling."));
  cmd.add(make_option(0, pose_snapshots, "pose-snapshots")
              .doc("Write JSON-lines pose snapshots after registrations and global BA."));
  cmd.add(make_option(0, track_mode_config, "track-mode-config")
              .doc("JSON configuration for incremental track mode."));
  cmd.add(make_option(0, weak_image_recovery, "weak-image-recovery")
              .doc("Fisheye image deregistration: off, colmap or weak."));
  const auto& refinement_cli = insight::sfm::fisheye_refinement_cli_options();
  std::vector<std::string> refinement_values;
  for (const auto& option : refinement_cli)
    refinement_values.emplace_back(option.default_value);
  for (size_t i = 0; i < refinement_cli.size(); ++i)
    cmd.add(make_option(0, refinement_values[i], refinement_cli[i].name)
                .doc(refinement_cli[i].doc));
  cmd.add(make_switch(0, "fix-intrinsics")
              .doc("Keep camera intrinsics fixed (do not optimize in BA). "));
  int flag_skip_2deg = 1;
  int flag_grid_subset = 1;
  int flag_fixed_pose = 1;
  cmd.add(make_option(0, flag_skip_2deg, "skip-2degree-tracks")
              .doc("Skip stable 2-view tracks from global BA (1=on [default], 0=off)."));
  cmd.add(make_option(0, flag_grid_subset, "ba-grid-subset")
              .doc("Grid-NMS BA subset selection (1=on [default], 0=off)."));
  cmd.add(make_option(0, ba_grid_target, "ba-grid-target")
              .doc("Target BA tracks per image for grid-NMS (default 1000)."));
  cmd.add(make_option(0, flag_fixed_pose, "ba-fixed-pose-skip")
              .doc("Fixed-pose Ceres solve for skipped tracks after global BA (1=on [default], "
                   "0=off)."));
  cmd.add(make_option(0, ba_threads, "ba-threads")
              .doc("Ceres num_threads for BA solves (default: 0 = use hardware concurrency)."));
  cmd.add(make_option(0, global_ba_schedule, "global-ba-schedule")
              .doc("Global BA schedule: growth (default), legacy, or adaptive (experimental)."));
  cmd.add(make_switch(0, "ba-snapshot")
              .doc("Write BA problems/results under a unique run below <output>/ba_snapshot/"));
  cmd.add(make_option(0, ba_snapshot_dir, "ba-snapshot-dir")
              .doc("Explicit root directory for per-call BA problem/result snapshots."));
  cmd.add(make_option(0, ba_snapshot_max_cases, "ba-snapshot-max-cases")
              .doc("Maximum BA snapshots to write (0=unlimited)."));
  cmd.add(make_option(0, ba_snapshot_capture_failures, "ba-snapshot-capture-failures")
              .doc("Keep failed BA problems too (1=on, 0=off)."));
  cmd.add(make_switch(0, "text").doc("Write COLMAP text (.txt); default is binary (.bin)."));
  cmd.add(make_option(0, max_registered_images, "max-registered-images")
              .doc("Early stop when registered image count reaches this cap (0=disabled)."));
  cmd.add(make_option(0, init_min_inliers, "init-min-inliers")
              .doc("Initial pair gate: minimum E-RANSAC inliers (default: 100)."));
  cmd.add(make_option(0, init_max_forward_motion, "init-max-forward-motion")
              .doc("Initial pair gate: max |tz|/||t|| forward-motion ratio (default: 0.95)."));
  cmd.add(make_option(0, init_min_angle_deg, "init-min-angle-deg")
              .doc("Initial pair gate: minimum per-point triangulation angle in degrees (default: "
                   "2.0)."));
  cmd.add(
      make_option(0, init_min_median_angle_deg, "init-min-median-angle-deg")
          .doc(
              "Initial pair gate: minimum median triangulation angle in degrees (default: 30.0)."));
  cmd.add(make_option(0, resection_min_inliers, "resection-min-inliers")
              .doc("Resection gate: minimum PnP RANSAC inliers to accept new image registration "
                   "(default: 30)."));
  cmd.add(make_switch('v', "verbose").doc("Verbose (INFO)"));
  cmd.add(make_switch('q', "quiet").doc("Quiet (ERROR only)"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (cmd.checkHelp(argv[0]))
    return 0;
  text_format = cmd.used("text");
  if (global_ba_schedule != "legacy" && global_ba_schedule != "growth" &&
      global_ba_schedule != "adaptive") {
    std::cerr << "Error: --global-ba-schedule must be legacy, growth, or adaptive\n";
    return 2;
  }
  if (tracks_path.empty() || project_path.empty() || pairs_path.empty() || geo_dir.empty() ||
      output_dir.empty()) {
    std::cerr << "Error: -t, -p, -m, -g, -o are required\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (ba_threads < 0) {
    std::cerr << "Error: --ba-threads must be >= 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (ba_snapshot_max_cases < 0 ||
      (ba_snapshot_capture_failures != 0 && ba_snapshot_capture_failures != 1)) {
    std::cerr << "Error: invalid BA snapshot option\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (cmd.used("ba-snapshot") && ba_snapshot_dir.empty())
    ba_snapshot_dir = (std::filesystem::path(output_dir) / "ba_snapshot").string();
  if (max_registered_images < 0) {
    std::cerr << "Error: --max-registered-images must be >= 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (init_min_inliers < 1) {
    std::cerr << "Error: --init-min-inliers must be >= 1\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (init_max_forward_motion <= 0.0 || init_max_forward_motion > 1.0) {
    std::cerr << "Error: --init-max-forward-motion must be in (0, 1]\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (init_min_angle_deg <= 0.0 || init_min_median_angle_deg <= 0.0) {
    std::cerr << "Error: --init-min-angle-deg and --init-min-median-angle-deg must be > 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (resection_min_inliers < 1) {
    std::cerr << "Error: --resection-min-inliers must be >= 1\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  insight::tools::apply_log_level(cmd.used('v'), cmd.used('q'), log_level);

  // Point colors: use --features if given, else auto-detect work/feat next to tracks/geo/output.
  features_dir = insight::export_util::resolve_features_dir(
      features_dir, {tracks_path, geo_dir, output_dir, project_path});
  if (features_dir.empty()) {
    LOG(INFO) << "No feature directory found; COLMAP/Bundler points will use gray RGB";
  } else if (insight::export_util::features_dir_has_colors(features_dir)) {
    LOG(INFO) << "Feature colors available in " << features_dir
              << " — will write real RGB to COLMAP/Bundler";
  } else {
    LOG(INFO) << "Feature directory " << features_dir
              << " has no colors blob; COLMAP/Bundler points will use gray RGB "
                 "(re-run isat_extract without --no-store-colors)";
  }

  ProjectData project;
  {
    ScopedTimer timer("load_project_data");
    if (!load_project_data(project_path, &project)) {
      LOG(ERROR) << "Failed to load project from " << project_path;
      return 1;
    }
  }
  {
    std::string camera_contract_reason;
    if (!check_default_sfm_camera_contract(project.cameras, nullptr, nullptr,
                                           &camera_contract_reason)) {
      LOG(ERROR) << camera_contract_reason;
      return 1;
    }
  }

  TrackStore store;
  std::vector<Eigen::Matrix3d> poses_R;
  std::vector<Eigen::Vector3d> poses_C;
  std::vector<bool> registered;
  IncrementalSfMOptions opts;
  opts.global_ba.max_iterations = 500;
  if (global_ba_schedule == "legacy")
    opts.global_ba.schedule = GlobalBASchedule::kLegacy;
  else if (global_ba_schedule == "adaptive")
    opts.global_ba.schedule = GlobalBASchedule::kAdaptive;
  opts.global_ba.ba_snapshot_dir = ba_snapshot_dir;
  opts.global_ba.ba_snapshot_max_cases = ba_snapshot_max_cases;
  opts.global_ba.ba_snapshot_capture_failures = ba_snapshot_capture_failures != 0;
  opts.global_ba.early_phase_max_cameras = 100;
  // Growth mode uses this early phase boundary. The experimental dynamic early BA also
  // uses it to begin checking intrinsics stability when the legacy schedule is selected.
  // Fisheye unlock extends the Brown schedule: n≥100 also releases k4.
  opts.global_ba.early_phase_global_only_images = 41;
  opts.global_ba.periodic_every_n_images = 100; ///< Late-phase fallback when periodic linear off.
  opts.global_ba.every_n_images =
      5; ///< Mid-phase fallback when mid_phase_global_linear_spacing is false.
  opts.global_ba.mid_phase_global_linear_spacing = true;
  opts.global_ba.mid_global_spacing_a = 5.0;
  opts.global_ba.mid_global_spacing_b = 0.12;
  // Late phase (n >= switch_after_n_images): full global every ceil(a+b*n) registrations after each
  // periodic global. Keep gap moderate when switch≈100 so long local-only runs do not precede one
  // huge joint solve (Schur complement indefinite / not PSD).
  opts.global_ba.periodic_global_spacing_a = 22.0;
  opts.global_ba.periodic_global_spacing_b = 0.06;
  // intermediate_loose_after_images: cleanup rounds (r>0) use looser Ceres tol once n_registered
  // hits this.
  opts.global_ba.intermediate_loose_after_images = 35;
  // ── Default-on optimisations (can be disabled via CLI --xxx 0) ─────────────
  opts.global_ba.skip_2degree_tracks = true;
  opts.global_ba.ba_grid_subset = true;
  opts.global_ba.ba_grid_target_per_image = 800;
  opts.global_ba.max_observations_per_track = 12;
  opts.global_ba.ba_fixed_pose_optimize_skipped = true;
  opts.intrinsics.focal_prior_weight = 1.f;
  // COLMAP-style initial two-view geometry gates.
  opts.init.min_num_inliers = init_min_inliers;
  opts.init.max_forward_motion = init_max_forward_motion;
  opts.init.min_angle_deg = init_min_angle_deg;
  opts.init.min_median_angle_deg = init_min_median_angle_deg;
  // Resection (incremental registration) gate: increase default from 9 to reduce false positives.
  opts.resection.min_inliers = resection_min_inliers;
  // Keep the candidate-count gate consistent with an explicitly relaxed PnP
  // inlier gate.  Otherwise --resection-min-inliers 8 would still hide every
  // image with fewer than the default 30 3D-2D correspondences until the
  // late no-candidate rescue path, and low-overlap sequence tails could never
  // be registered.
  if (cmd.used("resection-min-inliers")) {
    opts.resection.min_3d2d_count = std::min(opts.resection.min_3d2d_count, resection_min_inliers);
    LOG(INFO) << "--resection-min-inliers=" << resection_min_inliers
              << ": candidate minimum 3D-2D count=" << opts.resection.min_3d2d_count;
  }
  opts.max_registered_images = max_registered_images;
  // kBatchNeighbor: variable = batch cameras + newly triangulated points;
  // constant = top-K co-visible neighbors. Intrinsics are fixed in local BA.
  // Batch cameras: MAD tight rejection after local BA. Constant neighbors: default no gross delete
  // (set constant_cam_gross_outlier_px e.g. 80+ only if you want late-stage cleanup; low values
  // can strip too many constraints and worsen BA conditioning).
  opts.local_ba.enable = true;
  opts.local_ba.strategy = LocalBAStrategy::kBatchNeighbor;
  opts.local_ba.neighbor_k = 8; // co-visible anchor neighbors per batch camera
  opts.local_ba.switch_after_n_images = 100;
  opts.local_ba.constant_cam_gross_outlier_px = 0.0; ///< 0 = off (recommended default).
  opts.local_ba.constant_cam_gross_outlier_min_registered = 0;
  opts.local_ba.max_observations_per_track = 8;
  opts.local_ba.max_iterations = 250;
  opts.resection.backend = ResectionBackend::kPoseLib;
  if (ba_threads > 0) {
    opts.global_ba.solver_overrides.num_threads = ba_threads;
    LOG(INFO) << "Ceres BA num_threads=" << ba_threads;
  }
  opts.refine_logical_tracks = cmd.used("logical-tracks");
  opts.pinhole_direct_match = cmd.used("pinhole-direct-match");
  opts.pinhole_track_resection = cmd.used("pinhole-track-resection");
  opts.use_stored_relative_poses = cmd.used("use-stored-relative-poses");
  opts.calibrated_tracks = cmd.used("calibrated-tracks");
  opts.verified_matches_path = verified_matches_path;
  {
    std::string error;
    if (!insight::sfm::set_fisheye_refinement_option(
            &opts.final_refinement, "final-refinement-auto-intrinsics", auto_intrinsics, &error)) {
      std::cerr << "Error: " << error << "\n";
      return 1;
    }
  }
  {
    auto& mode = opts.track_mode;
    std::string error;
    if (track_mode == "prebuilt") {
      mode.mode = insight::sfm::TrackMode::kPrebuilt;
    } else if (track_mode == "incremental") {
      mode.mode = insight::sfm::TrackMode::kIncremental;
      if (opts.refine_logical_tracks)
        error = "--track-mode incremental conflicts with --logical-tracks";
    } else {
      error = "--track-mode must be prebuilt or incremental";
    }
    if (error.empty() && cmd.used("initial-pair") &&
        !insight::sfm::parse_initial_pair(initial_pair, &mode.initial_image0,
                                          &mode.initial_image1))
      error = "--initial-pair must be two distinct nonnegative image indices i,j";
    if (error.empty() && cmd.used("initial-poses")) {
      if (!insight::sfm::load_initial_poses(initial_poses, &mode.initial_poses, &error)) {
        error = "--initial-poses: " + error;
      } else if (mode.fixed_initial_pair() &&
                 (mode.initial_image0 != mode.initial_poses.image0 ||
                  mode.initial_image1 != mode.initial_poses.image1)) {
        error = "--initial-pair and --initial-poses specify different image pairs";
      } else {
        mode.has_initial_poses = true;
        mode.initial_image0 = mode.initial_poses.image0;
        mode.initial_image1 = mode.initial_poses.image1;
      }
    }
    if (error.empty() && cmd.used("random-seed")) {
      if (random_seed < 0)
        error = "--random-seed must be >= 0";
      mode.random_seed = random_seed;
    }
    if (error.empty() && cmd.used("track-mode-config")) {
      if (mode.mode != insight::sfm::TrackMode::kIncremental)
        error = "--track-mode-config requires --track-mode incremental";
      else if (!insight::sfm::load_incremental_track_options(track_mode_config, &mode.incremental,
                                                             &error))
        error = "--track-mode-config: " + error;
    }
    if (error.empty() && cmd.used("weak-image-recovery")) {
      if (weak_image_recovery == "off")
        mode.weak_image_recovery = insight::sfm::WeakImageRecovery::kOff;
      else if (weak_image_recovery == "colmap")
        mode.weak_image_recovery = insight::sfm::WeakImageRecovery::kColmap;
      else if (weak_image_recovery == "weak")
        mode.weak_image_recovery = insight::sfm::WeakImageRecovery::kWeak;
      else
        error = "--weak-image-recovery must be off, colmap or weak";
    }
    if (error.empty() && cmd.used("estimate-direct-initial-poses")) {
      if (estimate_direct_initial.empty() || !cmd.used("initial-pair") ||
          cmd.used("initial-poses"))
        error = "--estimate-direct-initial-poses requires --initial-pair and an output file, "
                "and cannot be combined with --initial-poses";
      else if (project.cameras.empty() ||
               !std::all_of(project.cameras.begin(), project.cameras.end(),
                            [](const camera::Intrinsics& K) {
                              return K.is_fisheye() && !K.is_equirectangular();
                            }))
        error = "--estimate-direct-initial-poses requires a project with only fisheye cameras";
    }
    if (!error.empty()) {
      std::cerr << "Error: " << error << "\n";
      return 1;
    }
    mode.save_initial_poses_path = save_initial_poses_path;
    mode.pose_snapshot_path = pose_snapshots;
    bool record = opts.pinhole_direct_match || opts.calibrated_tracks;
    for (const char* name : {"track-mode", "initial-pair", "initial-poses", "save-initial-poses",
                             "random-seed", "pose-snapshots", "track-mode-config",
                             "weak-image-recovery"})
      record = record || cmd.used(name);
    for (size_t i = 0; i < refinement_cli.size(); ++i) {
      if (!cmd.used(refinement_cli[i].name))
        continue;
      std::string refinement_error;
      if (!insight::sfm::set_fisheye_refinement_option(
              &opts.final_refinement, refinement_cli[i].name, refinement_values[i],
              &refinement_error)) {
        std::cerr << "Error: " << refinement_error << "\n";
        return 1;
      }
    }
    if (opts.final_refinement.enabled()) {
      opts.final_refinement.output_dir =
          (std::filesystem::path(output_dir) / "final_refinement").string();
      record = true;
    }
    if (record) {
      std::filesystem::create_directories(output_dir);
      mode.run_config_path = (std::filesystem::path(output_dir) / "run_config.json").string();
    }
  }
  if (cmd.used("fix-intrinsics")) {
    opts.global_ba.optimize_intrinsics = false;
    LOG(INFO) << "--fix-intrinsics: camera intrinsics will be held constant in all BA runs.";
  }
  // Apply CLI overrides (default 1; pass 0 to disable).
  opts.global_ba.skip_2degree_tracks = (flag_skip_2deg != 0);
  opts.global_ba.ba_grid_subset = (flag_grid_subset != 0);
  opts.global_ba.ba_fixed_pose_optimize_skipped = (flag_fixed_pose != 0);
  opts.global_ba.ba_grid_target_per_image = ba_grid_target;
  LOG(INFO) << "[opts] skip_2deg=" << opts.global_ba.skip_2degree_tracks
            << " grid_subset=" << opts.global_ba.ba_grid_subset
            << " grid_target=" << opts.global_ba.ba_grid_target_per_image
            << " max_obs_per_track(global/local)=" << opts.global_ba.max_observations_per_track
            << "/" << opts.local_ba.max_observations_per_track
            << " fixed_pose_skip=" << opts.global_ba.ba_fixed_pose_optimize_skipped;
  if (opts.global_ba.schedule == GlobalBASchedule::kLegacy) {
    LOG(INFO) << "[opts][ba_cadence] legacy: global every registration through n="
              << opts.local_ba.switch_after_n_images + 1
              << " | then local with periodic global gap=ceil(a+b*n), a="
              << opts.global_ba.periodic_global_spacing_a
              << " b=" << opts.global_ba.periodic_global_spacing_b;
  }
  if (opts.local_ba.constant_cam_gross_outlier_px > 0.0) {
    const int gross_min = opts.local_ba.constant_cam_gross_outlier_min_registered > 0
                              ? opts.local_ba.constant_cam_gross_outlier_min_registered
                              : opts.local_ba.switch_after_n_images;
    LOG(INFO) << "[opts][local_ba] const_neighbor_gross_reproj_px="
              << opts.local_ba.constant_cam_gross_outlier_px << " min_registered=" << gross_min;
  }

  // Per-iteration debug snapshots: write bundle.out + list.txt to debug_dir/iter_NNNN/
  if (!debug_dir.empty()) {
    std::filesystem::create_directories(debug_dir);
    opts.debug.snapshot_every_n_iters = (debug_interval > 0) ? debug_interval : 1;
    // Capture by value the data needed for writing (image_paths, cameras, image_to_camera_index).
    // poses_R/C and store are passed by const-ref from the pipeline.
    const std::vector<std::string> snap_image_paths = project.image_paths;
    const std::vector<camera::Intrinsics> snap_cameras = project.cameras;
    const std::vector<int> snap_img2cam = project.image_to_camera_index;
    const int snap_max_cams = bundler_max_cameras;
    const std::string snap_base = debug_dir;
    const std::string snap_features_dir = features_dir;
    opts.debug.on_snapshot =
        [snap_image_paths, snap_cameras, snap_img2cam, snap_max_cams, snap_base,
         snap_features_dir](int sfm_iter, int num_registered, const std::vector<Eigen::Matrix3d>& R,
                            const std::vector<Eigen::Vector3d>& C, const std::vector<bool>& reg,
                            const TrackStore& store) {
          std::ostringstream ss;
          ss << snap_base << "/iter_" << std::setw(4) << std::setfill('0') << sfm_iter;
          const std::string iter_dir = ss.str();
          std::filesystem::create_directories(iter_dir);
          write_bundler(iter_dir, snap_image_paths, R, C, reg, snap_cameras, snap_img2cam, store,
                        snap_max_cams, snap_features_dir, /*nest_under_bundler_subdir=*/false);
          LOG(INFO) << "[debug] iter=" << sfm_iter << " n_reg=" << num_registered << " snapshot → "
                    << iter_dir;
        };
    LOG(INFO) << "--debug-dir=" << debug_dir << "  interval=" << opts.debug.snapshot_every_n_iters
              << "  max_cameras="
              << (bundler_max_cameras > 0 ? std::to_string(bundler_max_cameras) : "all");
  }

#ifndef _WIN32
  if (opts.final_refinement.enabled() && !opts.final_refinement.resume_checkpoint.empty() &&
      opts.verified_matches_path.empty() && estimate_direct_initial.empty() &&
      !std::filesystem::exists(verified_matches_path_from_tracks(tracks_path))) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path self = fs::read_symlink("/proc/self/exe", ec);
    fs::path tool = ec ? fs::path() : self.parent_path() / "isat_tracks";
    std::vector<fs::path> candidates;
    auto add_parent = [&](const std::string& path, bool directory) {
      if (path.empty())
        return;
      fs::path p = fs::absolute(path);
      if (directory && p.filename().empty())
        p = p.parent_path();
      candidates.push_back(p.parent_path() / "match");
    };
    add_parent(geo_dir, true);
    add_parent(tracks_path, false);
    add_parent(project_path, false);
    add_parent(pairs_path, false);
    fs::path matches;
    for (const auto& c : candidates)
      if (fs::is_directory(c)) {
        matches = c;
        break;
      }
    if (!tool.empty() && fs::exists(tool) && !matches.empty() && !output_dir.empty()) {
      const fs::path recovered =
          fs::path(output_dir) / "final_refinement" / "recovered.isat_tracks";
      std::vector<std::string> args = {
          tool.string(), "-i", pairs_path,   "-m", matches.string(),   "-g",
          geo_dir,       "-l", project_path, "-o", recovered.string(), "--verified-matches-only"};
      if (opts.calibrated_tracks || opts.pinhole_direct_match)
        args.push_back("--calibrated-tracks");
      std::string command;
      for (const auto& arg : args) {
        if (!command.empty())
          command += ' ';
        command += '\'';
        for (char ch : arg) {
          if (ch == '\'')
            command += "'\\''";
          else
            command += ch;
        }
        command += '\'';
      }
      command += " >&2";
      LOG(INFO) << "Verified match graph is missing; rebuilding it from " << matches.string()
                << " and " << geo_dir;
      const int rc = std::system(command.c_str());
      const std::string graph = verified_matches_path_from_tracks(recovered.string());
      if (rc == 0 && fs::exists(graph)) {
        opts.verified_matches_path = graph;
      } else {
        LOG(ERROR) << "Failed to rebuild verified match graph for final refinement";
        return 1;
      }
    }
  }
#endif

  const std::string match_input =
      opts.verified_matches_path.empty() ? verified_matches_path_from_tracks(tracks_path)
                                         : opts.verified_matches_path;
  if (!estimate_direct_initial.empty()) {
    TrackStore input;
    std::vector<uint32_t> indices;
    FeatureCatalog catalog;
    VerifiedMatchIndex matches;
    if (!load_track_store_from_idc(tracks_path, &input, &indices) ||
        input.num_images() != project.num_images() || !catalog.extract(input)) {
      LOG(ERROR) << "Failed to load features for direct initial pose estimation";
      return 1;
    }
    for (size_t i = 0; i < indices.size(); ++i) {
      if (indices[i] != i) {
        LOG(ERROR) << "Track file image order differs from the project image order";
        return 1;
      }
    }
    input = TrackStore();
    if (!matches.open(match_input) || matches.num_images() != project.num_images()) {
      LOG(ERROR) << "Failed to open verified matches at " << match_input;
      return 1;
    }
    InitialPoses pose;
    int inliers = 0;
    set_sfm_random_seed(opts.track_mode.random_seed);
    const bool ok =
        estimate_direct_initial_pose(catalog, matches, project.cameras,
                                     project.image_to_camera_index, opts.track_mode.initial_image0,
                                     opts.track_mode.initial_image1, &pose, &inliers);
    set_sfm_random_seed(-1);
    if (!ok || !save_initial_poses(estimate_direct_initial, pose)) {
      LOG(ERROR) << "Failed to estimate or save direct initial poses";
      return 1;
    }
    LOG(INFO) << "Saved direct initial poses to " << estimate_direct_initial
              << " (inliers=" << inliers << ")";
    return 0;
  }

  json input_record;
  if (!opts.track_mode.run_config_path.empty()) {
    ScopedTimer timer("input_checksums");
    const auto start = std::chrono::steady_clock::now();
    json inputs = json::object();
    const std::vector<std::pair<std::string, std::string>> files = {
        {"tracks", tracks_path},
        {"project", project_path},
        {"pairs", pairs_path},
        {"verified_matches", match_input}};
    for (const auto& f : files) {
      std::error_code ec;
      if (!std::filesystem::exists(f.first == "verified_matches" ? match_input : f.second, ec) &&
          f.first == "verified_matches" &&
          opts.track_mode.mode == TrackMode::kPrebuilt) {
        inputs[f.first] = {{"path", f.second}, {"sha256", nullptr}};
        continue;
      }
      std::string hash;
      if (!sha256_file(f.second, &hash)) {
        LOG(ERROR) << "Failed to compute checksum of " << f.second;
        return 1;
      }
      inputs[f.first] = {{"path", f.second},
                         {"bytes", std::filesystem::file_size(f.second)},
                         {"sha256", hash}};
    }
    json cameras_json = json::array();
    for (const auto& K : project.cameras) {
      cameras_json.push_back({{"model", static_cast<int>(K.model)},
                              {"fx", K.fx}, {"fy", K.fy}, {"cx", K.cx}, {"cy", K.cy},
                              {"width", K.width}, {"height", K.height},
                              {"k1", K.k1}, {"k2", K.k2}, {"k3", K.k3}, {"k4", K.k4},
                              {"p1", K.p1}, {"p2", K.p2}, {"theta_max", K.theta_max},
                              {"fov_deg", K.fov_deg},
                              {"image_circle_cx", K.image_circle_cx},
                              {"image_circle_cy", K.image_circle_cy},
                              {"image_circle_radius", K.image_circle_radius}});
    }
    const json order = {{"image_paths", project.image_paths},
                        {"image_to_camera", project.image_to_camera_index}};
    input_record["inputs"] = inputs;
    input_record["image_order"] = order;
    input_record["image_order_sha256"] = sha256_string(order.dump());
    input_record["cameras"] = cameras_json;
    input_record["cameras_sha256"] = sha256_string(cameras_json.dump());
    input_record["feature_source"] = "initial_tracks";
    input_record["code"] = {{"version", INSIGHTAT_BUILD_VERSION},
                            {"commit", INSIGHTAT_BUILD_COMMIT},
                            {"dirty", INSIGHTAT_BUILD_DIRTY}};
    input_record["command"] = original_command;
    input_record["ba_threads"] = ba_threads;
    input_record["hardware_threads"] = std::thread::hardware_concurrency();
    input_record["global_ba_schedule"] = global_ba_schedule;
    input_record["ba_options"] = {{"skip_2degree_tracks", flag_skip_2deg},
                                  {"grid_subset", flag_grid_subset},
                                  {"grid_target", ba_grid_target},
                                  {"fixed_pose_skip", flag_fixed_pose}};
    const bool incremental = opts.track_mode.mode == TrackMode::kIncremental;
    std::string recovery = weak_image_recovery;
    if (recovery.empty())
      recovery = incremental ? "colmap" : "off";
    input_record["weak_image_recovery"] = recovery;
    input_record["checksum_seconds"] =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  }

  const auto pipeline_start = std::chrono::steady_clock::now();
  {
    ScopedTimer timer("run_incremental_sfm_pipeline");
    bool ok = false;
    ok = run_incremental_sfm_pipeline(tracks_path, pairs_path, geo_dir, &project.cameras,
                                      project.image_to_camera_index, opts, &store, &poses_R,
                                      &poses_C, &registered);
    if (!ok) {
      LOG(ERROR) << "Incremental SfM pipeline failed";
      return 1;
    }
  }
  json run_record;
  if (!opts.track_mode.run_config_path.empty()) {
    try {
      std::ifstream in(opts.track_mode.run_config_path);
      in >> run_record;
      in.close();
      run_record.update(input_record);
      run_record["pipeline_seconds"] =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - pipeline_start).count();
      run_record["registered_images"] =
          std::count(registered.begin(), registered.end(), true);
      run_record["triangulated_tracks"] = store.num_triangulated_tracks();
      run_record["valid_observations"] = store.num_valid_observations();
      std::ofstream out(opts.track_mode.run_config_path);
      out << run_record.dump(2) << "\n";
      if (!out)
        throw std::runtime_error("write failed");
    } catch (const std::exception& e) {
      LOG(ERROR) << "Failed to update " << opts.track_mode.run_config_path << ": " << e.what();
      return 1;
    }
  }

  int n_reg = 0;
  for (bool r : registered)
    if (r)
      ++n_reg;
  LOG(INFO) << "Registered " << n_reg << " / " << project.num_images() << " images";

  std::string out_path = output_dir;
  if (!out_path.empty() && out_path.back() != '/')
    out_path += '/';
  out_path += "poses.json";
  {
    ScopedTimer timer("write_poses_json");
    if (!write_poses_json(out_path, poses_R, poses_C, registered, project.cameras,
                          project.image_to_camera_index)) {
      LOG(ERROR) << "Failed to write poses";
      return 1;
    }
  }
  LOG(INFO) << "Wrote " << out_path;

  {
    ScopedTimer timer("write_bundler");
    write_bundler(output_dir, project.image_paths, poses_R, poses_C, registered, project.cameras,
                  project.image_to_camera_index, store, bundler_max_cameras, features_dir);
  }

  {
    ScopedTimer timer("write_colmap");
    write_colmap(output_dir, project.image_paths, poses_R, poses_C, registered, project.cameras,
                 project.image_to_camera_index, store, features_dir, text_format);
  }

  // ── Save TrackStore (3-D points + observation flags) to bundle dir ────────
  // Saved as tracks.isat_tracks in the same output directory so downstream
  // tools (test_sfm_diag2, isat_incremental_sfm re-run, …) can load it.
  // All tracks are written (including dead/outlier), track_flags preserves
  // kHasTriangulated so report tools can distinguish triangulated from raw.
  {
    const int n_imgs = project.num_images();
    std::vector<uint32_t> img_indices(static_cast<size_t>(n_imgs));
    for (int i = 0; i < n_imgs; ++i)
      img_indices[static_cast<size_t>(i)] = static_cast<uint32_t>(i);

    // ── Build embedded pose + intrinsics data (replaces poses.json) ─────────
    insight::sfm::SfMResultData sfm_pose;
    sfm_pose.pose_R.resize(static_cast<size_t>(n_imgs) * 9, 0.0f);
    sfm_pose.pose_C.resize(static_cast<size_t>(n_imgs) * 3, 0.0f);
    sfm_pose.registered.resize(static_cast<size_t>(n_imgs), 0);
    sfm_pose.cam_idx.resize(static_cast<size_t>(n_imgs), 0);

    for (int i = 0; i < n_imgs; ++i) {
      sfm_pose.registered[static_cast<size_t>(i)] = registered[static_cast<size_t>(i)] ? 1 : 0;
      sfm_pose.cam_idx[static_cast<size_t>(i)] =
          project.image_to_camera_index[static_cast<size_t>(i)];
      if (registered[static_cast<size_t>(i)]) {
        const auto& R = poses_R[static_cast<size_t>(i)];
        const auto& C = poses_C[static_cast<size_t>(i)];
        float* r = &sfm_pose.pose_R[static_cast<size_t>(i) * 9];
        r[0] = static_cast<float>(R(0, 0));
        r[1] = static_cast<float>(R(0, 1));
        r[2] = static_cast<float>(R(0, 2));
        r[3] = static_cast<float>(R(1, 0));
        r[4] = static_cast<float>(R(1, 1));
        r[5] = static_cast<float>(R(1, 2));
        r[6] = static_cast<float>(R(2, 0));
        r[7] = static_cast<float>(R(2, 1));
        r[8] = static_cast<float>(R(2, 2));
        float* c = &sfm_pose.pose_C[static_cast<size_t>(i) * 3];
        c[0] = static_cast<float>(C(0));
        c[1] = static_cast<float>(C(1));
        c[2] = static_cast<float>(C(2));
      }
    }

    sfm_pose.num_cameras = project.num_cameras();
    sfm_pose.intrinsics.resize(static_cast<size_t>(sfm_pose.num_cameras) * 11, 0.0f);
    sfm_pose.intrinsics_k4.resize(static_cast<size_t>(sfm_pose.num_cameras), 0.0f);
    sfm_pose.camera_model.resize(static_cast<size_t>(sfm_pose.num_cameras), 0);
    for (int ci = 0; ci < sfm_pose.num_cameras; ++ci) {
      const auto& K = project.cameras[static_cast<size_t>(ci)];
      float* k = &sfm_pose.intrinsics[static_cast<size_t>(ci) * 11];
      k[0] = static_cast<float>(K.fx);
      k[1] = static_cast<float>(K.fy);
      k[2] = static_cast<float>(K.cx);
      k[3] = static_cast<float>(K.cy);
      k[4] = static_cast<float>(K.width);
      k[5] = static_cast<float>(K.height);
      k[6] = static_cast<float>(K.k1);
      k[7] = static_cast<float>(K.k2);
      k[8] = static_cast<float>(K.k3);
      k[9] = static_cast<float>(K.p1);
      k[10] = static_cast<float>(K.p2);
      sfm_pose.intrinsics_k4[static_cast<size_t>(ci)] = static_cast<float>(K.k4);
      sfm_pose.camera_model[static_cast<size_t>(ci)] =
          K.is_equirectangular() ? 2u : (K.is_fisheye() ? 1u : 0u);
    }

    TrackSaveOptions sfm_opts;
    sfm_opts.is_sfm_result = true;
    sfm_opts.num_registered_images = n_reg;
    sfm_opts.sfm_pose = &sfm_pose;
    if (!opts.track_mode.run_config_path.empty()) {
      sfm_opts.track_mode =
          opts.track_mode.mode == TrackMode::kIncremental ? "incremental" : "prebuilt";
      json metadata = json::object();
      for (const char* key : {"incremental", "triangulation", "inputs", "image_order_sha256",
                              "cameras_sha256", "code", "random_seed", "initial_pair"})
        if (run_record.contains(key))
          metadata[key] = run_record[key];
      sfm_opts.track_mode_metadata = metadata.dump();
      sfm_opts.only_valid_triangulated = opts.track_mode.mode == TrackMode::kIncremental;
    }
    // num_triangulated / num_inlier auto-counted in save_track_store_to_idc

    const std::string tracks_out = output_dir + "/tracks.isat_tracks";
    {
      ScopedTimer timer("save_track_store_to_idc");
      if (save_track_store_to_idc(store, img_indices, tracks_out,
                                  /*view_graph=*/nullptr, &sfm_opts)) {
        LOG(INFO) << "Saved TrackStore → " << tracks_out << " (with " << n_reg
                  << " embedded poses, " << sfm_pose.num_cameras << " cameras)";
      } else {
        LOG(ERROR) << "Failed to save TrackStore to " << tracks_out;
      }
    }
  }

  {
    store.rebuild_image_n_tri();
    const int min_support = std::max(1, opts.resection.min_3d2d_count);
    int remaining_expandable = 0;
    for (int i = 0; i < project.num_images(); ++i) {
      if (registered[static_cast<size_t>(i)])
        continue;
      if (store.image_tri_count(i) >= min_support)
        ++remaining_expandable;
    }
    json growth = {{"registered_images", n_reg},
                   {"input_images", project.num_images()},
                   {"remaining_expandable_images", remaining_expandable},
                   {"min_3d2d_count", min_support}};
    const std::filesystem::path growth_path =
        std::filesystem::path(output_dir) / "growth.json";
    std::ofstream gf(growth_path);
    gf << growth.dump(2) << "\n";
    if (!gf)
      LOG(WARNING) << "Failed to write " << growth_path.string();
    else
      LOG(INFO) << "Wrote " << growth_path.string() << " remaining_expandable_images="
                << remaining_expandable;
  }

  insight::tools::print_event(insight::tools::make_event(
      "incremental_sfm.complete", true,
      {{"output", output_dir},
       {"registered_images", n_reg},
       {"input_images", project.num_images()},
       {"poses", out_path}}));
  return 0;
}
