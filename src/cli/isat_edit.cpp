/**
 * isat_edit - Editor-side triangulation, Sim3 alignment and GCP bundle adjustment.
 *
 *   isat_edit assist      --sparse DIR --session FILE --image-id ID --u U --v V
 *   isat_edit observe     --sparse DIR --session FILE --image-id ID --u U --v V
 *                         [--gcp-id ID] [--tie-id ID]
 *   isat_edit add-gcp     --sparse DIR --session FILE --name NAME --x X --y Y --z Z
 *   isat_edit triangulate --sparse DIR --session FILE [--gcp-id ID] [--tie-id ID]
 *   isat_edit refine      --sparse DIR --session FILE --gcp-id ID
 *   isat_edit align       --sparse DIR --session FILE [--out-session FILE]
 *   isat_edit ba          --sparse DIR --session FILE [--out-session FILE]
 *
 * --project / --out-project are aliases of --session / --out-session.
 *
 * stdout is reserved for ISAT_EVENT lines.
 */

#include "cli_events.h"
#include "cli_logging.h"
#include "cmdLine/cmdLine.h"
#include "colmap_sparse_io.h"

#include "algorithm/modules/camera/camera_utils.h"
#include "algorithm/modules/sfm/bundle_adjustment_analytic.h"
#include "algorithm/modules/sfm/gcp_alignment.h"
#include "algorithm/modules/sfm/incremental_triangulation.h"

#include <nlohmann/json.hpp>

#include <Eigen/Geometry>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using json = nlohmann::json;
using namespace insight;
using namespace insight::sfm;
namespace fs = std::filesystem;

namespace {

void print_event(const json& j) { insight::tools::print_event(j); }

void emit_progress(const std::string& step, double fraction, const std::string& message) {
  print_event({{"type", "progress"},
               {"ok", true},
               {"data", {{"step", step}, {"fraction", fraction}, {"message", message}}}});
}

void emit_fail(const std::string& type, const std::string& error,
               const std::string& code = "run_failed") {
  print_event(insight::tools::make_event(type, false, json::object(), error, code));
}

void print_edit_help() {
  insight::tools::print_help(
      "isat_edit - headless tie-point and control-point editing\n\n"
      "Usage:\n"
      "  isat_edit --help\n"
      "  isat_edit assist      --sparse DIR --project FILE --image-id ID --u U --v V\n"
      "  isat_edit observe     --sparse DIR --project FILE --image-id ID --u U --v V "
      "[--gcp-id ID] [--tie-id ID]\n"
      "  isat_edit add-gcp     --sparse DIR --project FILE --name NAME --x X --y Y --z Z "
      "[--type full|horizontal|vertical|check]\n"
      "  isat_edit triangulate --sparse DIR --project FILE [--gcp-id ID] [--tie-id ID]\n"
      "  isat_edit refine      --sparse DIR --project FILE --gcp-id ID\n"
      "  isat_edit align       --sparse DIR --project FILE\n"
      "  isat_edit ba          --sparse DIR --project FILE\n\n"
      "Observations are image pixel coordinates (image_id, u, v), not Viewer screen pixels.\n"
      "--session is an alias of --project. Runtime stdout is ISAT_EVENT only.\n");
}

json* find_gcp(json* session, int gcp_id) {
  if (!session || gcp_id <= 0)
    return nullptr;
  for (auto& gcp : (*session)["control_points"]) {
    if (gcp.value("id", -1) == gcp_id)
      return &gcp;
  }
  return nullptr;
}

int next_gcp_id(const json& session) {
  int next = 1;
  for (const auto& gcp : session["control_points"])
    next = std::max(next, gcp.value("id", 0) + 1);
  return next;
}

BAControlType parse_control_type(const std::string& type);

json load_json_file(const std::string& path, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error)
      *error = "cannot open " + path;
    return json();
  }
  try {
    json j;
    in >> j;
    return j;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    return json();
  }
}

bool save_json_file(const std::string& path, const json& j, std::string* error) {
  fs::create_directories(fs::path(path).parent_path());
  std::ofstream out(path);
  if (!out) {
    if (error)
      *error = "cannot write " + path;
    return false;
  }
  out << j.dump(2);
  return true;
}

json ensure_session(json session, const std::string& sparse) {
  if (!session.is_object())
    session = json::object();
  session["format"] = "isat_viewer_project_v1";
  if (!session.contains("sparse_dir") || session["sparse_dir"].get<std::string>().empty())
    session["sparse_dir"] = sparse;
  if (!session.contains("tie_edits") || !session["tie_edits"].is_object())
    session["tie_edits"] = {
        {"deleted", json::array()}, {"modified", json::array()}, {"added", json::array()}};
  if (!session.contains("control_points") || !session["control_points"].is_array())
    session["control_points"] = json::array();
  if (!session.contains("aligned"))
    session["aligned"] = false;
  return session;
}

const ColmapImage* find_image(const ColmapSparseModel& model, int image_id) {
  for (const auto& image : model.images) {
    if (image.id == image_id)
      return &image;
  }
  return nullptr;
}

bool observation_uv(const ColmapSparseModel& model, int image_id, uint32_t point2d_idx, double* u,
                    double* v) {
  const ColmapImage* image = find_image(model, image_id);
  if (!image || point2d_idx >= image->points2d.size())
    return false;
  *u = image->points2d[point2d_idx].u;
  *v = image->points2d[point2d_idx].v;
  return true;
}

struct EditObservation {
  int image_id = 0;
  double u = 0.0;
  double v = 0.0;
};

bool project_world(const ColmapSparseModel& model, const ColmapImage& image,
                   const Eigen::Vector3d& xyz, double* u, double* v, double* depth) {
  auto cam_it = model.cameras.find(image.camera_id);
  if (cam_it == model.cameras.end())
    return false;
  const camera::Intrinsics& K = cam_it->second.K;
  const Eigen::Vector3d xc = image.R * (xyz - image.C);
  if (!(xc.z() > 1e-9))
    return false;
  double xd = 0.0, yd = 0.0;
  camera::apply_distortion(xc.x() / xc.z(), xc.y() / xc.z(), K, &xd, &yd);
  *u = K.fx * xd + K.cx;
  *v = K.fy * yd + K.cy;
  if (depth)
    *depth = xc.z();
  return std::isfinite(*u) && std::isfinite(*v);
}

bool estimate_depth_xyz(const ColmapSparseModel& model, int image_id, double u, double v,
                        Eigen::Vector3d* xyz, double* pixel_error) {
  const ColmapImage* image = find_image(model, image_id);
  if (!image)
    return false;
  auto cam_it = model.cameras.find(image->camera_id);
  if (cam_it == model.cameras.end())
    return false;
  const camera::Intrinsics& K = cam_it->second.K;
  double best_depth = -1.0;
  double best_score = 1e300;
  std::vector<double> depths;
  depths.reserve(model.points.size() / 8 + 1);
  const size_t step = std::max<size_t>(1, model.points.size() / 4000);
  for (size_t i = 0; i < model.points.size(); i += step) {
    double pu = 0.0, pv = 0.0, depth = 0.0;
    if (!project_world(model, *image, model.points[i].xyz, &pu, &pv, &depth))
      continue;
    if (pu < 0 || pv < 0 || pu > K.width || pv > K.height)
      continue;
    depths.push_back(depth);
    const double d = std::hypot(pu - u, pv - v);
    if (d < best_score) {
      best_score = d;
      best_depth = depth;
    }
  }
  if (best_depth <= 0.0 || best_score > 40.0) {
    if (depths.empty())
      return false;
    std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
    best_depth = depths[depths.size() / 2];
  }
  double u_undist = u, v_undist = v;
  if (K.has_distortion())
    camera::undistort_point(K, u, v, &u_undist, &v_undist);
  const Eigen::Vector3d ray_c((u_undist - K.cx) / K.fx, (v_undist - K.cy) / K.fy, 1.0);
  *xyz = image->C + image->R.transpose() * (ray_c * best_depth);
  if (pixel_error)
    *pixel_error = best_score;
  return xyz->allFinite();
}

json candidate_images_json(const ColmapSparseModel& model, const Eigen::Vector3d& xyz,
                           int current_id) {
  const ColmapImage* current = find_image(model, current_id);
  json arr = json::array();
  for (const auto& image : model.images) {
    double u = 0.0, v = 0.0, depth = 0.0;
    if (!project_world(model, image, xyz, &u, &v, &depth))
      continue;
    auto cam_it = model.cameras.find(image.camera_id);
    if (cam_it == model.cameras.end())
      continue;
    const auto& K = cam_it->second.K;
    if (u < -0.05 * K.width || v < -0.05 * K.height || u > 1.05 * K.width || v > 1.05 * K.height)
      continue;
    double angle = 0.0;
    if (current) {
      const Eigen::Vector3d a = xyz - current->C;
      const Eigen::Vector3d b = xyz - image.C;
      const double na = a.norm();
      const double nb = b.norm();
      if (na > 1e-12 && nb > 1e-12) {
        const double dot = std::max(-1.0, std::min(1.0, a.dot(b) / (na * nb)));
        angle = std::acos(dot) * 180.0 / 3.14159265358979323846;
      }
    }
    arr.push_back({{"image_id", image.id},
                   {"imageId", image.id},
                   {"name", image.name},
                   {"u", u},
                   {"v", v},
                   {"angle", angle},
                   {"current", image.id == current_id}});
  }
  std::sort(arr.begin(), arr.end(), [](const json& a, const json& b) {
    if (a.value("current", false) != b.value("current", false))
      return a.value("current", false);
    return a.value("angle", 0.0) > b.value("angle", 0.0);
  });
  return arr;
}

bool triangulate_observations(const ColmapSparseModel& model,
                              const std::vector<EditObservation>& obs, Eigen::Vector3d* xyz) {
  std::vector<Eigen::Matrix3d> R_list;
  std::vector<Eigen::Vector3d> C_list;
  std::vector<Eigen::Vector2d> rays;
  std::vector<camera::Intrinsics> Ks;
  std::vector<double> us, vs;
  for (const auto& o : obs) {
    const ColmapImage* image = find_image(model, o.image_id);
    if (!image)
      continue;
    auto cam_it = model.cameras.find(image->camera_id);
    if (cam_it == model.cameras.end())
      continue;
    const camera::Intrinsics& K = cam_it->second.K;
    double u_undist = o.u, v_undist = o.v;
    if (K.has_distortion())
      camera::undistort_point(K, o.u, o.v, &u_undist, &v_undist);
    R_list.push_back(image->R);
    C_list.push_back(image->C);
    rays.emplace_back((u_undist - K.cx) / K.fx, (v_undist - K.cy) / K.fy);
    Ks.push_back(K);
    us.push_back(o.u);
    vs.push_back(o.v);
  }
  if (R_list.size() < 2)
    return false;
  RobustTriangulationOptions opt;
  RobustTriangulationResult result;
  if (!robust_triangulate_point_multiview(R_list, C_list, rays, Ks, us, vs, opt, &result) ||
      !result.success)
    return false;
  *xyz = result.X;
  return xyz->allFinite();
}

std::vector<EditObservation> json_observations(const json& arr) {
  std::vector<EditObservation> out;
  if (!arr.is_array())
    return out;
  for (const auto& item : arr) {
    EditObservation o;
    o.image_id = item.value("image_id", item.value("imageId", 0));
    o.u = item.value("u", 0.0);
    o.v = item.value("v", 0.0);
    if (o.image_id > 0)
      out.push_back(o);
  }
  return out;
}

json observations_to_json(const std::vector<EditObservation>& obs) {
  json arr = json::array();
  for (const auto& o : obs)
    arr.push_back({{"image_id", o.image_id}, {"u", o.u}, {"v", o.v}});
  return arr;
}

void apply_session_to_model(const json& session, ColmapSparseModel* model) {
  std::unordered_set<int> deleted;
  if (session.contains("tie_edits") && session["tie_edits"].contains("deleted")) {
    for (const auto& id : session["tie_edits"]["deleted"])
      deleted.insert(id.get<int>());
  }

  auto apply_modified = [&](const json& item) {
    const int source_index = item.value("source_index", -1);
    const int64_t point_id = item.value("point_id", source_index >= 0 ? source_index + 1 : -1);
    for (size_t pi = 0; pi < model->points.size(); ++pi) {
      auto& pt = model->points[pi];
      if (source_index >= 0) {
        if (static_cast<int>(pi) != source_index)
          continue;
      } else if (pt.id != point_id) {
        continue;
      }
      if (item.contains("xyz") && item["xyz"].is_array() && item["xyz"].size() == 3)
        pt.xyz = Eigen::Vector3d(item["xyz"][0], item["xyz"][1], item["xyz"][2]);
      if (item.contains("observations")) {
        pt.track.clear();
        for (const auto& o : json_observations(item["observations"])) {
          ColmapImage* image = nullptr;
          for (auto& im : model->images) {
            if (im.id == o.image_id) {
              image = &im;
              break;
            }
          }
          if (!image)
            continue;
          ColmapObservation obs;
          obs.u = o.u;
          obs.v = o.v;
          obs.point3d_id = pt.id;
          image->points2d.push_back(obs);
          ColmapTrackElement el;
          el.image_id = o.image_id;
          el.point2d_idx = static_cast<uint32_t>(image->points2d.size() - 1);
          pt.track.push_back(el);
        }
      }
      break;
    }
  };

  if (session.contains("tie_edits") && session["tie_edits"].contains("modified")) {
    for (const auto& item : session["tie_edits"]["modified"])
      apply_modified(item);
  }

  int64_t next_id = 1;
  for (const auto& pt : model->points)
    next_id = std::max(next_id, pt.id + 1);

  if (session.contains("tie_edits") && session["tie_edits"].contains("added")) {
    for (const auto& item : session["tie_edits"]["added"]) {
      if (item.value("deleted", false))
        continue;
      if (!item.contains("xyz") || !item["xyz"].is_array() || item["xyz"].size() != 3)
        continue;
      ColmapPoint3D pt;
      pt.id = next_id++;
      pt.xyz = Eigen::Vector3d(item["xyz"][0], item["xyz"][1], item["xyz"][2]);
      for (const auto& o : json_observations(item.value("observations", json::array()))) {
        for (auto& im : model->images) {
          if (im.id != o.image_id)
            continue;
          ColmapObservation obs;
          obs.u = o.u;
          obs.v = o.v;
          obs.point3d_id = pt.id;
          im.points2d.push_back(obs);
          ColmapTrackElement el;
          el.image_id = o.image_id;
          el.point2d_idx = static_cast<uint32_t>(im.points2d.size() - 1);
          pt.track.push_back(el);
        }
      }
      model->points.push_back(std::move(pt));
    }
  }

  if (!deleted.empty()) {
    std::vector<ColmapPoint3D> kept;
    kept.reserve(model->points.size());
    for (size_t i = 0; i < model->points.size(); ++i) {
      if (deleted.count(static_cast<int>(i)))
        continue;
      kept.push_back(std::move(model->points[i]));
    }
    model->points.swap(kept);
  }
}

int run_triangulate(ColmapSparseModel* model, json* session, std::string* error, int gcp_id,
                    const std::string& tie_id) {
  emit_progress("triangulate", 0.05, "triangulating edited points");
  int updated = 0;
  int failed = 0;
  auto& ties = (*session)["tie_edits"];
  const bool filter_gcp = gcp_id > 0;
  const bool filter_tie = !tie_id.empty();
  auto triangulate_item = [&](json& item) {
    auto obs = json_observations(item.value("observations", json::array()));
    if (obs.size() < 2)
      return;
    Eigen::Vector3d xyz;
    if (!triangulate_observations(*model, obs, &xyz)) {
      ++failed;
      return;
    }
    item["xyz"] = {xyz.x(), xyz.y(), xyz.z()};
    item["dirty"] = false;
    ++updated;
  };
  if (!filter_gcp && ties.contains("modified")) {
    for (auto& item : ties["modified"]) {
      if (filter_tie && item.value("id", "") != tie_id)
        continue;
      triangulate_item(item);
    }
  }
  if (!filter_gcp && ties.contains("added")) {
    for (auto& item : ties["added"]) {
      if (item.value("deleted", false))
        continue;
      if (filter_tie && item.value("id", "") != tie_id)
        continue;
      triangulate_item(item);
    }
  }
  if (!filter_tie) {
    for (auto& gcp : (*session)["control_points"]) {
      if (filter_gcp && gcp.value("id", 0) != gcp_id)
        continue;
      auto obs = json_observations(gcp.value("observations", json::array()));
      if (obs.size() < 2)
        continue;
      Eigen::Vector3d xyz;
      if (!triangulate_observations(*model, obs, &xyz)) {
        ++failed;
        continue;
      }
      gcp["xyz_recon"] = {xyz.x(), xyz.y(), xyz.z()};
      gcp["dirty"] = false;
      ++updated;
    }
  }
  if (failed > 0) {
    if (error)
      *error = "triangulation failed for edited observations";
    return -1;
  }
  if (!filter_gcp && !filter_tie)
    apply_session_to_model(*session, model);
  emit_progress("triangulate", 1.0, "done");
  return updated;
}

int run_assist(const ColmapSparseModel& model, json* session, int image_id, double u, double v,
               int gcp_id, std::string* error) {
  emit_progress("assist", 0.1, "estimating depth");
  Eigen::Vector3d xyz;
  double pixel_error = 0.0;
  bool used_recon = false;
  if (gcp_id > 0) {
    for (const auto& gcp : (*session)["control_points"]) {
      if (gcp.value("id", 0) != gcp_id)
        continue;
      if (gcp.contains("xyz_recon") && gcp["xyz_recon"].is_array() &&
          gcp["xyz_recon"].size() == 3 &&
          json_observations(gcp.value("observations", json::array())).size() >= 2) {
        xyz = Eigen::Vector3d(gcp["xyz_recon"][0], gcp["xyz_recon"][1], gcp["xyz_recon"][2]);
        used_recon = true;
      }
      break;
    }
  }
  if (!used_recon && !estimate_depth_xyz(model, image_id, u, v, &xyz, &pixel_error)) {
    if (error)
      *error = "depth estimation failed";
    return -1;
  }
  emit_progress("assist", 0.6, "projecting candidate images");
  json candidates = candidate_images_json(model, xyz, image_id);
  (*session)["assist"] = {{"gcp_id", gcp_id},
                          {"image_id", image_id},
                          {"u", u},
                          {"v", v},
                          {"xyz", {xyz.x(), xyz.y(), xyz.z()}},
                          {"pixel_error", pixel_error},
                          {"candidates", candidates}};
  emit_progress("assist", 1.0, "done");
  return static_cast<int>(candidates.size());
}

int run_observe(const ColmapSparseModel& model, json* session, int gcp_id,
                const std::string& tie_id, int image_id, double u, double v, std::string* error) {
  if (image_id <= 0) {
    if (error)
      *error = "--image-id --u --v are required";
    return -1;
  }
  if (!find_image(model, image_id)) {
    if (error)
      *error = "image_id not found in sparse model";
    return -1;
  }
  json obs = {{"image_id", image_id}, {"u", u}, {"v", v}};
  if (gcp_id > 0) {
    json* gcp = find_gcp(session, gcp_id);
    if (!gcp) {
      if (error)
        *error = "control point not found";
      return -1;
    }
    if (!gcp->contains("observations") || !(*gcp)["observations"].is_array())
      (*gcp)["observations"] = json::array();
    bool replaced = false;
    for (auto& existing : (*gcp)["observations"]) {
      if (existing.value("image_id", existing.value("imageId", 0)) == image_id) {
        existing = obs;
        replaced = true;
        break;
      }
    }
    if (!replaced)
      (*gcp)["observations"].push_back(obs);
    (*session)["last_observation"] = {
        {"gcp_id", gcp_id}, {"image_id", image_id}, {"u", u}, {"v", v}};
    return static_cast<int>((*gcp)["observations"].size());
  }
  if (tie_id.empty()) {
    if (error)
      *error = "--gcp-id or --tie-id is required";
    return -1;
  }
  if (!(*session)["tie_edits"].contains("modified") ||
      !(*session)["tie_edits"]["modified"].is_array())
    (*session)["tie_edits"]["modified"] = json::array();
  json* target = nullptr;
  for (auto& item : (*session)["tie_edits"]["modified"]) {
    if (std::to_string(item.value("point_id", -1)) == tie_id ||
        std::to_string(item.value("source_index", -1)) == tie_id) {
      target = &item;
      break;
    }
  }
  if (!target) {
    (*session)["tie_edits"]["modified"].push_back(
        {{"point_id", std::atoi(tie_id.c_str())}, {"observations", json::array()}});
    target = &(*session)["tie_edits"]["modified"].back();
  }
  if (!target->contains("observations") || !(*target)["observations"].is_array())
    (*target)["observations"] = json::array();
  (*target)["observations"].push_back(obs);
  (*session)["last_observation"] = {{"tie_id", tie_id}, {"image_id", image_id}, {"u", u}, {"v", v}};
  return static_cast<int>((*target)["observations"].size());
}

int run_add_gcp(json* session, const std::string& name, double x, double y, double z,
                const std::string& type, std::string* error) {
  if (name.empty()) {
    if (error)
      *error = "--name is required";
    return -1;
  }
  std::string gcp_type = type.empty() ? "full" : type;
  if (gcp_type != "full" && gcp_type != "horizontal" && gcp_type != "vertical" &&
      gcp_type != "check") {
    if (error)
      *error = "--type must be full, horizontal, vertical, or check";
    return -1;
  }
  const int id = next_gcp_id(*session);
  (*session)["control_points"].push_back({{"id", id},
                                          {"name", name},
                                          {"xyz", {x, y, z}},
                                          {"type", gcp_type},
                                          {"observations", json::array()}});
  (*session)["next_gcp_id"] = id + 1;
  (*session)["last_gcp_id"] = id;
  return id;
}

int run_refine(const ColmapSparseModel& model, json* session, int gcp_id, std::string* error) {
  emit_progress("refine", 0.1, "building single-point BA");
  json* gcp = nullptr;
  for (auto& item : (*session)["control_points"]) {
    if (item.value("id", 0) == gcp_id) {
      gcp = &item;
      break;
    }
  }
  if (!gcp) {
    if (error)
      *error = "control point not found";
    return -1;
  }
  auto obs = json_observations(gcp->value("observations", json::array()));
  if (obs.size() < 2) {
    if (error)
      *error = "refine needs at least 2 observations";
    return -1;
  }
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  if (gcp->contains("xyz_recon") && (*gcp)["xyz_recon"].is_array() &&
      (*gcp)["xyz_recon"].size() == 3)
    xyz = Eigen::Vector3d((*gcp)["xyz_recon"][0], (*gcp)["xyz_recon"][1], (*gcp)["xyz_recon"][2]);
  else if (!triangulate_observations(model, obs, &xyz)) {
    if (error)
      *error = "cannot initialize point for refine";
    return -1;
  }

  BAInput input;
  input.optimize_intrinsics = false;
  std::unordered_map<int, int> image_id_to_index;
  std::unordered_map<int, int> camera_id_to_index;
  for (const auto& o : obs) {
    const ColmapImage* image = find_image(model, o.image_id);
    if (!image || image_id_to_index.count(image->id))
      continue;
    image_id_to_index[image->id] = static_cast<int>(input.poses_R.size());
    input.poses_R.push_back(image->R);
    input.poses_C.push_back(image->C);
    input.fix_pose.push_back(true);
    if (!camera_id_to_index.count(image->camera_id)) {
      camera_id_to_index[image->camera_id] = static_cast<int>(input.cameras.size());
      auto it = model.cameras.find(image->camera_id);
      input.cameras.push_back(it == model.cameras.end() ? camera::Intrinsics{} : it->second.K);
    }
    input.image_camera_index.push_back(camera_id_to_index[image->camera_id]);
  }
  input.points3d.push_back(xyz);
  for (const auto& o : obs) {
    auto it = image_id_to_index.find(o.image_id);
    if (it == image_id_to_index.end())
      continue;
    BAObservation ba_obs;
    ba_obs.image_index = it->second;
    ba_obs.point_index = 0;
    ba_obs.u = o.u;
    ba_obs.v = o.v;
    input.observations.push_back(ba_obs);
  }
  if (session->value("aligned", false) && gcp->value("type", "full") != "check" &&
      gcp->contains("xyz") && (*gcp)["xyz"].is_array() && (*gcp)["xyz"].size() == 3) {
    BAControlConstraint cc;
    cc.point_index = 0;
    cc.type = parse_control_type(gcp->value("type", "full"));
    cc.xyz = Eigen::Vector3d((*gcp)["xyz"][0], (*gcp)["xyz"][1], (*gcp)["xyz"][2]);
    cc.covariance = Eigen::Matrix3d::Zero();
    if (gcp->contains("sigma") && (*gcp)["sigma"].is_array() && (*gcp)["sigma"].size() >= 3) {
      cc.covariance(0, 0) = std::pow((*gcp)["sigma"][0].get<double>(), 2);
      cc.covariance(1, 1) = std::pow((*gcp)["sigma"][1].get<double>(), 2);
      cc.covariance(2, 2) = std::pow((*gcp)["sigma"][2].get<double>(), 2);
    }
    input.control_constraints.push_back(cc);
  }
  if (input.observations.size() < 2) {
    if (error)
      *error = "refine has too few valid observations";
    return -1;
  }
  emit_progress("refine", 0.4, "solving single-point BA");
  BAResult result;
  if (!global_bundle_ceres(input, &result, 50) || !result.success || result.points3d.empty()) {
    if (error)
      *error = "single-point BA failed";
    return -1;
  }
  const auto& refined = result.points3d.front();
  (*gcp)["xyz_recon"] = {refined.x(), refined.y(), refined.z()};
  (*gcp)["dirty"] = false;
  emit_progress("refine", 1.0, "done");
  return static_cast<int>(input.observations.size());
}

void bake_session_edits(json* session) {
  (*session)["tie_edits"] = {
      {"deleted", json::array()}, {"modified", json::array()}, {"added", json::array()}};
}

int run_align(ColmapSparseModel* model, json* session, std::string* error) {
  emit_progress("align", 0.1, "collecting control correspondences");
  apply_session_to_model(*session, model);
  std::vector<Eigen::Vector3d> src, dst;
  for (const auto& gcp : (*session)["control_points"]) {
    const std::string type = gcp.value("type", "full");
    if (type == "check")
      continue;
    if (!gcp.contains("xyz_recon") || !gcp["xyz_recon"].is_array() || gcp["xyz_recon"].size() != 3)
      continue;
    if (!gcp.contains("xyz") || !gcp["xyz"].is_array() || gcp["xyz"].size() != 3)
      continue;
    src.emplace_back(gcp["xyz_recon"][0], gcp["xyz_recon"][1], gcp["xyz_recon"][2]);
    dst.emplace_back(gcp["xyz"][0], gcp["xyz"][1], gcp["xyz"][2]);
  }
  if (src.size() < 3) {
    if (error)
      *error = "align needs at least 3 non-check control points with triangulated xyz_recon";
    return -1;
  }
  Sim3RansacOptions opt;
  Sim3RansacResult result;
  if (!ransac_sim3(src, dst, opt, &result) || !result.success) {
    if (error)
      *error = "Sim3 RANSAC failed";
    return -1;
  }
  emit_progress("align", 0.6, "applying similarity transform");
  for (auto& pt : model->points)
    pt.xyz = result.sim3.transform_point(pt.xyz);
  for (auto& image : model->images) {
    apply_sim3_to_camera(result.sim3, &image.R, &image.C);
    image.t = image.R * (-image.C);
  }
  for (auto& gcp : (*session)["control_points"]) {
    if (!gcp.contains("xyz_recon") || !gcp["xyz_recon"].is_array())
      continue;
    Eigen::Vector3d x(gcp["xyz_recon"][0], gcp["xyz_recon"][1], gcp["xyz_recon"][2]);
    x = result.sim3.transform_point(x);
    gcp["xyz_recon"] = {x.x(), x.y(), x.z()};
  }
  (*session)["aligned"] = true;
  (*session)["sim3"] = {
      {"scale", result.sim3.scale}, {"rmse", result.rmse}, {"inliers", result.num_inliers}};
  emit_progress("align", 1.0, "done");
  return result.num_inliers;
}

BAControlType parse_control_type(const std::string& type) {
  if (type == "horizontal" || type == "xy")
    return BAControlType::kHorizontal;
  if (type == "vertical" || type == "z")
    return BAControlType::kVertical;
  if (type == "check")
    return BAControlType::kCheck;
  return BAControlType::kFull;
}

int run_ba(ColmapSparseModel* model, json* session, std::string* error) {
  const bool has_gcp = session->contains("control_points") && !(*session)["control_points"].empty();
  if (has_gcp && !session->value("aligned", false)) {
    bool any_measured = false;
    for (const auto& gcp : (*session)["control_points"]) {
      if (gcp.value("type", "full") != "check" && gcp.contains("observations") &&
          gcp["observations"].is_array() && !gcp["observations"].empty())
        any_measured = true;
    }
    if (any_measured) {
      if (error)
        *error = "control points are not aligned; run isat_edit align first";
      return -1;
    }
  }

  emit_progress("ba", 0.05, "building BA problem");
  apply_session_to_model(*session, model);

  std::unordered_map<int, int> image_id_to_index;
  BAInput input;
  input.optimize_intrinsics = false;
  std::unordered_map<int, int> camera_id_to_index;
  for (const auto& image : model->images) {
    image_id_to_index[image.id] = static_cast<int>(input.poses_R.size());
    input.poses_R.push_back(image.R);
    input.poses_C.push_back(image.C);
    if (!camera_id_to_index.count(image.camera_id)) {
      camera_id_to_index[image.camera_id] = static_cast<int>(input.cameras.size());
      auto it = model->cameras.find(image.camera_id);
      input.cameras.push_back(it == model->cameras.end() ? camera::Intrinsics{} : it->second.K);
    }
    input.image_camera_index.push_back(camera_id_to_index[image.camera_id]);
  }
  if (input.poses_R.empty()) {
    if (error)
      *error = "no cameras";
    return -1;
  }
  input.fix_pose.assign(input.poses_R.size(), false);
  input.fix_pose[0] = !session->value("aligned", false);

  std::unordered_map<int64_t, int> point_id_to_index;
  for (const auto& pt : model->points) {
    if (pt.track.size() < 2)
      continue;
    const int index = static_cast<int>(input.points3d.size());
    point_id_to_index[pt.id] = index;
    input.points3d.push_back(pt.xyz);
    for (const auto& el : pt.track) {
      auto iit = image_id_to_index.find(el.image_id);
      if (iit == image_id_to_index.end())
        continue;
      double u = 0, v = 0;
      if (!observation_uv(*model, el.image_id, el.point2d_idx, &u, &v))
        continue;
      BAObservation obs;
      obs.image_index = iit->second;
      obs.point_index = index;
      obs.u = u;
      obs.v = v;
      input.observations.push_back(obs);
    }
  }

  std::vector<int> gcp_point_index((*session)["control_points"].size(), -1);
  for (size_t gi = 0; gi < (*session)["control_points"].size(); ++gi) {
    auto& gcp = (*session)["control_points"][gi];
    auto obs = json_observations(gcp.value("observations", json::array()));
    if (obs.size() < 2)
      continue;
    Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
    if (gcp.contains("xyz_recon") && gcp["xyz_recon"].is_array() && gcp["xyz_recon"].size() == 3)
      xyz = Eigen::Vector3d(gcp["xyz_recon"][0], gcp["xyz_recon"][1], gcp["xyz_recon"][2]);
    else if (!triangulate_observations(*model, obs, &xyz))
      continue;
    const int index = static_cast<int>(input.points3d.size());
    gcp_point_index[gi] = index;
    input.points3d.push_back(xyz);
    for (const auto& o : obs) {
      auto iit = image_id_to_index.find(o.image_id);
      if (iit == image_id_to_index.end())
        continue;
      BAObservation ba_obs;
      ba_obs.image_index = iit->second;
      ba_obs.point_index = index;
      ba_obs.u = o.u;
      ba_obs.v = o.v;
      input.observations.push_back(ba_obs);
    }
    BAControlConstraint cc;
    cc.point_index = index;
    cc.type = parse_control_type(gcp.value("type", "full"));
    if (gcp.contains("xyz") && gcp["xyz"].is_array() && gcp["xyz"].size() == 3)
      cc.xyz = Eigen::Vector3d(gcp["xyz"][0], gcp["xyz"][1], gcp["xyz"][2]);
    cc.covariance = Eigen::Matrix3d::Zero();
    if (gcp.contains("cov") && gcp["cov"].is_array() && gcp["cov"].size() >= 3) {
      cc.covariance(0, 0) = gcp["cov"][0];
      cc.covariance(1, 1) = gcp["cov"][1];
      cc.covariance(2, 2) = gcp["cov"][2];
      if (gcp["cov"].size() >= 6) {
        cc.covariance(0, 1) = cc.covariance(1, 0) = gcp["cov"][3];
        cc.covariance(0, 2) = cc.covariance(2, 0) = gcp["cov"][4];
        cc.covariance(1, 2) = cc.covariance(2, 1) = gcp["cov"][5];
      }
    } else if (gcp.contains("sigma") && gcp["sigma"].is_array() && gcp["sigma"].size() >= 3) {
      cc.covariance(0, 0) = std::pow(gcp["sigma"][0].get<double>(), 2);
      cc.covariance(1, 1) = std::pow(gcp["sigma"][1].get<double>(), 2);
      cc.covariance(2, 2) = std::pow(gcp["sigma"][2].get<double>(), 2);
    }
    cc.default_sigma = gcp.value("default_sigma", 1.0);
    input.control_constraints.push_back(cc);
  }

  if (input.observations.empty() || input.points3d.empty()) {
    if (error)
      *error = "BA problem is empty";
    return -1;
  }

  emit_progress("ba", 0.3, "solving Ceres BA");
  BAResult result;
  if (!global_bundle_ceres(input, &result, 200) || !result.success) {
    if (error)
      *error = "Ceres BA failed";
    return -1;
  }

  for (size_t i = 0; i < model->images.size(); ++i) {
    model->images[i].R = result.poses_R[i];
    model->images[i].C = result.poses_C[i];
    model->images[i].t = model->images[i].R * (-model->images[i].C);
  }
  for (auto& pt : model->points) {
    auto it = point_id_to_index.find(pt.id);
    if (it != point_id_to_index.end())
      pt.xyz = result.points3d[static_cast<size_t>(it->second)];
  }
  for (size_t gi = 0; gi < gcp_point_index.size(); ++gi) {
    if (gcp_point_index[gi] < 0)
      continue;
    const auto& xyz = result.points3d[static_cast<size_t>(gcp_point_index[gi])];
    (*session)["control_points"][gi]["xyz_recon"] = {xyz.x(), xyz.y(), xyz.z()};
  }
  (*session)["ba_rmse_px"] = result.rmse_px;
  emit_progress("ba", 1.0, "done");
  return static_cast<int>(input.observations.size());
}

} // namespace

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = 1;
  if (argc < 2) {
    print_edit_help();
    return 2;
  }
  const std::string command = argv[1];
  if (command == "-h" || command == "--help" || command == "help") {
    print_edit_help();
    return 0;
  }
  std::string sparse;
  std::string session_path;
  std::string project_path;
  std::string out_session;
  std::string out_project;
  std::string out_sparse;
  std::string log_level;
  std::string tie_id;
  std::string gcp_name;
  std::string gcp_type = "full";
  int gcp_id = -1;
  int image_id = -1;
  double u = 0.0;
  double v = 0.0;
  double gcp_x = 0.0;
  double gcp_y = 0.0;
  double gcp_z = 0.0;
  CmdLine cmd("Editor triangulation, alignment and GCP BA");
  cmd.add(make_option(0, sparse, "sparse").doc("COLMAP sparse directory"));
  cmd.add(make_option(0, session_path, "session").doc("Viewer project JSON"));
  cmd.add(make_option(0, project_path, "project").doc("Alias of --session"));
  cmd.add(make_option(0, out_session, "out-session").doc("Output Viewer project JSON"));
  cmd.add(make_option(0, out_project, "out-project").doc("Alias of --out-session"));
  cmd.add(make_option(0, out_sparse, "out-sparse").doc("Output COLMAP text sparse directory"));
  cmd.add(make_option(0, log_level, "log-level").doc("Log level"));
  cmd.add(make_option(0, gcp_id, "gcp-id").doc("Control point id for single-point edit"));
  cmd.add(make_option(0, tie_id, "tie-id").doc("Tie point id for single-point edit"));
  cmd.add(make_option(0, image_id, "image-id").doc("Image id for an observation"));
  cmd.add(make_option(0, u, "u").doc("Observation u in image pixels"));
  cmd.add(make_option(0, v, "v").doc("Observation v in image pixels"));
  cmd.add(make_option(0, gcp_name, "name").doc("Control point name for add-gcp"));
  cmd.add(make_option(0, gcp_x, "x").doc("Survey X for add-gcp"));
  cmd.add(make_option(0, gcp_y, "y").doc("Survey Y for add-gcp"));
  cmd.add(make_option(0, gcp_z, "z").doc("Survey Z for add-gcp"));
  cmd.add(
      make_option(0, gcp_type, "type").doc("Control point type: full|horizontal|vertical|check"));
  cmd.add(make_switch(0, "no-write-sparse").doc("Update project only"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    std::vector<char*> forwarded;
    forwarded.push_back(argv[0]);
    for (int i = 2; i < argc; ++i)
      forwarded.push_back(argv[i]);
    int forwarded_argc = static_cast<int>(forwarded.size());
    cmd.process(forwarded_argc, forwarded.data());
  } catch (const std::string& e) {
    emit_fail("edit." + command, e, "usage_error");
    return 2;
  }
  if (cmd.checkHelp(argv[0])) {
    print_edit_help();
    return 0;
  }
  insight::tools::apply_log_level(false, false, log_level);
  const bool no_write_sparse = cmd.used("no-write-sparse");
  if (session_path.empty())
    session_path = project_path;
  if (out_session.empty())
    out_session = out_project;
  if (sparse.empty() || session_path.empty()) {
    emit_fail("edit." + command, "--sparse and --session/--project are required", "usage_error");
    return 2;
  }
  if (out_session.empty())
    out_session = session_path;
  if (out_sparse.empty())
    out_sparse = (fs::path(out_session).parent_path() / "colmap_edit" / "sparse" / "0").string();

  std::string error;
  json session = ensure_session(load_json_file(session_path, &error), sparse);
  if (!error.empty() && !fs::exists(session_path)) {
    session = ensure_session(json::object(), sparse);
    error.clear();
  } else if (!error.empty()) {
    emit_fail("edit." + command, error, "load_failed");
    return 1;
  }

  ColmapSparseModel model;
  const std::string load_dir = session.contains("result_sparse_dir") &&
                                       fs::exists(session["result_sparse_dir"].get<std::string>())
                                   ? session["result_sparse_dir"].get<std::string>()
                                   : sparse;
  if (!load_colmap_sparse(load_dir, &model, &error)) {
    emit_fail("edit." + command, error, "load_failed");
    return 1;
  }

  int metric = 0;
  const bool session_only = no_write_sparse || command == "assist" || command == "refine" ||
                            command == "observe" || command == "add-gcp" || gcp_id > 0 ||
                            !tie_id.empty();
  if (command == "assist") {
    if (image_id <= 0) {
      emit_fail("edit.assist", "--image-id --u --v are required", "usage_error");
      return 2;
    }
    metric = run_assist(model, &session, image_id, u, v, gcp_id, &error);
  } else if (command == "observe") {
    if (image_id <= 0 || !cmd.used("u") || !cmd.used("v")) {
      emit_fail("edit.observe", "--image-id --u --v are required", "usage_error");
      return 2;
    }
    metric = run_observe(model, &session, gcp_id, tie_id, image_id, u, v, &error);
  } else if (command == "add-gcp") {
    if (!cmd.used("x") || !cmd.used("y") || !cmd.used("z")) {
      emit_fail("edit.add-gcp", "--name --x --y --z are required", "usage_error");
      return 2;
    }
    metric = run_add_gcp(&session, gcp_name, gcp_x, gcp_y, gcp_z, gcp_type, &error);
  } else if (command == "triangulate") {
    metric = run_triangulate(&model, &session, &error, gcp_id, tie_id);
  } else if (command == "refine") {
    if (gcp_id <= 0) {
      emit_fail("edit.refine", "--gcp-id is required", "usage_error");
      return 2;
    }
    metric = run_refine(model, &session, gcp_id, &error);
  } else if (command == "align") {
    metric = run_align(&model, &session, &error);
  } else if (command == "ba") {
    metric = run_ba(&model, &session, &error);
  } else {
    emit_fail("edit", "unknown command: " + command, "usage_error");
    return 2;
  }
  if (metric < 0) {
    emit_fail("edit." + command, error.empty() ? "command failed" : error, "run_failed");
    return 1;
  }

  if (!session.contains("sparse_dir") || session["sparse_dir"].get<std::string>().empty())
    session["sparse_dir"] = sparse;
  if (!session_only) {
    session["result_sparse_dir"] = out_sparse;
    bake_session_edits(&session);
    if (!write_colmap_sparse_text(out_sparse, model, &error)) {
      emit_fail("edit." + command, error, "write_failed");
      return 1;
    }
  }
  json data = {{"session", out_session},
               {"project", out_session},
               {"metric", metric},
               {"aligned", session.value("aligned", false)}};
  if (!session_only)
    data["sparse"] = out_sparse;
  if (session.contains("assist"))
    data["assist"] = session["assist"];
  if (session.contains("last_observation")) {
    data["observation"] = session["last_observation"];
    session.erase("last_observation");
  }
  if (session.contains("last_gcp_id")) {
    data["gcp_id"] = session["last_gcp_id"];
    session.erase("last_gcp_id");
  }
  if (!save_json_file(out_session, session, &error)) {
    emit_fail("edit." + command, error, "write_failed");
    return 1;
  }
  print_event(insight::tools::make_event("edit." + command, true, data));
  return 0;
}
