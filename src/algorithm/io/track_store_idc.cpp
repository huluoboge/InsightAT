/**
 * @file  track_store_idc.cpp
 * @brief Load/save TrackStore (+ optional ViewGraph) from .isat_tracks IDC.
 */

#include "track_store_idc.h"
#include "../modules/sfm/view_graph.h"
#include "../modules/sfm/view_graph_loader.h"
#include "idc_reader.h"
#include "idc_writer.h"
#include <glog/logging.h>
#include <nlohmann/json.hpp>

namespace insight {
namespace sfm {

bool load_track_store_from_idc(const std::string& path, TrackStore* store_out,
                               std::vector<uint32_t>* image_indices_out, ViewGraph* view_graph_out,
                               SfMResultData* sfm_pose_out) {
  if (!store_out)
    return false;
  io::IDCReader reader(path);
  if (!reader.is_valid()) {
    LOG(ERROR) << "load_track_store_from_idc: invalid IDC " << path;
    return false;
  }
  const nlohmann::json& meta = reader.get_metadata();
  if (meta.contains("task_type") && meta["task_type"] == "feature_catalog") {
    LOG(ERROR) << "load_track_store_from_idc: " << path << " is a feature catalog, not tracks";
    return false;
  }
  const int num_images = meta["num_images"].get<int>();
  const int num_tracks = meta["num_tracks"].get<int>();
  const int num_observations = meta["num_observations"].get<int>();

  std::vector<uint32_t> image_indices;
  if (image_indices_out || meta.contains("image_indices") || meta.contains("image_ids")) {
    const auto& ids_arr =
        meta.contains("image_indices") ? meta["image_indices"] : meta["image_ids"];
    for (const auto& v : ids_arr) {
      if (v.is_number_unsigned())
        image_indices.push_back(v.get<uint32_t>());
      else if (v.is_string())
        image_indices.push_back(static_cast<uint32_t>(std::stoul(v.get<std::string>())));
      else
        image_indices.push_back(static_cast<uint32_t>(v.get<int64_t>()));
    }
    if (image_indices_out)
      *image_indices_out = image_indices;
  }

  auto track_xyz = reader.read_blob<float>("track_xyz");
  auto track_flags = reader.read_blob<uint8_t>("track_flags");
  auto track_obs_offset = reader.read_blob<uint32_t>("track_obs_offset");
  auto obs_image_slot = reader.read_blob<uint32_t>("obs_image_index");
  if (obs_image_slot.empty())
    obs_image_slot = reader.read_blob<uint32_t>("obs_image_id");
  auto obs_feature_id = reader.read_blob<uint32_t>("obs_feature_id");
  auto obs_u = reader.read_blob<float>("obs_u");
  auto obs_v = reader.read_blob<float>("obs_v");
  auto obs_scale = reader.read_blob<float>("obs_scale");
  std::vector<uint16_t> labels;
  if (reader.has_blob("obs_strong_component")) {
    labels = reader.read_blob<uint16_t>("obs_strong_component");
    if (labels.size() != static_cast<size_t>(num_observations))
      return false;
  }
  auto obs_flags = reader.read_blob<uint8_t>("obs_flags");

  if (track_xyz.size() != static_cast<size_t>(num_tracks) * 3u ||
      track_flags.size() != static_cast<size_t>(num_tracks) ||
      track_obs_offset.size() != static_cast<size_t>(num_tracks) + 1u ||
      obs_image_slot.size() != static_cast<size_t>(num_observations)) {
    LOG(ERROR) << "load_track_store_from_idc: IDC blob size mismatch";
    return false;
  }

  store_out->set_num_images(num_images);
  for (int t = 0; t < num_tracks; ++t) {
    float x = track_xyz[static_cast<size_t>(t) * 3];
    float y = track_xyz[static_cast<size_t>(t) * 3 + 1];
    float z = track_xyz[static_cast<size_t>(t) * 3 + 2];
    store_out->add_track(x, y, z);
    const uint8_t flags = track_flags[static_cast<size_t>(t)];
    if ((flags & track_flags::kAlive) == 0)
      store_out->mark_track_deleted(t);
    // Restore kHasTriangulated so that track_has_triangulated_xyz() works after reload.
    // add_track sets the flag only on camera-ready triangulations; on-disk the bit may
    // have been set by the SfM pipeline (schema >= 1.2).
    if (flags & track_flags::kHasTriangulated)
      store_out->set_track_xyz(t, x, y, z); // also increments num_triangulated_
  }
  for (int t = 0; t < num_tracks; ++t) {
    const size_t beg = track_obs_offset[static_cast<size_t>(t)];
    const size_t end = track_obs_offset[static_cast<size_t>(t) + 1];
    for (size_t g = beg; g < end; ++g) {
      float s = (g < obs_scale.size()) ? obs_scale[g] : 1.f;
      store_out->add_observation(t, obs_image_slot[g], obs_feature_id[g], obs_u[g], obs_v[g], s);
    }
  }
  if (!labels.empty())
    store_out->set_components(std::move(labels));
  for (int g = 0; g < num_observations; ++g) {
    if (static_cast<size_t>(g) < obs_flags.size() &&
        (obs_flags[static_cast<size_t>(g)] & obs_flags::kAlive) == 0)
      store_out->mark_observation_deleted(g);
  }

  if (view_graph_out && meta.contains("view_graph_pairs") && meta["view_graph_pairs"].is_array()) {
    if (!view_graph_from_json_array(meta["view_graph_pairs"], view_graph_out)) {
      LOG(WARNING) << "load_track_store_from_idc: failed to parse view_graph_pairs; leaving view "
                      "graph empty";
      view_graph_out->clear();
    }
  } else if (view_graph_out) {
    view_graph_out->clear();
  }
  // Rebuild the per-image triangulation counters (image_n_tri_) from scratch.
  store_out->rebuild_image_n_tri();

  // ── Optional: load embedded pose + intrinsics blobs (schema 1.3) ──────────
  if (sfm_pose_out && meta.value("has_pose_data", false)) {
    const int n_imgs = num_images;
    sfm_pose_out->pose_R = reader.read_blob<float>("pose_R");
    sfm_pose_out->pose_C = reader.read_blob<float>("pose_C");
    sfm_pose_out->registered = reader.read_blob<uint8_t>("registered");
    sfm_pose_out->cam_idx = reader.read_blob<int32_t>("cam_idx");
    sfm_pose_out->intrinsics = reader.read_blob<float>("intrinsics");
    sfm_pose_out->num_cameras = meta.value("num_cameras", 0);
    if (reader.has_blob("intrinsics_k4"))
      sfm_pose_out->intrinsics_k4 = reader.read_blob<float>("intrinsics_k4");
    if (reader.has_blob("camera_model"))
      sfm_pose_out->camera_model = reader.read_blob<uint8_t>("camera_model");

    // Validate sizes
    if (sfm_pose_out->pose_R.size() != static_cast<size_t>(n_imgs) * 9) {
      LOG(WARNING) << "load_track_store_from_idc: pose_R size mismatch, clearing pose data";
      *sfm_pose_out = SfMResultData();
    } else if (sfm_pose_out->intrinsics.size() !=
               static_cast<size_t>(sfm_pose_out->num_cameras) * 11) {
      LOG(WARNING) << "load_track_store_from_idc: intrinsics size mismatch, clearing pose data";
      *sfm_pose_out = SfMResultData();
    } else if ((!sfm_pose_out->intrinsics_k4.empty() &&
                sfm_pose_out->intrinsics_k4.size() !=
                    static_cast<size_t>(sfm_pose_out->num_cameras)) ||
               (!sfm_pose_out->camera_model.empty() &&
                sfm_pose_out->camera_model.size() !=
                    static_cast<size_t>(sfm_pose_out->num_cameras))) {
      LOG(WARNING) << "load_track_store_from_idc: camera model metadata size mismatch, "
                      "clearing pose data";
      *sfm_pose_out = SfMResultData();
    } else {
      // Older schema 1.3 files omit these optional blobs. Treat them as Brown
      // with k4 = 0 so later readers do not have to special-case empty vectors.
      if (sfm_pose_out->intrinsics_k4.empty())
        sfm_pose_out->intrinsics_k4.assign(static_cast<size_t>(sfm_pose_out->num_cameras), 0.0f);
      if (sfm_pose_out->camera_model.empty())
        sfm_pose_out->camera_model.assign(static_cast<size_t>(sfm_pose_out->num_cameras), 0);
      LOG(INFO) << "Loaded " << n_imgs << " poses, " << sfm_pose_out->num_cameras
                << " cameras from embedded pose data";
    }
  }

  return true;
}

bool save_track_store_to_idc(const TrackStore& store, const std::vector<uint32_t>& image_indices,
                             const std::string& path, const ViewGraph* view_graph,
                             const TrackSaveOptions* opts) {
  if (opts && opts->only_valid_triangulated) {
    TrackStore compact;
    compact.set_num_images(store.num_images());
    std::vector<Observation> observations;
    for (size_t t = 0; t < store.num_tracks(); ++t) {
      const int tid = static_cast<int>(t);
      if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
        continue;
      store.get_track_observations(tid, &observations);
      if (observations.size() < 2)
        continue;
      float x, y, z;
      store.get_track_xyz(tid, &x, &y, &z);
      const int out = compact.add_track(x, y, z);
      compact.set_track_xyz(out, x, y, z);
      compact.set_track_skip_ba(out, store.is_track_skip_ba(tid));
      for (const auto& o : observations)
        compact.add_observation(out, o.image_index, o.feature_id, o.u, o.v, o.scale);
    }
    TrackSaveOptions compact_opts = *opts;
    compact_opts.only_valid_triangulated = false;
    return save_track_store_to_idc(compact, image_indices, path, view_graph, &compact_opts);
  }
  const size_t n_tracks = store.num_tracks();
  const bool embed_vg = view_graph != nullptr && view_graph->num_pairs() > 0;
  const bool is_sfm = opts != nullptr && opts->is_sfm_result;

  // Determine schema_version
  const bool has_sfm_pose = (opts != nullptr && opts->sfm_pose != nullptr);
  std::string schema_ver = "1.0";
  if (has_sfm_pose)
    schema_ver = "1.4";
  else if (is_sfm)
    schema_ver = "1.2";
  else if (embed_vg)
    schema_ver = "1.1";

  nlohmann::json meta;
  meta["schema_version"] = schema_ver;
  meta["task_type"] = "tracks";
  meta["num_images"] = static_cast<int>(image_indices.size());
  meta["image_indices"] = image_indices;
  meta["num_tracks"] = static_cast<int>(n_tracks);

  if (embed_vg)
    meta["view_graph_pairs"] = view_graph_pairs_to_json_array(*view_graph);

  // ── Serialize tracks (always all tracks, never filter) ───────────────────
  std::vector<float> track_xyz(static_cast<size_t>(n_tracks) * 3);
  std::vector<uint8_t> track_flag_bytes(static_cast<size_t>(n_tracks));

  int auto_num_triangulated = 0;
  int auto_num_inlier = 0;

  for (size_t t = 0; t < n_tracks; ++t) {
    float x, y, z;
    store.get_track_xyz(static_cast<int>(t), &x, &y, &z);
    track_xyz[t * 3] = x;
    track_xyz[t * 3 + 1] = y;
    track_xyz[t * 3 + 2] = z;

    uint8_t flags = 0;
    const bool alive = store.is_track_valid(static_cast<int>(t));
    const bool tri = store.track_has_triangulated_xyz(static_cast<int>(t));
    if (alive)
      flags |= track_flags::kAlive;
    if (tri)
      flags |= track_flags::kHasTriangulated;
    if (is_sfm && store.is_track_skip_ba(static_cast<int>(t)))
      flags |= track_flags::kSkipFromBA;
    track_flag_bytes[t] = flags;

    if (tri) {
      ++auto_num_triangulated;
      if (alive)
        ++auto_num_inlier;
    }
  }

  // ── Embed SfM-result metadata ─────────────────────────────────────────────
  if (is_sfm) {
    const int num_tri =
        (opts->num_triangulated >= 0) ? opts->num_triangulated : auto_num_triangulated;
    const int num_inlier = (opts->num_inlier >= 0) ? opts->num_inlier : auto_num_inlier;
    const int num_outlier = num_tri - num_inlier;
    const int num_not_triangulated = static_cast<int>(n_tracks) - num_tri;
    meta["is_sfm_result"] = true;
    meta["num_registered_images"] = opts->num_registered_images;
    meta["num_triangulated"] = num_tri;
    meta["num_inlier"] = num_inlier;
    meta["num_outlier"] = num_outlier;
    meta["num_not_triangulated"] = num_not_triangulated;
  }

  std::vector<uint32_t> track_obs_offset(static_cast<size_t>(n_tracks) + 1);
  std::vector<uint32_t> obs_image_slot, obs_feature_id;
  std::vector<float> obs_u, obs_v, obs_scale;
  std::vector<uint16_t> labels;
  std::vector<uint8_t> obs_flag_bytes;
  obs_image_slot.reserve(store.num_observations());
  obs_feature_id.reserve(store.num_observations());
  obs_u.reserve(store.num_observations());
  obs_v.reserve(store.num_observations());
  obs_scale.reserve(store.num_observations());
  obs_flag_bytes.reserve(store.num_observations());

  std::vector<Observation> obs_buf;
  size_t offset = 0;
  for (size_t t = 0; t < n_tracks; ++t) {
    track_obs_offset[t] = static_cast<uint32_t>(offset);
    obs_buf.clear();
    store.get_track_observations(static_cast<int>(t), &obs_buf);
    if (store.has_components() && store.is_track_valid(t))
      for (int oid : store.track_all_obs_ids_view(t))
        if (store.is_obs_valid(oid))
          labels.push_back(store.component(oid));
    for (const auto& o : obs_buf) {
      obs_image_slot.push_back(o.image_index);
      obs_feature_id.push_back(o.feature_id);
      obs_u.push_back(o.u);
      obs_v.push_back(o.v);
      obs_scale.push_back(o.scale);
      obs_flag_bytes.push_back(obs_flags::kAlive);
    }
    offset += obs_buf.size();
  }
  track_obs_offset[n_tracks] = static_cast<uint32_t>(offset);
  const size_t n_obs = obs_image_slot.size();
  meta["num_observations"] = static_cast<int>(n_obs);

  io::IDCWriter writer(path);
  writer.add_blob("track_xyz", track_xyz.data(), track_xyz.size() * sizeof(float), "float32",
                  {static_cast<int>(n_tracks), 3});
  writer.add_blob("track_flags", track_flag_bytes.data(), track_flag_bytes.size() * sizeof(uint8_t),
                  "uint8", {static_cast<int>(n_tracks)});
  writer.add_blob("track_obs_offset", track_obs_offset.data(),
                  track_obs_offset.size() * sizeof(uint32_t), "uint32",
                  {static_cast<int>(n_tracks) + 1});
  writer.add_blob("obs_image_index", obs_image_slot.data(),
                  obs_image_slot.size() * sizeof(uint32_t), "uint32",
                  {static_cast<int>(obs_image_slot.size())});
  writer.add_blob("obs_feature_id", obs_feature_id.data(), obs_feature_id.size() * sizeof(uint32_t),
                  "uint32", {static_cast<int>(obs_feature_id.size())});
  writer.add_blob("obs_u", obs_u.data(), obs_u.size() * sizeof(float), "float32",
                  {static_cast<int>(obs_u.size())});
  writer.add_blob("obs_v", obs_v.data(), obs_v.size() * sizeof(float), "float32",
                  {static_cast<int>(obs_v.size())});
  writer.add_blob("obs_scale", obs_scale.data(), obs_scale.size() * sizeof(float), "float32",
                  {static_cast<int>(obs_scale.size())});
  if (!labels.empty()) {
    if (labels.size() != n_obs)
      return false;
    writer.add_blob("obs_strong_component", labels.data(), labels.size() * sizeof(uint16_t),
                    "uint16", {static_cast<int>(labels.size())});
  }
  writer.add_blob("obs_flags", obs_flag_bytes.data(), obs_flag_bytes.size() * sizeof(uint8_t),
                  "uint8", {static_cast<int>(obs_flag_bytes.size())});

  // ── Optional: embed pose + intrinsics blobs (schema 1.3) ──────────────────
  if (has_sfm_pose) {
    const auto* sp = opts->sfm_pose;
    meta["has_pose_data"] = true;
    meta["num_cameras"] = sp->num_cameras;
    meta["has_camera_model_data"] = sp->camera_model.size() == static_cast<size_t>(sp->num_cameras);
    meta["has_fisheye_k4_data"] = sp->intrinsics_k4.size() == static_cast<size_t>(sp->num_cameras);

    writer.add_blob("pose_R", sp->pose_R.data(), sp->pose_R.size() * sizeof(float), "float32",
                    {static_cast<int>(sp->pose_R.size() / 9), 9});
    writer.add_blob("pose_C", sp->pose_C.data(), sp->pose_C.size() * sizeof(float), "float32",
                    {static_cast<int>(sp->pose_C.size() / 3), 3});
    writer.add_blob("registered", sp->registered.data(), sp->registered.size() * sizeof(uint8_t),
                    "uint8", {static_cast<int>(sp->registered.size())});
    writer.add_blob("cam_idx", sp->cam_idx.data(), sp->cam_idx.size() * sizeof(int32_t), "int32",
                    {static_cast<int>(sp->cam_idx.size())});
    writer.add_blob("intrinsics", sp->intrinsics.data(), sp->intrinsics.size() * sizeof(float),
                    "float32", {static_cast<int>(sp->num_cameras), 11});
    if (sp->intrinsics_k4.size() == static_cast<size_t>(sp->num_cameras)) {
      writer.add_blob("intrinsics_k4", sp->intrinsics_k4.data(),
                      sp->intrinsics_k4.size() * sizeof(float), "float32",
                      {static_cast<int>(sp->num_cameras)});
    }
    if (sp->camera_model.size() == static_cast<size_t>(sp->num_cameras)) {
      writer.add_blob("camera_model", sp->camera_model.data(),
                      sp->camera_model.size() * sizeof(uint8_t), "uint8",
                      {static_cast<int>(sp->num_cameras)});
    }
    VLOG(1) << "save_track_store_to_idc: embedded " << sp->pose_R.size() / 9 << " poses, "
            << sp->num_cameras << " cameras";
  }

  if (opts && !opts->track_mode.empty()) {
    meta["track_mode"] = opts->track_mode;
    if (!opts->track_mode_metadata.empty()) {
      const auto extra = nlohmann::json::parse(opts->track_mode_metadata, nullptr, false);
      if (!extra.is_object()) {
        LOG(ERROR) << "save_track_store_to_idc: invalid track mode metadata";
        return false;
      }
      meta["track_mode_metadata"] = extra;
    }
  }

  // Set metadata after adding the optional SfM fields above.  IDCWriter copies
  // the JSON object, so setting it earlier would silently drop schema 1.4
  // flags such as has_pose_data/camera_model.
  writer.set_metadata(meta);
  if (!writer.write()) {
    LOG(ERROR) << "save_track_store_to_idc: failed to write " << path;
    return false;
  }
  VLOG(1) << "save_track_store_to_idc: wrote " << path << " (" << n_tracks << " tracks, " << n_obs
          << " observations" << (embed_vg ? ", view_graph embedded" : "")
          << (is_sfm ? ", sfm_result meta" : "") << ")";
  return true;
}

bool load_track_mode_metadata(const std::string& path, std::string* metadata_json) {
  if (!metadata_json)
    return false;
  io::IDCReader reader(path);
  if (!reader.is_valid())
    return false;
  const auto& meta = reader.get_metadata();
  nlohmann::json out = nlohmann::json::object();
  if (meta.contains("track_mode_metadata") && meta["track_mode_metadata"].is_object())
    out = meta["track_mode_metadata"];
  out["track_mode"] = meta.value("track_mode", std::string("prebuilt"));
  *metadata_json = out.dump();
  return true;
}

} // namespace sfm
} // namespace insight
