/**
 * @file  view_graph_loader.cpp
 * @brief Load ViewGraph from pairs.json and .isat_geo directory; track-consistent graph + JSON I/O.
 */

#include "view_graph_loader.h"
#include "../../io/geopack_index.h"
#include "../../io/idc_reader.h"
#include "cli/pair_json_utils.h"
#include "track_store.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <glog/logging.h>
#include <nlohmann/json.hpp>
#include <set>
#include <unordered_set>

namespace insight {
namespace sfm {

namespace {

/// Avoid constructing IDCReader when the file is absent — IDCReader logs ERROR on open failure,
/// which is noisy for optional pairs (e.g. covisibility edges without a direct geo file).
bool geo_file_exists(const std::string& path) {
  std::error_code ec;
  return std::filesystem::is_regular_file(std::filesystem::path(path), ec);
}

void pair_geo_info_from_geopack_entry(const io::GeoPackPairEntry& e, PairGeoInfo* info) {
  if (!info)
    return;
  info->F_ok = e.F_ok;
  info->F_radial = e.F_radial;
  info->F_calibrated = e.F_calibrated;
  if (!e.F_ok && e.E_ok) {
    // E-only geopack edges are model geometry.  Spherical, fisheye and mixed
    // Brown/fisheye all refuse a pixel-F fallback, so this label is sufficient
    // for admission even when the pack does not store the mixed type.
    info->geometry_type = GeometryType::kCalibratedFisheyeEssential;
  } else {
    info->geometry_type =
        e.F_calibrated
            ? GeometryType::kCalibratedVirtualPinholeFundamental
            : (e.F_radial ? GeometryType::kDivisionRadialFundamental
                          : (e.F_ok ? GeometryType::kBrownFundamental : GeometryType::kUnknown));
  }
  info->F_inliers = e.F_inliers;
  info->F_inlier_ratio = e.F_inlier_ratio;
  info->H_ok = e.H_ok;
  info->H_inliers = e.H_inliers;
  info->is_degenerate = e.is_degenerate;
  info->E_ok = e.E_ok;
  info->E_inliers = e.E_inliers;
  info->twoview_ok = e.twoview_ok;
  info->stable = e.stable;
  info->num_valid_points = e.num_valid_points;
  info->median_pixel_disp = e.median_pixel_disp;
  info->score_prelim = e.score_prelim;
  info->stability.median_parallax_deg = e.median_parallax_deg;
  info->stability.median_depth_baseline = e.median_depth_baseline;
  info->stability.is_stable = e.stable;
}

} // namespace

void pair_geo_info_from_isat_geo_metadata(const nlohmann::json& meta, PairGeoInfo* info) {
  if (!info)
    return;
  if (meta.contains("geometry")) {
    const auto& gm = meta["geometry"];
    if (gm.contains("F")) {
      const auto& jF = gm["F"];
      if (jF.contains("estimated"))
        info->F_ok = jF["estimated"].get<bool>();
      if (jF.contains("num_inliers"))
        info->F_inliers = jF["num_inliers"].get<int>();
      if (jF.contains("inlier_ratio"))
        info->F_inlier_ratio = jF["inlier_ratio"].get<float>();
      if (jF.contains("radial"))
        info->F_radial = jF["radial"].get<bool>();
      if (jF.contains("calibrated"))
        info->F_calibrated = jF["calibrated"].get<bool>();
      if (jF.contains("geometry_type")) {
        GeometryType parsed = GeometryType::kUnknown;
        if (geometry_type_from_name(jF["geometry_type"].get<std::string>(), &parsed))
          info->geometry_type = parsed;
      }
      if (jF.contains("residual_domain")) {
        const std::string domain = jF["residual_domain"].get<std::string>();
        info->F_radial = info->F_radial || domain == "radial_tangent_pixel_equivalent";
        info->F_calibrated = info->F_calibrated || domain == "virtual_pinhole_normalized";
      }
      if (info->geometry_type == GeometryType::kUnknown) {
        info->geometry_type = info->F_calibrated
                                  ? GeometryType::kCalibratedVirtualPinholeFundamental
                                  : (info->F_radial ? GeometryType::kDivisionRadialFundamental
                                                    : GeometryType::kBrownFundamental);
      }
    }
    if (gm.contains("E") && gm["E"].contains("geometry_type")) {
      GeometryType parsed = GeometryType::kUnknown;
      if (geometry_type_from_name(gm["E"]["geometry_type"].get<std::string>(), &parsed) &&
          parsed != GeometryType::kUnknown)
        info->geometry_type = parsed;
    }
    if (gm.contains("H")) {
      const auto& jH = gm["H"];
      if (jH.contains("estimated"))
        info->H_ok = jH["estimated"].get<bool>();
      if (jH.contains("num_inliers"))
        info->H_inliers = jH["num_inliers"].get<int>();
    }
    if (gm.contains("degeneracy") && gm["degeneracy"].contains("is_degenerate"))
      info->is_degenerate = gm["degeneracy"]["is_degenerate"].get<bool>();
    if (gm.contains("E")) {
      const auto& jE = gm["E"];
      if (jE.contains("estimated"))
        info->E_ok = jE["estimated"].get<bool>();
      if (jE.contains("num_inliers"))
        info->E_inliers = jE["num_inliers"].get<int>();
    }
    if (gm.contains("median_pixel_disp"))
      info->median_pixel_disp = gm["median_pixel_disp"].get<double>();
    if (gm.contains("score_prelim"))
      info->score_prelim = gm["score_prelim"].get<double>();
  }
  if (meta.contains("twoview")) {
    const auto& tv = meta["twoview"];
    info->twoview_ok = true;
    if (tv.contains("stable"))
      info->stable = tv["stable"].get<bool>();
    if (tv.contains("num_valid_points"))
      info->num_valid_points = tv["num_valid_points"].get<int>();
    if (tv.contains("median_parallax_deg"))
      info->stability.median_parallax_deg = tv["median_parallax_deg"].get<double>();
    if (tv.contains("median_depth_baseline"))
      info->stability.median_depth_baseline = tv["median_depth_baseline"].get<double>();
  }
}

bool load_pair_geo_info_from_isat_geo_file(const std::string& geo_path, uint32_t image1_index,
                                           uint32_t image2_index, PairGeoInfo* out) {
  if (!out)
    return false;
  if (!geo_file_exists(geo_path))
    return false;
  io::IDCReader reader(geo_path);
  if (!reader.is_valid())
    return false;
  *out = PairGeoInfo{};
  out->image1_index = image1_index;
  out->image2_index = image2_index;
  pair_geo_info_from_isat_geo_metadata(reader.get_metadata(), out);
  return true;
}

void collect_covisible_image_pairs_from_track_store(
    const TrackStore& store, std::vector<std::pair<uint32_t, uint32_t>>* out_pairs) {
  if (!out_pairs)
    return;
  out_pairs->clear();
  std::set<std::pair<uint32_t, uint32_t>> edge_set;
  std::vector<Observation> obs;
  for (int t = 0; t < static_cast<int>(store.num_tracks()); ++t) {
    if (!store.is_track_valid(t))
      continue;
    obs.clear();
    store.get_track_observations(t, &obs);
    if (obs.size() < 2)
      continue;
    std::vector<uint32_t> imgs;
    imgs.reserve(obs.size());
    for (const auto& o : obs)
      imgs.push_back(o.image_index);
    std::sort(imgs.begin(), imgs.end());
    imgs.erase(std::unique(imgs.begin(), imgs.end()), imgs.end());
    for (size_t a = 0; a < imgs.size(); ++a) {
      for (size_t b = a + 1; b < imgs.size(); ++b) {
        uint32_t i = imgs[a];
        uint32_t j = imgs[b];
        if (i > j)
          std::swap(i, j);
        edge_set.insert({i, j});
      }
    }
  }
  out_pairs->assign(edge_set.begin(), edge_set.end());
  std::sort(out_pairs->begin(), out_pairs->end());
}

bool build_view_graph_from_pairs_list_and_track_store(
    const std::vector<std::pair<uint32_t, uint32_t>>& canonical_pairs, const std::string& geo_dir,
    const TrackStore& store, ViewGraph* out) {
  if (!out)
    return false;
  // Co-visibility in the filtered store (any pair of images on the same track at least once).
  std::vector<std::pair<uint32_t, uint32_t>> cov_vec;
  collect_covisible_image_pairs_from_track_store(store, &cov_vec);
  std::unordered_set<uint64_t> covisible;
  covisible.reserve(cov_vec.size() * 2u + 1u);
  for (const auto& e : cov_vec) {
    covisible.insert((static_cast<uint64_t>(e.first) << 32) | static_cast<uint64_t>(e.second));
  }

  std::string dir = geo_dir;
  if (!dir.empty() && dir.back() != '/')
    dir += '/';

  io::GeoPackIndex geopack_index;
  const bool have_geopack_index = geopack_index.load_from_dir(geo_dir);

  out->reserve(canonical_pairs.size());
  size_t loaded = 0;
  size_t loaded_from_geopack = 0;
  size_t skipped_not_covisible = 0;
  size_t skipped_no_geo = 0;
  for (const auto& e : canonical_pairs) {
    uint32_t i = e.first;
    uint32_t j = e.second;
    if (i > j)
      std::swap(i, j);
    const uint64_t key = (static_cast<uint64_t>(i) << 32) | static_cast<uint64_t>(j);
    if (!covisible.count(key)) {
      ++skipped_not_covisible;
      continue;
    }

    PairGeoInfo info;
    info.image1_index = i;
    info.image2_index = j;

    bool ok = false;
    if (have_geopack_index) {
      const io::GeoPackPairEntry* entry = geopack_index.find(i, j);
      if (entry) {
        pair_geo_info_from_geopack_entry(*entry, &info);
        ok = true;
        ++loaded_from_geopack;
      }
    }

    if (!ok) {
      const std::string path = dir + std::to_string(i) + "_" + std::to_string(j) + ".isat_geo";
      ok = load_pair_geo_info_from_isat_geo_file(path, i, j, &info);
    }
    if (!ok) {
      ++skipped_no_geo;
      continue;
    }

    out->add_pair(info);
    ++loaded;
  }
  LOG(INFO) << "build_view_graph_from_pairs_list_and_track_store: " << loaded
            << " pairs embedded (from " << canonical_pairs.size()
            << " direct pairs; skipped_not_covisible=" << skipped_not_covisible
            << " skipped_no_geo_file=" << skipped_no_geo
            << " loaded_from_geopack=" << loaded_from_geopack << " geo_dir=" << geo_dir << ")";
  return true;
}

nlohmann::json view_graph_pairs_to_json_array(const ViewGraph& vg) {
  nlohmann::json arr = nlohmann::json::array();
  for (size_t i = 0; i < vg.num_pairs(); ++i) {
    const PairGeoInfo& p = vg.pair_at(i);
    nlohmann::json o;
    o["image1_index"] = p.image1_index;
    o["image2_index"] = p.image2_index;
    o["F_ok"] = p.F_ok;
    o["F_inliers"] = p.F_inliers;
    o["F_inlier_ratio"] = p.F_inlier_ratio;
    o["F_radial"] = p.F_radial;
    o["F_calibrated"] = p.F_calibrated;
    o["geometry_type"] = geometry_type_name(p.geometry_type);
    o["H_ok"] = p.H_ok;
    o["H_inliers"] = p.H_inliers;
    o["is_degenerate"] = p.is_degenerate;
    o["E_ok"] = p.E_ok;
    o["E_inliers"] = p.E_inliers;
    o["twoview_ok"] = p.twoview_ok;
    o["stable"] = p.stable;
    o["num_valid_points"] = p.num_valid_points;
    o["median_pixel_disp"] = p.median_pixel_disp;
    o["score_prelim"] = p.score_prelim;
    o["median_parallax_deg"] = p.stability.median_parallax_deg;
    o["median_depth_baseline"] = p.stability.median_depth_baseline;
    o["stability_is_stable"] = p.stability.is_stable;
    arr.push_back(std::move(o));
  }
  return arr;
}

bool view_graph_from_json_array(const nlohmann::json& arr, ViewGraph* out) {
  if (!out || !arr.is_array())
    return false;
  out->clear();
  out->reserve(arr.size());
  for (const auto& el : arr) {
    if (!el.is_object())
      return false;
    PairGeoInfo p;
    p.image1_index = el.value("image1_index", 0u);
    p.image2_index = el.value("image2_index", 0u);
    p.F_ok = el.value("F_ok", false);
    p.F_inliers = el.value("F_inliers", 0);
    p.F_inlier_ratio = el.value("F_inlier_ratio", 0.f);
    p.F_radial = el.value("F_radial", false);
    p.F_calibrated = el.value("F_calibrated", false);
    const std::string geometry_name = el.value("geometry_type", std::string());
    if (!geometry_name.empty())
      geometry_type_from_name(geometry_name, &p.geometry_type);
    if (p.geometry_type == GeometryType::kUnknown) {
      if (!p.F_ok && p.E_ok)
        p.geometry_type = GeometryType::kCalibratedFisheyeEssential; // E-only model geometry
      else
        p.geometry_type = p.F_calibrated ? GeometryType::kCalibratedVirtualPinholeFundamental
                                         : (p.F_radial ? GeometryType::kDivisionRadialFundamental
                                                       : GeometryType::kBrownFundamental);
    }
    p.H_ok = el.value("H_ok", false);
    p.H_inliers = el.value("H_inliers", 0);
    p.is_degenerate = el.value("is_degenerate", false);
    p.E_ok = el.value("E_ok", false);
    p.E_inliers = el.value("E_inliers", 0);
    p.twoview_ok = el.value("twoview_ok", false);
    p.stable = el.value("stable", false);
    p.num_valid_points = el.value("num_valid_points", 0);
    p.median_pixel_disp = el.value("median_pixel_disp", 0.0);
    p.score_prelim = el.value("score_prelim", 0.0);
    p.stability.median_parallax_deg = el.value("median_parallax_deg", 0.0);
    p.stability.median_depth_baseline = el.value("median_depth_baseline", 0.0);
    p.stability.is_stable = el.value("stability_is_stable", false);
    out->add_pair(p);
  }
  return true;
}

bool build_view_graph_from_geo(const std::string& pairs_json_path, const std::string& geo_dir,
                               ViewGraph* out) {
  if (!out)
    return false;
  out->reserve(4096);
  std::ifstream file(pairs_json_path);
  if (!file.is_open())
    return false;
  nlohmann::json j;
  try {
    file >> j;
  } catch (...) {
    return false;
  }
  if (!j.contains("pairs") || !j["pairs"].is_array())
    return false;
  const size_t num_pairs_json = j["pairs"].size();
  std::string dir = geo_dir;
  if (!dir.empty() && dir.back() != '/')
    dir += '/';

  io::GeoPackIndex geopack_index;
  const bool have_geopack_index = geopack_index.load_from_dir(geo_dir);

  size_t num_loaded = 0;
  size_t num_loaded_geopack = 0;
  for (const auto& p : j["pairs"]) {
    uint32_t idx1 = insight::tools::get_image_index_from_pair(p, "image1_index");
    uint32_t idx2 = insight::tools::get_image_index_from_pair(p, "image2_index");
    if (idx1 > idx2)
      std::swap(idx1, idx2);

    PairGeoInfo info;
    info.image1_index = idx1;
    info.image2_index = idx2;
    // If adjacency/pairs.json contains preliminary metrics, copy them into info.
    if (p.contains("median_pixel_disp"))
      info.median_pixel_disp = p.value("median_pixel_disp", 0.0);
    if (p.contains("score_prelim"))
      info.score_prelim = p.value("score_prelim", 0.0);
    if (p.contains("inlier_ratio"))
      info.F_inlier_ratio = p.value("inlier_ratio", 0.0f);
    if (p.contains("degenerate"))
      info.is_degenerate = p.value("degenerate", false);

    bool ok = false;
    if (have_geopack_index) {
      const io::GeoPackPairEntry* entry = geopack_index.find(idx1, idx2);
      if (entry) {
        pair_geo_info_from_geopack_entry(*entry, &info);
        ok = true;
        ++num_loaded_geopack;
      }
    }
    if (!ok) {
      std::string geo_path = dir + std::to_string(idx1) + "_" + std::to_string(idx2) + ".isat_geo";
      if (!geo_file_exists(geo_path))
        continue;
      insight::io::IDCReader reader(geo_path);
      if (!reader.is_valid())
        continue;
      // Now augment with any detailed metadata stored in the .isat_geo IDC file.
      pair_geo_info_from_isat_geo_metadata(reader.get_metadata(), &info);
    }

    out->add_pair(info);
    ++num_loaded;
  }
  LOG(INFO) << "build_view_graph_from_geo: " << num_loaded << " pairs loaded from "
            << num_pairs_json << " (from_geopack=" << num_loaded_geopack << ", geo_dir=" << geo_dir
            << ")";
  return true;
}

} // namespace sfm
} // namespace insight
