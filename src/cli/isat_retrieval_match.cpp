/**
 * isat_retrieval_match.cpp
 * InsightAT Retrieval-by-Matching – discover image pairs via exhaustive low-res matching.
 *
 * Strategy (Wu, VisualSFM style):
 *   1. Generate exhaustive pairs from the image list
 *   2. Run matching on low-resolution retrieval features:
 *      - isat_match (--match-impl gpu)
 *      - isat_cpu_cascade_hashing_match (--match-impl cascade)
 *      - isat_gpu_cascade_hashing_match (default, --match-impl cascade-gpu)
 *   3. Run geometry verification: prefer isat_geo_cuda; fallback to isat_geo --backend gpu-gl.
 *      Uses F RANSAC with -t 16 px, --min-inliers 6 (aligned with isat_sfm defaults;
 *      pairs.json / neighbour graph use F_ok only — downstream SfM trusts F)
 *   4. Read geo output pairs.json, count neighbours per image
 *   5. Images with < K neighbours (default 5): add exhaustive pairs to all other images
 *   6. Merge and output final pairs.json
 *
 * Usage:
 *   isat_retrieval_match -l images_all.json -f feat_retrieval/ -w retrieval_work/ -o pairs.json
 *
 * The tool invokes sibling matchers (isat_match, isat_cpu_cascade_hashing_match, or
 * isat_gpu_cascade_hashing_match) and geometry tools (isat_geo_cuda / isat_geo) as subprocesses.
 */

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <glog/logging.h>
#include <nlohmann/json.hpp>

#include "cli_events.h"
#include "cli_logging.h"
#include "cmdLine/cmdLine.h"

namespace fs = std::filesystem;
using json = nlohmann::json;

// isat_geo (retrieval step): same F Sampson threshold and min-inlier gate as isat_sfm defaults
// (--geo-thresh-f / --geo-min-inliers). pairs.json lists only F_ok pairs.
static constexpr int kRetrievalGeoMinInliers = 6;
static constexpr const char* kRetrievalGeoThreshFPx = "16";

// ─────────────────────────────────────────────────────────────────────────────
// Subprocess
// ─────────────────────────────────────────────────────────────────────────────

static std::string g_bin_dir;

static std::string tool_path(const std::string& name) {
  fs::path p = fs::path(g_bin_dir) / name;
  if (fs::exists(p)) return p.string();
#ifdef _WIN32
  fs::path with_exe = p;
  with_exe += ".exe";
  if (fs::exists(with_exe)) return with_exe.string();
#endif
  return name;
}

static int run(const std::vector<std::string>& args) {
  std::string cmd;
  for (size_t i = 0; i < args.size(); ++i) {
    if (i > 0) cmd += ' ';
    std::string a = args[i];
    bool needs_quote = a.find(' ') != std::string::npos || a.find('\'') != std::string::npos;
    if (needs_quote) {
      std::string escaped;
      for (char c : a) {
        if (c == '\'') escaped += "'\\''";
        else escaped += c;
      }
      cmd += '\'' + escaped + '\'';
    } else {
      cmd += a;
    }
  }
  LOG(INFO) << "RUN: " << cmd;
  int rc = std::system(cmd.c_str());
#ifdef _WIN32
  return rc;
#else
  return WIFEXITED(rc) ? WEXITSTATUS(rc) : 1;
#endif
}

static void run_or_die(const std::string& step, const std::vector<std::string>& args) {
  auto t0 = std::chrono::steady_clock::now();
  int rc = run(args);
  double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (rc != 0) {
    LOG(ERROR) << "Step [" << step << "] failed (exit code " << rc << ")";
    std::exit(1);
  }
  LOG(INFO) << "Step [" << step << "] completed in " << secs << "s";
}

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Read image count from images_all.json
static int count_images(const std::string& image_list_path) {
  std::ifstream f(image_list_path);
  if (!f.is_open()) return 0;
  json j;
  try { f >> j; } catch (...) { return 0; }
  if (j.contains("images") && j["images"].is_array())
    return static_cast<int>(j["images"].size());
  return 0;
}

/// Generate exhaustive pairs JSON: all (i,j) where i < j
static void write_exhaustive_pairs(const std::string& output_path, int n_images) {
  json pairs_arr = json::array();
  for (int i = 0; i < n_images; ++i) {
    for (int j = i + 1; j < n_images; ++j) {
      pairs_arr.push_back({{"image1_index", i}, {"image2_index", j}});
    }
  }
  json out = {{"pairs", pairs_arr}};
  std::ofstream f(output_path);
  f << out.dump(2) << "\n";
  LOG(INFO) << "Wrote " << pairs_arr.size() << " exhaustive pairs to " << output_path;
}

/// Read geo output pairs.json → set of (min,max) index pairs + per-image neighbour count
static void read_geo_pairs(const std::string& pairs_path,
                           std::set<std::pair<int,int>>& verified_pairs,
                           std::map<int,int>& neighbour_count,
                           int n_images) {
  // Init counts to 0
  for (int i = 0; i < n_images; ++i) neighbour_count[i] = 0;

  std::ifstream f(pairs_path);
  if (!f.is_open()) {
    LOG(WARNING) << "Cannot open geo pairs: " << pairs_path;
    return;
  }
  json j;
  try { f >> j; } catch (...) { return; }
  if (!j.contains("pairs") || !j["pairs"].is_array()) return;

  for (const auto& p : j["pairs"]) {
    int i1 = p.value("image1_index", -1);
    int i2 = p.value("image2_index", -1);
    if (i1 < 0 || i2 < 0) continue;
    int lo = std::min(i1, i2), hi = std::max(i1, i2);
    if (verified_pairs.insert({lo, hi}).second) {
      neighbour_count[lo]++;
      neighbour_count[hi]++;
    }
  }
  LOG(INFO) << "Read " << verified_pairs.size() << " verified pairs from " << pairs_path;
}

/// Write final merged pairs JSON
static void write_final_pairs(const std::string& output_path,
                              const std::set<std::pair<int,int>>& pairs) {
  json pairs_arr = json::array();
  for (const auto& [i, j] : pairs) {
    pairs_arr.push_back({{"image1_index", i}, {"image2_index", j}});
  }
  json out = {{"pairs", pairs_arr}};
  std::ofstream f(output_path);
  f << out.dump(2) << "\n";
  LOG(INFO) << "Wrote " << pairs_arr.size() << " final pairs to " << output_path;
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char* argv[]) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = 1;

  g_bin_dir = fs::path(argv[0]).parent_path().string();
  if (g_bin_dir.empty()) g_bin_dir = ".";

  std::string image_list;
  std::string feat_dir;
  std::string work_dir;
  std::string output_path;
  std::string match_backend = "cuda";
  std::string match_impl = "cascade-gpu";
  std::string log_level;
  int min_neighbours = 5;
  int match_threads = 4;
  int max_features = 4096;
  // Cascade (CPU or GPU): shared tuning; GPU-only where noted.
  int cascade_sample_images = 256;
  int cascade_image_block_size = 1000;
  int cascade_min_output_matches = 16;
  std::string cascade_cpu_preset = "modern";
  int cascade_gpu_device = 0;

  CmdLine cmd("InsightAT Retrieval-by-Matching – discover pairs via exhaustive low-res matching + F verification");
  cmd.add(make_option('l', image_list, "image-list").doc("Image list JSON (images_all.json)"));
  cmd.add(make_option('f', feat_dir, "feat-dir").doc("Feature directory (.isat_feat files)"));
  cmd.add(make_option('w', work_dir, "work-dir").doc("Working directory for intermediate match/geo results"));
  cmd.add(make_option('o', output_path, "output").doc("Output pairs JSON path"));
  cmd.add(make_option(0, match_impl, "match-impl")
              .doc("Matcher: gpu | cascade | cascade-gpu (default: cascade-gpu; "
                   "gpu=isat_match, cascade=CPU hash, cascade-gpu=GPU hash)"));
  cmd.add(make_option(0, match_backend, "match-backend")
              .doc("For --match-impl=gpu only: cuda or glsl (default: cuda)"));
  cmd.add(make_option('k', min_neighbours, "min-neighbours").doc("Min neighbours; images below this get exhaustive pairs added (default: 5)"));
  cmd.add(make_option(0, max_features, "max-features")
              .doc("For --match-impl=gpu only: max features per image (default: 4096)"));
  cmd.add(make_option(0, match_threads, "threads").doc("Matching worker threads (default: 4)"));
  cmd.add(make_option(0, cascade_sample_images, "cascade-sample-images")
              .doc("For cascade / cascade-gpu: sample images for global mean (default: 256)"));
  cmd.add(make_option(0, cascade_image_block_size, "cascade-image-block-size")
              .doc("For cascade / cascade-gpu: max unique images per block (default: 1000)"));
  cmd.add(make_option(0, cascade_min_output_matches, "cascade-min-output-matches")
              .doc("For cascade / cascade-gpu: skip writing .isat_match if matches below this threshold (default: 16)"));
  cmd.add(make_option(0, cascade_cpu_preset, "cascade-cpu-preset")
              .doc("For --match-impl=cascade: legacy or modern (default: modern)"));
  cmd.add(make_option(0, cascade_gpu_device, "cascade-gpu-device")
              .doc("For --match-impl=cascade-gpu: CUDA device id (default: 0)"));
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_switch(0, "calibrated-pinhole")
              .doc("Use trusted pinhole intrinsics and distortion; verify pairs by calibrated E"));
  cmd.add(
      make_switch(0, "calibrated-mixed")
          .doc("Verify calibrated pinhole/Brown, fisheye and mixed pairs with CPU calibrated E"));
  cmd.add(make_switch(0, "bearing-cuda")
              .doc("Verify calibrated pinhole/fisheye pairs with CUDA bearing-vector E"));
  cmd.add(make_switch('v', "verbose").doc("Verbose (INFO)"));
  cmd.add(make_switch('q', "quiet").doc("Quiet (ERROR only)"));
  cmd.add(make_switch('h', "help").doc("Show help"));

  try { cmd.process(argc, argv); }
  catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (cmd.checkHelp(argv[0])) return 0;
  if (image_list.empty() || feat_dir.empty() || work_dir.empty() || output_path.empty()) {
    std::cerr << "Error: -l, -f, -w, -o are all required\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (match_impl != "gpu" && match_impl != "cascade" && match_impl != "cascade-gpu") {
    std::cerr << "Error: --match-impl must be gpu, cascade, or cascade-gpu\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (cascade_image_block_size <= 0 || cascade_sample_images <= 0 || cascade_min_output_matches < 0) {
    std::cerr << "Error: --cascade-image-block-size and --cascade-sample-images must be > 0; "
                 "--cascade-min-output-matches must be >= 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (match_impl == "cascade" && cascade_cpu_preset != "legacy" && cascade_cpu_preset != "modern") {
    std::cerr << "Error: --cascade-cpu-preset must be legacy or modern\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  insight::tools::apply_log_level(cmd.used('v'), cmd.used('q'), log_level);

  auto t_start = std::chrono::steady_clock::now();

  int n_images = count_images(image_list);
  if (n_images < 2) {
    LOG(ERROR) << "Need at least 2 images, got " << n_images;
    return 1;
  }
  int n_exhaustive = n_images * (n_images - 1) / 2;
  LOG(INFO) << "Images: " << n_images << ", exhaustive pairs: " << n_exhaustive;

  // ── Paths ────────────────────────────────────────────────────────────────
  fs::path wp = fs::absolute(work_dir);
  fs::path match_dir = wp / "match";
  fs::path geo_dir   = wp / "geo";
  fs::path exhaustive_pairs = wp / "exhaustive_pairs.json";
  fs::path matched_pairs = wp / "matched_pairs.json";
  fs::create_directories(match_dir);
  fs::create_directories(geo_dir);

  LOG(INFO) << "Retrieval pair JSONs:";
  LOG(INFO) << "  candidate_pairs : " << exhaustive_pairs.string();
  LOG(INFO) << "  matched_pairs   : " << matched_pairs.string();
  LOG(INFO) << "  verified_pairs  : " << (geo_dir / "pairs.json").string();
  LOG(INFO) << "  final_pairs     : " << output_path;

  // ── Step 1: Generate exhaustive pairs ────────────────────────────────────
  LOG(INFO) << "=== Step 1/3: Generate exhaustive pairs ===";
  write_exhaustive_pairs(exhaustive_pairs.string(), n_images);

  // ── Step 2: Match (low-res features) ─────────────────────────────────────
  LOG(INFO) << "=== Step 2/3: Exhaustive matching (low-res, impl=" << match_impl << ") ===";
  if (match_impl == "gpu") {
    run_or_die("match",
               {tool_path("isat_match"),
                "-i",
                exhaustive_pairs.string(),
                "-f",
                feat_dir,
                "-o",
                match_dir.string(),
                "--output-pairs-json",
                matched_pairs.string(),
                "--match-backend",
                match_backend,
                "--max-features",
                std::to_string(max_features),
                "--threads",
                std::to_string(match_threads),
                "--image-list",
                image_list});
  } else if (match_impl == "cascade") {
    run_or_die("match",
               {tool_path("isat_cpu_cascade_hashing_match"),
                "-i",
                exhaustive_pairs.string(),
                "-f",
                feat_dir,
                "-o",
                match_dir.string(),
                "--output-pairs-json",
                matched_pairs.string(),
                "-j",
                std::to_string(match_threads),
                "--sample-images",
                std::to_string(cascade_sample_images),
                "--image-block-size",
                std::to_string(cascade_image_block_size),
                "--min-output-matches",
                std::to_string(cascade_min_output_matches),
                "--preset",
                cascade_cpu_preset,
                "--image-list",
                image_list});
  } else {
    run_or_die("match",
               {tool_path("isat_gpu_cascade_hashing_match"),
                "-i",
                exhaustive_pairs.string(),
                "-f",
                feat_dir,
                "-o",
                match_dir.string(),
                "--output-pairs-json",
                matched_pairs.string(),
                "-j",
                std::to_string(match_threads),
                "--cuda-device",
                std::to_string(cascade_gpu_device),
                "--sample-images",
                std::to_string(cascade_sample_images),
                "--image-block-size",
                std::to_string(cascade_image_block_size),
                "--min-output-matches",
                std::to_string(cascade_min_output_matches),
                "--image-list",
                image_list});
  }
  // ── Step 3: Geometric verification (F; pairs.json = F_ok only) ────────────
  LOG(INFO) << "=== Step 3/3: Geometric verification (F, -t=" << kRetrievalGeoThreshFPx
            << "px, min-inliers=" << kRetrievalGeoMinInliers << ") ===";
  const std::string geo_cuda_bin = tool_path("isat_geo_cuda");
  bool mixed_cpu_pinhole = false;
  if (cmd.used("calibrated-pinhole")) {
    std::ifstream in(image_list);
    const json project = json::parse(in, nullptr, false);
    if (project.is_object() && project.contains("cameras") && project["cameras"].is_array()) {
      bool brown = false, fish = false;
      for (const auto& c : project["cameras"]) {
        if (!c.is_object())
          continue;
        const std::string model = c.value("camera_model", std::string("brown"));
        if (model == "opencv_fisheye" || model == "fisheye")
          fish = true;
        else if (model == "brown" || model == "pinhole" || model == "brown_conrady")
          brown = true;
      }
      mixed_cpu_pinhole = brown && fish;
    }
  }
  bool has_fisheye = false, has_brown = false, has_spherical = false;
  {
    std::ifstream in(image_list);
    const json project = json::parse(in, nullptr, false);
    if (project.is_object() && project.contains("cameras") && project["cameras"].is_array()) {
      for (const auto& c : project["cameras"]) {
        if (!c.is_object())
          continue;
        const auto it = c.find("camera_model");
        const std::string model =
            it != c.end() && it->is_string() ? it->get<std::string>() : std::string("brown");
        if (model == "opencv_fisheye" || model == "fisheye")
          has_fisheye = true;
        else if (model == "equirectangular" || model == "spherical")
          has_spherical = true;
        else
          has_brown = true;
      }
    }
  }
  const bool calibrated_cpu = cmd.used("calibrated-mixed") || mixed_cpu_pinhole;
  // Match the final geometry verification route for fisheye, mixed and panoramic projects.
  const bool model_aware_geo = !cmd.used("bearing-cuda") && !calibrated_cpu &&
                               !cmd.used("calibrated-pinhole") && (has_fisheye || has_spherical);
  if (geo_cuda_bin != "isat_geo_cuda" && fs::exists(geo_cuda_bin) && !calibrated_cpu &&
      !model_aware_geo) {
    LOG(INFO) << "Geometry backend resolved: cuda (isat_geo_cuda)";
    {
      std::vector<std::string> calibrated_cmd = {tool_path("isat_geo_cuda"),
                "-i",
                matched_pairs.string(),
                "-m",
                match_dir.string(),
                "-o",
                geo_dir.string(),
                "-l",
                image_list,
                "-t",
                kRetrievalGeoThreshFPx,
                "--min-inliers",
                std::to_string(kRetrievalGeoMinInliers),
                "--vis"};
      if (cmd.used("calibrated-pinhole"))
        calibrated_cmd.push_back("--calibrated-pinhole");
      if (cmd.used("bearing-cuda"))
        calibrated_cmd.push_back("--bearing-cuda");
      run_or_die("geo", calibrated_cmd);
    }
  } else {
    if (cmd.used("bearing-cuda")) {
      LOG(ERROR) << "--bearing-cuda requires isat_geo_cuda";
      return 1;
    }
    if (cmd.used("calibrated-mixed") && cmd.used("calibrated-pinhole")) {
      LOG(ERROR) << "--calibrated-mixed and --calibrated-pinhole are mutually exclusive";
      return 1;
    }
    const bool mixed_gpu = model_aware_geo && has_fisheye && has_brown && !has_spherical &&
                           geo_cuda_bin != "isat_geo_cuda" && fs::exists(geo_cuda_bin);
    const std::string model_backend = mixed_gpu ? "gpu" : "poselib";
    if (calibrated_cpu) {
      LOG(INFO) << "Geometry backend resolved: cpu calibrated E (isat_geo)";
    } else if (model_aware_geo) {
      LOG(INFO) << "Geometry backend resolved: " << model_backend
                << " camera-aware (isat_geo)";
    } else {
      LOG(WARNING) << "Geometry backend downgrade: requested cuda, but isat_geo_cuda not found at "
                   << geo_cuda_bin << "; falling back to isat_geo --backend gpu-gl";
      LOG(INFO) << "Geometry backend resolved: gpu-gl (isat_geo)";
    }
    {
      std::vector<std::string> calibrated_cmd = {tool_path("isat_geo"),
                                                 "-i",
                                                 matched_pairs.string(),
                                                 "-m",
                                                 match_dir.string(),
                                                 "-o",
                                                 geo_dir.string(),
                                                 "--image-list",
                                                 image_list,
                                                 "-t",
                                                 kRetrievalGeoThreshFPx,
                                                 "--min-inliers",
                                                 std::to_string(kRetrievalGeoMinInliers),
                                                 "--backend",
                                                 calibrated_cpu ? "cpu"
                                                 : model_aware_geo ? model_backend
                                                                   : "gpu-gl",
                                                 "--vis"};
      if (model_aware_geo && has_fisheye) {
        calibrated_cmd.push_back("--camera-model");
        calibrated_cmd.push_back(has_brown ? "auto" : "opencv_fisheye");
      }
      if (cmd.used("calibrated-pinhole"))
        calibrated_cmd.push_back("--calibrated-pinhole");
      if (cmd.used("calibrated-mixed"))
        calibrated_cmd.push_back("--calibrated-mixed");
      run_or_die("geo", calibrated_cmd);
    }
  }

  // ── Analyse results ──────────────────────────────────────────────────────
  std::set<std::pair<int,int>> verified_pairs;
  std::map<int,int> neighbour_count;
  read_geo_pairs((geo_dir / "pairs.json").string(), verified_pairs, neighbour_count, n_images);

  LOG(INFO) << "Retrieval pair flow complete:";
  LOG(INFO) << "  candidate_pairs : " << exhaustive_pairs.string();
  LOG(INFO) << "  matched_pairs   : " << matched_pairs.string();
  LOG(INFO) << "  verified_pairs  : " << (geo_dir / "pairs.json").string();
  LOG(INFO) << "  final_pairs     : " << output_path;

  LOG(INFO) << "Verified pairs: " << verified_pairs.size() << " / " << n_exhaustive;

  // ── Supplement weak images ───────────────────────────────────────────────
  int weak_count = 0;
  int added_pairs = 0;
  for (int i = 0; i < n_images; ++i) {
    if (neighbour_count[i] < min_neighbours) {
      weak_count++;
      // Add pairs to ALL other images (unverified, "better too many than too few")
      for (int j = 0; j < n_images; ++j) {
        if (i == j) continue;
        int lo = std::min(i, j), hi = std::max(i, j);
        if (verified_pairs.insert({lo, hi}).second)
          added_pairs++;
      }
    }
  }
  if (weak_count > 0) {
    LOG(INFO) << "Weak images (neighbours < " << min_neighbours << "): " << weak_count
              << ", added " << added_pairs << " exhaustive pairs for them";
  } else {
    LOG(INFO) << "All images have >= " << min_neighbours << " neighbours, no supplement needed";
  }

  // ── Write final output ───────────────────────────────────────────────────
  write_final_pairs(output_path, verified_pairs);

  double total_secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  LOG(INFO) << "Retrieval-by-matching complete in " << total_secs << "s";
  LOG(INFO) << "  Verified: " << (verified_pairs.size() - added_pairs)
            << ", supplemented: " << added_pairs
            << ", total: " << verified_pairs.size();

  insight::tools::print_event(insight::tools::make_event(
      "retrieval_match.complete", true,
      {{"output", output_path},
       {"pairs", static_cast<int>(verified_pairs.size())},
       {"elapsed_s", total_secs}}));
  return 0;
}
