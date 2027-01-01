/**
 * isat - Agent and human discovery entry for InsightAT.
 *
 *   isat --help | --version
 *   isat catalog
 *   isat describe <tool>
 *   isat inspect-dataset --input DIR
 *   isat inspect-work --work DIR
 *   isat inspect-result --work DIR
 *   isat inspect-edit --project FILE
 *
 * catalog / describe / inspect-* write ISAT_EVENT on stdout.
 * --help and --version stay human text on stdout.
 */

#include "cli_events.h"
#include "cmdLine/cmdLine.h"
#include "colmap_sparse_io.h"
#include "colmap_sparse_stats.h"
#include "pipeline_strategy.h"

#include <cstdio>
#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

#include "algorithm/modules/camera/camera_utils.h"

#include <Eigen/Core>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <glog/logging.h>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using json = nlohmann::json;
using insight::tools::kExitOk;
using insight::tools::kExitRun;
using insight::tools::kExitUsage;
using insight::tools::make_event;
using insight::tools::print_event;
using insight::tools::print_help;

#ifndef INSIGHTAT_VERSION
#define INSIGHTAT_VERSION "0.0.0"
#endif

namespace {

json arg_desc(const std::string& name, const std::string& type, bool required,
              const std::string& summary, const json& default_value = nullptr) {
  json a = {{"name", name}, {"type", type}, {"required", required}, {"summary", summary}};
  if (!default_value.is_null())
    a["default"] = default_value;
  return a;
}

json tool_desc(const std::string& name, const std::string& summary, const json& args,
               const json& inputs, const json& outputs, const json& events, const json& artifacts) {
  return {{"name", name},
          {"summary", summary},
          {"args", args},
          {"inputs", inputs},
          {"outputs", outputs},
          {"events", events},
          {"artifacts", artifacts},
          {"exit_codes", {{"0", "success"}, {"1", "runtime failure"}, {"2", "usage error"}}}};
}

json catalog_tools() {
  json tools = json::array();
  tools.push_back(tool_desc(
      "isat", "Discover capabilities and inspect datasets, work dirs, and results",
      json::array(
          {arg_desc("command", "string", true,
                    "catalog | describe | camera-schema | validate-camera | inspect-dataset | "
                    "inspect-work | inspect-result | inspect-edit")}),
      json::array({"paths"}), json::array({"ISAT_EVENT"}),
      json::array({"catalog", "describe", "camera.schema", "camera.validate", "inspect.dataset",
                   "inspect.work", "inspect.result", "inspect.edit"}),
      json::array()));
  tools.push_back(tool_desc(
      "isat_sfm", "End-to-end sparse reconstruction driver",
      json::array({arg_desc("-i/--input", "dir", false, "Image directory"),
                   arg_desc("--rig", "file", false, "Rig calibration JSON (create only)"),
                   arg_desc("--captures", "file", false, "Rig capture CSV"),
                   arg_desc("--videos", "file", false, "Rig video CSV"),
                   arg_desc("--video", "dir", false,
                            "Ordered frames; brown/fisheye need a calibrated camera, "
                            "equirectangular --video stays on the default spherical pipeline"),
                   arg_desc("--video-manifest", "file", false, "Explicit frame timeline"),
                   arg_desc("--video-stride", "integer", false, "Frame interval", "1"),
                   arg_desc("--video-pairing", "string", false, "temporal | retrieval", "temporal"),
                   arg_desc("-w/--work-dir", "dir", true, "Work directory"),
                   arg_desc("--existing-task", "flag", false, "Reuse images_all.json"),
                   arg_desc("--steps", "string", false, "Comma-separated stages or rig_sfm for imported rig projects",
                            "create,extract,match,tracks,seed_eval,incremental_sfm"),
                   arg_desc("--undistort", "flag", false, "Also export undistorted images"),
                   arg_desc("--fix-intrinsics", "flag", false, "Hold intrinsics fixed in BA"),
                   arg_desc("--rebuild", "flag", false, "Clean pipeline outputs then rerun"),
                   arg_desc("--clean-from", "string", false, "features | matching | sfm"),
                   arg_desc("--dry-run", "flag", false, "Validate and print planned steps"),
                   arg_desc("--params", "file", false, "JSON job file"),
                   arg_desc("--camera", "file", false,
                            "Camera calibration JSON; selects calibrated except for "
                            "equirectangular --video"),
                   arg_desc("--strategy", "string", false, "default | calibrated", "default"),
                   arg_desc("--refine", "string", false,
                            "off | on | record; default strategy: off, calibrated strategy: on"),
                   arg_desc("--geometry-backend", "string", false,
                            "auto | bearing-cuda | cpu | legacy-cuda", "auto"),
                   arg_desc("--final-reregistration", "string", false, "off | record | on"),
                   arg_desc("--high-precision-refinement", "string", false, "off | on"),
                   arg_desc("--help-all", "flag", false, "Show all advanced options")}),
      json::array({"image directory, video frame directory or images_all.json"}),
      json::array({"ISAT_EVENT", "work directory"}),
      json::array({"pipeline.start", "progress", "step.start", "step.end", "pipeline.end"}),
      json::array({"project.iat", "images_all.json", "incremental_sfm/", "logs/", "sfm_timing.json",
                   "pipeline_config.json", "result.json", "video/frames.json"})));
  tools.push_back(
      tool_desc("isat_project", "Create and inspect project.iat and AT task snapshots",
                json::array({arg_desc("subcommand", "string", true,
                                      "create|add-group|add-images|set-camera|set-cs|inspect|ls|"
                                      "create-at-task|delete-at-task|extract")}),
                json::array({"project.iat"}), json::array({"ISAT_EVENT"}),
                json::array({"project.create", "project.inspect", "project.ls", "project.extract"}),
                json::array({"project.iat", "images_all.json"})));
  tools.push_back(tool_desc("isat_camera_estimator", "Estimate per-group intrinsics from EXIF",
                            json::array({arg_desc("-p", "file", true, "project.iat")}),
                            json::array({"project.iat"}), json::array({"ISAT_EVENT"}),
                            json::array({"camera_estimator.estimate"}),
                            json::array({"project.iat", "camera_estimate_meta.json"})));
  tools.push_back(tool_desc("isat_extract", "Extract SIFT features",
                            json::array({arg_desc("-l", "file", true, "images_all.json")}),
                            json::array({"images_all.json"}), json::array({"ISAT_EVENT"}),
                            json::array({"extract.complete"}),
                            json::array({"feat/", "feat_retrieval/"})));
  tools.push_back(tool_desc("isat_retrieval_match", "Discover candidate pairs by low-res matching",
                            json::array({arg_desc("-l", "file", true, "images_all.json")}),
                            json::array({"images_all.json", "feat_retrieval/"}),
                            json::array({"ISAT_EVENT"}), json::array({"retrieval_match.complete"}),
                            json::array({"match/pairs_retrieve.json"})));
  tools.push_back(tool_desc("isat_match", "Match features and verify geometry",
                            json::array({arg_desc("-l", "file", true, "images_all.json")}),
                            json::array({"images_all.json", "feat/"}), json::array({"ISAT_EVENT"}),
                            json::array({"match.complete"}), json::array({"match/", "geo/"})));
  tools.push_back(tool_desc("isat_tracks", "Build tracks from matches and geometry",
                            json::array({arg_desc("-o", "file", true, "output tracks IDC")}),
                            json::array({"geo/pairs.json"}), json::array({"ISAT_EVENT"}),
                            json::array({"tracks.build"}),
                            json::array({"tracks/tracks.isat_tracks"})));
  tools.push_back(tool_desc("isat_seed_eval", "Evaluate initial-pair strategies",
                            json::array({arg_desc("-p", "file", true, "images_all.json")}),
                            json::array({"tracks", "images_all.json"}), json::array({"ISAT_EVENT"}),
                            json::array({"seed_eval.complete"}),
                            json::array({"seed_eval_all/best_seed.json"})));
  tools.push_back(tool_desc("isat_incremental_sfm", "Incremental SfM and bundle adjustment",
                            json::array({arg_desc("-t", "file", true, "tracks IDC"),
                                         arg_desc("-p", "file", true, "images_all.json"),
                                         arg_desc("-o", "dir", true, "output directory")}),
                            json::array({"tracks", "images_all.json", "geo/"}),
                            json::array({"ISAT_EVENT"}), json::array({"incremental_sfm.complete"}),
                            json::array({"poses.json", "colmap/sparse/0/"})));
  tools.push_back(tool_desc("isat_undistort", "Undistort registered images and write COLMAP",
                            json::array({arg_desc("-p", "file", true, "images_all.json")}),
                            json::array({"poses.json", "images"}), json::array({"ISAT_EVENT"}),
                            json::array({"undistort.complete"}),
                            json::array({"colmap/images/", "colmap/sparse/0/"})));
  tools.push_back(tool_desc("isat_geo", "Two-view geometry verification", json::array(),
                            json::array({"matches"}), json::array({"ISAT_EVENT"}),
                            json::array({"geo.complete"}), json::array({"geo/"})));
  tools.push_back(tool_desc("isat_geo_cuda", "CUDA two-view geometry pipeline", json::array(),
                            json::array({"matches"}), json::array({"ISAT_EVENT"}),
                            json::array({"geo.complete"}), json::array({"geo/"})));
  tools.push_back(tool_desc("isat_focal_from_geo", "Estimate focal length from the view graph",
                            json::array(), json::array({"geo/", "images_all.json"}),
                            json::array({"ISAT_EVENT"}), json::array(),
                            json::array({"images_all.json"})));
  tools.push_back(tool_desc("isat_ba_replay", "Replay a serialized BA snapshot", json::array(),
                            json::array({"BA snapshot"}), json::array({"ISAT_EVENT"}),
                            json::array({"ba_replay.complete"}), json::array()));
  tools.push_back(tool_desc("isat_cpu_cascade_hashing_match", "CPU cascade hashing matcher",
                            json::array(), json::array({"features"}), json::array({"ISAT_EVENT"}),
                            json::array(), json::array({"match/"})));
  tools.push_back(tool_desc("isat_gpu_cascade_hashing_match", "CUDA cascade hashing matcher",
                            json::array(), json::array({"features"}), json::array({"ISAT_EVENT"}),
                            json::array(), json::array({"match/"})));
  tools.push_back(tool_desc("isat_retrieve", "Standalone image-pair retrieval", json::array(),
                            json::array({"images"}), json::array({"ISAT_EVENT"}), json::array(),
                            json::array()));
  tools.push_back(tool_desc("isat_train_vlad", "Train a VLAD codebook", json::array(),
                            json::array({"images"}), json::array({"ISAT_EVENT"}), json::array(),
                            json::array()));
  tools.push_back(tool_desc(
      "isat_edit", "Headless tie-point and control-point editing using image pixel observations",
      json::array({arg_desc("subcommand", "string", true,
                            "assist|observe|add-gcp|update-gcp|delete-gcp|delete-obs|"
                            "import-csv|import-project|triangulate|refine|align|ba"),
                   arg_desc("--sparse", "dir", true, "COLMAP sparse directory"),
                   arg_desc("--project/--session", "file", true, "Viewer project JSON"),
                   arg_desc("--out-session/--out-project", "file", false, "Output Viewer project"),
                   arg_desc("--out-sparse", "dir", false, "Output COLMAP text sparse directory"),
                   arg_desc("--no-write-sparse", "flag", false, "Update project only"),
                   arg_desc("--image-id", "int", false, "COLMAP image id for an observation"),
                   arg_desc("--u", "float", false, "Observation u in image pixels"),
                   arg_desc("--v", "float", false, "Observation v in image pixels"),
                   arg_desc("--gcp-id", "int", false, "Control point id"),
                   arg_desc("--tie-id", "string", false, "Tie point id"),
                   arg_desc("--name", "string", false, "Control point name"),
                   arg_desc("--x/--y/--z", "float", false, "Survey coordinates"),
                   arg_desc("--sx/--sy/--sz", "float", false, "Survey sigma"),
                   arg_desc("--type", "string", false, "full|horizontal|vertical|check", "full"),
                   arg_desc("--csv", "file", false, "CSV file for import-csv"),
                   arg_desc("--from-project", "file", false, "project.iat for import-project")}),
      json::array({"COLMAP sparse", "*.iat_view.json or *.isat_edit.json", "CSV", "project.iat"}),
      json::array({"ISAT_EVENT", "Viewer project JSON"}),
      json::array({"progress", "edit.assist", "edit.observe", "edit.add-gcp", "edit.update-gcp",
                   "edit.delete-gcp", "edit.delete-obs", "edit.import-csv", "edit.import-project",
                   "edit.triangulate", "edit.refine", "edit.align", "edit.ba"}),
      json::array({"*.iat_view.json", "colmap_edit/sparse/0/"})));
  tools.push_back(tool_desc(
      "isat_export_pinhole_tiles", "Export fisheye images as overlapping pinhole tiles",
      json::array({arg_desc("-p", "file", true, "images_all.json"),
                   arg_desc("-t", "file", true, "Reconstruction tracks"),
                   arg_desc("-j", "file", true, "poses.json"),
                   arg_desc("-o", "dir", true, "Output directory")}),
      json::array({"images_all.json", "poses.json", "tracks"}), json::array({"ISAT_EVENT"}),
      json::array(), json::array({"incremental_sfm/pinhole_tiles/"})));
  tools.push_back(tool_desc("isat_twoview", "Estimate two-view geometry", json::array(),
                            json::array({"matches"}), json::array({"ISAT_EVENT"}), json::array(),
                            json::array()));
  tools.push_back(tool_desc("isat_calibrate", "Camera calibration utilities", json::array(),
                            json::array({"images"}), json::array({"ISAT_EVENT"}), json::array(),
                            json::array()));

  auto add_args = [&](const std::string& name, const json& args) {
    for (auto& tool : tools)
      if (tool["name"] == name)
        for (const auto& a : args)
          tool["args"].push_back(a);
  };
  add_args(
      "isat_geo",
      json::array({arg_desc("--calibrated-pinhole", "flag", false,
                            "Calibrated Brown essential-matrix geometry"),
                   arg_desc("--calibrated-mixed", "flag", false,
                            "Calibrated Brown, fisheye, and mixed essential-matrix geometry")}));
  add_args("isat_geo_cuda", json::array({arg_desc("--calibrated-pinhole", "flag", false,
                                                  "Original CUDA calibrated pinhole geometry"),
                                         arg_desc("--bearing-cuda", "flag", false,
                                                  "CUDA bearing-vector geometry")}));
  add_args(
      "isat_retrieval_match",
      json::array({arg_desc("--calibrated-pinhole", "flag", false, "Calibrated pinhole geometry"),
                   arg_desc("--calibrated-mixed", "flag", false, "CPU calibrated mixed geometry"),
                   arg_desc("--bearing-cuda", "flag", false, "CUDA bearing-vector geometry")}));
  add_args(
      "isat_tracks",
      json::array(
          {arg_desc("--hierarchical-uf", "flag", false, "Build hierarchical tracks"),
           arg_desc("--calibrated-tracks", "flag", false, "Build calibrated hierarchical tracks"),
           arg_desc("--pinhole-direct-match", "flag", false, "Build direct-match pinhole tracks"),
           arg_desc("--verified-matches-only", "flag", false,
                    "Rebuild only the verified match graph")}));
  add_args(
      "isat_seed_eval",
      json::array(
          {arg_desc("--calibrated-tracks", "flag", false, "Use calibrated direct-match selection"),
           arg_desc("--logical-tracks", "flag", false, "Split and merge logical tracks")}));
  add_args(
      "isat_incremental_sfm",
      json::array(
          {arg_desc("--track-mode", "string", false, "prebuilt | incremental", "prebuilt"),
           arg_desc("--calibrated-tracks", "flag", false, "Use calibrated direct-match selection"),
           arg_desc("--logical-tracks", "flag", false, "Split and merge logical tracks"),
           arg_desc("--pinhole-direct-match", "flag", false, "Use pinhole direct-match selection"),
           arg_desc("--final-reregistration", "string", false, "off | record | on", "off"),
           arg_desc("--high-precision-refinement", "string", false, "off | on", "off"),
           arg_desc("--final-refinement-resume", "dir", false, "Checkpoint or previous output"),
           arg_desc("--final-refinement-auto-intrinsics", "string", false,
                    "Optimize automatically estimated intrinsics in final refinement", "off")}));
  for (auto& tool : tools)
    if (tool["name"] == "isat_sfm")
      tool["capabilities"] = insight::tools::pipeline_capabilities();
  return tools;
}

fs::path g_executable;

json pipeline_cli_options() {
  fs::path dir = g_executable.parent_path();
#ifdef _WIN32
  fs::path binary = dir / "isat_sfm.exe";
#else
  fs::path binary = dir / "isat_sfm";
#endif
  if (!fs::exists(binary))
    return json::array();
#ifdef _WIN32
  const std::string command = "\"\"" + binary.string() + "\" --describe-options\"";
  FILE* pipe = _popen(command.c_str(), "r");
#else
  std::string quoted = "'";
  for (char c : binary.string()) {
    if (c == '\'')
      quoted += "'\\''";
    else
      quoted += c;
  }
  quoted += "'";
  const std::string command = quoted + " --describe-options 2>/dev/null";
  FILE* pipe = popen(command.c_str(), "r");
#endif
  if (!pipe)
    return json::array();
  std::string output;
  char buffer[4096];
  while (fgets(buffer, sizeof(buffer), pipe))
    output += buffer;
#ifdef _WIN32
  _pclose(pipe);
#else
  pclose(pipe);
#endif
  std::istringstream in(output);
  std::string line;
  while (std::getline(in, line)) {
    if (line.compare(0, 11, "ISAT_EVENT ") == 0) {
      try {
        const json event = json::parse(line.substr(11));
        return event.at("data").at("options");
      } catch (...) {
      }
    }
  }
  return json::array();
}

json catalog_with_cli() {
  json tools = catalog_tools();
  const json options = pipeline_cli_options();
  for (auto& tool : tools) {
    if (tool["name"] != "isat_sfm")
      continue;
    std::set<std::string> known;
    for (const auto& arg : tool["args"]) {
      std::string name = arg.value("name", "");
      const auto slash = name.find('/');
      if (slash != std::string::npos)
        name = name.substr(slash + 1);
      known.insert(name);
    }
    for (const auto& option : options) {
      const std::string name = "--" + option.value("name", "");
      if (!known.count(name))
        tool["args"].push_back(
            arg_desc(name, option.value("type", "value"), false, option.value("summary", "")));
    }
  }
  return tools;
}

const std::set<std::string> kImageExts = {".jpg",  ".jpeg", ".png", ".tif",
                                          ".tiff", ".bmp",  ".webp"};

std::string lower_ext(const fs::path& p) {
  std::string ext = p.extension().string();
  for (char& c : ext)
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return ext;
}

json read_json_file(const fs::path& path) {
  std::ifstream in(path);
  if (!in)
    return nullptr;
  json j;
  try {
    in >> j;
  } catch (...) {
    return nullptr;
  }
  return j;
}

bool dir_has_files(const fs::path& dir, const std::string& suffix) {
  if (!fs::is_directory(dir))
    return false;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (entry.path().filename().string().size() >= suffix.size() &&
        entry.path().filename().string().compare(
            entry.path().filename().string().size() - suffix.size(), suffix.size(), suffix) == 0)
      return true;
  }
  return false;
}

int run_catalog() {
  json tools = catalog_with_cli();
  print_event(make_event("catalog", true,
                         {{"version", INSIGHTAT_VERSION},
                          {"tools", tools},
                          {"pipeline", insight::tools::pipeline_capabilities()},
                          {"event_prefix", "ISAT_EVENT "},
                          {"help", "Human --help stays on stdout. Agents use catalog/describe."}}));
  return kExitOk;
}

int run_describe(const std::string& name) {
  if (name.empty()) {
    std::cerr << "Error: describe requires a tool name\n";
    return kExitUsage;
  }
  for (const auto& tool : catalog_with_cli()) {
    if (tool.value("name", "") == name) {
      print_event(make_event("describe", true, tool));
      return kExitOk;
    }
  }
  print_event(make_event("describe", false, {{"name", name}}, "unknown tool", "unknown_tool"));
  return kExitRun;
}

int run_inspect_dataset(int argc, char* argv[]) {
  CmdLine cmd("Inspect an image dataset directory");
  std::string input_dir;
  cmd.add(make_option('i', input_dir, "input").doc("Image directory"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n";
    return kExitUsage;
  }
  if (cmd.checkHelp(argv[0]))
    return kExitOk;
  if (input_dir.empty()) {
    std::cerr << "Error: --input is required\n";
    return kExitUsage;
  }
  const fs::path root(input_dir);
  if (!fs::is_directory(root)) {
    print_event(make_event("inspect.dataset", false, {{"input", input_dir}},
                           "input is not a directory", "not_directory"));
    return kExitRun;
  }

  std::map<std::string, int> ext_counts;
  json suspicious = json::array();
  int images = 0;
  int other_files = 0;
  std::error_code ec;
  for (fs::recursive_directory_iterator it(root, ec), end; it != end; it.increment(ec)) {
    if (ec)
      break;
    if (!it->is_regular_file())
      continue;
    const std::string ext = lower_ext(it->path());
    if (kImageExts.count(ext)) {
      ++images;
      ext_counts[ext] += 1;
      std::error_code sec;
      const auto sz = it->file_size(sec);
      if (sec || sz == 0) {
        if (suspicious.size() < 20)
          suspicious.push_back({{"path", it->path().string()}, {"reason", "empty_or_unreadable"}});
      }
    } else {
      ++other_files;
    }
  }

  json counts = json::object();
  for (const auto& kv : ext_counts)
    counts[kv.first] = kv.second;

  json groups = json::array();
  try {
    const auto scanned =
        insight::tools::scan_pipeline_images(root, ".jpg,.jpeg,.png,.tif,.tiff,.bmp,.webp");
    for (const auto& group : scanned) {
      std::map<std::pair<int, int>, int> resolutions;
      int unreadable = 0;
      for (const auto& image : group.images) {
        int width = 0, height = 0;
        if (insight::tools::image_dimensions(image, &width, &height))
          ++resolutions[{width, height}];
        else
          ++unreadable;
      }
      json sizes = json::array();
      for (const auto& r : resolutions)
        sizes.push_back(
            {{"width", r.first.first}, {"height", r.first.second}, {"count", r.second}});
      groups.push_back({{"images", group.relative},
                        {"image_count", group.images.size()},
                        {"resolutions", sizes},
                        {"unreadable", unreadable}});
    }
  } catch (const std::exception& e) {
    print_event(
        make_event("inspect.dataset", false, {{"input", input_dir}}, e.what(), "read_failed"));
    return kExitRun;
  }

  const bool ok = images > 0;
  print_event(make_event("inspect.dataset", ok,
                         {{"input", fs::absolute(root).string()},
                          {"images", images},
                          {"other_files", other_files},
                          {"extensions", counts},
                          {"groups", groups},
                          {"suspicious", suspicious}},
                         ok ? "" : "no images found", ok ? "" : "no_images"));
  return ok ? kExitOk : kExitRun;
}

int run_validate_camera(int argc, char* argv[]) {
  CmdLine cmd("Validate a camera calibration file against an image directory");
  std::string input_dir, camera_file, work_dir;
  std::string extensions = ".jpg,.tif,.png";
  cmd.add(make_option('i', input_dir, "input").doc("Image directory"));
  cmd.add(make_option(0, camera_file, "camera").doc("Camera calibration JSON"));
  cmd.add(make_option('w', work_dir, "work").doc("Existing work directory"));
  cmd.add(make_option(0, extensions, "ext").doc("Image extensions"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n";
    return kExitUsage;
  }
  if (cmd.checkHelp(argv[0]))
    return kExitOk;
  if (camera_file.empty() || (input_dir.empty() == work_dir.empty())) {
    std::cerr << "Error: --camera and exactly one of --input or --work are required\n";
    return kExitUsage;
  }
  try {
    const json document =
        insight::tools::validate_camera_document(insight::tools::read_json_strict(camera_file));
    json groups = json::array();
    if (!input_dir.empty()) {
      groups = insight::tools::validate_camera_for_input(document, input_dir, extensions);
    } else {
      const json project = insight::tools::read_json_strict(fs::path(work_dir) / "images_all.json");
      insight::tools::apply_camera_to_project(project, document, fs::path(), extensions);
    }
    std::vector<insight::camera::Intrinsics> cameras;
    for (const auto& c : document["cameras"])
      cameras.push_back(insight::tools::camera_from_public_json(c));
    bool calibrated = true;
    for (const auto& c : cameras)
      calibrated = calibrated && insight::tools::camera_model_supports(
                                     insight::camera::camera_model_name(c.model), "calibrated");
    print_event(
        make_event("camera.validate", true,
                   {{"valid", true},
                    {"camera", document},
                    {"groups", groups},
                    {"distortion_convention", "opencv"},
                    {"supported_strategies", calibrated ? json::array({"default", "calibrated"})
                                                        : json::array({"default"})}}));
    return kExitOk;
  } catch (const std::exception& e) {
    print_event(
        make_event("camera.validate", false, {{"valid", false}}, e.what(), "invalid_camera"));
    return kExitUsage;
  }
}

int run_inspect_work(int argc, char* argv[]) {
  CmdLine cmd("Inspect an InsightAT work directory");
  std::string work_dir;
  cmd.add(make_option('w', work_dir, "work").doc("Work directory"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n";
    return kExitUsage;
  }
  if (cmd.checkHelp(argv[0]))
    return kExitOk;
  if (work_dir.empty()) {
    std::cerr << "Error: --work is required\n";
    return kExitUsage;
  }
  const fs::path work(work_dir);
  if (!fs::is_directory(work)) {
    print_event(make_event("inspect.work", false, {{"work", work_dir}}, "work is not a directory",
                           "not_directory"));
    return kExitRun;
  }

  const bool has_project = fs::exists(work / "project.iat");
  const bool has_images = fs::exists(work / "images_all.json");
  std::set<std::string> stale;
  try {
    stale = insight::tools::stale_pipeline_steps(work);
  } catch (const std::exception& e) {
    print_event(make_event("inspect.work", false, {{"work", work_dir}}, e.what(), "invalid_state"));
    return kExitRun;
  }
  const bool stale_reconstruction = insight::tools::reconstruction_is_stale(stale);
  const bool has_feat = !stale.count("create") && !stale.count("extract") &&
                        dir_has_files(work / "feat", ".isat_feat");
  const bool match_stale = stale.count("create") || stale.count("extract") || stale.count("match");
  const bool has_match =
      !match_stale && (fs::exists(work / "geo" / "pairs.json") || fs::exists(work / "match"));
  const fs::path sfm_dir = insight::tools::reconstruction_directory(work);
  const bool incremental = sfm_dir == work / "incremental_tracks" / "incremental_sfm";
  const fs::path tracks_dir =
      incremental ? work / "incremental_tracks" / "tracks" : work / "tracks";
  const bool tracks_stale = match_stale || stale.count("tracks");
  const bool has_tracks = !tracks_stale && fs::exists(tracks_dir / "tracks.isat_tracks");
  const bool has_sfm =
      !stale_reconstruction &&
      (fs::exists(sfm_dir / "poses.json") || fs::is_directory(sfm_dir / "colmap" / "sparse" / "0"));
  const json config = read_json_file(work / "pipeline_config.json");
  const json result = read_json_file(work / "result.json");
  const json report = stale_reconstruction
                          ? json(nullptr)
                          : read_json_file(sfm_dir / "final_refinement" / "report.json");
  const fs::path checkpoint = sfm_dir / "final_refinement" / "checkpoint";

  json current = read_json_file(work / "logs" / "current.json");
  std::string run_id;
  std::string log_dir;
  if (current.is_object()) {
    run_id = current.value("run_id", "");
    log_dir = current.value("log_dir", current.value("dir", ""));
  }

  json options = read_json_file(work / "isat_pipeline_options.json");
  json sidecar = read_json_file(work / "insightat-simple-project.json");
  bool fix_intrinsics = false;
  std::string fix_source = "unset";
  if (options.is_object() && options.contains("fix_intrinsics")) {
    fix_intrinsics = options.value("fix_intrinsics", false);
    fix_source = "isat_pipeline_options.json";
  } else if (sidecar.is_object()) {
    if (sidecar.value("cameraMode", "") == "manual") {
      for (const auto& g : sidecar.value("groups", json::array())) {
        if (g.value("fixIntrinsics", false)) {
          fix_intrinsics = true;
          break;
        }
      }
    }
    fix_source = "insightat-simple-project.json";
  }

  if (config.is_object() && config.contains("fix_intrinsics")) {
    fix_intrinsics = config.value("fix_intrinsics", false);
    fix_source = "pipeline_config.json";
  }

  std::string resume_from = "create";
  if (has_sfm)
    resume_from = "";
  else if (has_tracks)
    resume_from = "seed_eval";
  else if (has_match)
    resume_from = "tracks";
  else if (has_feat)
    resume_from = "match";
  else if (stale.count("create"))
    resume_from = "create";
  else if (has_images)
    resume_from = "extract";
  else if (has_project)
    resume_from = "create";

  json viewer_projects = json::array();
  std::error_code scan_ec;
  for (fs::recursive_directory_iterator it(work, scan_ec), end; it != end; it.increment(scan_ec)) {
    if (scan_ec)
      break;
    if (!it->is_regular_file())
      continue;
    const std::string name = it->path().filename().string();
    if ((name.size() >= 14 && name.compare(name.size() - 14, 14, ".iat_view.json") == 0) ||
        (name.size() >= 15 && name.compare(name.size() - 15, 15, ".isat_edit.json") == 0)) {
      viewer_projects.push_back(fs::absolute(it->path()).string());
      if (viewer_projects.size() >= 20)
        break;
    }
  }

  json resumable = json::array();
  if (has_images) {
    if (stale.count("create"))
      resumable.push_back("create");
    else if (stale.count("extract"))
      resumable.push_back("extract");
    if (has_feat)
      resumable.push_back("match");
    if (!match_stale && fs::exists(work / "geo" / "pairs.json"))
      resumable.push_back("tracks");
    if (has_tracks) {
      resumable.push_back("seed_eval");
      resumable.push_back("incremental_sfm");
    }
    if (!incremental && !tracks_stale && !stale.count("incremental_sfm") &&
        (fs::exists(sfm_dir / "poses.json") || fs::exists(checkpoint / "checkpoint.json")))
      resumable.push_back("final_refinement");
    if (has_sfm)
      resumable.push_back("undistort");
  }
  std::string post_status = "not_started";
  if (stale_reconstruction)
    post_status = "stale";
  else if (report.is_object())
    post_status = "completed";
  else if (fs::exists(checkpoint / "checkpoint.json"))
    post_status = "checkpoint_saved";

  json data = {{"work", fs::absolute(work).string()},
               {"has_project", has_project},
               {"has_images_all", has_images},
               {"stages",
                {{"features", has_feat},
                 {"matching", has_match},
                 {"tracks", has_tracks},
                 {"incremental_sfm", has_sfm},
                 {"final_refinement", report.is_object()}}},
               {"run_id", run_id},
               {"log_dir", log_dir},
               {"can_resume", has_images && !has_sfm},
               {"resume_from", resume_from},
               {"resumable_steps", resumable},
               {"fix_intrinsics", fix_intrinsics},
               {"fix_intrinsics_source", fix_source},
               {"gui_sidecar", fs::exists(work / "insightat-simple-project.json")},
               {"strategy", config.is_object() ? config.value("strategy", "default") : "default"},
               {"camera_source", config.is_object() ? config.value("camera_source", "") : ""},
               {"pipeline_config", config},
               {"reconstruction_directory", sfm_dir.lexically_relative(work).generic_string()},
               {"checkpoint", !stale_reconstruction && fs::exists(checkpoint / "checkpoint.json")
                                  ? checkpoint.string()
                                  : ""},
               {"postprocessing_status", post_status},
               {"postprocessing", insight::tools::postprocessing_summary(report)},
               {"result_status", result.is_object() ? result.value("status", "") : ""},
               {"viewer_projects", viewer_projects}};
  if (!stale.empty()) {
    data["stale_steps"] = stale;
    if (stale_reconstruction && data["result_status"] == "completed")
      data["result_status"] = "partial";
  }
  print_event(make_event("inspect.work", true, data));
  return kExitOk;
}

json inspect_observation(const json& obs) {
  json out = {{"image_id", obs.value("image_id", obs.value("imageId", 0))},
              {"u", obs.value("u", 0.0)},
              {"v", obs.value("v", 0.0)}};
  if (obs.contains("image") || obs.contains("name"))
    out["image"] = obs.value("image", obs.value("name", ""));
  return out;
}

json gcp_sigma(const json& gcp) {
  if (gcp.contains("sigma") && gcp["sigma"].is_array() && gcp["sigma"].size() >= 3)
    return gcp["sigma"];
  json sigma = json::array({0.0, 0.0, 0.0});
  if (gcp.contains("cov") && gcp["cov"].is_array() && gcp["cov"].size() >= 3) {
    sigma[0] = std::sqrt(std::max(0.0, gcp["cov"][0].get<double>()));
    sigma[1] = std::sqrt(std::max(0.0, gcp["cov"][1].get<double>()));
    sigma[2] = std::sqrt(std::max(0.0, gcp["cov"][2].get<double>()));
  }
  return sigma;
}

bool project_gcp_observation(const ColmapSparseModel& model, int image_id,
                             const Eigen::Vector3d& xyz, double* u, double* v,
                             const insight::camera::Intrinsics** K_out) {
  const ColmapImage* image = nullptr;
  for (const auto& item : model.images) {
    if (item.id == image_id) {
      image = &item;
      break;
    }
  }
  if (!image)
    return false;
  auto cam_it = model.cameras.find(image->camera_id);
  if (cam_it == model.cameras.end())
    return false;
  const insight::camera::Intrinsics& K = cam_it->second.K;
  const Eigen::Vector3d xc = image->R * (xyz - image->C);
  Eigen::Vector2d pixel;
  if (!insight::camera::project_camera_point(K, xc, &pixel))
    return false;
  *u = pixel.x();
  *v = pixel.y();
  if (K_out)
    *K_out = &K;
  return true;
}

int run_inspect_edit(int argc, char* argv[]) {
  CmdLine cmd("Inspect a Viewer project without opening the Viewer");
  std::string project_path;
  std::string session_path;
  std::string work_dir;
  std::string sparse_override;
  cmd.add(make_option(0, project_path, "project").doc("Viewer project JSON"));
  cmd.add(make_option(0, session_path, "session").doc("Alias of --project"));
  cmd.add(make_option('w', work_dir, "work").doc("Work directory containing a Viewer project"));
  cmd.add(make_option(0, sparse_override, "sparse").doc("COLMAP sparse directory override"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n";
    return kExitUsage;
  }
  if (cmd.checkHelp(argv[0]))
    return kExitOk;
  if (project_path.empty())
    project_path = session_path;
  if (project_path.empty() && !work_dir.empty()) {
    std::vector<fs::path> found;
    const fs::path work(work_dir);
    if (!fs::is_directory(work)) {
      print_event(make_event("inspect.edit", false, {{"work", work_dir}}, "work is not a directory",
                             "not_directory"));
      return kExitRun;
    }
    std::error_code scan_ec;
    for (fs::recursive_directory_iterator it(work, scan_ec), end; it != end;
         it.increment(scan_ec)) {
      if (scan_ec)
        break;
      if (!it->is_regular_file())
        continue;
      const std::string name = it->path().filename().string();
      if ((name.size() >= 14 && name.compare(name.size() - 14, 14, ".iat_view.json") == 0) ||
          (name.size() >= 15 && name.compare(name.size() - 15, 15, ".isat_edit.json") == 0))
        found.push_back(it->path());
    }
    if (found.size() == 1) {
      project_path = found[0].string();
    } else if (found.empty()) {
      print_event(make_event("inspect.edit", false, {{"work", work_dir}}, "no Viewer project found",
                             "missing_project"));
      return kExitRun;
    } else {
      json paths = json::array();
      for (const auto& p : found)
        paths.push_back(fs::absolute(p).string());
      print_event(make_event("inspect.edit", false,
                             {{"work", work_dir}, {"viewer_projects", paths}},
                             "multiple Viewer projects found; pass --project", "usage_error"));
      return kExitUsage;
    }
  }
  if (project_path.empty()) {
    std::cerr << "Error: --project is required\n";
    return kExitUsage;
  }
  const fs::path project(project_path);
  if (!fs::exists(project) || !fs::is_regular_file(project)) {
    print_event(make_event("inspect.edit", false, {{"project", project_path}},
                           "Viewer project not found", "missing_project"));
    return kExitRun;
  }
  json raw = read_json_file(project);
  if (!raw.is_object()) {
    print_event(make_event("inspect.edit", false, {{"project", project_path}},
                           "Viewer project is not valid JSON", "load_failed"));
    return kExitRun;
  }

  std::string sparse_dir = sparse_override;
  if (sparse_dir.empty()) {
    const std::string result_dir = raw.value("result_sparse_dir", "");
    if (!result_dir.empty() && fs::exists(result_dir))
      sparse_dir = result_dir;
    else
      sparse_dir = raw.value("sparse_dir", "");
  }
  ColmapSparseModel model;
  std::string sparse_error;
  const bool sparse_ok =
      !sparse_dir.empty() && load_colmap_sparse(sparse_dir, &model, &sparse_error);
  json images = json::array();
  if (sparse_ok) {
    for (const auto& image : model.images)
      images.push_back({{"image_id", image.id}, {"name", image.name}});
  }

  json control_points = json::array();
  int observation_count = 0;
  if (raw.contains("control_points") && raw["control_points"].is_array()) {
    for (const auto& gcp : raw["control_points"]) {
      if (!gcp.is_object())
        continue;
      const bool has_recon =
          gcp.contains("xyz_recon") && gcp["xyz_recon"].is_array() && gcp["xyz_recon"].size() == 3;
      Eigen::Vector3d recon = Eigen::Vector3d::Zero();
      if (has_recon)
        recon = Eigen::Vector3d(gcp["xyz_recon"][0], gcp["xyz_recon"][1], gcp["xyz_recon"][2]);
      json obs = json::array();
      if (gcp.contains("observations") && gcp["observations"].is_array()) {
        for (const auto& item : gcp["observations"]) {
          if (!item.is_object())
            continue;
          json rec = inspect_observation(item);
          if (sparse_ok && has_recon) {
            double pred_u = 0.0, pred_v = 0.0;
            const insight::camera::Intrinsics* K = nullptr;
            if (project_gcp_observation(model, rec.value("image_id", 0), recon, &pred_u, &pred_v,
                                        &K)) {
              rec["pred_u"] = pred_u;
              rec["pred_v"] = pred_v;
              const double obs_u = rec.value("u", 0.0);
              const double obs_v = rec.value("v", 0.0);
              rec["residual_px"] = std::hypot(
                  insight::camera::horizontal_pixel_residual(*K, obs_u, pred_u), obs_v - pred_v);
            }
          }
          obs.push_back(rec);
          ++observation_count;
        }
      }
      json xyz = gcp.value("xyz", json::array());
      json point = {{"id", gcp.value("id", 0)},
                    {"name", gcp.value("name", "")},
                    {"type", gcp.value("type", "full")},
                    {"xyz", xyz},
                    {"sigma", gcp_sigma(gcp)},
                    {"observation_count", static_cast<int>(obs.size())},
                    {"observations", obs}};
      if (has_recon)
        point["xyz_recon"] = gcp["xyz_recon"];
      control_points.push_back(std::move(point));
    }
  }

  json tie =
      raw.contains("tie_edits") && raw["tie_edits"].is_object() ? raw["tie_edits"] : json::object();
  const int deleted = tie.contains("deleted") && tie["deleted"].is_array()
                          ? static_cast<int>(tie["deleted"].size())
                          : 0;
  const int modified = tie.contains("modified") && tie["modified"].is_array()
                           ? static_cast<int>(tie["modified"].size())
                           : 0;
  const int added =
      tie.contains("added") && tie["added"].is_array() ? static_cast<int>(tie["added"].size()) : 0;

  json data = {{"project", fs::absolute(project).string()},
               {"format", raw.value("format", "")},
               {"sparse_dir", raw.value("sparse_dir", "")},
               {"images_dir", raw.value("images_dir", "")},
               {"result_sparse_dir", raw.value("result_sparse_dir", "")},
               {"aligned", raw.value("aligned", false)},
               {"control_point_count", static_cast<int>(control_points.size())},
               {"observation_count", observation_count},
               {"control_points", control_points},
               {"images", images},
               {"tie_edits", {{"deleted", deleted}, {"modified", modified}, {"added", added}}}};
  if (raw.contains("ba_rmse_px"))
    data["ba_rmse_px"] = raw["ba_rmse_px"];
  if (!sparse_ok && !sparse_dir.empty())
    data["sparse_error"] = sparse_error.empty() ? "cannot load sparse model" : sparse_error;
  print_event(make_event("inspect.edit", true, data));
  return kExitOk;
}

int run_inspect_result(int argc, char* argv[]) {
  CmdLine cmd("Inspect reconstruction result without opening the Viewer");
  std::string work_dir;
  std::string image_filter;
  int limit = 100;
  int offset = 0;
  cmd.add(make_option('w', work_dir, "work").doc("Work directory"));
  cmd.add(make_option(0, image_filter, "images")
              .doc("List images: all, registered, unregistered, or flagged"));
  cmd.add(make_option(0, limit, "limit").doc("Maximum images per page (default: 100)"));
  cmd.add(make_option(0, offset, "offset").doc("Number of matching images to skip"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n";
    return kExitUsage;
  }
  if (cmd.checkHelp(argv[0]))
    return kExitOk;
  if (work_dir.empty()) {
    std::cerr << "Error: --work is required\n";
    return kExitUsage;
  }
  if ((cmd.used("images") && image_filter != "all" && image_filter != "registered" &&
       image_filter != "unregistered" && image_filter != "flagged") ||
      limit < 1 || offset < 0) {
    std::cerr << "Error: --images must be all, registered, unregistered, or flagged; "
                 "--limit must be > 0 and --offset must be >= 0\n";
    return kExitUsage;
  }
  const fs::path work(work_dir);
  if (!fs::is_directory(work)) {
    print_event(make_event("inspect.result", false, {{"work", work_dir}}, "work is not a directory",
                           "not_directory"));
    return kExitRun;
  }

  try {
    const auto stale = insight::tools::stale_pipeline_steps(work);
    if (insight::tools::reconstruction_is_stale(stale)) {
      json manifest = read_json_file(work / "result.json");
      std::string status = "partial";
      std::string code, error;
      if (manifest.is_object()) {
        const std::string previous = manifest.value("status", "");
        if (previous == "failed" || previous == "running")
          status = previous;
        code = manifest.value("code", "");
        error = manifest.value("error", "");
      }
      json config = read_json_file(work / "pipeline_config.json");
      if (!config.is_object())
        config = {{"strategy", "default"}, {"geometry_backend", "default"}};
      json data = insight::tools::build_pipeline_result(
          work, insight::tools::reconstruction_directory(work), config,
          manifest.is_object() ? manifest.value("run_id", "") : "", status, code, error,
          json::array());
      data["work"] = fs::absolute(work).string();
      data["unregistered_count"] = data["unregistered_images"].size();
      data["model_path"] = "";
      data["poses_path"] = "";
      if (manifest.is_object() && manifest.contains("failed_step"))
        data["failed_step"] = manifest["failed_step"];
      if (cmd.used("images") || cmd.used("limit") || cmd.used("offset"))
        data["images"] = json::array();
      print_event(make_event("inspect.result", false, data,
                             "reconstruction is stale; rerun the stale pipeline stages",
                             "result_stale"));
      return kExitRun;
    }
  } catch (const std::exception& e) {
    print_event(
        make_event("inspect.result", false, {{"work", work_dir}}, e.what(), "invalid_state"));
    return kExitRun;
  }

  json images_all = read_json_file(work / "images_all.json");
  int input_images = 0;
  std::vector<std::string> input_paths;
  if (images_all.is_object() && images_all.contains("images") && images_all["images"].is_array()) {
    input_images = static_cast<int>(images_all["images"].size());
    for (const auto& img : images_all["images"])
      input_paths.push_back(img.value("path", ""));
  }

  const fs::path sfm_dir = insight::tools::reconstruction_directory(work);
  const fs::path poses_path = sfm_dir / "poses.json";
  json poses = read_json_file(poses_path);
  std::set<int> registered_idx;
  if (poses.is_object() && poses.contains("poses") && poses["poses"].is_array()) {
    for (const auto& pose : poses["poses"]) {
      if (pose.contains("image_index"))
        registered_idx.insert(pose.value("image_index", -1));
    }
  }

  const fs::path model_dir = sfm_dir / "colmap" / "sparse" / "0";
  insight::tools::ColmapSparseStats model;
  if (fs::is_directory(model_dir))
    model = insight::tools::read_colmap_sparse_stats(model_dir.string());

  int registered = static_cast<int>(registered_idx.size());
  if (registered == 0 && model.ok)
    registered = model.registered_images;
  int points = model.ok ? model.points3d : 0;
  if (points == 0) {
    const fs::path bundle = sfm_dir / "bundler" / "bundle.out";
    std::ifstream in(bundle);
    std::string line1, line2;
    if (in && std::getline(in, line1) && std::getline(in, line2)) {
      std::istringstream ss(line2);
      int cams = 0, pts = 0;
      if (ss >> cams >> pts)
        points = pts;
    }
  }

  json unregistered = json::array();
  if (input_images > 0 && !registered_idx.empty()) {
    for (int i = 0; i < input_images; ++i) {
      if (!registered_idx.count(i)) {
        unregistered.push_back(
            {{"image_index", i},
             {"path", i < static_cast<int>(input_paths.size()) ? input_paths[i] : ""}});
      }
    }
  } else if (input_images > 0 && model.ok) {
    std::set<std::string> registered_names;
    for (const auto& name : model.image_names) {
      registered_names.insert(fs::path(name).filename().string());
      registered_names.insert(name);
    }
    for (int i = 0; i < input_images; ++i) {
      const std::string path = i < static_cast<int>(input_paths.size()) ? input_paths[i] : "";
      const std::string base = fs::path(path).filename().string();
      if (!registered_names.count(path) && !registered_names.count(base))
        unregistered.push_back({{"image_index", i}, {"path", path}});
    }
    registered = model.registered_images;
  }

  json timing = read_json_file(work / "sfm_timing.json");
  double elapsed = 0.0;
  if (timing.is_object())
    elapsed = timing.value("total_s", 0.0);

  const double rate =
      input_images > 0 ? static_cast<double>(registered) / static_cast<double>(input_images) : 0.0;
  const bool artifacts_ok = input_images > 0 && (registered > 0 || model.ok);
  const bool ok = artifacts_ok && registered > 0;
  json data = {{"work", fs::absolute(work).string()},
               {"input_images", input_images},
               {"registered_images", registered},
               {"registration_rate", rate},
               {"unregistered", unregistered},
               {"unregistered_count", static_cast<int>(unregistered.size())},
               {"sparse_points", points},
               {"model_path", model.ok ? model_dir.string() : ""},
               {"model_format", model.ok ? model.format : ""},
               {"poses_path", fs::exists(poses_path) ? poses_path.string() : ""},
               {"elapsed_s", elapsed}};
  if (!model.ok && fs::is_directory(model_dir))
    data["model_error"] = model.error;

  try {
    json manifest = read_json_file(work / "result.json");
    if (!manifest.is_object() || manifest.value("status", "") == "running") {
      json config = read_json_file(work / "pipeline_config.json");
      if (!config.is_object())
        config = {{"strategy", "default"}, {"geometry_backend", "default"}};
      const std::string status =
          manifest.is_object() ? "running" : (artifacts_ok ? "completed" : "partial");
      manifest = insight::tools::build_pipeline_result(work, sfm_dir, config, "", status, "", "",
                                                       json::array());
    }
    for (const char* key :
         {"status", "strategy", "geometry_backend", "cameras", "postprocessing", "artifacts",
          "warnings", "distortion_convention", "pose_convention", "scale"})
      if (manifest.contains(key))
        data[key] = manifest[key];
    for (const char* key : {"code", "error", "failed_step"})
      if (manifest.contains(key))
        data[key] = manifest[key];
    const json video = read_json_file(work / "video/summary.json");
    if (video.is_object() && manifest.value("status", "") == "completed" &&
        manifest.contains("run_id") && video.value("run_id", "") == manifest.at("run_id")) {
      data["video"] = video;
      if (video.contains("solved") && fs::exists(work / "video/poses.json"))
        data["artifacts"]["video_poses"] = "video/poses.json";
    }
    if (model.ok)
      data["sparse_points"] = model.points3d;

    if (cmd.used("images") || cmd.used("limit") || cmd.used("offset")) {
      if (image_filter.empty())
        image_filter = "all";
      std::map<int, json> flagged;
      const json report = read_json_file(sfm_dir / "final_refinement" / "report.json");
      if (report.is_object() && report.contains("detection_initial") &&
          report["detection_initial"].is_object()) {
        for (const auto& item : report["detection_initial"].value("images", json::array()))
          if (item.value("marked", false))
            flagged[item.value("image", -1)] = item;
      }
      std::map<int, json> pose_by_image;
      if (poses.is_object())
        for (const auto& pose : poses.value("poses", json::array()))
          pose_by_image[pose.value("image_index", -1)] = pose;

      json page = json::array();
      int total = 0;
      for (int i = 0; i < input_images; ++i) {
        const bool is_registered = registered_idx.count(i) > 0;
        const bool is_flagged = flagged.count(i) > 0;
        if ((image_filter == "registered" && !is_registered) ||
            (image_filter == "unregistered" && is_registered) ||
            (image_filter == "flagged" && !is_flagged))
          continue;
        if (total >= offset && static_cast<int>(page.size()) < limit) {
          json entry = {{"image_index", i},
                        {"path", input_paths[static_cast<size_t>(i)]},
                        {"registered", is_registered},
                        {"flagged", is_flagged}};
          if (is_registered) {
            const auto& pose = pose_by_image[i];
            for (const char* key : {"R", "C", "camera_index"})
              if (pose.contains(key))
                entry[key] = pose[key];
          }
          if (is_flagged)
            entry["detection"] = flagged[i];
          page.push_back(std::move(entry));
        }
        ++total;
      }
      data["images"] = page;
      data["pagination"] = {{"filter", image_filter},
                            {"offset", offset},
                            {"limit", limit},
                            {"total", total},
                            {"has_more", offset + static_cast<int>(page.size()) < total}};
    }
  } catch (const std::exception& e) {
    print_event(make_event("inspect.result", false, data, e.what(), "invalid_result"));
    return kExitRun;
  }

  print_event(make_event("inspect.result", ok, data,
                         ok ? "" : "reconstruction artifacts missing or empty",
                         ok ? "" : "result_incomplete"));
  return ok ? kExitOk : kExitRun;
}

void print_top_help() {
  print_help("InsightAT discovery and query entry\n\n"
             "Usage:\n"
             "  isat --help\n"
             "  isat --version\n"
             "  isat catalog\n"
             "  isat describe <tool>\n"
             "  isat camera-schema\n"
             "  isat validate-camera --input DIR --camera FILE\n"
             "  isat inspect-dataset --input DIR\n"
             "  isat inspect-work --work DIR\n"
             "  isat inspect-result --work DIR [--images all|registered|unregistered|flagged]\n"
             "                      [--limit 100] [--offset 0]\n"
             "  isat inspect-edit --project FILE [--sparse DIR]\n\n"
             "catalog, describe, and inspect-* write ISAT_EVENT lines on stdout.\n"
             "--help and --version print human text on stdout.\n");
}

} // namespace

int main(int argc, char* argv[]) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = 1;

  if (argc < 2) {
    print_top_help();
    return kExitUsage;
  }
  const std::string cmd = argv[1];
  if (cmd == "-h" || cmd == "--help" || cmd == "help") {
    print_top_help();
    return kExitOk;
  }
  if (cmd == "--version" || cmd == "-V") {
    std::cout << "isat " << INSIGHTAT_VERSION << "\n";
    return kExitOk;
  }
  g_executable = fs::absolute(fs::path(argv[0]));
#ifdef _WIN32
  {
    wchar_t buffer[32768];
    const DWORD n = GetModuleFileNameW(nullptr, buffer, 32768);
    if (n > 0 && n < 32768)
      g_executable = fs::path(buffer);
  }
#else
  {
    std::error_code ec;
    const fs::path self = fs::read_symlink("/proc/self/exe", ec);
    if (!ec)
      g_executable = self;
  }
#endif
  if (cmd == "camera-schema") {
    if (argc > 2 && (std::string(argv[2]) == "--help" || std::string(argv[2]) == "-h")) {
      print_help("Usage: isat camera-schema\n");
      return kExitOk;
    }
    if (argc > 2) {
      std::cerr << "Error: camera-schema takes no arguments\n";
      return kExitUsage;
    }
    print_event(make_event("camera.schema", true, insight::tools::camera_schema()));
    return kExitOk;
  }
  if (cmd == "validate-camera")
    return run_validate_camera(argc - 1, argv + 1);
  if (cmd == "catalog")
    return run_catalog();
  if (cmd == "describe")
    return run_describe(argc >= 3 ? argv[2] : "");
  if (cmd == "inspect-dataset")
    return run_inspect_dataset(argc - 1, argv + 1);
  if (cmd == "inspect-work")
    return run_inspect_work(argc - 1, argv + 1);
  if (cmd == "inspect-result")
    return run_inspect_result(argc - 1, argv + 1);
  if (cmd == "inspect-edit")
    return run_inspect_edit(argc - 1, argv + 1);

  std::cerr << "Error: unknown command: " << cmd << "\n";
  print_top_help();
  return kExitUsage;
}
