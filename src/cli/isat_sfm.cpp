/**
 * isat_sfm.cpp
 * InsightAT SfM Pipeline Driver – single binary, end-to-end SfM.
 *
 * Orchestrates the full pipeline by invoking sibling CLI tools as subprocesses:
 *   1. create            – project setup, add images, camera estimation, export image list
 *   2. extract           – dual feature extraction (matching + retrieval)
 *   3. match             – 默认：检索穷举 → 全分辨率 match → geo；图像数 <
 * --auto-exhaustive-max-images 时自动改全穷举；若有 matching_extract_meta.json 中的 low_peak
 * 图，则与 检索 pairs 并集后再匹配；--exhaustive-match 强制全穷举；
 * geo 后按焦距估计情况（--focal-from-geo=auto|always|never）运行 isat_focal_from_geo
 *   4. tracks            – build tracks from matches + geometry
 *   5. seed_eval         – 四策略 seed 评估（balanced/wide_baseline/support_first/conservative）
 *   6. incremental_sfm   – incremental SfM (resection + BA)
 *   7. undistort         – [可选] 去畸变图像导出 + COLMAP sparse (--undistort 开启)
 *
 * Work directory layout (scheme B):
 *   work/{images_all.json,project.iat,feat/,feat_retrieval/,match/,geo/,tracks/,
 *         seed_eval_all/,incremental_sfm/{poses.json,tracks.isat_tracks,bundler/,colmap/}}
 *   pairs_*.json under match/; tracks stage under tracks/; Bundler under incremental_sfm/bundler/.
 *
 * Usage:
 *   isat_sfm -i /photos -w work/                              # run all steps
 *   isat_sfm -i /photos -w work/ --exhaustive-match           # 跳过检索，全图像对全分辨率匹配
 *   isat_sfm -i /photos -w work/ --no-grid                    # 提取不传 --nms（关空间网格）
 *   isat_sfm -i /photos -w work/ --sift-threshold 0.0067     # 全分辨率 SIFT 特征提取阈值
 *   isat_sfm -i /photos -w work/ --geo-thresh-f 3             # 更严 F 内点（像素，见 --help）
 *   isat_sfm -i /photos -w work/ --io-threads 8 --ba-threads 8  # I/O 与 Ceres 线程数
 *   isat_sfm -i /photos -w work/ --steps create,extract       # 只跑 create + extract
 *   isat_sfm -i /photos -w work/ --steps tracks,seed_eval,incremental_sfm  # 从 tracks
 * 续跑并评估seed isat_sfm -i /photos -w work/ --output-interval-sfm           # 在
 * <work>/sfm_interval/ 写每步 Bundler 快照 isat_sfm -i /photos -w work/ # COLMAP sparse 默认写 .bin
 *   isat_sfm -i /photos -w work/ --text                          # COLMAP sparse 写 .txt
 *   isat_sfm -i /photos -w work/ --undistort                     # 另导出去畸变图像 + COLMAP (.bin)
 *
 * The binary locates sibling tools relative to its own path (same directory).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <process.h>
#define isat_getpid _getpid
#else
#include <unistd.h>
#define isat_getpid getpid
#endif

#include <glog/logging.h>
#include <nlohmann/json.hpp>

#include "cli_events.h"
#include "cli_logging.h"
#include "cmdLine/cmdLine.h"
#include "pipeline_strategy.h"
#include "project_loader.h"
#include "seed_eval_common.h"
#include "video_sequence.h"
#include "sha256.h"

#include "algorithm/modules/sfm/fisheye_final_refinement_options.h"
#include "algorithm/modules/sfm/calibrated_fisheye_geometry.h"
#include "algorithm/modules/sfm/calibrated_pinhole_geometry.h"

namespace fs = std::filesystem;
using json = nlohmann::json;

#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#endif

static void printEvent(const json& j) { insight::tools::print_event(j); }

// ─────────────────────────────────────────────────────────────────────────────
// Run log directory: console.log / detail.log / events.ndjson
// ─────────────────────────────────────────────────────────────────────────────

static std::string g_bin_dir;
static std::string g_run_id;
static fs::path g_run_dir;
static fs::path g_console_log;
static fs::path g_detail_log;
static fs::path g_events_path;
static FILE* g_console_fp = nullptr;
static FILE* g_detail_fp = nullptr;
static FILE* g_events_fp = nullptr;

static std::vector<std::string> g_active_step_order;
static std::string g_current_step;
static int g_step_index = 0; // 1-based while inside a step; 0 = idle
static int g_step_count = 0;
static std::chrono::steady_clock::time_point g_pipeline_t0;
static std::chrono::steady_clock::time_point g_step_t0;

/// Legacy alias used by older tee paths → detail.log
static std::string g_log_file;

class DualFileSink : public google::LogSink {
public:
  void send(google::LogSeverity sev, const char* /*full_filename*/, const char* base_filename,
            int line, const struct ::tm* tm_time, const char* message,
            size_t message_len) override {
    static const char kCodes[] = "IWEF";
    char ts[24];
    strftime(ts, sizeof(ts), "%m%d %H:%M:%S", tm_time);
    char header[256];
    snprintf(header, sizeof(header), "%c%s %s:%d] ", kCodes[std::min(static_cast<int>(sev), 3)], ts,
             base_filename, line);
    if (g_detail_fp) {
      fprintf(g_detail_fp, "%s%.*s\n", header, static_cast<int>(message_len), message);
      fflush(g_detail_fp);
    }
    if (sev >= google::GLOG_INFO && g_console_fp) {
      fprintf(g_console_fp, "%s%.*s\n", header, static_cast<int>(message_len), message);
      fflush(g_console_fp);
    }
  }
};

static void write_event_disk(const json& j) {
  if (!g_events_fp)
    return;
  fprintf(g_events_fp, "%s\n", j.dump().c_str());
  fflush(g_events_fp);
}

static void emit_event(const json& j) {
  printEvent(j);
  write_event_disk(j);
}

static double clamp01(double x) {
  if (x < 0.0)
    return 0.0;
  if (x > 1.0)
    return 1.0;
  return x;
}

static json enrich_progress_data(json data) {
  if (g_step_count > 0 && !g_current_step.empty()) {
    data["step"] = g_current_step;
    data["step_index"] = g_step_index;
    data["step_count"] = g_step_count;
    const double fraction = clamp01(data.value("fraction", 0.0));
    data["fraction"] = fraction;
    data["overall"] = clamp01((static_cast<double>(g_step_index - 1) + fraction) /
                              static_cast<double>(g_step_count));
  }
  return data;
}

static void emit_progress(double fraction, const std::string& message = {}, int current = -1,
                          int total = -1, const std::string& unit = {}) {
  json data = {{"fraction", clamp01(fraction)}};
  if (!message.empty())
    data["message"] = message;
  if (current >= 0)
    data["current"] = current;
  if (total >= 0)
    data["total"] = total;
  if (!unit.empty())
    data["unit"] = unit;
  emit_event({{"type", "progress"}, {"ok", true}, {"data", enrich_progress_data(std::move(data))}});
}

static void handle_child_event(json ev) {
  const std::string type = ev.value("type", "");
  if (type == "progress") {
    json data = ev.contains("data") && ev["data"].is_object() ? ev["data"] : json::object();
    ev["data"] = enrich_progress_data(std::move(data));
    ev["ok"] = ev.value("ok", true);
    ev["type"] = "progress";
  }
  emit_event(ev);
}

static int step_index_of(const std::string& step) {
  for (size_t i = 0; i < g_active_step_order.size(); ++i) {
    if (g_active_step_order[i] == step)
      return static_cast<int>(i) + 1;
  }
  return 0;
}

static const std::vector<std::string> ALL_STEPS = {
    "create",          "extract",          "match",    "tracks", "seed_eval",
    "incremental_sfm", "final_refinement", "undistort"};

struct PipelineStageState {
  bool enabled = false;
  fs::path work;
  fs::path output;
  fs::path tracks;
  fs::path seed_eval;
  std::set<std::string> stale;
};
static PipelineStageState g_stages;

static bool stage_has_output(const std::string& step, const PipelineStageState& s = g_stages) {
  if (step == "create")
    return fs::exists(s.work / "images_all.json");
  if (step == "extract")
    return fs::exists(s.work / "feat") || fs::exists(s.work / "feat_retrieval");
  if (step == "match")
    return fs::exists(s.work / "match") || fs::exists(s.work / "geo");
  if (step == "tracks")
    return fs::exists(s.tracks);
  if (step == "seed_eval")
    return fs::exists(s.seed_eval);
  if (step == "incremental_sfm")
    return fs::exists(s.output);
  if (step == "final_refinement")
    return fs::exists(s.output / "final_refinement");
  if (step == "undistort")
    return fs::exists(s.output / "pinhole_tiles") || fs::exists(s.output / "colmap" / "images");
  return false;
}

static std::vector<std::string> stage_dependencies(const std::string& step) {
  std::vector<std::string> deps;
  for (const auto& s : ALL_STEPS) {
    if (s == step)
      break;
    if (s == "seed_eval")
      continue; // Seed evaluation is optional and is used only within the same run.
    if (step == "incremental_sfm" && s == "final_refinement")
      continue;
    deps.push_back(s);
  }
  return deps;
}

static void begin_pipeline_step(const std::string& step) {
  if (g_stages.enabled) {
    const auto before = g_stages.stale;
    bool downstream = false;
    for (const auto& s : ALL_STEPS) {
      if (s == step) {
        downstream = true;
        // The stage remains stale if it fails or is interrupted before completing.
        g_stages.stale.insert(s);
        continue;
      }
      if (!downstream)
        continue;
      if (step == "seed_eval")
        break; // Evaluating seeds does not change the reconstruction.
      if (stage_has_output(s))
        g_stages.stale.insert(s);
    }
    try {
      if (before != g_stages.stale)
        insight::tools::write_stale_pipeline_steps(g_stages.work, g_stages.stale);
    } catch (const std::exception& e) {
      LOG(ERROR) << e.what();
      std::exit(1);
    }
    std::string invalidated;
    for (const auto& s : g_stages.stale)
      if (s != step && !before.count(s))
        invalidated += (invalidated.empty() ? "" : ", ") + s;
    if (!invalidated.empty())
      LOG(WARNING) << "Running " << step << " invalidated downstream stages: " << invalidated;
  }
  g_current_step = step;
  g_step_index = step_index_of(step);
  g_step_t0 = std::chrono::steady_clock::now();
  emit_event(
      {{"type", "step.start"},
       {"ok", true},
       {"data", {{"step", step}, {"step_index", g_step_index}, {"step_count", g_step_count}}}});
  emit_progress(0.0, "Starting " + step);
}

static void end_pipeline_step(const std::string& step, bool ok, const std::string& error = {}) {
  if (g_stages.enabled && ok) {
    size_t changed = g_stages.stale.erase(step);
    if (step == "incremental_sfm")
      changed += g_stages.stale.erase("final_refinement");
    if (changed) {
      try {
        insight::tools::write_stale_pipeline_steps(g_stages.work, g_stages.stale);
      } catch (const std::exception& e) {
        LOG(ERROR) << e.what();
        std::exit(1);
      }
    }
  }
  const double secs =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - g_step_t0).count();
  if (ok) {
    emit_progress(1.0, "Finished " + step);
    emit_event(
        {{"type", "step.end"}, {"ok", true}, {"data", {{"step", step}, {"elapsed_s", secs}}}});
  } else {
    emit_event({{"type", "step.end"},
                {"ok", false},
                {"error", error.empty() ? ("step failed: " + step) : error},
                {"data", {{"step", step}, {"elapsed_s", secs}}}});
  }
}

static void write_current_json(const fs::path& work_path) {
  json cur = {{"run_id", g_run_id}, {"dir", (fs::path("logs") / ("run_" + g_run_id)).string()}};
  std::ofstream ofs(work_path / "logs" / "current.json");
  ofs << cur.dump(2) << "\n";
}

static void write_meta_json(const json& extra = json::object()) {
  if (g_run_dir.empty())
    return;
  json meta = {{"run_id", g_run_id},
               {"pid", static_cast<int>(isat_getpid())},
               {"steps", g_active_step_order}};
  for (auto it = extra.begin(); it != extra.end(); ++it)
    meta[it.key()] = it.value();
  std::ofstream ofs(g_run_dir / "meta.json");
  ofs << meta.dump(2) << "\n";
}

static bool setup_run_logs(const fs::path& work_path) {
  fs::path logs_root = work_path / "logs";
  fs::create_directories(logs_root);
  {
    std::time_t now = std::time(nullptr);
    std::tm* lt = std::localtime(&now);
    char ts[32];
    std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", lt);
    g_run_id = ts;
  }
  g_run_dir = logs_root / ("run_" + g_run_id);
  fs::create_directories(g_run_dir);
  g_console_log = g_run_dir / "console.log";
  g_detail_log = g_run_dir / "detail.log";
  g_events_path = g_run_dir / "events.ndjson";
  g_console_fp = fopen(g_console_log.string().c_str(), "a");
  g_detail_fp = fopen(g_detail_log.string().c_str(), "a");
  g_events_fp = fopen(g_events_path.string().c_str(), "a");
  if (!g_console_fp || !g_detail_fp || !g_events_fp) {
    fprintf(stderr, "[isat_sfm] WARNING: cannot open run log files under %s\n",
            g_run_dir.string().c_str());
    return false;
  }
  g_log_file = g_detail_log.string();
  static DualFileSink* s_sink = nullptr;
  s_sink = new DualFileSink();
  google::AddLogSink(s_sink);
  write_current_json(work_path);
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Subprocess helper
// ─────────────────────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────────────────────
// Step timing registry
// ─────────────────────────────────────────────────────────────────────────────

struct StepTiming {
  std::string label; ///< human-readable step name
  double secs;       ///< wall-clock seconds
};
static std::vector<StepTiming> g_step_timings;

/// Verbosity flags to forward to every child process (e.g. {"-v"} or {"--log-level","debug"}).
static std::vector<std::string> g_verbosity_args;

static std::string tool_path(const std::string& name) {
  fs::path p = fs::path(g_bin_dir) / name;
  if (fs::exists(p))
    return p.string();
#ifdef _WIN32
  fs::path with_exe = p;
  with_exe += ".exe";
  if (fs::exists(with_exe))
    return with_exe.string();
#endif
  return name;
}

static bool sibling_tool_exists(const std::string& name) {
  const std::string resolved = tool_path(name);
  return resolved != name && fs::exists(resolved);
}

static bool load_seed_eval_best_profile(const fs::path& best_seed_path,
                                        insight::tools::SeedStrategyProfile* profile,
                                        std::string* error_message) {
  if (!profile)
    return false;
  try {
    std::ifstream f(best_seed_path);
    if (!f.is_open()) {
      if (error_message)
        *error_message = "cannot open " + best_seed_path.string();
      return false;
    }

    json best_json;
    f >> best_json;
    const auto& best_strategy = best_json.at("best_strategy");

    profile->id = best_strategy.value("id", std::string());
    profile->name = best_strategy.value("name", std::string());
    profile->init_min_inliers = best_strategy.value("init_min_inliers", 100);
    profile->init_max_forward_motion = best_strategy.value("init_max_forward_motion", 0.95);
    profile->init_min_angle_deg = best_strategy.value("init_min_angle_deg", 2.0);
    profile->init_min_median_angle_deg = best_strategy.value("init_min_median_angle_deg", 30.0);
    // Seed evaluation uses only a short prefix of the sequence. Do not let an old or
    // under-supported profile lower the production PnP support gate below COLMAP's 30.
    profile->resection_min_inliers = std::max(30, best_strategy.value("resection_min_inliers", 30));
    return !profile->name.empty();
  } catch (const std::exception& e) {
    if (error_message)
      *error_message = e.what();
    return false;
  }
}

static int count_registered_poses(const fs::path& poses_json_path) {
  try {
    std::ifstream f(poses_json_path);
    if (!f)
      return 0;
    json j;
    f >> j;
    if (!j.contains("poses") || !j["poses"].is_array())
      return 0;
    return static_cast<int>(j["poses"].size());
  } catch (...) {
    return 0;
  }
}

static int count_reconstruction_points(const fs::path& sfm_out) {
  std::ifstream f(sfm_out / "bundler" / "bundle.out");
  if (f) {
    std::string line1, line2;
    if (std::getline(f, line1) && std::getline(f, line2)) {
      std::istringstream iss(line2);
      int cams = 0, pts = 0;
      if (iss >> cams >> pts)
        return pts;
    }
  }
  return insight::tools::read_colmap_point_count(sfm_out).value_or(0);
}

static void set_cmd_option(std::vector<std::string>* args, const std::string& name,
                           const std::string& value) {
  if (!args)
    return;
  for (size_t i = 1; i + 1 < args->size(); ++i) {
    if ((*args)[i] == name) {
      (*args)[i + 1] = value;
      return;
    }
  }
  args->push_back(name);
  args->push_back(value);
}

static void apply_seed_profile_to_sfm_cmd(std::vector<std::string>* sfm_cmd,
                                          const insight::tools::SeedStrategyProfile& profile) {
  set_cmd_option(sfm_cmd, "--init-min-inliers", std::to_string(profile.init_min_inliers));
  set_cmd_option(sfm_cmd, "--init-max-forward-motion",
                 std::to_string(profile.init_max_forward_motion));
  set_cmd_option(sfm_cmd, "--init-min-angle-deg", std::to_string(profile.init_min_angle_deg));
  set_cmd_option(sfm_cmd, "--init-min-median-angle-deg",
                 std::to_string(profile.init_min_median_angle_deg));
  set_cmd_option(sfm_cmd, "--resection-min-inliers",
                 std::to_string(std::max(30, profile.resection_min_inliers)));
}

static bool load_seed_eval_ranked_profiles(const fs::path& report_path,
                                           std::vector<insight::tools::SeedStrategyProfile>* out) {
  if (!out)
    return false;
  out->clear();
  try {
    std::ifstream f(report_path);
    if (!f)
      return false;
    json report;
    f >> report;
    if (!report.contains("results") || !report["results"].is_array())
      return false;
    for (const auto& row : report["results"]) {
      if (!row.contains("strategy"))
        continue;
      insight::tools::SeedStrategyProfile profile;
      const auto& strategy = row["strategy"];
      profile.id = strategy.value("id", std::string());
      profile.name = strategy.value("name", std::string());
      profile.init_min_inliers = strategy.value("init_min_inliers", 100);
      profile.init_max_forward_motion = strategy.value("init_max_forward_motion", 0.95);
      profile.init_min_angle_deg = strategy.value("init_min_angle_deg", 2.0);
      profile.init_min_median_angle_deg = strategy.value("init_min_median_angle_deg", 30.0);
      profile.resection_min_inliers = std::max(30, strategy.value("resection_min_inliers", 30));
      if (!profile.name.empty())
        out->push_back(profile);
    }
    return !out->empty();
  } catch (...) {
    return false;
  }
}

static std::string build_cmd(const std::vector<std::string>& args) {
  std::string cmd;
  for (size_t i = 0; i < args.size(); ++i) {
    if (i > 0)
      cmd += ' ';
    std::string a = args[i];
    bool needs_quote = a.find(' ') != std::string::npos || a.find('\'') != std::string::npos;
    if (needs_quote) {
      std::string escaped;
      for (char c : a) {
        if (c == '\'')
          escaped += "'\\''";
        else
          escaped += c;
      }
      cmd += '\'' + escaped + '\'';
    } else {
      cmd += a;
    }
  }
  return cmd;
}

/// Append g_verbosity_args to an args list.
static std::vector<std::string> with_verbosity(std::vector<std::string> args) {
  for (const auto& a : g_verbosity_args)
    args.push_back(a);
  return args;
}

/// Run subprocess, tee output to detail/console, parse + forward ISAT_EVENT.
static int run_capture(const std::vector<std::string>& args, std::vector<json>& events) {
  auto full_args = with_verbosity(args);
  std::string cmd = build_cmd(full_args) + " 2>&1";
  LOG(INFO) << "RUN: " << build_cmd(full_args);
  FILE* pipe = popen(cmd.c_str(), "r");
  if (!pipe) {
    LOG(ERROR) << "popen failed";
    return 1;
  }
  char buf[4096];
  static const std::string prefix = "ISAT_EVENT ";
  while (fgets(buf, sizeof(buf), pipe)) {
    std::string line(buf);
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r'))
      line.pop_back();
    if (line.compare(0, prefix.size(), prefix) == 0) {
      try {
        json ev = json::parse(line.substr(prefix.size()));
        events.push_back(ev);
        handle_child_event(std::move(ev));
      } catch (...) {
        if (g_detail_fp) {
          fprintf(g_detail_fp, "%s\n", line.c_str());
          fflush(g_detail_fp);
        }
      }
    } else {
      std::cerr << line << "\n";
      if (g_detail_fp) {
        fprintf(g_detail_fp, "%s\n", line.c_str());
        fflush(g_detail_fp);
      }
      // Short info-looking lines also go to console
      if (g_console_fp && line.size() < 400 &&
          (line.find("I") == 0 || line.find("W") == 0 || line.find("E") == 0 ||
           line.find("RUN:") != std::string::npos || line.find("===") != std::string::npos)) {
        fprintf(g_console_fp, "%s\n", line.c_str());
        fflush(g_console_fp);
      }
    }
  }
  int status = pclose(pipe);
#ifdef _WIN32
  return status;
#else
  return WIFEXITED(status) ? WEXITSTATUS(status) : 1;
#endif
}

/// Run subprocess (always capture so events land in events.ndjson).
static int run(const std::vector<std::string>& args) {
  std::vector<json> ignored;
  return run_capture(args, ignored);
}

struct PipelineResultState {
  bool active = false;
  fs::path work;
  fs::path output;
  json config = json::object();
  json warnings = json::array();
};
static PipelineResultState g_result;

static bool write_pipeline_result(const std::string& status, const std::string& error = {},
                                  const std::string& code = {}) {
  if (!g_result.active)
    return true;
  try {
    json result =
        insight::tools::build_pipeline_result(g_result.work, g_result.output, g_result.config,
                                              g_run_id, status, code, error, g_result.warnings);
    result["steps"] = g_active_step_order;
    if (status == "failed" && !g_current_step.empty())
      result["failed_step"] = g_current_step;
    insight::tools::write_json_atomic(g_result.work / "result.json", result);
    g_result.active = false;
    return true;
  } catch (const std::exception& e) {
    LOG(ERROR) << "Failed to write result.json: " << e.what();
    g_result.active = false;
    return false;
  }
}

struct PipelineResultGuard {
  ~PipelineResultGuard() {
    if (g_result.active)
      write_pipeline_result("failed",
                            g_current_step.empty() ? "pipeline failed"
                                                   : "pipeline failed during " + g_current_step,
                            "run_failed");
  }
};

static void run_or_die(const std::string& step, const std::vector<std::string>& args) {
  auto t0 = std::chrono::steady_clock::now();
  int rc = run(args);
  double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (rc != 0) {
    write_pipeline_result("failed", "subprocess failed: " + step, "run_failed");
    LOG(ERROR) << "Step [" << step << "] failed (exit code " << rc << ")";
    if (!g_current_step.empty())
      end_pipeline_step(g_current_step, false, "subprocess failed: " + step);
    emit_event({{"type", "pipeline.end"},
                {"ok", false},
                {"error", "subprocess failed: " + step},
                {"code", "run_failed"},
                {"data", {{"run_id", g_run_id}, {"step", step}, {"exit_code", rc}}}});
    std::exit(1);
  }
  LOG(INFO) << "Step [" << step << "] completed in " << secs << "s";
  g_step_timings.push_back({step, secs});
}

/// Run and capture ISAT_EVENT; abort on failure. Returns parsed events.
static std::vector<json> run_capture_or_die(const std::string& step,
                                            const std::vector<std::string>& args) {
  std::vector<json> events;
  auto t0 = std::chrono::steady_clock::now();
  int rc = run_capture(args, events);
  double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (rc != 0) {
    write_pipeline_result("failed", "subprocess failed: " + step, "run_failed");
    LOG(ERROR) << "Step [" << step << "] failed (exit code " << rc << ")";
    if (!g_current_step.empty())
      end_pipeline_step(g_current_step, false, "subprocess failed: " + step);
    emit_event({{"type", "pipeline.end"},
                {"ok", false},
                {"error", "subprocess failed: " + step},
                {"code", "run_failed"},
                {"data", {{"run_id", g_run_id}, {"step", step}, {"exit_code", rc}}}});
    std::exit(1);
  }
  LOG(INFO) << "Step [" << step << "] completed in " << secs << "s";
  g_step_timings.push_back({step, secs});
  return events;
}

// ─────────────────────────────────────────────────────────────────────────────
// Steps parsing
// ─────────────────────────────────────────────────────────────────────────────

static std::set<std::string> parse_steps(const std::string& steps_str) {
  std::set<std::string> result;
  std::istringstream ss(steps_str);
  std::string token;
  while (std::getline(ss, token, ',')) {
    // trim whitespace
    token.erase(0, token.find_first_not_of(" \t"));
    token.erase(token.find_last_not_of(" \t") + 1);
    if (token.empty())
      continue;
    if (std::find(ALL_STEPS.begin(), ALL_STEPS.end(), token) == ALL_STEPS.end()) {
      LOG(ERROR) << "Unknown step: '" << token << "'";
      LOG(ERROR) << "Valid steps: create, extract, match, tracks, seed_eval, incremental_sfm, "
                    "final_refinement, undistort";
      std::exit(2);
    }
    result.insert(token);
  }
  return result;
}

/// Classic camera_estimator fallback: f35=35 → fx = 35 * diag / 43.2666.
static bool looks_like_f35_fallback(double fx, double width, double height) {
  if (!(fx > 0.0) || !(width > 0.0) || !(height > 0.0))
    return false;
  const double diag = std::sqrt(width * width + height * height);
  const double expected = 35.0 * diag / 43.266615305567875;
  if (!(expected > 0.0))
    return false;
  return std::abs(fx - expected) / expected < 0.02;
}

/// Persist camera_estimator ISAT_EVENT sources for later pipeline decisions.
static void write_camera_estimate_meta(const fs::path& meta_path, const std::vector<json>& events) {
  json root;
  root["type"] = "camera_estimate_meta";
  root["groups"] = json::array();
  bool any_fallback = false;
  for (const auto& ev : events) {
    if (!ev.contains("type") || ev["type"] != "camera_estimator.estimate")
      continue;
    if (!ev.value("ok", false) || !ev.contains("data"))
      continue;
    const auto& d = ev["data"];
    json g;
    g["group_id"] = d.value("group_id", -1);
    g["group_name"] = d.value("group_name", "");
    g["source"] = d.value("source", "");
    g["fx"] = d.value("fx", 0.0);
    g["fy"] = d.value("fy", 0.0);
    g["width"] = d.value("width", 0);
    g["height"] = d.value("height", 0);
    g["make"] = d.value("make", "");
    g["model"] = d.value("model", "");
    if (g["source"] == "fallback")
      any_fallback = true;
    root["groups"].push_back(std::move(g));
  }
  root["any_fallback"] = any_fallback;
  root["needs_focal_from_geo"] = any_fallback;
  std::ofstream ofs(meta_path);
  ofs << root.dump(2) << "\n";
}

/// Decide whether to run isat_focal_from_geo after geometry.
/// mode: auto | always | never
static bool should_run_focal_from_geo(const std::string& mode, const fs::path& meta_path,
                                      const fs::path& images_all_path) {
  if (mode == "never")
    return false;
  if (mode == "always")
    return true;
  // auto
  if (fs::exists(meta_path)) {
    try {
      std::ifstream ifs(meta_path);
      json meta;
      ifs >> meta;
      if (meta.contains("needs_focal_from_geo"))
        return meta["needs_focal_from_geo"].get<bool>();
      if (meta.value("any_fallback", false))
        return true;
    } catch (...) {
    }
  }
  // Resume without meta: detect classic f35=35 fallback in images_all cameras.
  try {
    std::ifstream ifs(images_all_path);
    if (!ifs)
      return false;
    json j;
    ifs >> j;
    if (!j.contains("cameras") || !j["cameras"].is_array())
      return false;
    for (const auto& cam : j["cameras"]) {
      const double fx = cam.value("fx", 0.0);
      const double w = cam.value("width", 0.0);
      const double h = cam.value("height", 0.0);
      if (looks_like_f35_fallback(fx, w, h))
        return true;
    }
  } catch (...) {
  }
  return false;
}

/// images_all.json → 图像数量（与 isat_retrieval_match 一致）。
static int count_images_in_images_all_json(const fs::path& images_all_path) {
  std::ifstream f(images_all_path);
  if (!f)
    return 0;
  json j;
  try {
    f >> j;
  } catch (...) {
    return 0;
  }
  if (j.contains("images") && j["images"].is_array())
    return static_cast<int>(j["images"].size());
  return 0;
}

/// 写入全穷举图像对 JSON（image1_index < image2_index），供 isat_match / isat_geo 使用。
static bool write_exhaustive_pairs_json(const fs::path& output_path, int n_images,
                                        std::string* err_out) {
  if (n_images < 2) {
    if (err_out)
      *err_out = "need at least 2 images for exhaustive pairs";
    return false;
  }
  json pairs_arr = json::array();
  for (int i = 0; i < n_images; ++i) {
    for (int j = i + 1; j < n_images; ++j)
      pairs_arr.push_back({{"image1_index", i}, {"image2_index", j}});
  }
  json out = {{"pairs", pairs_arr}};
  std::ofstream f(output_path);
  if (!f) {
    if (err_out)
      *err_out = "cannot write " + output_path.string();
    return false;
  }
  f << out.dump(2) << "\n";
  LOG(INFO) << "Exhaustive pairs: " << pairs_arr.size() << " → " << output_path.string();
  return true;
}

/// 读取 isat_extract 写入的 matching_extract_meta.json，返回 low_peak_matching==true 的
/// image_index。
static std::vector<int> read_low_peak_matching_indices(const fs::path& meta_path) {
  std::vector<int> out;
  std::ifstream f(meta_path);
  if (!f)
    return out;
  json j;
  try {
    f >> j;
  } catch (...) {
    return out;
  }
  if (!j.contains("images") || !j["images"].is_array())
    return out;
  for (const auto& im : j["images"]) {
    if (!im.contains("image_index"))
      continue;
    const int idx = im["image_index"].get<int>();
    if (im.value("low_peak_matching", false))
      out.push_back(idx);
  }
  return out;
}

/// 将检索得到的 pairs 与「所有涉及 boost 图像的穷举对」取并集，写回 pairs_path（同一 JSON 格式）。
static bool merge_retrieval_pairs_with_low_peak_boost(const fs::path& pairs_path, int n_images,
                                                      const std::vector<int>& boost_indices,
                                                      std::string* err_out) {
  if (n_images < 2) {
    if (err_out)
      *err_out = "merge pairs: n_images < 2";
    return false;
  }
  std::set<std::pair<int, int>> seen;
  std::ifstream pf(pairs_path);
  if (!pf) {
    if (err_out)
      *err_out = "cannot read " + pairs_path.string();
    return false;
  }
  json jp;
  try {
    pf >> jp;
  } catch (...) {
    if (err_out)
      *err_out = "invalid JSON " + pairs_path.string();
    return false;
  }
  if (jp.contains("pairs") && jp["pairs"].is_array()) {
    for (const auto& p : jp["pairs"]) {
      int a = p.value("image1_index", -1);
      int b = p.value("image2_index", -1);
      if (a < 0 || b < 0)
        continue;
      if (a > b)
        std::swap(a, b);
      seen.insert({a, b});
    }
  }
  const size_t from_retrieval = seen.size();
  for (int bi : boost_indices) {
    if (bi < 0 || bi >= n_images)
      continue;
    for (int j = 0; j < n_images; ++j) {
      if (j == bi)
        continue;
      int a = bi, b = j;
      if (a > b)
        std::swap(a, b);
      seen.insert({a, b});
    }
  }
  json pairs_arr = json::array();
  for (const auto& pr : seen)
    pairs_arr.push_back({{"image1_index", pr.first}, {"image2_index", pr.second}});
  json out = {{"pairs", pairs_arr}};
  std::ofstream of(pairs_path);
  if (!of) {
    if (err_out)
      *err_out = "cannot write " + pairs_path.string();
    return false;
  }
  of << out.dump(2) << "\n";
  LOG(INFO) << "Adaptive pairs: retrieval " << from_retrieval << " unique → merged "
            << pairs_arr.size() << " (added exhaustive links for " << boost_indices.size()
            << " low-peak image(s)) → " << pairs_path.string();
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Directory scanning
// ─────────────────────────────────────────────────────────────────────────────

/// Normalize extension string: ensure each token has a leading dot and is lowercase.
/// Input: "JPG,.tif,png" → ".jpg,.tif,.png"
static std::string normalize_exts(const std::string& raw) {
  std::string result;
  std::istringstream ss(raw);
  std::string token;
  while (std::getline(ss, token, ',')) {
    token.erase(0, token.find_first_not_of(" \t"));
    token.erase(token.find_last_not_of(" \t") + 1);
    if (token.empty())
      continue;
    if (token[0] != '.')
      token = "." + token;
    std::transform(token.begin(), token.end(), token.begin(), ::tolower);
    if (!result.empty())
      result += ',';
    result += token;
  }
  return result;
}

static bool has_images(const fs::path& dir, const std::string& exts) {
  for (const auto& entry : fs::directory_iterator(dir)) {
    if (!entry.is_regular_file())
      continue;
    std::string ext = entry.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (exts.find(ext) != std::string::npos)
      return true;
  }
  return false;
}

static std::vector<std::pair<std::string, fs::path>> scan_groups(const fs::path& root_in,
                                                                 const std::string& exts) {
  // Strip trailing separator at string level (lexically_normal() is unreliable on some GCC builds)
  std::string root_str = root_in.string();
  while (!root_str.empty() && (root_str.back() == '/' || root_str.back() == '\\'))
    root_str.pop_back();
  const fs::path root(root_str);
  std::vector<std::pair<std::string, fs::path>> groups;
  for (const auto& entry : fs::recursive_directory_iterator(root)) {
    if (entry.is_directory() && has_images(entry.path(), exts)) {
      std::string name = fs::relative(entry.path(), root).string();
      std::replace(name.begin(), name.end(), '/', '_');
      std::replace(name.begin(), name.end(), '\\', '_');
      groups.emplace_back(name, entry.path());
    }
  }
  std::sort(groups.begin(), groups.end());
  if (groups.empty() && has_images(root, exts))
    groups.emplace_back(root.lexically_normal().filename().string(), root);
  return groups;
}

static bool single_equirectangular_camera(const nlohmann::json& document) {
  return document.is_object() && document.contains("cameras") && document["cameras"].is_array() &&
         document["cameras"].size() == 1 &&
         document["cameras"][0].value("camera_model", "") == "equirectangular";
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char* argv[]) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = 1;

  g_bin_dir = fs::path(argv[0]).parent_path().string();
  if (g_bin_dir.empty())
    g_bin_dir = ".";

  // ── CLI options ──────────────────────────────────────────────────────────
  std::string rig, captures, videos;
  std::string video_dir, video_pairing, video_manifest;
  int video_stride = 1;
  json video_frames;
  std::string input_dir;
  std::string work_dir;
  std::string steps_str = "create,extract,match,tracks,seed_eval,incremental_sfm";

  // Default backends based on compile-time CUDA availability
#ifdef ISAT_SFM_DEFAULT_EXTRACT_BACKEND
  std::string extract_backend = ISAT_SFM_DEFAULT_EXTRACT_BACKEND;
#else
  std::string extract_backend = "cuda"; // fallback
#endif

#ifdef ISAT_SFM_DEFAULT_MATCH_BACKEND
  std::string match_backend = ISAT_SFM_DEFAULT_MATCH_BACKEND;
#else
  std::string match_backend = "cuda"; // fallback
#endif

#ifdef ISAT_SFM_DEFAULT_GEO_BACKEND
  std::string geo_backend = ISAT_SFM_DEFAULT_GEO_BACKEND;
#else
  std::string geo_backend = "cuda"; // fallback
#endif

  std::string match_impl = "cascade-gpu";
  int cascade_gpu_device = 0;
  int cascade_gpu_image_block_size = 1000;
  int cascade_gpu_sample_images = 256;
  int cascade_gpu_min_output_matches = 16;
  int retrieval_min_output_matches = 16;
  std::string cascade_cpu_preset = "modern";
  bool use_pop_sift = false;
  bool use_sift_gpu = false;

  // Override match_impl default based on compile-time CUDA availability
#ifdef ISAT_SFM_DEFAULT_MATCH_IMPL
  match_impl = ISAT_SFM_DEFAULT_MATCH_IMPL;
#endif
  std::string ext = ".jpg,.tif,.png";
  std::string log_level;
  int max_sample = 5;
  // int image_max_dim = 6000;
  int image_max_dim = 3200;
  double sift_threshold = 0.0067;
  int nms_max_per_cell = 4;
  bool exhaustive_match = false;
  /// When not using --exhaustive-match: if image count < this, skip retrieval and use full
  /// exhaustive pairs (same as manual exhaustive for small sets).
  int auto_exhaustive_max_images = 60;
  /// Geometry backend selection for SfM geometry stage.
  /// Accepted values:
  ///   cuda    -> isat_geo_cuda (default when CUDA available)
  ///   gpu     -> legacy isat_geo --backend gpu-gl (explicit OpenGL fallback)
  ///   poselib -> legacy isat_geo --backend poselib
  // Note: geo_backend already initialized above with compile-time defaults

  /// Passed to isat_geo --min-inliers (F/E/H RANSAC inlier count gate for pairs.json).
  int geo_min_inliers = 10;
  /// Passed to isat_geo -t / --thresh-f (F 内点 Sampson 门限，单位像素；越大越宽松).
  double geo_thresh_f = 16.0;
  /// isat_extract / isat_retrieval_match / isat_match CPU I/O worker count (GPU 仍单线程上下文).
  int io_threads = -1;
  /// isat_incremental_sfm Ceres BA threads (0 = 子进程默认，按硬件并发).
  int ba_threads = 0;
  std::string global_ba_schedule = "growth";
  std::string track_mode = "prebuilt";
  std::string initial_pair, initial_poses, track_mode_config, weak_image_recovery;
  int random_seed = -1;
  std::string ba_snapshot_dir;
  int ba_snapshot_max_cases = 0;
  int ba_snapshot_capture_failures = 0;
  /// isat_seed_eval short-window evaluation cap.
  int seed_eval_max_images = 6;
  /// After geo: refine fx from F when camera prior is unreliable.
  /// auto (default) = only if camera_estimator used fallback (or images look like f35=35);
  /// always / never override.
  std::string focal_from_geo = "auto";
  std::string camera_model = "brown";
  std::string from_k_file;
  double cam_fx = 0.0, cam_fy = 0.0, cam_cx = 0.0, cam_cy = 0.0;
  double cam_k1 = 0.0, cam_k2 = 0.0, cam_k3 = 0.0, cam_k4 = 0.0;
  double cam_p1 = 0.0, cam_p2 = 0.0;
  double fov_deg = 0.0;
  double image_circle_cx = 0.0, image_circle_cy = 0.0, image_circle_radius = 0.0;
  double theta_max = 0.0;
  std::string clean_from;
  std::string params_path;
  std::string camera_file, strategy_name, refine_mode, geometry_backend_option;

  CmdLine cmd("InsightAT SfM Pipeline – end-to-end incremental SfM");
  cmd.add(
      make_option(0, video_dir, "video").doc("Ordered frame directory with optional frames.json"));
  cmd.add(make_option(0, video_manifest, "video-manifest")
              .doc("External timeline, optionally with explicit keyframe flags"));
  cmd.add(make_option(0, video_stride, "video-stride").doc("Sample every N frames (default 1)"));
  cmd.add(make_option(0, video_pairing, "video-pairing").doc("temporal (default) or retrieval"));
  cmd.add(make_option(0, rig, "rig").doc("Rig calibration JSON for project creation"));
  cmd.add(make_option(0, captures, "captures").doc("Rig capture CSV"));
  cmd.add(make_option(0, videos, "videos").doc("Rig video CSV with start times"));
  cmd.add(make_option('i', input_dir, "input")
              .doc("Image directory (alternative to --video or --existing-task)"));
  cmd.add(make_option('w', work_dir, "work-dir")
              .doc("Working directory for all outputs (required; created if missing)"));
  cmd.add(make_switch(0, "existing-task")
              .doc("Run on an existing ATTask directory. Ignores -i, skips create step. "
                   "Requires <work-dir> to contain images_all.json. "
                   "Useful for re-running or continuing partial steps."));
  cmd.add(make_option('s', steps_str, "steps")
              .doc("Comma-separated steps to run (default: "
                   "create,extract,match,tracks,seed_eval,incremental_sfm)"));
  cmd.add(make_option(0, extract_backend, "extract-backend")
              .doc("Feature extraction backend: cuda or glsl (default: cuda)"));
  cmd.add(
      make_switch(0, "use-pop-sift")
          .doc(
              "Feature extraction implementation: use PopSift (default if neither switch is set)"));
  cmd.add(make_switch(0, "use-sift-gpu")
              .doc("Feature extraction implementation: force SiftGPU instead of PopSift"));
  cmd.add(make_option(0, match_backend, "match-backend")
              .doc("Matching backend: cuda or glsl (default: cuda)"));
  cmd.add(make_option(0, match_impl, "match-impl")
              .doc("Matching implementation: gpu or cascade or cascade-gpu (default: cascade-gpu). "
                   "cascade invokes isat_cpu_cascade_hashing_match; "
                   "cascade-gpu invokes isat_gpu_cascade_hashing_match."));
  cmd.add(make_option(0, cascade_gpu_device, "cascade-gpu-device")
              .doc("CUDA device id for --match-impl=cascade-gpu (default: 0)"));
  cmd.add(make_option(0, cascade_gpu_image_block_size, "cascade-gpu-image-block-size")
              .doc("Unique-image block size for GPU cascade matching (default: 1000)"));
  cmd.add(make_option(0, cascade_gpu_sample_images, "cascade-gpu-sample-images")
              .doc("Sample images for GPU cascade global mean descriptor (default: 256)"));
  cmd.add(make_option(0, cascade_gpu_min_output_matches, "cascade-gpu-min-output-matches")
              .doc("Minimum matches per pair for GPU cascade output (default: 16)"));
  cmd.add(make_option(0, retrieval_min_output_matches, "retrieval-min-output-matches")
              .doc("Minimum matches per pair written during retrieval-stage low-resolution "
                   "matching (default: 16). Forwarded to isat_retrieval_match "
                   "--cascade-min-output-matches."));
  cmd.add(make_option(0, cascade_cpu_preset, "cascade-cpu-preset")
              .doc("Preset for --match-impl=cascade: legacy or modern (default: modern)"));
  cmd.add(make_option(0, ext, "ext")
              .doc("Image extensions, comma-separated (default: .jpg,.tif,.png)"));
  cmd.add(make_option(0, max_sample, "max-sample")
              .doc("Max images sampled for focal estimation (default: 5)"));
  cmd.add(make_option(0, image_max_dim, "image-max-dim")
              .doc("Forwarded to isat_extract --image-max-dim (default: 6000); "
                   "reduce to lower PopSift GPU memory usage, e.g. 4096"));
  cmd.add(make_option(0, sift_threshold, "sift-threshold")
              .doc("Full-resolution SIFT feature extraction threshold forwarded to "
                   "isat_extract --threshold (default: 0.0067). Lower values increase recall "
                   "in weak-texture scenes but may admit more unstable features."));
  cmd.add(make_switch(0, "fix-intrinsics").doc("Hold camera intrinsics fixed during BA"));
  cmd.add(make_switch(0, "rebuild")
              .doc("Delete feature/match/SfM outputs, then run the selected steps"));
  cmd.add(make_option(0, clean_from, "clean-from")
              .doc("Delete artifacts from this GUI stage onward: features | matching | sfm"));
  cmd.add(make_switch(0, "dry-run")
              .doc("Validate inputs and print planned steps without running GPU work"));
  cmd.add(make_option(0, params_path, "params").doc("JSON job file for long argument lists"));
  cmd.add(make_option(0, camera_file, "camera")
              .doc("Versioned camera calibration JSON; automatically uses --strategy calibrated, "
                   "except a single equirectangular --video camera which stays on the default "
                   "spherical pipeline. See `isat camera-schema`."));
  cmd.add(make_option(0, strategy_name, "strategy")
              .doc("Reconstruction strategy: default or calibrated."));
  cmd.add(make_option(0, refine_mode, "refine")
              .doc("Final re-registration and track/global refinement: off, on, or record. "
                   "Default: off for default strategy, on for calibrated strategy."));
  cmd.add(make_option(0, geometry_backend_option, "geometry-backend")
              .doc("Calibrated strategy geometry: auto, bearing-cuda, cpu, or legacy-cuda."));
  cmd.add(make_switch(0, "hierarchical-uf").doc("Build hierarchical tracks."));
  cmd.add(make_switch(0, "logical-tracks").doc("Split and merge logical tracks during SfM."));
  cmd.add(make_switch(0, "pinhole-direct-match")
              .doc("Use direct-match selection for pinhole cameras."));
  cmd.add(make_switch(0, "help-all").doc("Show all options, including advanced options."));
  cmd.add(make_switch(0, "describe-options").doc("Print registered options as an ISAT_EVENT."));
  cmd.add(make_switch(0, "exhaustive-match")
              .doc("Skip isat_retrieval_match; generate all image pairs and run full-resolution "
                   "matching only (O(n²) pairs, heavy for large sets)"));
  cmd.add(make_option(0, auto_exhaustive_max_images, "auto-exhaustive-max-images")
              .doc("When --exhaustive-match is off: if image count is below this, automatically "
                   "use full exhaustive pairs (default: 60). Set 0 to disable."));
  cmd.add(make_switch(0, "no-grid")
              .doc("Feature extract: do not pass --nms to isat_extract (disable spatial grid on "
                   "matching + retrieval features; temporary A/B vs dense SIFT)"));
  cmd.add(make_option(0, nms_max_per_cell, "nms-max-per-cell")
              .doc("Feature extract: base features per NMS grid cell (default: 4; "
                   "orientation-preserving mode may keep up to 2x)."));
  cmd.add(make_option(0, geo_min_inliers, "geo-min-inliers")
              .doc("Geometry min inliers: forwarded to isat_geo_cuda/isat_geo --min-inliers "
                   "(default: 10). Stricter scenes: try 12–15."));
  cmd.add(make_switch(0, "calibrated-pinhole")
              .doc("Use trusted user/imported pinhole intrinsics and distortion for E-based "
                   "geometry verification and tracks"));
  cmd.add(make_switch(0, "bearing-cuda")
              .doc("Use CUDA bearing-vector RANSAC for trusted pinhole/Brown and fisheye cameras"));
  cmd.add(make_option(0, geo_backend, "geo-backend")
              .doc("Geometry backend: cuda (default, runs isat_geo_cuda), gpu (runs legacy "
                   "isat_geo --backend gpu-gl), or poselib (runs legacy isat_geo --backend "
                   "poselib; CPU, usually slower)."));
  cmd.add(
      make_option(0, geo_thresh_f, "geo-thresh-f")
          .doc("Geometry -t/--thresh: F inlier threshold in pixels (default: 16.0). "
               "Larger tolerates calibration / distortion / noise; too large admits bad pairs."));
  cmd.add(make_option(0, focal_from_geo, "focal-from-geo")
              .doc("After geo, estimate fx from F matrices via isat_focal_from_geo and update "
                   "images_all.json. auto (default): only when camera_estimator source is "
                   "fallback (or images look like classic f35=35 fallback); always; never."));
  cmd.add(make_option(0, camera_model, "camera-model")
              .doc("Input camera model: brown (default), opencv_fisheye|fisheye, or "
                   "equirectangular for stitched 360x180 panoramas."));
  cmd.add(make_option(0, from_k_file, "from-k")
              .doc("OpenCV fisheye user intrinsics JSON with fx, fy, cx, cy, k1, k2, k3, k4"));
  cmd.add(make_option(0, cam_fx, "fx").doc("Group-level fx for opencv_fisheye create"));
  cmd.add(make_option(0, cam_fy, "fy").doc("Group-level fy for opencv_fisheye create"));
  cmd.add(make_option(0, cam_cx, "cx").doc("Group-level cx for opencv_fisheye create"));
  cmd.add(make_option(0, cam_cy, "cy").doc("Group-level cy for opencv_fisheye create"));
  cmd.add(make_option(0, cam_k1, "k1").doc("Group-level k1 for opencv_fisheye create"));
  cmd.add(make_option(0, cam_k2, "k2").doc("Group-level k2 for opencv_fisheye create"));
  cmd.add(make_option(0, cam_k3, "k3").doc("Group-level k3 for opencv_fisheye create"));
  cmd.add(make_option(0, cam_k4, "k4").doc("Group-level k4 for opencv_fisheye create"));
  cmd.add(make_option(0, cam_p1, "p1").doc("Brown tangential p1; rejected for fisheye"));
  cmd.add(make_option(0, cam_p2, "p2").doc("Brown tangential p2; rejected for fisheye"));
  cmd.add(make_switch(0, "allow-refinement")
              .doc("Allow BA to refine user-supplied fisheye intrinsics"));
  cmd.add(make_option(0, fov_deg, "fov-deg").doc("Optional fisheye field of view in degrees"));
  cmd.add(make_option(0, image_circle_cx, "image-circle-cx")
              .doc("Optional fisheye imaging-circle center x"));
  cmd.add(make_option(0, image_circle_cy, "image-circle-cy")
              .doc("Optional fisheye imaging-circle center y"));
  cmd.add(make_option(0, image_circle_radius, "image-circle-radius")
              .doc("Optional fisheye imaging-circle radius"));
  cmd.add(make_option(0, theta_max, "theta-max")
              .doc("Optional invertible fisheye incidence limit in radians"));
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_switch('v', "verbose").doc("Verbose (INFO); also forwarded to all sub-tools"));
  cmd.add(make_switch('q', "quiet").doc("Quiet (ERROR only); also forwarded to all sub-tools"));
  cmd.add(make_switch('h', "help").doc("Show help"));
  cmd.add(make_switch(0, "no-log-file").doc("Disable automatic log file in <work-dir>/logs/"));
  cmd.add(make_option(0, io_threads, "io-threads")
              .doc("CPU threads for extract + retrieval + match I/O stages "
                   "(default: -1 = auto detect). "
                   "Forwarded as -j/--threads to those tools."));
  cmd.add(make_option(0, ba_threads, "ba-threads")
              .doc("Ceres thread count for incremental SfM bundle adjustment (default: 0 = use "
                   "isat_incremental_sfm hardware default). Set >0 to cap or fix parallelism."));
  cmd.add(make_option(0, global_ba_schedule, "global-ba-schedule")
              .doc("Global BA schedule: growth (default), legacy, or adaptive (experimental)."));
  cmd.add(make_option(0, track_mode, "track-mode")
              .doc("Fisheye track mode: prebuilt (default) or incremental."));
  cmd.add(make_option(0, initial_pair, "initial-pair").doc("Ordered initial image pair i,j."));
  cmd.add(make_option(0, initial_poses, "initial-poses").doc("Shared initial pose JSON."));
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
  cmd.add(make_option(0, random_seed, "random-seed").doc("Nonnegative random seed."));
  cmd.add(make_switch(0, "ba-snapshot")
              .doc("Write BA problems/results under a unique run below <work-dir>/ba_snapshot/"));
  cmd.add(make_option(0, ba_snapshot_dir, "ba-snapshot-dir")
              .doc("Explicit root directory for per-call BA problem/result snapshots."));
  cmd.add(make_option(0, ba_snapshot_max_cases, "ba-snapshot-max-cases")
              .doc("Maximum BA snapshots to write (0=unlimited)."));
  cmd.add(make_option(0, ba_snapshot_capture_failures, "ba-snapshot-capture-failures")
              .doc("Keep failed BA problems too (1=on, 0=off)."));
  cmd.add(make_option(0, seed_eval_max_images, "seed-eval-max-images")
              .doc("Short-window max registered images for seed evaluation step (default: 6)."));
  cmd.add(
      make_switch(0, "output-interval-sfm")
          .doc("During incremental SfM, write per-iteration Bundler bundle.out + list.txt under "
               "<work-dir>/sfm_interval/iter_NNNN/ (interval fixed at 1). "
               "No need to set paths manually."));
  cmd.add(make_switch(0, "undistort")
              .doc("After incremental SfM, export a downstream PINHOLE model for 3DGS / MVS. "
                   "Brown projects run isat_undistort. Fisheye projects run "
                   "isat_export_pinhole_tiles and keep the native OPENCV_FISHEYE sparse model. "
                   "Default: off. COLMAP is written as binary (.bin) unless --text."));
  cmd.add(make_switch(0, "binary")
              .doc("Write COLMAP binary (.bin); this is the default, kept for compatibility."));
  cmd.add(make_switch(0, "text").doc(
      "Write COLMAP text (.txt) instead of binary for both standard and undistorted "
      "sparse models."));

  std::vector<std::string> original_args;
  for (int i = 0; i < argc; ++i)
    original_args.emplace_back(argv[i]);
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (cmd.used("describe-options")) {
    json options = json::array();
    for (const auto& o : cmd.options()) {
      if (o.name.empty() || o.name == "describe-options")
        continue;
      options.push_back({{"name", o.name},
                         {"type", o.is_switch ? "flag" : "value"},
                         {"summary", o.documentation}});
    }
    printEvent({{"type", "cli.options"}, {"ok", true}, {"data", {{"options", options}}}});
    return 0;
  }
  if (cmd.used("help-all")) {
    cmd.printHelp(std::cout, argv[0]);
    return 0;
  }
  if (cmd.used("help")) {
    std::cout << "InsightAT SfM Pipeline – end-to-end incremental SfM\n\n"
              << "Usage:\n"
              << "  " << argv[0] << " -i IMAGES -w WORK\n"
              << "  " << argv[0] << " -i IMAGES -w WORK --camera cameras.json\n"
              << "  " << argv[0] << " -i IMAGES -w WORK --refine on\n"
              << "  " << argv[0] << " -w WORK --steps final_refinement --refine on\n\n"
              << "Common options:\n"
              << "  -w WORK --steps rig_sfm     Solve an imported rig project\n"
              << "  --rig FILE (--captures CSV | --videos CSV) -w WORK   Import calibrated groups\n"
              << "  -i, --input DIR             Image directory\n"
              << "  -w, --work-dir DIR          Working directory\n"
              << "  --video DIR                 Frame directory instead of -i; requires --camera\n"
              << "                              brown/fisheye stay calibrated; one equirectangular\n"
              << "                              camera stays on the default spherical pipeline\n"
              << "  --video-manifest FILE       JSON or CSV timeline with optional keyframe flags\n"
              << "  --video-stride N            Keep every Nth frame (default 1)\n"
              << "  --video-pairing MODE        temporal (default) | retrieval (adds retrieval)\n"
              << "  --camera FILE               Known camera intrinsics and distortion (JSON)\n"
              << "  --strategy default|calibrated\n"
              << "  --refine off|on|record      Final re-registration and global refinement\n"
              << "  --existing-task             Continue an existing task in WORK\n"
              << "  --steps LIST                Run selected stages\n"
              << "  --undistort                 Export undistorted images\n"
              << "  --params FILE               JSON job file\n"
              << "  --dry-run                   Validate input and show the planned pipeline\n"
              << "  --rebuild                   Remove previous outputs and rebuild\n"
              << "  --clean-from STAGE          Clean features, matching, or sfm and later stages\n"
              << "  -v, --verbose               Verbose output\n"
              << "  -q, --quiet                 Errors only\n"
              << "  --help-all                  Show all advanced options\n\n"
              << "Camera file format: isat camera-schema\n";
    return 0;
  }

  const bool stereo = steps_str == "rig_sfm";
  if (stereo || cmd.used("rig") || cmd.used("captures") || cmd.used("videos")) {
    for (const auto& option : cmd.options()) {
      static const std::set<std::string> allowed{"rig", "captures", "videos", "steps", "work-dir"};
      if (option.used && !allowed.count(option.name)) {
        std::cerr << "Unsupported Rig import option --" << option.name << "\n";
        return 2;
      }
    }
    if (stereo && (work_dir.empty() || !rig.empty() || !captures.empty() || !videos.empty())) {
      std::cerr << "Use -w WORK --steps rig_sfm on an imported rig project\n";
      return 2;
    }
    if (!stereo && (rig.empty() || work_dir.empty() || captures.empty() == videos.empty() ||
                    (cmd.used("steps") && steps_str != "create"))) {
      std::cerr << "Rig import requires --rig FILE (--captures CSV | --videos CSV) -w WORK "
                   "and supports --steps create only\n";
      return 2;
    }
    fs::path executable(argv[0]);
#ifdef __linux__
    executable = fs::read_symlink("/proc/self/exe");
#endif
    const auto helper = executable.parent_path() / (stereo ? "rig_stereo.py" : "rig_import.py");
    if (!fs::is_regular_file(helper)) {
      std::cerr << "Missing Rig import script " << helper << "\n";
      return 1;
    }
    std::vector<std::string> args{"python3", helper.string()};
    if (stereo)
      args.insert(args.end(), {work_dir, "--binary", (executable.parent_path() / "isat_rig_ba").string()});
    else
      args.insert(args.end(), {"--sfm", executable.string(), "--rig", rig,
                               captures.empty() ? "--videos" : "--captures",
                               captures.empty() ? videos : captures, "-w", work_dir});
    std::vector<char*> arguments;
    for (auto& arg : args)
      arguments.push_back(arg.data());
    arguments.push_back(nullptr);
#ifdef _WIN32
    return static_cast<int>(_spawnvp(_P_WAIT, arguments[0], arguments.data()));
#else
    execvp(arguments[0], arguments.data());
    std::cerr << "Cannot start Python 3 for Rig import\n";
    return 1;
#endif
  }

  json job = json::object();
  bool new_job = false;
  std::set<std::string> cli_options;
  for (const auto& o : cmd.options())
    if (o.used)
      cli_options.insert(o.name);
  if (!params_path.empty()) {
    std::ifstream pf(params_path);
    if (pf) {
      try {
        pf >> job;
      } catch (...) {
        job = json::object(); // The existing parser below reports the error.
      }
    }
    if (job.is_object()) {
      for (const char* key :
           {"camera", "cameras", "strategy", "refine", "geometry_backend", "schema_version"})
        new_job = new_job || job.contains(key);
    }
    if (new_job) {
      try {
        job = insight::tools::read_json_strict(params_path);
        if (job.contains("schema_version") &&
            (!job["schema_version"].is_number_integer() || job["schema_version"] != 1))
          throw std::invalid_argument("schema_version: expected 1");
        if (job.contains("camera") && job.contains("cameras"))
          throw std::invalid_argument("params: camera and cameras are mutually exclusive");
        const fs::path base = fs::absolute(fs::path(params_path)).parent_path();
        const auto options = cmd.options();
        std::vector<std::string> combined = original_args;
        for (auto it = job.begin(); it != job.end(); ++it) {
          std::string key = it.key();
          if (key == "schema_version" || key == "cameras")
            continue;
          if (key == "work")
            key = "work_dir";
          if (key == "input_dir")
            key = "input";
          std::string name = key;
          std::replace(name.begin(), name.end(), '_', '-');
          auto found = std::find_if(options.begin(), options.end(),
                                    [&](const auto& o) { return o.name == name; });
          if (found == options.end() || name == "params" || name == "help" || name == "help-all" ||
              name == "describe-options")
            throw std::invalid_argument("params." + it.key() + ": unknown field");
          const json& value = it.value();
          std::string text;
          if (found->is_switch) {
            if (!value.is_boolean())
              throw std::invalid_argument("params." + it.key() + ": expected a boolean");
          } else if (name == "steps" && value.is_array()) {
            for (const auto& step : value) {
              if (!step.is_string())
                throw std::invalid_argument("params.steps: expected an array of strings");
              text += (text.empty() ? "" : ",") + step.get<std::string>();
            }
          } else if (value.is_string()) {
            text = value.get<std::string>();
          } else if (value.is_number() && value.is_number_float() == false) {
            text = value.dump();
          } else if (value.is_number()) {
            text = value.dump();
          } else {
            throw std::invalid_argument("params." + it.key() + ": invalid value type");
          }
          const std::set<std::string> paths = {"input",
                                               "video",
                                               "video-manifest",
                                               "work-dir",
                                               "camera",
                                               "from-k",
                                               "initial-poses",
                                               "track-mode-config",
                                               "ba-snapshot-dir",
                                               "final-refinement-save",
                                               "final-refinement-resume"};
          if (paths.count(name) && !text.empty()) {
            fs::path p(text);
            if (p.is_relative())
              p = base / p;
            text = fs::absolute(p).lexically_normal().string();
            it.value() = text;
          }
          if (cli_options.count(name))
            continue;
          if (found->is_switch) {
            if (value.get<bool>())
              combined.push_back("--" + name);
          } else {
            combined.push_back("--" + name);
            combined.push_back(text);
          }
        }
        std::vector<char*> pointers;
        for (auto& s : combined)
          pointers.push_back(s.data());
        pointers.push_back(nullptr);
        int count = static_cast<int>(combined.size());
        cmd.process(count, pointers.data());
      } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
      } catch (const std::string& e) {
        std::cerr << "Error: " << e << "\n";
        return 2;
      }
    }
  }

  if (!params_path.empty()) {
    std::ifstream pf(params_path);
    if (!pf) {
      std::cerr << "Error: cannot open --params file: " << params_path << "\n";
      return 2;
    }
    json job;
    try {
      pf >> job;
    } catch (const std::exception& e) {
      std::cerr << "Error: invalid --params JSON: " << e.what() << "\n";
      return 2;
    }
    if (input_dir.empty())
      input_dir = job.value("input", job.value("input_dir", ""));
    if (work_dir.empty())
      work_dir = job.value("work", job.value("work_dir", ""));
    if (!cmd.used("steps") && job.contains("steps"))
      steps_str = job["steps"].is_array() ? [&]() {
        std::string s;
        for (const auto& item : job["steps"]) {
          if (!s.empty())
            s += ",";
          s += item.get<std::string>();
        }
        return s;
      }()
                                          : job.value("steps", steps_str);
    if (!cmd.used("existing-task") && job.value("existing_task", false)) {
      // CmdLine switch cannot be set after parse; existing-task is applied below via a flag.
    }
  }
  const bool params_existing_task = !params_path.empty() && [&]() {
    std::ifstream pf(params_path);
    json job;
    try {
      pf >> job;
    } catch (...) {
      return false;
    }
    return job.value("existing_task", false);
  }();
  const bool params_undistort = !params_path.empty() && [&]() {
    std::ifstream pf(params_path);
    json job;
    try {
      pf >> job;
    } catch (...) {
      return false;
    }
    return job.value("undistort", false);
  }();
  const bool params_fix_intrinsics = !params_path.empty() && [&]() {
    std::ifstream pf(params_path);
    json job;
    try {
      pf >> job;
    } catch (...) {
      return false;
    }
    return job.value("fix_intrinsics", false);
  }();
  const bool params_rebuild = !params_path.empty() && [&]() {
    std::ifstream pf(params_path);
    json job;
    try {
      pf >> job;
    } catch (...) {
      return false;
    }
    return job.value("rebuild", false);
  }();
  const bool params_dry_run = !params_path.empty() && [&]() {
    std::ifstream pf(params_path);
    json job;
    try {
      pf >> job;
    } catch (...) {
      return false;
    }
    return job.value("dry_run", false);
  }();
  if (!params_path.empty() && clean_from.empty()) {
    std::ifstream pf(params_path);
    json job;
    try {
      pf >> job;
      clean_from = job.value("clean_from", "");
    } catch (...) {
    }
  }
  if (global_ba_schedule != "legacy" && global_ba_schedule != "growth" &&
      global_ba_schedule != "adaptive") {
    std::cerr << "Error: --global-ba-schedule must be legacy, growth, or adaptive\n";
    return 2;
  }

  if (track_mode != "prebuilt" && track_mode != "incremental") {
    std::cerr << "Error: --track-mode must be prebuilt or incremental\n";
    return 1;
  }
  if (cmd.used("random-seed") && random_seed < 0) {
    std::cerr << "Error: --random-seed must be >= 0\n";
    return 1;
  }
  if (cmd.used("track-mode-config") && track_mode != "incremental") {
    std::cerr << "Error: --track-mode-config requires --track-mode incremental\n";
    return 1;
  }

  if (!video_dir.empty()) {
    if (!input_dir.empty()) {
      std::cerr << "--video and --input are mutually exclusive\n";
      return 2;
    }
    input_dir = video_dir;
  }
  // Resume a saved pipeline without requiring the input directory again.
  bool inferred_existing_task = false;
  if (!work_dir.empty() && input_dir.empty() && !cmd.used("existing-task") &&
      !params_existing_task) {
    const fs::path saved_path = fs::path(work_dir) / "pipeline_config.json";
    const json saved = insight::tools::read_json_optional(saved_path);
    if (saved.is_object()) {
      if (saved.contains("video"))
        video_dir = saved.value("input", "");
      if (saved.value("existing_task", false))
        inferred_existing_task = true;
      else
        input_dir = saved.value("input", "");
    } else if (cmd.used("steps")) {
      const auto requested = parse_steps(steps_str);
      if (requested.count("final_refinement") && !requested.count("create") &&
          fs::exists(fs::path(work_dir) / "images_all.json"))
        inferred_existing_task = true;
    }
  }

  // ── Mode validation ──────────────────────────────────────────────────────
  const bool existing_task_mode =
      cmd.used("existing-task") || params_existing_task || inferred_existing_task;
  const bool video = !video_dir.empty();
  if ((video && (existing_task_mode || cmd.used("exhaustive-match"))) ||
      (!video && (!video_manifest.empty() || cmd.used("video-stride") || cmd.used("video-pairing")))) {
    std::cerr << "Video options require --video without --existing-task or --exhaustive-match\n";
    return 2;
  }
  if (existing_task_mode) {
    // Mode: existing ATTask
    // - Requires: -w
    // - Ignores: -i (logged as warning if provided)
    if (work_dir.empty()) {
      std::cerr << "Error: --work-dir is required with --existing-task\n\n";
      cmd.printHelp(std::cerr, argv[0]);
      return 2;
    }
    if (!input_dir.empty()) {
      LOG(WARNING) << "--existing-task mode: -i/--input is ignored (found: " << input_dir << ")";
      input_dir.clear();
    }
  } else {
    // Mode: traditional (create new project)
    // - Requires: -i and -w
    if (input_dir.empty() || work_dir.empty()) {
      std::cerr
          << "Error: without --existing-task, both -i/--input and -w/--work-dir are required\n\n";
      cmd.printHelp(std::cerr, argv[0]);
      return 2;
    }
  }
  if (geo_min_inliers < 1) {
    std::cerr << "Error: --geo-min-inliers must be >= 1\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (!(geo_thresh_f > 0.0)) {
    std::cerr << "Error: --geo-thresh-f must be > 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (focal_from_geo != "auto" && focal_from_geo != "always" && focal_from_geo != "never") {
    std::cerr << "Error: --focal-from-geo must be auto|always|never (got '" << focal_from_geo
              << "')\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (camera_model == "fisheye")
    camera_model = "opencv_fisheye";
  if (camera_model != "brown" && camera_model != "equirectangular" &&
      camera_model != "opencv_fisheye") {
    std::cerr << "Error: --camera-model must be brown|opencv_fisheye|equirectangular\n";
    return 1;
  }
  if (camera_model != "opencv_fisheye" && cmd.used("k4")) {
    std::cerr << "Error: --k4 is only valid for opencv_fisheye\n";
    return 1;
  }
  if (camera_model == "opencv_fisheye" && (cmd.used("p1") || cmd.used("p2"))) {
    std::cerr << "Error: OpenCV fisheye does not accept Brown tangential p1/p2\n";
    return 1;
  }
  if (camera_model == "equirectangular" && (cmd.used("k1") || cmd.used("k2") || cmd.used("k3") ||
                                            cmd.used("k4") || cmd.used("p1") || cmd.used("p2"))) {
    std::cerr << "Error: equirectangular does not accept distortion coefficients\n";
    return 1;
  }
  if (!(sift_threshold > 0.0)) {
    std::cerr << "Error: --sift-threshold must be > 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (auto_exhaustive_max_images < 0) {
    std::cerr << "Error: --auto-exhaustive-max-images must be >= 0 (0 disables)\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (io_threads != -1 && io_threads < 1) {
    std::cerr << "Error: --io-threads must be >= 1, or -1 for auto\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (ba_threads < 0) {
    std::cerr << "Error: --ba-threads must be >= 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (ba_snapshot_max_cases < 0 ||
      (ba_snapshot_capture_failures != 0 && ba_snapshot_capture_failures != 1)) {
    std::cerr << "Error: invalid BA snapshot option\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (nms_max_per_cell < 1) {
    std::cerr << "Error: --nms-max-per-cell must be >= 1\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (seed_eval_max_images < 2) {
    std::cerr << "Error: --seed-eval-max-images must be >= 2\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (match_impl != "gpu" && match_impl != "cascade" && match_impl != "cascade-gpu") {
    std::cerr << "Error: --match-impl must be gpu or cascade or cascade-gpu\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (cascade_cpu_preset != "legacy" && cascade_cpu_preset != "modern") {
    std::cerr << "Error: --cascade-cpu-preset must be legacy or modern\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (cascade_gpu_image_block_size <= 0 || cascade_gpu_sample_images <= 0 ||
      cascade_gpu_min_output_matches < 0) {
    std::cerr << "Error: --cascade-gpu-image-block-size must be > 0, "
                 "--cascade-gpu-sample-images must be > 0, "
                 "--cascade-gpu-min-output-matches must be >= 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (retrieval_min_output_matches < 0) {
    std::cerr << "Error: --retrieval-min-output-matches must be >= 0\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  if (geo_backend != "cuda" && geo_backend != "gpu" && geo_backend != "poselib") {
    std::cerr << "Error: --geo-backend must be cuda or gpu or poselib\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }
  insight::tools::apply_log_level(cmd.used('v'), cmd.used('q'), log_level);
  bool fix_intrinsics = cmd.used("fix-intrinsics") || params_fix_intrinsics;
  exhaustive_match = cmd.used("exhaustive-match");
  const bool no_grid = cmd.used("no-grid");
  use_pop_sift = cmd.used("use-pop-sift");
  use_sift_gpu = cmd.used("use-sift-gpu");

  if (use_pop_sift && use_sift_gpu) {
    std::cerr << "Error: cannot set both --use-pop-sift and --use-sift-gpu\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 2;
  }

  // If neither switch is set, use compile-time default
  if (!use_pop_sift && !use_sift_gpu) {
#ifdef ISAT_SFM_DEFAULT_EXTRACT_IMPL
    if (std::string(ISAT_SFM_DEFAULT_EXTRACT_IMPL) == "popsift") {
      use_pop_sift = true;
    } else {
      use_sift_gpu = true;
    }
#else
    // Fallback: prefer PopSift if available (default historical behavior)
    use_pop_sift = true;
#endif
  }

  if (io_threads == -1) {
    const unsigned int hw = std::thread::hardware_concurrency();
    io_threads = static_cast<int>(hw > 0 ? hw : 4);
  }

  // ── Build verbosity args to forward to all sub-tools ────────────────────
  if (cmd.used('v'))
    g_verbosity_args.push_back("-v");
  else if (cmd.used('q'))
    g_verbosity_args.push_back("-q");
  else if (!log_level.empty()) {
    g_verbosity_args.push_back("--log-level");
    g_verbosity_args.push_back(log_level);
  }

  // Normalize extensions: "JPG" → ".jpg", "tif" → ".tif", etc.
  ext = normalize_exts(ext);
  LOG(INFO) << "Image extensions: " << ext;
  LOG(INFO) << "Threading: io_threads=" << io_threads << "  ba_threads=" << ba_threads
            << (ba_threads > 0 ? "" : " (BA: auto)");
  LOG(INFO) << "SIFT image max dim: " << image_max_dim;
  LOG(INFO) << "SIFT threshold: " << sift_threshold;
  LOG(INFO) << "NMS max per cell: " << nms_max_per_cell;
  LOG(INFO) << "SIFT extractor implementation: " << (use_pop_sift ? "popsift" : "sift_gpu");
  LOG(INFO) << "Match implementation: " << match_impl;
  LOG(INFO) << "Retrieval min output matches: " << retrieval_min_output_matches;

  auto active_steps = parse_steps(steps_str);

  // In existing-task mode, remove 'create' from active steps
  if (existing_task_mode) {
    if (active_steps.erase("create") > 0) {
      LOG(INFO) << "--existing-task mode: 'create' step automatically removed";
    }
  }

  if (camera_model == "opencv_fisheye" && active_steps.count("create")) {
    if (from_k_file.empty()) {
      const char* required[] = {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"};
      for (const char* name : required) {
        if (!cmd.used(name)) {
          std::cerr << "Error: opencv_fisheye create requires --from-k or explicit --" << name
                    << ". Distortion may be 0 but must be given.\n"
                    << "Alternatively use --camera cameras.json; see `isat camera-schema`.\n";
          return 1;
        }
      }
    } else if (!fs::exists(from_k_file)) {
      std::cerr << "Error: cannot open --from-k file: " << from_k_file << "\n";
      return 1;
    }
  }

  // Auto-add undistort step if --undistort is specified
  if (cmd.used("undistort") || params_undistort) {
    active_steps.insert("undistort");
  }

  {
    std::string active_list;
    for (const auto& s : ALL_STEPS)
      if (active_steps.count(s))
        active_list += (active_list.empty() ? "" : ", ") + s;
    LOG(INFO) << "Active steps: " << active_list;
  }
  if (cmd.used("output-interval-sfm") && !active_steps.count("incremental_sfm")) {
    LOG(WARNING) << "--output-interval-sfm is ignored: incremental_sfm is not in --steps.";
  }

  // Strip trailing directory separators before constructing paths.
  // lexically_normal() does not reliably remove trailing '/' on all GCC/libstdc++ versions.
  auto strip_trailing_sep = [](std::string s) -> std::string {
    while (!s.empty() && (s.back() == '/' || s.back() == '\\'))
      s.pop_back();
    return s;
  };
  fs::path work_path = fs::absolute(strip_trailing_sep(work_dir));

  // Create work directory if missing; error if path exists but is not a directory.
  if (fs::exists(work_path) && !fs::is_directory(work_path)) {
    LOG(ERROR) << "Work path exists but is not a directory: " << work_path;
    return 1;
  }
  const bool new_options_used = video || new_job || cmd.used("camera") || cmd.used("strategy") ||
                                cmd.used("refine") || cmd.used("geometry-backend") ||
                                active_steps.count("final_refinement") ||
                                fs::exists(work_path / "pipeline_config.json");
  if (!(new_options_used && (cmd.used("dry-run") || params_dry_run))) {
    std::error_code ec;
    fs::create_directories(work_path, ec);
    if (ec || !fs::is_directory(work_path)) {
      LOG(ERROR) << "Failed to create work directory: " << work_path
                 << (ec ? (" (" + ec.message() + ")") : "");
      return 1;
    }
  }
  if (cmd.used("ba-snapshot") && ba_snapshot_dir.empty())
    ba_snapshot_dir = (work_path / "ba_snapshot").string();

  if (!fix_intrinsics) {
    const fs::path opt_path = work_path / "isat_pipeline_options.json";
    if (fs::exists(opt_path)) {
      std::ifstream opt(opt_path);
      json oj;
      try {
        opt >> oj;
        if (oj.value("fix_intrinsics", false))
          fix_intrinsics = true;
      } catch (...) {
      }
    }
  }

  fs::path input_path;
  if (!existing_task_mode) {
    // Traditional mode: validate input directory
    input_path = fs::absolute(strip_trailing_sep(input_dir));
    if (!fs::is_directory(input_path)) {
      LOG(ERROR) << "Input directory does not exist: " << input_path;
      return 1;
    }
  }

  // In existing-task mode, verify images_all.json exists
  if (existing_task_mode) {
    fs::path images_all_check = work_path / "images_all.json";
    if (!fs::exists(images_all_check)) {
      LOG(ERROR) << "--existing-task mode requires images_all.json in work directory: "
                 << images_all_check;
      return 1;
    }
    LOG(INFO) << "--existing-task mode: found images_all.json in " << work_path;
  }

  // ── Resolve the reconstruction strategy before changing any pipeline output ──
  insight::tools::PipelineStrategy resolved;
  json pipeline_config = json::object();
  json pending_project = nullptr;
  json pipeline_warnings = json::array();
  int invalidate_from = -1; // 0 features, 1 matching, 2 tracks, 3 reconstruction
  bool clear_postprocessing = false;
  const bool dry_run = cmd.used("dry-run") || params_dry_run;
  const bool rebuild = cmd.used("rebuild") || params_rebuild;
  std::map<std::string, bool> advanced_tracks;
  try {
    using insight::tools::read_json_optional;
    using insight::tools::read_json_strict;
    const fs::path config_path = work_path / "pipeline_config.json";
    json saved = json::object();
    if (fs::exists(config_path)) {
      saved = read_json_strict(config_path);
      if (!saved.is_object() || saved.value("schema_version", 0) != 1)
        throw std::invalid_argument("unsupported pipeline configuration: " + config_path.string());
    }
    if (saved.contains("rig")) {
      const auto& checksums = saved.at("rig");
      for (const auto& file : {fs::path("rig/captures.csv"), fs::path("rig/calibration.json"),
                               fs::path("images_all.json")}) {
        std::string digest;
        if (!insight::tools::sha256_file((work_path / file).string(), &digest) ||
            checksums.at(file.filename().string()) != digest)
          throw std::invalid_argument("Rig project mapping changed: " + file.string());
      }
      if (existing_task_mode || video || active_steps.count("create") || cmd.used("camera") ||
          active_steps.count("incremental_sfm") || active_steps.count("final_refinement"))
        throw std::invalid_argument("Rig projects support import and feature preparation only");
      pipeline_config["rig"] = checksums;
    }
    if (saved.contains("video") && !video && (existing_task_mode || !active_steps.count("create")))
      throw std::invalid_argument("resume video with -w alone or --video");
    if (video) {
      const json prior = saved.value("video", json::object());
      if (video_manifest.empty() && !cmd.used("video-stride"))
        video_manifest = prior.value("manifest", "");
      if (!video_manifest.empty())
        video_manifest = fs::absolute(video_manifest).lexically_normal().string();
      if (!cmd.used("video-stride") && !cmd.used("video-manifest"))
        video_stride = prior.value("stride", 1);
      if (video_pairing.empty())
        video_pairing = prior.value("pairing", "temporal");
      if (video_pairing != "temporal" && video_pairing != "retrieval")
        throw std::invalid_argument("--video-pairing must be temporal or retrieval");
    }
    json gui = read_json_optional(work_path / "isat_pipeline_options.json");
    if (!gui.is_object())
      gui = json::object();
    bool gui_managed = false;
    for (const char* key : {"camera", "cameras", "strategy", "refine", "geometry_backend",
                            "final_reregistration", "high_precision_refinement"})
      gui_managed = gui_managed || gui.contains(key);

    resolved.managed = new_options_used || gui_managed;
    if (resolved.managed) {
      struct Layer {
        std::string source;
        json values = json::object();
        json camera = nullptr;
        std::string camera_source;
      };
      std::vector<Layer> layers(4);
      layers[0].source = "cli";
      layers[1].source = "params";
      layers[2].source = "pipeline_config.json";
      layers[3].source = "isat_pipeline_options.json";

      auto refinement_value = [&](const std::string& name) -> std::string {
        for (size_t i = 0; i < refinement_cli.size(); ++i)
          if (name == refinement_cli[i].name)
            return refinement_values[i];
        return {};
      };
      const std::vector<std::pair<std::string, std::string>> cli_values = {
          {"strategy", strategy_name},
          {"refine", refine_mode},
          {"geometry_backend", geometry_backend_option},
          {"final_reregistration", refinement_value("final-reregistration")},
          {"high_precision_refinement", refinement_value("high-precision-refinement")}};
      for (const auto& kv : cli_values) {
        std::string option = kv.first;
        std::replace(option.begin(), option.end(), '_', '-');
        if (cli_options.count(option))
          layers[0].values[kv.first] = kv.second;
      }
      if (cli_options.count("fix-intrinsics") && cli_options.count("allow-refinement"))
        throw std::invalid_argument(
            "--fix-intrinsics and --allow-refinement are mutually exclusive");
      if (cli_options.count("fix-intrinsics"))
        layers[0].values["fix_intrinsics"] = true;
      if (cli_options.count("allow-refinement"))
        layers[0].values["allow_refinement"] = true;

      auto load_camera_layer = [&](Layer& layer, const json& values, const fs::path& base) {
        if (values.contains("camera") && values.contains("cameras"))
          throw std::invalid_argument(layer.source + ": camera and cameras are mutually exclusive");
        if (values.contains("camera")) {
          if (!values["camera"].is_string())
            throw std::invalid_argument(layer.source + ".camera: expected a file path");
          fs::path path(values["camera"].get<std::string>());
          if (path.is_relative())
            path = base / path;
          layer.camera = insight::tools::validate_camera_document(read_json_strict(path));
          layer.camera_source = fs::absolute(path).lexically_normal().string();
        } else if (values.contains("cameras")) {
          layer.camera = insight::tools::validate_camera_document(
              {{"schema_version", 1}, {"cameras", values["cameras"]}});
          layer.camera_source = layer.source;
        }
      };
      if (cli_options.count("camera"))
        load_camera_layer(layers[0], {{"camera", camera_file}}, fs::current_path());

      if (new_job) {
        for (auto it = job.begin(); it != job.end(); ++it) {
          std::string key = it.key();
          std::replace(key.begin(), key.end(), '-', '_');
          layers[1].values[key] = it.value();
        }
        load_camera_layer(layers[1], job, fs::absolute(fs::path(params_path)).parent_path());
      } else if (!params_path.empty()) {
        std::ifstream pf(params_path);
        json legacy_job;
        pf >> legacy_job;
        if (legacy_job.is_object() && legacy_job.contains("fix_intrinsics"))
          layers[1].values["fix_intrinsics"] = legacy_job["fix_intrinsics"];
      }

      if (!saved.empty()) {
        layers[2].values["strategy"] = saved.at("strategy");
        layers[2].values["final_reregistration"] = saved.at("final_reregistration");
        layers[2].values["high_precision_refinement"] = saved.at("high_precision_refinement");
        if (saved.value("strategy", "") == "calibrated")
          layers[2].values["geometry_backend"] = saved.value("requested_geometry_backend", "auto");
        if (saved.contains("intrinsics_override") && saved["intrinsics_override"].is_boolean()) {
          if (saved["intrinsics_override"].get<bool>())
            layers[2].values["fix_intrinsics"] = true;
          else if (saved.value("allow_refinement_override", false))
            layers[2].values["allow_refinement"] = true;
          else
            layers[2].values["fix_intrinsics"] = false;
        }
        if (saved.contains("camera_document") && saved["camera_document"].is_object()) {
          layers[2].camera = insight::tools::validate_camera_document(saved["camera_document"]);
          layers[2].camera_source = saved.value("camera_source", "pipeline_config.json");
        }
      }
      layers[3].values = gui;
      if (gui_managed)
        load_camera_layer(layers[3], gui, work_path);
      // The GUI always writes fix_intrinsics; only true requests fixed intrinsics.
      if (gui.contains("fix_intrinsics") && gui["fix_intrinsics"] == false)
        layers[3].values.erase("fix_intrinsics");

      auto string_value = [&](const Layer& layer, const char* key) {
        if (!layer.values.at(key).is_string())
          throw std::invalid_argument(layer.source + "." + key + ": expected a string");
        return layer.values.at(key).get<std::string>();
      };

      int strategy_layer = -1;
      resolved.sources["strategy"] = "default";
      for (size_t i = 0; i < layers.size(); ++i) {
        const auto& layer = layers[i];
        if (layer.values.contains("strategy")) {
          resolved.strategy = string_value(layer, "strategy");
        } else if (!layer.camera.is_null()) {
          // Equirectangular video keeps the default spherical pipeline. Intrinsics come from
          // the 2:1 frame size, and the calibrated strategy does not support this model.
          resolved.strategy =
              video && single_equirectangular_camera(layer.camera) ? "default" : "calibrated";
        } else {
          continue;
        }
        strategy_layer = static_cast<int>(i);
        resolved.sources["strategy"] = layer.source;
        break;
      }
      if (resolved.strategy == "auto")
        throw std::invalid_argument(
            "--strategy auto is not supported yet; use default or calibrated");
      if (resolved.strategy != "default" && resolved.strategy != "calibrated")
        throw std::invalid_argument("--strategy must be default or calibrated");

      const bool strategy_changed =
          !saved.empty() && saved.value("strategy", "default") != resolved.strategy;
      for (size_t i = 0; i < layers.size(); ++i) {
        const auto& layer = layers[i];
        if (layer.camera.is_null())
          continue;
        if (!resolved.calibrated()) {
          const bool panorama_video_camera =
              video && single_equirectangular_camera(layer.camera);
          if (!panorama_video_camera) {
            if (i < 2)
              throw std::invalid_argument("--camera requires --strategy calibrated");
            continue;
          }
        }
        resolved.camera_document = layer.camera;
        resolved.camera_source = layer.camera_source;
        resolved.sources["camera"] = layer.source;
        break;
      }
      (void)strategy_layer;

      const std::vector<std::string> legacy_camera_options = {"camera-model",
                                                              "from-k",
                                                              "fx",
                                                              "fy",
                                                              "cx",
                                                              "cy",
                                                              "k1",
                                                              "k2",
                                                              "k3",
                                                              "k4",
                                                              "p1",
                                                              "p2",
                                                              "fov-deg",
                                                              "theta-max",
                                                              "image-circle-cx",
                                                              "image-circle-cy",
                                                              "image-circle-radius"};
      if (!resolved.camera_document.is_null()) {
        for (const auto& option : legacy_camera_options)
          if (cmd.used(option))
            throw std::invalid_argument("--camera cannot be combined with --" + option);
      }

      // Restore persisted input and track settings for staged runs.
      if (!saved.empty()) {
        if (!cmd.used("track-mode"))
          track_mode = saved.value("track_mode", track_mode);
        if (!cmd.used("ext"))
          ext = saved.value("extensions", ext);
      } else if (active_steps.count("final_refinement") &&
                 insight::tools::reconstruction_directory(work_path) ==
                     work_path / "incremental_tracks" / "incremental_sfm" &&
                 !cmd.used("track-mode")) {
        track_mode = "incremental";
      }

      resolved.reregistration = "off";
      resolved.high_precision = "off";
      if (resolved.calibrated() || active_steps.count("final_refinement")) {
        resolved.reregistration = "on";
        resolved.high_precision = "on";
      }
      resolved.sources["final_reregistration"] = "strategy default";
      resolved.sources["high_precision_refinement"] = "strategy default";
      bool have_rr = false, have_hp = false;
      for (size_t i = 0; i < layers.size(); ++i) {
        const auto& layer = layers[i];
        if (i == 2 && strategy_changed)
          continue;
        // An explicit standalone postprocessing request enables postprocessing unless the
        // current invocation disables it.
        const bool standalone_default = i >= 2 && active_steps.count("final_refinement") &&
                                        !active_steps.count("incremental_sfm");
        if (layer.values.contains("refine")) {
          if (layer.values.contains("final_reregistration") ||
              layer.values.contains("high_precision_refinement"))
            throw std::invalid_argument(layer.source +
                                        ": refine cannot be combined with individual refinement "
                                        "options at the same priority");
          std::string rr, hp;
          insight::tools::apply_refine_mode(string_value(layer, "refine"), &rr, &hp);
          if (!have_rr) {
            resolved.reregistration = rr;
            have_rr = true;
            resolved.sources["final_reregistration"] = layer.source;
          }
          if (!have_hp) {
            resolved.high_precision = hp;
            have_hp = true;
            resolved.sources["high_precision_refinement"] = layer.source;
          }
        }
        for (const char* key : {"final_reregistration", "high_precision_refinement"}) {
          if (!layer.values.contains(key))
            continue;
          const std::string value = string_value(layer, key);
          const bool is_rr = std::string(key) == "final_reregistration";
          if (is_rr ? (value != "off" && value != "on" && value != "record")
                    : (value != "off" && value != "on"))
            throw std::invalid_argument(layer.source + "." + key + ": invalid value '" + value +
                                        "'");
          bool& have = is_rr ? have_rr : have_hp;
          if (!have) {
            (is_rr ? resolved.reregistration : resolved.high_precision) = value;
            have = true;
            resolved.sources[key] = layer.source;
          }
        }
        if (standalone_default && !resolved.postprocess() && i == 2) {
          resolved.reregistration = "on";
          resolved.high_precision = "on";
          have_rr = have_hp = true;
          resolved.sources["final_reregistration"] = "final_refinement step";
          resolved.sources["high_precision_refinement"] = "final_refinement step";
        }
      }

      std::optional<bool> intrinsics_override;
      bool allow_override = false;
      size_t camera_layer = layers.size();
      if (!resolved.camera_document.is_null()) {
        for (size_t i = 0; i < layers.size(); ++i)
          if (layers[i].source == resolved.sources["camera"])
            camera_layer = i;
      }
      for (size_t i = 0; i < layers.size(); ++i) {
        const auto& layer = layers[i];
        if (i == 2 && strategy_changed)
          continue;
        // A newly supplied camera document defines its own intrinsics mode unless the same
        // or a higher-priority layer explicitly overrides it.
        if (camera_layer < 2 && i > camera_layer)
          break;
        bool has_fix = layer.values.contains("fix_intrinsics");
        bool has_allow = layer.values.contains("allow_refinement");
        if (has_fix && !layer.values["fix_intrinsics"].is_boolean())
          throw std::invalid_argument(layer.source + ".fix_intrinsics: expected a boolean");
        if (has_allow && !layer.values["allow_refinement"].is_boolean())
          throw std::invalid_argument(layer.source + ".allow_refinement: expected a boolean");
        const bool fix = has_fix && layer.values["fix_intrinsics"].get<bool>();
        const bool allow = has_allow && layer.values["allow_refinement"].get<bool>();
        if (fix && allow)
          throw std::invalid_argument(
              layer.source + ": fix_intrinsics and allow_refinement are mutually exclusive");
        if (has_fix || allow) {
          intrinsics_override = fix;
          allow_override = allow;
          resolved.sources["fix_intrinsics"] = layer.source;
          break;
        }
      }

      for (const char* flag : {"hierarchical-uf", "logical-tracks", "pinhole-direct-match"}) {
        bool enabled = cmd.used(flag);
        if (!enabled && !saved.empty() && !strategy_changed && saved.contains("advanced_tracks"))
          enabled = saved["advanced_tracks"].value(flag, false);
        advanced_tracks[flag] = enabled;
      }

      std::vector<insight::camera::Intrinsics> cameras;
      json image_manifest = json::array();
      std::map<std::string, json> canonical_images;
      const fs::path project_file = work_path / "images_all.json";
      // The GUI continues CLI-created work directories through --existing-task.
      const std::string saved_input = saved.value("input", "");
      const bool continue_saved_input =
          existing_task_mode && !saved_input.empty() && fs::exists(project_file);
      if (!existing_task_mode) {
        const auto groups = insight::tools::scan_pipeline_images(input_path, ext);
        if (video) {
          const bool have_camera = !resolved.camera_document.is_null() &&
                                   resolved.camera_document.contains("cameras") &&
                                   resolved.camera_document.at("cameras").is_array() &&
                                   resolved.camera_document.at("cameras").size() == 1;
          const std::string video_model =
              have_camera ? resolved.camera_document.at("cameras")[0].value("camera_model", "")
                          : "";
          const bool panorama_video = video_model == "equirectangular";
          if (groups.size() != 1 || !have_camera ||
              (video_model != "brown" && video_model != "opencv_fisheye" && !panorama_video))
            throw std::invalid_argument(
                "--video requires a flat directory and one brown, opencv_fisheye, or "
                "equirectangular camera (--camera)");
          if (panorama_video && resolved.calibrated())
            throw std::invalid_argument(
                "--video equirectangular cameras use the default spherical pipeline; "
                "--strategy calibrated does not support this model");
          if (panorama_video && resolved.postprocess())
            throw std::invalid_argument(
                "final refinement does not support equirectangular cameras; use --refine off");
          video_frames = insight::tools::video_sequence(groups.front(), video_stride,
                                                        video_manifest);
          if (!active_steps.count("create")) {
            insight::tools::check_video_project(video_frames, read_json_strict(project_file));
            if (read_json_strict(work_path / "video/frames.json") != video_frames)
              throw std::invalid_argument("video sequence changed, rerun from --steps create");
          }
        }
        for (const auto& g : groups)
          for (const auto& image : g.images) {
            const auto size = fs::file_size(image);
            image_manifest.push_back(
                {{"path", image.lexically_relative(input_path).generic_string()}, {"bytes", size}});
            canonical_images[fs::absolute(image).lexically_normal().generic_string()] = size;
          }
      }

      if (video)
        image_manifest.push_back({{"sequence_sha256", insight::tools::json_sha256(video_frames)}});

      // Only create rescans the input directory. Check this before applying cameras to the
      // old project, which may refer to images that have since been removed.
      if (!saved.empty() && !existing_task_mode && !active_steps.count("create") &&
          fs::exists(project_file)) {
        bool images_changed;
        if (saved.value("existing_task", false) && saved.contains("absolute_images_sha256")) {
          images_changed = saved["absolute_images_sha256"] !=
                           json(insight::tools::json_sha256(json(canonical_images)));
        } else {
          images_changed =
              saved.value("images_sha256", "") != insight::tools::json_sha256(image_manifest) ||
              saved.value("input", "") != input_path.lexically_normal().string();
        }
        if (images_changed) {
          throw std::invalid_argument(
              "configuration changed (input images); the input images differ from the saved "
              "project. Rerun from --steps create"
              " (include create in --steps, for example create,extract,match,tracks,seed_eval,"
              "incremental_sfm). Existing outputs were not removed.");
        }
      }

      resolved.original_camera_document = resolved.camera_document;
      if (!resolved.camera_document.is_null()) {
        if (allow_override)
          for (auto& c : resolved.camera_document["cameras"])
            if (c.contains("intrinsics_mode"))
              c["intrinsics_mode"] = "refine";
        for (const auto& c : resolved.camera_document["cameras"])
          cameras.push_back(insight::tools::camera_from_public_json(c));
        if (!existing_task_mode)
          insight::tools::validate_camera_for_input(resolved.camera_document, input_path, ext);
        if (!active_steps.count("create")) {
          if (!fs::exists(project_file))
            throw std::invalid_argument("existing project is missing: " + project_file.string());
          const json project = read_json_strict(project_file);
          const json updated = insight::tools::apply_camera_to_project(
              project, resolved.camera_document,
              existing_task_mode ? (continue_saved_input ? fs::path(saved_input) : fs::path())
                                 : input_path,
              ext);
          if (updated != project)
            pending_project = updated;
        }
      } else if (!active_steps.count("create") && fs::exists(project_file)) {
        insight::tools::ProjectData project;
        if (!insight::tools::load_project_data(project_file.string(), &project))
          throw std::invalid_argument("cannot load project: " + project_file.string());
        cameras = project.cameras;
        resolved.camera_source = project_file.string();
        if (saved.contains("camera_source") && !strategy_changed)
          resolved.camera_source = saved.value("camera_source", resolved.camera_source);
      } else if (resolved.calibrated()) {
        throw std::invalid_argument(
            "--strategy calibrated requires --camera cameras.json or an existing task with "
            "known intrinsics; see `isat camera-schema`");
      } else {
        resolved.camera_source = active_steps.count("create") ? "pipeline" : "project";
      }

      if (existing_task_mode && fs::exists(project_file)) {
        const json project = read_json_strict(project_file);
        for (const auto& image : project.value("images", json::array())) {
          const fs::path path(image.value("path", ""));
          json entry = {{"path", path.generic_string()}};
          std::error_code ec;
          const auto size = fs::file_size(path, ec);
          if (!ec) {
            entry["bytes"] = size;
            canonical_images[fs::absolute(path).lexically_normal().generic_string()] = size;
          } else {
            canonical_images[fs::absolute(path).lexically_normal().generic_string()] = nullptr;
          }
          image_manifest.push_back(std::move(entry));
        }
      }

      if (!cameras.empty())
        insight::tools::check_strategy_cameras(resolved.strategy, cameras, resolved.postprocess());
      else if (camera_model == "equirectangular" && resolved.postprocess())
        throw std::invalid_argument(
            "final refinement does not support equirectangular cameras; use --refine off");

      for (const auto& c : cameras) {
        const bool trusted = c.source == insight::camera::IntrinsicsSource::kUser ||
                             c.source == insight::camera::IntrinsicsSource::kImported;
        if (!c.is_equirectangular() && (!trusted || c.allow_refinement))
          resolved.any_refinement = true;
      }
      if (resolved.calibrated()) {
        if (allow_override && resolved.camera_document.is_null()) {
          // Existing task: enable refinement for each calibrated camera.
          json project =
              pending_project.is_null() ? read_json_strict(project_file) : pending_project;
          for (auto& c : project["cameras"])
            c["allow_refinement"] = true;
          pending_project = project;
          resolved.any_refinement = true;
        }
        if (intrinsics_override.value_or(false) && resolved.any_refinement)
          throw std::invalid_argument(
              "--fix-intrinsics conflicts with camera intrinsics_mode=refine");
        resolved.fix_intrinsics = !resolved.any_refinement;
        if (focal_from_geo == "always")
          throw std::invalid_argument(
              "--strategy calibrated conflicts with --focal-from-geo always");
        if (track_mode != "prebuilt")
          throw std::invalid_argument("--strategy calibrated requires --track-mode prebuilt");
        for (const char* flag : {"bearing-cuda", "calibrated-pinhole", "pinhole-direct-match"})
          if (cmd.used(flag))
            throw std::invalid_argument(std::string("--strategy calibrated cannot be combined "
                                                    "with --") +
                                        flag + "; use --geometry-backend to select geometry");
      } else {
        resolved.fix_intrinsics = intrinsics_override.value_or(false);
      }
      fix_intrinsics = resolved.fix_intrinsics;
      if (!resolved.sources.count("fix_intrinsics"))
        resolved.sources["fix_intrinsics"] = "strategy default";

      if (track_mode == "incremental" && resolved.postprocess())
        throw std::invalid_argument("final refinement requires --track-mode prebuilt");

      resolved.requested_geometry_backend = "auto";
      resolved.sources["geometry_backend"] = "strategy default";
      bool backend_found = false;
      for (size_t i = 0; i < layers.size(); ++i) {
        if (i == 2 && strategy_changed)
          continue;
        if (layers[i].values.contains("geometry_backend")) {
          resolved.requested_geometry_backend = string_value(layers[i], "geometry_backend");
          resolved.sources["geometry_backend"] = layers[i].source;
          backend_found = true;
          break;
        }
      }
      const std::string requested = resolved.requested_geometry_backend;
      if (requested != "auto" && requested != "bearing-cuda" && requested != "cpu" &&
          requested != "legacy-cuda")
        throw std::invalid_argument(
            "--geometry-backend must be auto, bearing-cuda, cpu, or legacy-cuda");

      if (resolved.calibrated()) {
        std::string choice = requested;
        if (cmd.used("geo-backend")) {
          const std::string mapped = geo_backend == "poselib" ? "cpu" : "auto";
          if (geo_backend == "gpu")
            throw std::invalid_argument(
                "--geo-backend gpu is not supported by --strategy calibrated; use "
                "--geometry-backend auto|bearing-cuda|cpu|legacy-cuda");
          if (geo_backend == "poselib") {
            if (backend_found && requested != "auto" && requested != mapped &&
                resolved.sources["geometry_backend"] != "pipeline_config.json")
              throw std::invalid_argument("--geo-backend conflicts with --geometry-backend");
            choice = mapped;
            resolved.requested_geometry_backend = mapped;
            resolved.sources["geometry_backend"] =
                cli_options.count("geo-backend") ? "cli" : "params";
          }
        }
        bool has_fisheye = false;
        for (const auto& c : cameras)
          has_fisheye = has_fisheye || c.is_fisheye();
        if (choice == "legacy-cuda" && has_fisheye)
          throw std::invalid_argument(
              "--geometry-backend legacy-cuda supports only Brown cameras; use bearing-cuda "
              "or cpu");

        std::string reason;
        const bool reuse_saved = choice == "auto" && !saved.empty() && !strategy_changed &&
                                 saved.value("requested_geometry_backend", "") == "auto" &&
                                 !active_steps.count("match");
        if (reuse_saved) {
          resolved.geometry_backend = saved.value("geometry_backend", "cpu");
          resolved.backend_reason = saved.value("geometry_backend_reason", "");
        } else if (choice == "cpu") {
          resolved.geometry_backend = "cpu";
          resolved.backend_reason = "CPU calibrated geometry requested";
        } else {
          bool available = sibling_tool_exists("isat_geo_cuda");
          if (!available)
            reason = "isat_geo_cuda is not installed beside isat_sfm";
          else
            available = insight::tools::cuda_runtime_available(&reason);
          if (available) {
            resolved.geometry_backend = choice == "auto" ? "bearing-cuda" : choice;
            resolved.backend_reason =
                choice == "auto" ? "CUDA is available" : "CUDA backend requested";
          } else if (choice == "auto") {
            resolved.geometry_backend = "cpu";
            resolved.backend_reason = reason + "; using CPU calibrated geometry";
            pipeline_warnings.push_back(resolved.backend_reason);
          } else {
            throw std::invalid_argument("--geometry-backend " + choice +
                                        " is unavailable: " + reason);
          }
        }
      } else {
        if (backend_found)
          throw std::invalid_argument(
              "--geometry-backend requires --strategy calibrated; the default strategy uses "
              "--geo-backend");
        resolved.geometry_backend = "default";
        resolved.backend_reason = "default pipeline routing";
      }

      if (!clean_from.empty() && clean_from != "features" && clean_from != "matching" &&
          clean_from != "sfm")
        throw std::invalid_argument("--clean-from must be features, matching, or sfm");

      const fs::path out_dir = track_mode == "incremental"
                                   ? work_path / "incremental_tracks" / "incremental_sfm"
                                   : work_path / "incremental_sfm";
      pipeline_config = resolved.describe();
      pipeline_config["schema_version"] = 1;
      pipeline_config["input"] = existing_task_mode ? "" : input_path.lexically_normal().string();
      pipeline_config["existing_task"] = existing_task_mode;
      pipeline_config["track_mode"] = track_mode;
      pipeline_config["extensions"] = ext;
      pipeline_config["camera_document"] = resolved.original_camera_document;
      if (!resolved.camera_document.is_null())
        pipeline_config["effective_camera_document"] = resolved.camera_document;
      pipeline_config["camera_sha256"] =
          resolved.camera_document.is_null()
              ? json(nullptr)
              : json(insight::tools::json_sha256(resolved.camera_document));
      pipeline_config["images_sha256"] = insight::tools::json_sha256(image_manifest);
      pipeline_config["absolute_images_sha256"] =
          insight::tools::json_sha256(json(canonical_images));
      pipeline_config["image_count"] =
          video ? video_frames.at("keyframes") : json(image_manifest.size());
      if (video)
        pipeline_config["video"] = {{"stride", video_stride},
                                    {"pairing", video_pairing},
                                    {"manifest", video_manifest},
                                    {"frames_sha256", insight::tools::json_sha256(video_frames)}};
      pipeline_config["intrinsics_override"] =
          intrinsics_override ? json(*intrinsics_override) : json(nullptr);
      pipeline_config["allow_refinement_override"] = allow_override;
      pipeline_config["advanced_tracks"] = advanced_tracks;

      int required = -1;
      std::string changed;
      auto change = [&](int level, const std::string& what) {
        if (required < 0 || level < required)
          required = level;
        changed += (changed.empty() ? "" : ", ") + what;
      };
      bool input_images_changed = false;
      bool postprocessing_changed = false;
      const auto previous_stale = insight::tools::stale_pipeline_steps(work_path);

      if (!active_steps.count("create") && fs::exists(project_file)) {
        const json fingerprints =
            insight::tools::project_camera_fingerprints(project_file, pending_project);
        for (auto it = fingerprints.begin(); it != fingerprints.end(); ++it)
          pipeline_config[it.key()] = it.value();
      } else if (active_steps.count("create")) {
        // Replaced after create exports the new project.
        for (const char* key : {"project_cameras_sha256", "project_camera_optimization_sha256"})
          if (saved.contains(key))
            pipeline_config[key] = saved[key];
      }
      const bool has_features = fs::exists(work_path / "feat");
      const bool has_geometry = fs::exists(work_path / "geo");
      const bool has_tracks =
          fs::exists(work_path / "tracks") || fs::exists(work_path / "incremental_tracks");
      const bool has_reconstruction =
          fs::exists(out_dir / "poses.json") ||
          fs::exists(out_dir / "final_refinement" / "checkpoint" / "checkpoint.json");

      if (!saved.empty()) {
        const bool camera_document_changed =
            saved.value("camera_sha256", json(nullptr)) != pipeline_config["camera_sha256"];
        if (camera_document_changed)
          change(0, "camera");
        if (!camera_document_changed && saved.contains("project_cameras_sha256") &&
            pipeline_config.contains("project_cameras_sha256") &&
            saved["project_cameras_sha256"] != pipeline_config["project_cameras_sha256"])
          change(0, "project cameras");
        if (!camera_document_changed && saved.contains("project_camera_optimization_sha256") &&
            pipeline_config.contains("project_camera_optimization_sha256") &&
            saved["project_camera_optimization_sha256"] !=
                pipeline_config["project_camera_optimization_sha256"])
          change(3, "camera refinement settings");
        const bool switched_input_mode = saved.value("existing_task", false) != existing_task_mode;
        const bool same_saved_input =
            continue_saved_input || (!existing_task_mode && saved.value("existing_task", false));
        if (switched_input_mode && same_saved_input && saved.contains("absolute_images_sha256")) {
          if (saved["absolute_images_sha256"] != pipeline_config["absolute_images_sha256"]) {
            input_images_changed = true;
            change(0, "input images");
          } else if (continue_saved_input) {
            // Preserve the original input representation for later CLI resumes.
            for (const char* key : {"input", "existing_task", "images_sha256"})
              pipeline_config[key] = saved.at(key);
          }
        } else if (saved.value("images_sha256", "") !=
                       pipeline_config["images_sha256"].get<std::string>() ||
                   saved.value("input", "") != pipeline_config["input"].get<std::string>()) {
          input_images_changed = true;
          change(0, "input images");
        }
        if (video && saved.contains("video") && saved.at("video").at("pairing") != video_pairing)
          change(video_pairing == "retrieval" ? 0 : 1, "video pairing");
        if (strategy_changed)
          change(1, "strategy");
        if (saved.value("geometry_backend", "") != resolved.geometry_backend)
          change(1, "geometry backend");
        if (saved.value("track_mode", "prebuilt") != track_mode ||
            saved.value("advanced_tracks", json::object()) != pipeline_config["advanced_tracks"])
          change(2, "track options");
        if (saved.value("fix_intrinsics", false) != resolved.fix_intrinsics)
          change(3, "intrinsics optimization");
        if (saved.value("final_reregistration", "off") != resolved.reregistration ||
            saved.value("high_precision_refinement", "off") != resolved.high_precision) {
          postprocessing_changed = true;
          change(4, "postprocessing");
        }
      } else {
        // First managed run in a directory previously used by the original pipeline.
        if (!resolved.camera_document.is_null() && !pending_project.is_null() &&
            !active_steps.count("create"))
          change(0, "camera");
        if (resolved.calibrated() && !active_steps.count("create"))
          change(1, "strategy");
        if (resolved.postprocess() && has_reconstruction &&
            !active_steps.count("incremental_sfm")) {
          postprocessing_changed = true;
          change(4, "postprocessing");
        }
      }

      const bool must_recreate_project =
          input_images_changed && !existing_task_mode && fs::exists(project_file);
      if (must_recreate_project && !active_steps.count("create")) {
        throw std::invalid_argument(
            "configuration changed (" + changed +
            "); the input images differ from the saved project. Rerun from --steps create"
            " (include create in --steps, for example create,extract,match,tracks,seed_eval,"
            "incremental_sfm). Existing outputs were not removed.");
      }

      // Ignore changes whose affected artifacts have not been produced.
      if (required == 0 && !has_features && !has_geometry && !has_tracks && !has_reconstruction &&
          !must_recreate_project)
        required = -1;
      else if (required == 1 && !has_geometry && !has_tracks && !has_reconstruction)
        required = -1;
      else if (required == 2 && !has_tracks && !has_reconstruction)
        required = -1;
      else if (required >= 3 && !has_reconstruction)
        required = -1;

      const std::string cleaning = rebuild ? "features" : clean_from;
      const int clean_level = cleaning == "features"   ? 0
                              : cleaning == "matching" ? 1
                              : cleaning == "sfm"      ? 2
                                                       : -1;
      if (postprocessing_changed && has_reconstruction &&
          !insight::tools::reconstruction_is_stale(previous_stale) &&
          !active_steps.count("incremental_sfm") && !active_steps.count("final_refinement") &&
          clean_level < 0) {
        // Recreating or rerunning an earlier stage invalidates the reconstruction. The new
        // postprocessing settings then apply when the reconstruction is regenerated.
        const bool upstream_rerun = active_steps.count("create") || active_steps.count("extract") ||
                                    active_steps.count("match") || active_steps.count("tracks");
        if (!upstream_rerun) {
          throw std::invalid_argument(
              "configuration changed (" + changed +
              "); postprocessing changes require --steps incremental_sfm" +
              (resolved.postprocess() ? " or --steps final_refinement" : "") +
              ". Existing outputs were not removed.");
        }
      }

      if (required >= 0) {
        const char* stage_names[] = {"extract", "match", "tracks", "incremental_sfm",
                                     "final_refinement"};
        bool reruns = active_steps.count("create") || active_steps.count(stage_names[required]);
        for (int earlier = 1; earlier < required && earlier < 4; ++earlier)
          reruns = reruns || active_steps.count(stage_names[earlier]);
        if (required == 4 && active_steps.count("incremental_sfm"))
          reruns = true;
        const bool cleaned = clean_level >= 0 && clean_level <= required;
        if (!reruns && !cleaned) {
          std::string start = stage_names[required];
          if (required == 0 && !existing_task_mode)
            start = "create";
          throw std::invalid_argument(
              "configuration changed (" + changed + "); rerun from --steps " + start +
              (required < 4 ? " or use --rebuild" : "") + ". Existing outputs were not removed.");
        }
        if (required <= 3)
          invalidate_from = required;
        else
          clear_postprocessing = required == 4 && !active_steps.count("final_refinement");
      }

      if (active_steps.count("final_refinement") && active_steps.count("incremental_sfm"))
        throw std::invalid_argument(
            "final_refinement is a standalone step; incremental_sfm already runs the configured "
            "postprocessing");
      if (active_steps.count("final_refinement")) {
        if (rebuild || !clean_from.empty())
          throw std::invalid_argument(
              "standalone final_refinement cannot be combined with --rebuild or --clean-from");
        if (!has_reconstruction)
          throw std::invalid_argument("final_refinement requires an existing reconstruction in " +
                                      out_dir.string());
      }
      {
        auto simulated = insight::tools::stale_pipeline_steps(work_path);
        if (existing_task_mode)
          simulated.erase("create");
        PipelineStageState existing;
        existing.work = work_path;
        const fs::path mode_dir =
            track_mode == "incremental" ? work_path / "incremental_tracks" : work_path;
        existing.output = mode_dir / "incremental_sfm";
        existing.tracks = mode_dir / "tracks" / "tracks.isat_tracks";
        existing.seed_eval = mode_dir / "seed_eval_all";
        for (const auto& step : ALL_STEPS) {
          if (!active_steps.count(step))
            continue;
          for (const auto& dep : stage_dependencies(step)) {
            if (simulated.count(dep)) {
              std::string first = dep;
              for (const auto& s : ALL_STEPS) {
                if (simulated.count(s) && s != "seed_eval" && s != "undistort") {
                  first = s;
                  break;
                }
              }
              throw std::invalid_argument(
                  "cannot run " + step + ": " + dep + " is stale; rerun from --steps " + first +
                  " and include all dependent stages. Existing outputs were not removed.");
            }
          }
          simulated.erase(step);
          if (step == "incremental_sfm")
            simulated.erase("final_refinement");
          // A later stage in the same run must not reuse outputs invalidated by this stage.
          if (step != "seed_eval") {
            bool downstream = false;
            for (const auto& s : ALL_STEPS) {
              if (s == step) {
                downstream = true;
              } else if (downstream && stage_has_output(s, existing)) {
                simulated.insert(s);
              }
            }
          }
        }
      }
      LOG(INFO) << "Pipeline strategy: " << resolved.strategy
                << "  geometry: " << resolved.geometry_backend
                << "  final re-registration: " << resolved.reregistration
                << "  high-precision refinement: " << resolved.high_precision;
    }
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << "\n";
    printEvent({{"type", "pipeline.end"},
                {"ok", false},
                {"error", e.what()},
                {"code", "invalid_configuration"},
                {"data", json::object()}});
    return 2;
  }

  if (cmd.used("dry-run") || params_dry_run) {
    json steps = json::array();
    for (const auto& s : ALL_STEPS) {
      if (active_steps.count(s))
        steps.push_back(s);
    }
    json dry_data = {
        {"work_dir", work_path.string()},
        {"input", input_dir},
        {"existing_task", existing_task_mode},
        {"steps", steps},
        {"fix_intrinsics", fix_intrinsics},
        {"rebuild", cmd.used("rebuild") || params_rebuild},
        {"clean_from", clean_from},
        {"artifacts",
         {{"project", (work_path / "project.iat").string()},
          {"images_all", (work_path / "images_all.json").string()},
          {"model", (work_path / "incremental_sfm" / "colmap" / "sparse" / "0").string()},
          {"timing", (work_path / "sfm_timing.json").string()}}}};
    if (resolved.managed) {
      dry_data["pipeline"] = pipeline_config;
      dry_data["warnings"] = pipeline_warnings;
      dry_data["artifacts"]["result"] = (work_path / "result.json").string();
      const fs::path model_dir = track_mode == "incremental"
                                     ? work_path / "incremental_tracks" / "incremental_sfm"
                                     : work_path / "incremental_sfm";
      dry_data["artifacts"]["model"] = (model_dir / "colmap" / "sparse" / "0").string();
    }
    printEvent({{"type", "pipeline.dry_run"}, {"ok", true}, {"data", dry_data}});
    return 0;
  }

  auto remove_path = [&](const fs::path& target) {
    std::error_code ec;
    fs::remove_all(target, ec);
  };
  auto clean_stage = [&](const std::string& stage) {
    if (stage == "features") {
      remove_path(work_path / "feat");
      remove_path(work_path / "feat_retrieval");
    } else if (stage == "matching") {
      remove_path(work_path / "match");
      remove_path(work_path / "geo");
      remove_path(work_path / "retrieval_match_work");
      remove_path(work_path / "camera_estimate_meta.json");
    } else if (stage == "sfm") {
      remove_path(work_path / "incremental_sfm");
      remove_path(work_path / "seed_eval_all");
      remove_path(work_path / "tracks");
      remove_path(work_path / "incremental_tracks");
    }
  };
  std::string clean_stage_from = clean_from;
  if (cmd.used("rebuild") || params_rebuild)
    clean_stage_from = "features";
  if (!clean_stage_from.empty()) {
    if (clean_stage_from != "features" && clean_stage_from != "matching" &&
        clean_stage_from != "sfm") {
      std::cerr << "Error: --clean-from must be features, matching, or sfm\n";
      return 2;
    }
    const std::vector<std::string> order = {"features", "matching", "sfm"};
    bool start = false;
    for (const auto& stage : order) {
      if (stage == clean_stage_from)
        start = true;
      if (start)
        clean_stage(stage);
    }
    if (clean_stage_from == "features" && !(resolved.managed && !active_steps.count("create")))
      remove_path(work_path / "images_all.json");
    remove_path(work_path / "result.json");
    LOG(INFO) << "Cleaned pipeline artifacts from " << clean_stage_from;
  }

  if (resolved.managed) {
    const fs::path mode_dir =
        track_mode == "incremental" ? work_path / "incremental_tracks" : work_path;
    if (invalidate_from >= 0) {
      if (invalidate_from == 0) {
        clean_stage("features");
        clean_stage("matching");
      } else if (invalidate_from == 1) {
        clean_stage("matching");
      }
      if (invalidate_from <= 2) {
        clean_stage("sfm");
      } else {
        remove_path(mode_dir / "incremental_sfm");
      }
      remove_path(work_path / "result.json");
    }
    if (clear_postprocessing)
      remove_path(work_path / "result.json");
    try {
      if (video && active_steps.count("create")) {
        fs::create_directories(work_path / "video");
        insight::tools::write_json_atomic(work_path / "video/frames.json", video_frames);
      }
      if (!pending_project.is_null())
        insight::tools::write_json_atomic(work_path / "images_all.json", pending_project);
      insight::tools::write_json_atomic(work_path / "pipeline_config.json", pipeline_config);
    } catch (const std::exception& e) {
      LOG(ERROR) << e.what();
      return 1;
    }
  }

  // ── Derived paths ────────────────────────────────────────────────────────
  // Layout (scheme B): root keeps project entry files; pairs live under match/;
  // tracks under tracks/; Bundler export under incremental_sfm/bundler/.
  fs::path project_path = work_path / "project.iat";
  fs::path images_all = work_path / "images_all.json";
  fs::path feat_dir = work_path / "feat";
  fs::path feat_ret_dir = work_path / "feat_retrieval";
  fs::path match_dir_path = work_path / "match";
  fs::path pairs_retrieve = match_dir_path / "pairs_retrieve.json";
  fs::path pairs_matched = match_dir_path / "pairs_matched.json";
  fs::path geo_dir = work_path / "geo";
  fs::path pairs_json = geo_dir / "pairs.json";
  fs::path tracks_dir = work_path / "tracks";
  fs::path tracks_path = tracks_dir / "tracks.isat_tracks";
  fs::path seed_eval_out = work_path / "seed_eval_all";
  fs::path sfm_out = work_path / "incremental_sfm";
  if (track_mode == "incremental") {
    const fs::path mode_dir = work_path / "incremental_tracks";
    tracks_dir = mode_dir / "tracks";
    tracks_path = tracks_dir / "tracks.isat_tracks";
    seed_eval_out = mode_dir / "seed_eval_all";
    sfm_out = mode_dir / "incremental_sfm";
  }
  const std::vector<std::pair<std::string, std::string>> track_mode_options = {
      {"track-mode", track_mode},
      {"initial-pair", initial_pair},
      {"initial-poses", initial_poses},
      {"track-mode-config", track_mode_config},
      {"weak-image-recovery", weak_image_recovery},
      {"random-seed", std::to_string(random_seed)}};
  const auto append_track_mode_options = [&](std::vector<std::string>* command,
                                             bool include_final_refinement) {
    for (const auto& option : track_mode_options) {
      if (cmd.used(option.first))
        command->insert(command->end(), {"--" + option.first, option.second});
      else if (resolved.managed && option.first == "track-mode" && track_mode == "incremental")
        command->insert(command->end(), {"--track-mode", track_mode});
    }
    if (resolved.managed) {
      const auto args = resolved.reconstruction_arguments(!include_final_refinement);
      command->insert(command->end(), args.begin(), args.end());
      if (!resolved.calibrated() && advanced_tracks["pinhole-direct-match"])
        command->push_back("--pinhole-direct-match");
      if (include_final_refinement && !resolved.calibrated() && resolved.postprocess() &&
          !fix_intrinsics && !advanced_tracks["pinhole-direct-match"])
        command->insert(command->end(), {"--final-refinement-auto-intrinsics", "on"});
    } else {
      command->push_back("--logical-tracks");
    }
    if (!include_final_refinement)
      return;
    for (size_t i = 0; i < refinement_cli.size(); ++i) {
      const std::string name = refinement_cli[i].name;
      if (resolved.managed &&
          (name == "final-reregistration" || name == "high-precision-refinement"))
        continue;
      if (cmd.used(name))
        command->insert(command->end(), {"--" + name, refinement_values[i]});
    }
    if (!resolved.managed && !fix_intrinsics) {
      bool legacy_postprocess = false;
      for (size_t i = 0; i < refinement_cli.size(); ++i) {
        const std::string name = refinement_cli[i].name;
        if ((name == "final-reregistration" || name == "high-precision-refinement") &&
            cmd.used(name) && refinement_values[i] != "off")
          legacy_postprocess = true;
      }
      if (legacy_postprocess)
        command->insert(command->end(), {"--final-refinement-auto-intrinsics", "on"});
    }
  };

  // ── Run log directory (console / detail / events) ───────────────────────
  if (!cmd.used("no-log-file")) {
    if (setup_run_logs(work_path)) {
      LOG(INFO) << "Pipeline log dir: " << g_run_dir.string();
    }
  }

  // Sensor DB: look next to binary
  std::string sensor_db;
  {
    fs::path candidate = fs::path(g_bin_dir) / "data" / "config" / "camera_sensor_database.txt";
    if (fs::exists(candidate))
      sensor_db = candidate.string();
  }

  g_active_step_order.clear();
  for (const auto& s : ALL_STEPS) {
    if (active_steps.count(s))
      g_active_step_order.push_back(s);
  }
  g_step_count = static_cast<int>(g_active_step_order.size());
  g_pipeline_t0 = std::chrono::steady_clock::now();
  write_meta_json({{"started_at", g_run_id}, {"work_dir", work_path.string()}});
  emit_event({{"type", "pipeline.start"},
              {"ok", true},
              {"data",
               {{"run_id", g_run_id},
                {"steps", g_active_step_order},
                {"log_dir", g_run_dir.empty() ? "" : g_run_dir.string()}}}});

  g_result.active = true;
  g_result.work = work_path;
  g_result.output = sfm_out;
  g_result.warnings = pipeline_warnings;
  if (resolved.managed) {
    g_result.config = pipeline_config;
  } else {
    std::string legacy_backend = "default";
    if (cmd.used("bearing-cuda"))
      legacy_backend = "bearing-cuda";
    else if (cmd.used("calibrated-pinhole"))
      legacy_backend = "calibrated-pinhole";
    g_result.config = {{"strategy", "default"},
                       {"geometry_backend", legacy_backend},
                       {"fix_intrinsics", fix_intrinsics}};
  }
  PipelineResultGuard result_guard;
  if (resolved.managed) {
    try {
      g_stages.work = work_path;
      g_stages.output = sfm_out;
      g_stages.tracks = tracks_path;
      g_stages.seed_eval = seed_eval_out;
      g_stages.stale = insight::tools::stale_pipeline_steps(work_path);
      if (existing_task_mode && g_stages.stale.erase("create"))
        insight::tools::write_stale_pipeline_steps(work_path, g_stages.stale);
      g_stages.enabled = true;
    } catch (const std::exception& e) {
      LOG(ERROR) << e.what();
      return 1;
    }
  }
  try {
    insight::tools::write_json_atomic(work_path / "result.json",
                                      {{"schema_version", 1},
                                       {"run_id", g_run_id},
                                       {"status", "running"},
                                       {"strategy", g_result.config.value("strategy", "default")},
                                       {"steps", g_active_step_order}});
  } catch (const std::exception& e) {
    LOG(ERROR) << e.what();
    return 1;
  }

  auto fail_pipeline = [&](const std::string& error) {
    write_pipeline_result("failed", error, "run_failed");
    emit_event({{"type", "pipeline.end"},
                {"ok", false},
                {"error", error},
                {"code", "run_failed"},
                {"data", {{"run_id", g_run_id}}}});
    return 1;
  };

  auto record_project_cameras = [&]() -> bool {
    if (!resolved.managed)
      return true;
    try {
      const json fingerprints =
          insight::tools::project_camera_fingerprints(images_all, json(nullptr));
      for (auto it = fingerprints.begin(); it != fingerprints.end(); ++it) {
        pipeline_config[it.key()] = it.value();
        g_result.config[it.key()] = it.value();
      }
      insight::tools::write_json_atomic(work_path / "pipeline_config.json", pipeline_config);
      return true;
    } catch (const std::exception& e) {
      LOG(ERROR) << "Cannot save project camera fingerprint: " << e.what();
      return false;
    }
  };

  auto pipeline_start = g_pipeline_t0;
  int step_num = 0;

  bool has_fisheye_camera = false;
  bool has_brown_camera = false;
  bool has_spherical_camera = camera_model == "equirectangular";
  auto inspect_project_cameras = [&]() -> int {
    if (!fs::exists(images_all)) {
      LOG(ERROR) << "images_all.json is required before camera-model routing: " << images_all;
      return 1;
    }
    insight::tools::ProjectData project;
    if (!insight::tools::load_project_data(images_all.string(), &project)) {
      LOG(ERROR) << "Failed to load cameras from " << images_all;
      return 1;
    }
    bool found_fisheye = false;
    bool found_equirect = false;
    bool found_brown = false;
    std::string reason;
    if (!insight::sfm::check_default_sfm_camera_contract(project.cameras, &found_fisheye,
                                                         &found_equirect, &reason, &found_brown)) {
      LOG(ERROR) << "Default SfM camera contract failed: " << reason;
      return 1;
    }
    if (resolved.managed) {
      try {
        std::vector<insight::camera::Intrinsics> used_cameras;
        std::set<int> seen;
        for (int c : project.image_to_camera_index)
          if (c >= 0 && c < project.num_cameras() && seen.insert(c).second)
            used_cameras.push_back(project.cameras[static_cast<size_t>(c)]);
        insight::tools::check_strategy_cameras(resolved.strategy, used_cameras,
                                               resolved.postprocess());
      } catch (const std::exception& e) {
        LOG(ERROR) << e.what();
        return 1;
      }
    }
    if (cmd.used("bearing-cuda") && cmd.used("calibrated-pinhole")) {
      LOG(ERROR) << "--bearing-cuda and --calibrated-pinhole are mutually exclusive";
      return 1;
    }
    if (cmd.used("calibrated-pinhole") || cmd.used("bearing-cuda")) {
      std::vector<insight::camera::Intrinsics> cameras;
      for (int i = 0; i < project.num_images(); ++i) {
        const int c = project.image_to_camera_index[static_cast<size_t>(i)];
        cameras.push_back(c >= 0 && c < project.num_cameras()
                              ? project.cameras[static_cast<size_t>(c)]
                              : insight::camera::Intrinsics{});
      }
      const bool bearing = cmd.used("bearing-cuda");
      const bool ready = bearing ? insight::sfm::bearing_cameras_ready(cameras, &reason)
                                 : insight::sfm::calibrated_pinhole_cameras_ready(cameras, &reason);
      if (!ready) {
        LOG(ERROR) << reason;
        return 1;
      }
      for (const auto& camera : cameras) {
        if (camera.source != insight::camera::IntrinsicsSource::kUser &&
            camera.source != insight::camera::IntrinsicsSource::kImported) {
          LOG(ERROR) << (bearing ? "--bearing-cuda" : "--calibrated-pinhole")
                     << " requires user or imported camera intrinsics";
          return 1;
        }
      }
    }
    has_fisheye_camera = found_fisheye;
    has_brown_camera = found_brown;
    has_spherical_camera = found_equirect;
    if (cmd.used("bearing-cuda")) {
      if (geo_backend != "cuda") {
        LOG(ERROR) << "--bearing-cuda requires --geo-backend cuda";
        return 1;
      }
      if (!sibling_tool_exists("isat_geo_cuda")) {
        LOG(ERROR) << "--bearing-cuda requires isat_geo_cuda";
        return 1;
      }
    }
    if (cmd.used("bearing-cuda")) {
      LOG(INFO) << "Calibrated project uses CUDA bearing-vector geometry, skip focal_from_geo";
    } else if (found_fisheye && !found_brown) {
      LOG(INFO) << "All-fisheye project with user initials: CPU model geometry, "
                   "skip focal_from_geo, Ceres BA";
    } else if (found_fisheye && found_brown) {
      LOG(INFO) << "Brown+fisheye mixed project: per-edge geometry, Ceres BA";
    }
    return 0;
  };
  if (!active_steps.count("create")) {
    if (int rc = inspect_project_cameras())
      return rc;
  }
  int total_steps = g_step_count;

  // ════════════════════════════════════════════════════════════════════════
  // Step: CREATE
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("create")) {
    ++step_num;
    begin_pipeline_step("create");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Create project ===";

    run_or_die("create-project",
               {tool_path("isat_project"), "create", "-p", project_path.string()});

    auto groups = scan_groups(input_path, ext);
    std::vector<insight::tools::PipelineImageGroup> camera_groups;
    std::map<std::string, int> camera_mapping;
    if (!resolved.camera_document.is_null()) {
      camera_groups = insight::tools::scan_pipeline_images(input_path, ext);
      camera_mapping = insight::tools::map_camera_groups(resolved.camera_document, camera_groups);
      groups.clear();
      std::set<std::string> names;
      for (const auto& g : camera_groups) {
        std::string name = g.relative;
        if (name == ".")
          name = input_path.lexically_normal().filename().string();
        if (name.empty())
          name = "images";
        std::replace(name.begin(), name.end(), '/', '_');
        std::replace(name.begin(), name.end(), '\\', '_');
        const std::string base = name;
        for (int suffix = 2; !names.insert(name).second; ++suffix)
          name = base + "_" + std::to_string(suffix);
        groups.emplace_back(name, g.path);
      }
    }
    if (groups.empty()) {
      LOG(ERROR) << "No image groups found under " << input_path;
      return fail_pipeline("No image groups found under " + input_path.string());
    }
    LOG(INFO) << "Found " << groups.size() << " image group(s)";

    // Add groups and capture actual group_ids from ISAT_EVENT
    std::vector<int> group_ids;
    for (const auto& [name, path] : groups) {
      auto events = run_capture_or_die("add-group", {tool_path("isat_project"), "add-group", "-p",
                                                     project_path.string(), "-n", name});
      int gid = -1;
      for (const auto& ev : events) {
        if (ev.contains("data") && ev["data"].contains("group_id"))
          gid = ev["data"]["group_id"].get<int>();
      }
      if (gid < 0) {
        LOG(ERROR) << "Failed to get group_id for group '" << name << "'";
        return fail_pipeline("Failed to get group_id for group '" + name + "'");
      }
      group_ids.push_back(gid);
      LOG(INFO) << "Group '" << name << "' → group_id=" << gid;
    }

    // Add images to each group using actual group_id
    for (size_t gi = 0; gi < groups.size(); ++gi) {
      std::vector<std::string> add = {tool_path("isat_project"),
                                      "add-images",
                                      "-p",
                                      project_path.string(),
                                      "-g",
                                      std::to_string(group_ids[gi]),
                                      "-i",
                                      groups[gi].second.string(),
                                      "--ext",
                                      ext};
      if (video)
        add.insert(add.end(), {"--frames", (work_path / "video/frames.json").string()});
      run_or_die("add-images", add);
    }

    if (!resolved.camera_document.is_null()) {
      for (size_t gi = 0; gi < camera_groups.size(); ++gi) {
        const int index = camera_mapping.at(camera_groups[gi].relative);
        std::vector<std::string> set_cmd = {
            tool_path("isat_project"), "set-camera", "-p",
            project_path.string(),     "-g",         std::to_string(group_ids[gi])};
        const auto args =
            insight::tools::camera_project_arguments(resolved.camera_document["cameras"][index]);
        set_cmd.insert(set_cmd.end(), args.begin(), args.end());
        run_or_die("set-camera", set_cmd);
      }
    } else if (camera_model == "equirectangular") {
      for (const int gid : group_ids) {
        run_or_die("set-spherical-camera",
                   {tool_path("isat_project"), "set-camera", "-p", project_path.string(), "-g",
                    std::to_string(gid), "--camera-model", "equirectangular"});
      }
    } else if (camera_model == "opencv_fisheye") {
      auto append_opt = [](std::vector<std::string>* args, const char* flag, double value) {
        args->push_back(flag);
        args->push_back(std::to_string(value));
      };
      const bool allow_refinement = cmd.used("allow-refinement") && !cmd.used("fix-intrinsics");
      for (const int gid : group_ids) {
        std::vector<std::string> set_cmd = {tool_path("isat_project"),
                                            "set-camera",
                                            "-p",
                                            project_path.string(),
                                            "-g",
                                            std::to_string(gid),
                                            "--camera-model",
                                            "opencv_fisheye"};
        if (!from_k_file.empty()) {
          set_cmd.push_back("--from-k");
          set_cmd.push_back(from_k_file);
        }
        if (cmd.used("fx"))
          append_opt(&set_cmd, "--fx", cam_fx);
        if (cmd.used("fy"))
          append_opt(&set_cmd, "--fy", cam_fy);
        if (cmd.used("cx"))
          append_opt(&set_cmd, "--cx", cam_cx);
        if (cmd.used("cy"))
          append_opt(&set_cmd, "--cy", cam_cy);
        if (cmd.used("k1"))
          append_opt(&set_cmd, "--k1", cam_k1);
        if (cmd.used("k2"))
          append_opt(&set_cmd, "--k2", cam_k2);
        if (cmd.used("k3"))
          append_opt(&set_cmd, "--k3", cam_k3);
        if (cmd.used("k4"))
          append_opt(&set_cmd, "--k4", cam_k4);
        if (cmd.used("fov-deg"))
          append_opt(&set_cmd, "--fov-deg", fov_deg);
        if (cmd.used("image-circle-cx") || cmd.used("image-circle-cy") ||
            cmd.used("image-circle-radius")) {
          append_opt(&set_cmd, "--image-circle-cx", image_circle_cx);
          append_opt(&set_cmd, "--image-circle-cy", image_circle_cy);
          append_opt(&set_cmd, "--image-circle-radius", image_circle_radius);
        }
        if (cmd.used("theta-max"))
          append_opt(&set_cmd, "--theta-max", theta_max);
        if (allow_refinement)
          set_cmd.push_back("--allow-refinement");
        run_or_die("set-fisheye-camera", set_cmd);
      }
    } else {
      std::vector<std::string> cam_cmd = {tool_path("isat_camera_estimator"),
                                          "-p",
                                          project_path.string(),
                                          "-a",
                                          "--max-sample",
                                          std::to_string(max_sample),
                                          "--auto-split"};
      if (!sensor_db.empty()) {
        cam_cmd.push_back("-d");
        cam_cmd.push_back(sensor_db);
      }
      const auto cam_events = run_capture_or_die("camera-estimate", cam_cmd);
      const fs::path cam_meta = work_path / "camera_estimate_meta.json";
      write_camera_estimate_meta(cam_meta, cam_events);
      LOG(INFO) << "Wrote camera estimate meta: " << cam_meta.string();
    }

    run_or_die("create-at-task",
               {tool_path("isat_project"), "create-at-task", "-p", project_path.string()});

    run_or_die("export-images", {tool_path("isat_project"), "extract", "-p", project_path.string(),
                                 "-t", "0", "-o", images_all.string(), "-a"});
    if (!resolved.camera_document.is_null()) {
      // Keep one camera per input entry, including entries shared by several directories.
      try {
        const json project = insight::tools::read_json_strict(images_all);
        if (video)
          insight::tools::check_video_project(video_frames, project);
        insight::tools::write_json_atomic(
            images_all, insight::tools::apply_camera_to_project(project, resolved.camera_document,
                                                                input_path, ext));
      } catch (const std::exception& e) {
        return fail_pipeline(e.what());
      }
    }
    if (int rc = inspect_project_cameras())
      return rc;
    if (!record_project_cameras())
      return fail_pipeline("cannot save project camera fingerprint");
    end_pipeline_step("create", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: EXTRACT
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("extract")) {
    ++step_num;
    begin_pipeline_step("extract");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Feature extraction ===";
    fs::create_directories(feat_dir);
    fs::create_directories(feat_ret_dir);

    const int sift_levels = 3;
    const std::string sift_octaves = "-1";
    const std::string matching_nfeatures = "15000";
    // const std::string sift_octaves = "4";
    //           << sift_levels << ")";
    if (no_grid) {
      LOG(INFO) << "isat_extract: spatial grid disabled (--no-grid, omitting --nms)";
    }
    { // 无论是否retrieval，都需要先全分辨率取特征一次
      LOG(INFO) << "Exhaustive full-res matching + Geometry";
      char sift_threshold_buf[64];
      std::snprintf(sift_threshold_buf, sizeof(sift_threshold_buf), "%.9g", sift_threshold);
      std::vector<std::string> extract_cmd = {tool_path("isat_extract"),
                                              "-i",
                                              images_all.string(),
                                              "-o",
                                              feat_dir.string(),
                                              "--extract-backend",
                                              extract_backend,
                                              "--nfeatures",
                                              matching_nfeatures,
                                              "--threshold",
                                              std::string(sift_threshold_buf),
                                              "--octaves",
                                              sift_octaves,
                                              "--levels",
                                              std::to_string(sift_levels),
                                              "--image-max-dim",
                                              std::to_string(image_max_dim),
                                              "--norm",
                                              "l1root",
                                              "--no-adapt",
                                              "--uint8",
                                              "--image-list",
                                              images_all.string(),
                                              "-j",
                                              std::to_string(io_threads)};
      if (!no_grid)
        extract_cmd.push_back("--nms");
      if (!no_grid) {
        extract_cmd.push_back("--nms-max-per-cell");
        extract_cmd.push_back(std::to_string(nms_max_per_cell));
      }
      if (use_pop_sift)
        extract_cmd.push_back("--use-pop-sift");
      else
        extract_cmd.push_back("--use-sift-gpu");
      run_or_die("extract", extract_cmd);
    }
    if (!exhaustive_match && video_pairing != "temporal") { // 需要提取小图像
      std::vector<std::string> extract_cmd = {tool_path("isat_extract"),
                                              "-i",
                                              images_all.string(),
                                              "-o",
                                              feat_dir.string(),
                                              "--output-retrieval",
                                              feat_ret_dir.string(),
                                              "--nfeatures-retrieval",
                                              "1500",
                                              "--resize-retrieval",
                                              "1024",
                                              "--extract-backend",
                                              extract_backend,
                                              "--nfeatures",
                                              matching_nfeatures,
                                              "--threshold",
                                              "0.02",
                                              "--octaves",
                                              sift_octaves,
                                              "--levels",
                                              std::to_string(sift_levels),
                                              "--image-max-dim",
                                              std::to_string(image_max_dim),
                                              "--norm",
                                              "l1root",
                                              "--no-adapt",
                                              "--uint8",
                                              "--image-list",
                                              images_all.string(),
                                              "-j",
                                              std::to_string(io_threads),
                                              "--only-retrieval"};
      if (!no_grid)
        extract_cmd.push_back("--nms");
      if (!no_grid) {
        extract_cmd.push_back("--nms-max-per-cell");
        extract_cmd.push_back(std::to_string(nms_max_per_cell));
      }
      if (use_pop_sift)
        extract_cmd.push_back("--use-pop-sift");
      else
        extract_cmd.push_back("--use-sift-gpu");
      run_or_die("extract", extract_cmd);
    }
    end_pipeline_step("extract", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: MATCH (retrieval-by-matching → match → geo) 或 全穷举全分辨率匹配
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("match")) {
    ++step_num;
    begin_pipeline_step("match");

    const int n_img = count_images_in_images_all_json(images_all);
    if (n_img < 2) {
      LOG(ERROR) << "match step: need at least 2 images in " << images_all << " (got " << n_img
                 << ")";
      end_pipeline_step("match", false, "need at least 2 images");
      return fail_pipeline("match step: need at least 2 images");
    }

    const bool manual_exhaustive = exhaustive_match;
    const bool auto_exhaustive = !video && !manual_exhaustive && auto_exhaustive_max_images > 0 &&
                                 (n_img < auto_exhaustive_max_images);
    const bool use_exhaustive_pairs = manual_exhaustive || auto_exhaustive;

    fs::create_directories(match_dir_path);
    fs::create_directories(geo_dir);

    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Match + Geometry ===";
    LOG(INFO) << "  Images: " << n_img
              << "  manual_exhaustive=" << (manual_exhaustive ? "yes" : "no")
              << "  auto_exhaustive=" << (auto_exhaustive ? "yes" : "no") << " (threshold "
              << auto_exhaustive_max_images << ")";
    LOG(INFO) << "Pair JSONs:";
    LOG(INFO) << "  candidate_pairs : " << pairs_retrieve.string();
    LOG(INFO) << "  matched_pairs   : " << pairs_matched.string();
    LOG(INFO) << "  verified_pairs  : " << pairs_json.string();

    if (use_exhaustive_pairs) {
      const long long n_pairs = static_cast<long long>(n_img) * (n_img - 1) / 2;
      if (manual_exhaustive) {
        LOG(INFO) << "Exhaustive pairs (--exhaustive-match): " << n_img << " images → " << n_pairs
                  << " pairs (skipped isat_retrieval_match)";
      } else {
        LOG(INFO) << "Auto exhaustive pairs (image count " << n_img << " < "
                  << auto_exhaustive_max_images << "): " << n_pairs
                  << " pairs (skipped isat_retrieval_match)";
      }
      if (n_img > 80) {
        LOG(WARNING) << "Very large image count; exhaustive matching may be extremely slow and "
                        "memory-heavy.";
      }
      std::string werr;
      if (!write_exhaustive_pairs_json(pairs_retrieve, n_img, &werr)) {
        LOG(ERROR) << werr;
        return fail_pipeline(werr);
      }
    } else if (video_pairing != "temporal") {
      fs::path retrieval_work = work_path / "retrieval_match_work";
      fs::create_directories(retrieval_work);

      {
        std::vector<std::string> calibrated_cmd = {tool_path("isat_retrieval_match"),
                                     "-l",
                                     images_all.string(),
                                     "-f",
                                     feat_ret_dir.string(),
                                     "-w",
                                     retrieval_work.string(),
                                     "-o",
                                     pairs_retrieve.string(),
                                     "--match-impl",
                                     match_impl,
                                     "--match-backend",
                                     match_backend,
                                     "--max-features",
                                     "4096",
                                     "--threads",
                                     std::to_string(io_threads),
                                     "--cascade-gpu-device",
                                     std::to_string(cascade_gpu_device),
                                     "--cascade-image-block-size",
                                     std::to_string(cascade_gpu_image_block_size),
                                     "--cascade-sample-images",
                                     std::to_string(cascade_gpu_sample_images),
                                     "--cascade-min-output-matches",
                                     std::to_string(retrieval_min_output_matches),
                                     "--cascade-cpu-preset",
                                     cascade_cpu_preset};
        if (cmd.used("calibrated-pinhole"))
          calibrated_cmd.push_back("--calibrated-pinhole");
        if (cmd.used("bearing-cuda"))
          calibrated_cmd.push_back("--bearing-cuda");
        if (resolved.calibrated()) {
          if (resolved.geometry_backend == "bearing-cuda")
            calibrated_cmd.push_back("--bearing-cuda");
          else if (resolved.geometry_backend == "legacy-cuda")
            calibrated_cmd.push_back("--calibrated-pinhole");
          else
            calibrated_cmd.push_back("--calibrated-mixed");
        }
        if (video)
          calibrated_cmd.insert(calibrated_cmd.end(), {"--min-neighbours", "0"});
        run_or_die("retrieval-match", calibrated_cmd);
      }

      if (!video) {
        const fs::path meta_path = feat_dir / "matching_extract_meta.json";
        const std::vector<int> boost_idx = read_low_peak_matching_indices(meta_path);
        if (!boost_idx.empty()) {
          std::string werr;
          if (!merge_retrieval_pairs_with_low_peak_boost(pairs_retrieve, n_img, boost_idx, &werr)) {
            LOG(ERROR) << werr;
            return fail_pipeline(werr);
          }
        } else {
          LOG(INFO) << "No low-peak boost (missing or empty " << meta_path.string()
                    << "); pairs = retrieval output only.";
        }
      }
    }
    if (video) {
      try {
        const auto retrieved = video_pairing == "temporal"
                                   ? json::array()
                                   : insight::tools::read_json_strict(pairs_retrieve).at("pairs");
        insight::tools::write_json_atomic(pairs_retrieve,
                                          insight::tools::video_pairs(video_frames, retrieved));
      } catch (const std::exception& e) {
        return fail_pipeline(e.what());
      }
    }

    if (match_impl == "cascade") {
      run_or_die("match",
                 {tool_path("isat_cpu_cascade_hashing_match"), "-i", pairs_retrieve.string(), "-f",
                  feat_dir.string(), "-o", match_dir_path.string(), "--output-pairs-json",
                  pairs_matched.string(), "--image-list", images_all.string(), "-j",
                  std::to_string(io_threads), "--preset", cascade_cpu_preset});
    } else if (match_impl == "cascade-gpu") {
      run_or_die("match", {tool_path("isat_gpu_cascade_hashing_match"),
                           "-i",
                           pairs_retrieve.string(),
                           "-f",
                           feat_dir.string(),
                           "-o",
                           match_dir_path.string(),
                           "--output-pairs-json",
                           pairs_matched.string(),
                           "--image-list",
                           images_all.string(),
                           "-j",
                           std::to_string(io_threads),
                           "--cuda-device",
                           std::to_string(cascade_gpu_device),
                           "--image-block-size",
                           std::to_string(cascade_gpu_image_block_size),
                           "--sample-images",
                           std::to_string(cascade_gpu_sample_images),
                           "--min-output-matches",
                           std::to_string(cascade_gpu_min_output_matches)});
    } else {
      run_or_die("match",
                 {tool_path("isat_match"), "-i", pairs_retrieve.string(), "-f", feat_dir.string(),
                  "-o", match_dir_path.string(), "--output-pairs-json", pairs_matched.string(),
                  "--image-list", images_all.string(), "--match-backend", match_backend,
                  "--max-features", "-1", "--threads", std::to_string(io_threads),
                  (use_pop_sift ? "--use-pop-sift" : "--use-sift-gpu")});
    }

    // Full geometric verification on full-resolution matches
    char geo_tf_buf[64];
    std::snprintf(geo_tf_buf, sizeof(geo_tf_buf), "%.9g", geo_thresh_f);
    LOG(INFO) << "Geometry thresholds: min-inliers=" << geo_min_inliers
              << "  thresh-f(px)=" << geo_tf_buf;
    LOG(INFO) << "Final full-res pair flow:";
    LOG(INFO) << "  candidate_pairs : " << pairs_retrieve.string();
    LOG(INFO) << "  matched_pairs   : " << pairs_matched.string();
    LOG(INFO) << "  verified_pairs  : " << pairs_json.string();

    if (int rc = inspect_project_cameras())
      return rc;
    const bool mixed_brown_fisheye = has_fisheye_camera && has_brown_camera;
    const bool abandon_cuda_geo = has_spherical_camera || (has_fisheye_camera && !has_brown_camera);
    const fs::path geo_cuda_bin = fs::path(tool_path("isat_geo_cuda"));
    const bool use_cuda_geometry =
        resolved.calibrated()
            ? (resolved.geometry_backend == "bearing-cuda" ||
               resolved.geometry_backend == "legacy-cuda")
            : ((cmd.used("bearing-cuda") || (!abandon_cuda_geo && !mixed_brown_fisheye)) &&
               geo_backend == "cuda" && sibling_tool_exists("isat_geo_cuda"));
    if (use_cuda_geometry) {
      LOG(INFO) << "Geometry backend resolved: cuda (isat_geo_cuda)";
      {
        std::vector<std::string> calibrated_cmd = {tool_path("isat_geo_cuda"), "-i", pairs_matched.string(), "-m",
                  match_dir_path.string(), "-o", geo_dir.string(), "-l", images_all.string(), "-t",
                  std::string(geo_tf_buf), "--min-inliers", std::to_string(geo_min_inliers), "-j",
                  std::to_string(io_threads), "--vis"};
        if (cmd.used("calibrated-pinhole"))
          calibrated_cmd.push_back("--calibrated-pinhole");
        if (cmd.used("bearing-cuda"))
          calibrated_cmd.push_back("--bearing-cuda");
        if (resolved.calibrated())
          calibrated_cmd.push_back(resolved.geometry_backend == "legacy-cuda"
                                       ? "--calibrated-pinhole"
                                       : "--bearing-cuda");
        run_or_die("geo", calibrated_cmd);
      }
    } else {
      if (has_fisheye_camera && !has_brown_camera) {
        LOG(INFO) << "Fisheye project uses CPU calibrated geometry; isat_geo_cuda is disabled";
      } else if (mixed_brown_fisheye) {
        LOG(INFO) << "Mixed Brown+fisheye project uses isat_geo per-edge routing; "
                     "isat_geo_cuda is disabled";
      } else if (geo_backend == "cuda" && !has_spherical_camera) {
        LOG(WARNING)
            << "Geometry backend downgrade: requested cuda, but isat_geo_cuda not found at "
            << geo_cuda_bin.string() << "; falling back to isat_geo --backend gpu-gl";
      }
      const std::string legacy_backend =
          abandon_cuda_geo ? "poselib"
                           : (mixed_brown_fisheye && (geo_backend == "cuda" || geo_backend == "gpu")
                                  ? "gpu"
                                  : ((geo_backend == "cuda") ? "gpu-gl" : geo_backend));
      LOG(INFO) << "Geometry backend resolved: " << legacy_backend << " (isat_geo)";
      std::vector<std::string> geo_cmd = {tool_path("isat_geo"),
                                          "-i",
                                          pairs_matched.string(),
                                          "-m",
                                          match_dir_path.string(),
                                          "-o",
                                          geo_dir.string(),
                                          "--image-list",
                                          images_all.string(),
                                          "-t",
                                          std::string(geo_tf_buf),
                                          "--min-inliers",
                                          std::to_string(geo_min_inliers),
                                          "--backend",
                                          legacy_backend,
                                          "--estimate-h",
                                          "--twoview",
                                          "--vis"};
      if (has_fisheye_camera && !has_brown_camera) {
        geo_cmd.push_back("--camera-model");
        geo_cmd.push_back("opencv_fisheye");
      } else if (has_fisheye_camera && has_brown_camera) {
        geo_cmd.push_back("--camera-model");
        geo_cmd.push_back("auto");
      }
      if (cmd.used("calibrated-pinhole"))
        geo_cmd.push_back("--calibrated-pinhole");
      if (resolved.calibrated()) {
        for (size_t i = 0; i + 1 < geo_cmd.size(); ++i)
          if (geo_cmd[i] == "--backend")
            geo_cmd[i + 1] = "cpu";
        geo_cmd.push_back("--calibrated-mixed");
      }
      if (video && has_spherical_camera)
        geo_cmd.push_back("--spherical-forward-low-parallax");
      run_or_die("geo", geo_cmd);
    }

    // After geometry: refine focal when camera prior is unreliable (fallback / f35=35).
    {
      const fs::path cam_meta = work_path / "camera_estimate_meta.json";
      const bool all_fisheye_camera = has_fisheye_camera && !has_brown_camera;
      if (all_fisheye_camera) {
        LOG(INFO) << "Skipping focal_from_geo for fisheye project; keeping user initials";
      }
      const bool do_focal = !resolved.calibrated() && !cmd.used("calibrated-pinhole") &&
                            !cmd.used("bearing-cuda") && !has_spherical_camera &&
                            !all_fisheye_camera &&
                            should_run_focal_from_geo(focal_from_geo, cam_meta, images_all);
      if (do_focal) {
        LOG(INFO) << "Focal prior unreliable (--focal-from-geo=" << focal_from_geo
                  << "); estimating fx from geo F matrices";
        const fs::path focal_bin = fs::path(tool_path("isat_focal_from_geo"));
        if (!sibling_tool_exists("isat_focal_from_geo")) {
          LOG(ERROR) << "isat_focal_from_geo not found at " << focal_bin.string();
          return fail_pipeline("isat_focal_from_geo not found");
        }
        std::vector<std::string> focal_cmd = {tool_path("isat_focal_from_geo"),
                                              "-p",
                                              images_all.string(),
                                              "-g",
                                              geo_dir.string(),
                                              "-o",
                                              images_all.string(),
                                              "-j",
                                              std::to_string(io_threads)};
        std::vector<json> focal_events;
        auto t0 = std::chrono::steady_clock::now();
        const int focal_rc = run_capture(focal_cmd, focal_events);
        if (!record_project_cameras())
          return fail_pipeline("cannot save project camera fingerprint");
        const double focal_secs =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (focal_rc != 0) {
          if (focal_from_geo == "always") {
            LOG(ERROR) << "Step [focal-from-geo] failed (exit code " << focal_rc << ")";
            return fail_pipeline("focal-from-geo failed");
          }
          LOG(WARNING) << "focal-from-geo failed (exit " << focal_rc << " in " << focal_secs
                       << "s); keeping camera prior and continuing";
        } else {
          LOG(INFO) << "Step [focal-from-geo] completed in " << focal_secs << "s";
          g_step_timings.push_back({"focal-from-geo", focal_secs});
          // Stamp meta so resumed runs know prior was refined.
          try {
            json stamp;
            if (fs::exists(cam_meta)) {
              std::ifstream ifs(cam_meta);
              ifs >> stamp;
            }
            stamp["focal_from_geo_ran"] = true;
            stamp["needs_focal_from_geo"] = false;
            for (const auto& ev : focal_events) {
              if (ev.value("type", "") == "focal_from_geo.estimate") {
                stamp["focal_from_geo"] = ev;
                break;
              }
            }
            std::ofstream ofs(cam_meta);
            ofs << stamp.dump(2) << "\n";
          } catch (...) {
          }
        }
      } else {
        LOG(INFO) << "Skipping focal-from-geo (--focal-from-geo=" << focal_from_geo
                  << "; camera prior trusted)";
      }
    }
    end_pipeline_step("match", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: TRACKS
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("tracks")) {
    ++step_num;
    begin_pipeline_step("tracks");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Track building ===";
    fs::create_directories(tracks_dir);

    {
      std::vector<std::string> calibrated_cmd = {tool_path("isat_tracks"), "-i", pairs_json.string(), "-m", match_dir_path.string(),
                "-g", geo_dir.string(), "-l", images_all.string(), "-o", tracks_path.string(),
                "--min-track-length", "2"};
      if (cmd.used("calibrated-pinhole"))
        calibrated_cmd.push_back("--calibrated-pinhole");
      if (cmd.used("bearing-cuda"))
        calibrated_cmd.push_back("--bearing-cuda");
      if (resolved.managed) {
        const auto args = resolved.track_arguments();
        calibrated_cmd.insert(calibrated_cmd.end(), args.begin(), args.end());
        if (!resolved.calibrated()) {
          if (advanced_tracks["pinhole-direct-match"])
            calibrated_cmd.push_back("--pinhole-direct-match");
        }
      } else if (!cmd.used("calibrated-pinhole") && !cmd.used("bearing-cuda")) {
        calibrated_cmd.push_back("--hierarchical-uf");
      }
      run_or_die("tracks", calibrated_cmd);
    }
    end_pipeline_step("tracks", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: SEED_EVAL
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("seed_eval")) {
    ++step_num;
    begin_pipeline_step("seed_eval");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Seed evaluation ===";
    fs::create_directories(seed_eval_out);

    std::vector<std::string> seed_eval_cmd = {tool_path("isat_seed_eval"),
                                              "-t",
                                              tracks_path.string(),
                                              "-p",
                                              images_all.string(),
                                              "-m",
                                              pairs_json.string(),
                                              "-g",
                                              geo_dir.string(),
                                              "-o",
                                              seed_eval_out.string(),
                                              "--max-eval-images",
                                              std::to_string(seed_eval_max_images),
                                              "--incremental-sfm-bin",
                                              tool_path("isat_incremental_sfm")};
    if (!ba_snapshot_dir.empty()) {
      seed_eval_cmd.insert(seed_eval_cmd.end(),
                           {"--ba-snapshot-dir", ba_snapshot_dir, "--ba-snapshot-max-cases",
                            std::to_string(ba_snapshot_max_cases), "--ba-snapshot-capture-failures",
                            std::to_string(ba_snapshot_capture_failures)});
    }

    append_track_mode_options(&seed_eval_cmd, false);
    if (video && has_spherical_camera)
      seed_eval_cmd.push_back("--use-stored-relative-poses");
    run_or_die("seed-eval", seed_eval_cmd);
    end_pipeline_step("seed_eval", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: INCREMENTAL_SFM
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("incremental_sfm")) {
    ++step_num;
    begin_pipeline_step("incremental_sfm");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Incremental SfM ===";
    fs::create_directories(sfm_out);

    insight::tools::SeedStrategyProfile seed_profile;
    bool use_seed_profile = false;
    if (active_steps.count("seed_eval")) {
      std::string seed_error;
      if (load_seed_eval_best_profile(seed_eval_out / "best_seed.json", &seed_profile,
                                      &seed_error)) {
        use_seed_profile = true;
        LOG(INFO) << "Using seed-eval winner for incremental SfM: " << seed_profile.name
                  << " (min_inliers=" << seed_profile.init_min_inliers
                  << ", max_forward_motion=" << seed_profile.init_max_forward_motion
                  << ", min_angle_deg=" << seed_profile.init_min_angle_deg
                  << ", min_median_angle_deg=" << seed_profile.init_min_median_angle_deg << ")";
      } else {
        LOG(WARNING) << "Seed-eval best profile unavailable; falling back to incremental SfM "
                     << "defaults (" << seed_error << ")";
      }
    }

    std::vector<std::string> sfm_cmd = {tool_path("isat_incremental_sfm"),
                                        "-t",
                                        tracks_path.string(),
                                        "-p",
                                        images_all.string(),
                                        "-m",
                                        pairs_json.string(),
                                        "-g",
                                        geo_dir.string(),
                                        "-o",
                                        sfm_out.string(),
                                        "-f",
                                        feat_dir.string()};
    if (cmd.used("text"))
      sfm_cmd.push_back("--text");
    if (use_seed_profile) {
      sfm_cmd.push_back("--init-min-inliers");
      sfm_cmd.push_back(std::to_string(seed_profile.init_min_inliers));
      sfm_cmd.push_back("--init-max-forward-motion");
      sfm_cmd.push_back(std::to_string(seed_profile.init_max_forward_motion));
      sfm_cmd.push_back("--init-min-angle-deg");
      sfm_cmd.push_back(std::to_string(seed_profile.init_min_angle_deg));
      sfm_cmd.push_back("--init-min-median-angle-deg");
      sfm_cmd.push_back(std::to_string(seed_profile.init_min_median_angle_deg));
      sfm_cmd.push_back("--resection-min-inliers");
      sfm_cmd.push_back(std::to_string(seed_profile.resection_min_inliers));
    }
    if (fix_intrinsics)
      sfm_cmd.push_back("--fix-intrinsics");
    if (cmd.used("global-ba-schedule")) {
      sfm_cmd.push_back("--global-ba-schedule");
      sfm_cmd.push_back(global_ba_schedule);
    }
    if (ba_threads > 0) {
      sfm_cmd.push_back("--ba-threads");
      sfm_cmd.push_back(std::to_string(ba_threads));
    }
    if (!ba_snapshot_dir.empty()) {
      sfm_cmd.push_back("--ba-snapshot-dir");
      sfm_cmd.push_back(ba_snapshot_dir);
      sfm_cmd.push_back("--ba-snapshot-max-cases");
      sfm_cmd.push_back(std::to_string(ba_snapshot_max_cases));
      sfm_cmd.push_back("--ba-snapshot-capture-failures");
      sfm_cmd.push_back(std::to_string(ba_snapshot_capture_failures));
    }
    if (cmd.used("output-interval-sfm")) {
      const fs::path sfm_interval_dir = work_path / "sfm_interval";
      fs::create_directories(sfm_interval_dir);
      const std::string abs_interval = fs::absolute(sfm_interval_dir).string();
      sfm_cmd.push_back("--debug-dir");
      sfm_cmd.push_back(abs_interval);
      sfm_cmd.push_back("--debug-interval");
      sfm_cmd.push_back("1");
      LOG(INFO) << "Per-iteration Bundler snapshots: " << abs_interval
                << "/iter_NNNN/  (interval=1)";
    }
    append_track_mode_options(&sfm_cmd, true);
    if (video && has_spherical_camera)
      sfm_cmd.push_back("--use-stored-relative-poses");
    // A new incremental reconstruction invalidates any previous postprocessing output.
    if (!cmd.used("final-refinement-resume")) {
      std::error_code stale_ec;
      fs::remove_all(sfm_out / "final_refinement", stale_ec);
    }
    if (resolved.managed && resolved.postprocess()) {
      const fs::path graph = tracks_dir / "tracks.isat_cg";
      if (!fs::exists(graph)) {
        std::vector<std::string> recover = {
            tool_path("isat_tracks"), "-i", pairs_json.string(),  "-m",
            match_dir_path.string(),  "-g", geo_dir.string(),     "-l",
            images_all.string(),      "-o", tracks_path.string(), "--verified-matches-only"};
        if (resolved.calibrated())
          recover.push_back("--calibrated-tracks");
        run_or_die("recover-verified-matches", recover);
      }
    }
    run_or_die("incremental-sfm", sfm_cmd);

    const int input_images = count_images_in_images_all_json(images_all);
    int best_registered = count_registered_poses(sfm_out / "poses.json");
    int best_points = count_reconstruction_points(sfm_out);
    if (!video && input_images > 0 && best_registered < input_images) {
      LOG(WARNING) << "Incremental SfM registered " << best_registered << " / " << input_images
                   << " images; retrying remaining seed strategies";
      std::vector<insight::tools::SeedStrategyProfile> ranked;
      if (!load_seed_eval_ranked_profiles(seed_eval_out / "report.json", &ranked))
        ranked = insight::tools::default_seed_profiles();
      const std::string used_name = use_seed_profile ? seed_profile.name : std::string();
      fs::path best_dir = sfm_out;
      for (const auto& profile : ranked) {
        if (!used_name.empty() && profile.name == used_name)
          continue;
        const fs::path retry_dir = work_path / ("incremental_sfm_retry_" + profile.name);
        std::error_code retry_ec;
        fs::remove_all(retry_dir, retry_ec);
        fs::create_directories(retry_dir);
        std::vector<std::string> retry_cmd = sfm_cmd;
        set_cmd_option(&retry_cmd, "-o", retry_dir.string());
        apply_seed_profile_to_sfm_cmd(&retry_cmd, profile);
        LOG(INFO) << "Retrying incremental SfM with seed strategy " << profile.name;
        run_or_die("incremental-sfm-retry", retry_cmd);
        const int retry_registered = count_registered_poses(retry_dir / "poses.json");
        int retry_points = count_reconstruction_points(retry_dir);
        LOG(INFO) << "Seed retry " << profile.name << " registered " << retry_registered << " / "
                  << input_images << " images, points=" << retry_points;
        const bool better = retry_registered > best_registered ||
                            (retry_registered == best_registered && retry_points > best_points);
        if (better) {
          best_registered = retry_registered;
          best_points = retry_points;
          best_dir = retry_dir;
        }
        if (best_registered >= input_images)
          break;
      }
      if (best_dir != sfm_out) {
        LOG(INFO) << "Keeping retry reconstruction from " << best_dir.string() << " with "
                  << best_registered << " registered images";
        std::error_code copy_ec;
        fs::remove_all(sfm_out, copy_ec);
        fs::copy(best_dir, sfm_out,
                 fs::copy_options::recursive | fs::copy_options::overwrite_existing, copy_ec);
        if (copy_ec)
          return fail_pipeline("failed to keep retried reconstruction: " + copy_ec.message());
      }
    }
    end_pipeline_step("incremental_sfm", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: FINAL_REFINEMENT (standalone, starts from the incremental checkpoint)
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("final_refinement")) {
    ++step_num;
    begin_pipeline_step("final_refinement");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Final refinement ===";
    const fs::path refinement_dir = sfm_out / "final_refinement";
    const fs::path checkpoint = refinement_dir / "checkpoint";
    fs::path resume = checkpoint;
    try {
      if (!fs::exists(checkpoint / "checkpoint.json")) {
        // Preserve a legacy reconstruction before writing the new result.
        resume = sfm_out / "final_refinement_legacy";
        fs::remove_all(resume);
        fs::create_directories(resume);
        for (const char* name : {"poses.json", "tracks.isat_tracks", "run_config.json"})
          if (fs::exists(sfm_out / name))
            fs::copy_file(sfm_out / name, resume / name, fs::copy_options::overwrite_existing);
      }
    } catch (const std::exception& e) {
      return fail_pipeline(std::string("cannot prepare final refinement: ") + e.what());
    }

    const fs::path graph = tracks_dir / "tracks.isat_cg";
    fs::path verified = graph;
    if (!fs::exists(graph)) {
      const fs::path recovered = refinement_dir / "recovered.isat_tracks";
      fs::create_directories(refinement_dir);
      std::vector<std::string> recover = {
          tool_path("isat_tracks"), "-i", pairs_json.string(), "-m",
          match_dir_path.string(),  "-g", geo_dir.string(),    "-l",
          images_all.string(),      "-o", recovered.string(),  "--verified-matches-only"};
      if (resolved.calibrated())
        recover.push_back("--calibrated-tracks");
      run_or_die("recover-verified-matches", recover);
      verified = refinement_dir / "recovered.isat_cg";
      g_result.warnings.push_back(
          "Verified match graph was rebuilt from saved matches and geometry");
    }

    std::vector<std::string> refine_cmd = {tool_path("isat_incremental_sfm"),
                                           "-t",
                                           tracks_path.string(),
                                           "-p",
                                           images_all.string(),
                                           "-m",
                                           pairs_json.string(),
                                           "-g",
                                           geo_dir.string(),
                                           "-o",
                                           sfm_out.string(),
                                           "-f",
                                           feat_dir.string(),
                                           "--verified-matches",
                                           verified.string()};
    if (cmd.used("text"))
      refine_cmd.push_back("--text");
    if (fix_intrinsics)
      refine_cmd.push_back("--fix-intrinsics");
    if (ba_threads > 0)
      refine_cmd.insert(refine_cmd.end(), {"--ba-threads", std::to_string(ba_threads)});
    if (cmd.used("global-ba-schedule"))
      refine_cmd.insert(refine_cmd.end(), {"--global-ba-schedule", global_ba_schedule});
    append_track_mode_options(&refine_cmd, true);

    auto set_option = [&](const std::string& name, const std::string& value) {
      for (size_t i = 1; i + 1 < refine_cmd.size(); ++i) {
        if (refine_cmd[i] == name) {
          refine_cmd[i + 1] = value;
          return;
        }
      }
      refine_cmd.insert(refine_cmd.end(), {name, value});
    };
    if (!cmd.used("final-refinement-resume"))
      set_option("--final-refinement-resume", resume.string());
    if (!cmd.used("final-refinement-save"))
      set_option("--final-refinement-save", checkpoint.string());

    std::error_code ec;
    fs::remove(refinement_dir / "report.json", ec);
    run_or_die("final-refinement", refine_cmd);
    if (resume != checkpoint && fs::exists(checkpoint / "checkpoint.json"))
      fs::remove_all(resume, ec);
    end_pipeline_step("final_refinement", true);
  }

  // ════════════════════════════════════════════════════════════════════════
  // Step: UNDISTORT (optional, off by default)
  // ════════════════════════════════════════════════════════════════════════
  if (active_steps.count("undistort")) {
    ++step_num;
    begin_pipeline_step("undistort");
    LOG(INFO) << "=== Step " << step_num << "/" << total_steps << ": Undistort ===";

    const fs::path tracks_idc = sfm_out / "tracks.isat_tracks";
    const fs::path poses_json = sfm_out / "poses.json";
    if (!fs::exists(tracks_idc) || !fs::exists(poses_json)) {
      const std::string missing =
          !fs::exists(tracks_idc) ? "tracks.isat_tracks missing" : "poses.json missing";
      const fs::path path = !fs::exists(tracks_idc) ? tracks_idc : poses_json;
      LOG(ERROR) << "Undistort skipped: " << path << " not found (run incremental_sfm first)";
      end_pipeline_step("undistort", false, missing);
      if (resolved.calibrated())
        return fail_pipeline("undistort failed: " + missing);
      g_result.warnings.push_back("Undistort skipped: " + missing);
    } else if (has_fisheye_camera) {
      const fs::path tiles_out = sfm_out / "pinhole_tiles";
      LOG(INFO) << "Fisheye downstream export uses overlapping PINHOLE tiles at " << tiles_out;
      std::vector<std::string> tile_cmd = {tool_path("isat_export_pinhole_tiles"),
                                           "-p",
                                           images_all.string(),
                                           "-t",
                                           tracks_idc.string(),
                                           "-j",
                                           poses_json.string(),
                                           "-o",
                                           tiles_out.string(),
                                           "-f",
                                           feat_dir.string()};
      if (cmd.used("text"))
        tile_cmd.push_back("--text");
      else
        tile_cmd.push_back("--binary");
      run_or_die("undistort", tile_cmd);
      end_pipeline_step("undistort", true);
    } else {
      std::vector<std::string> ud_cmd = {
          tool_path("isat_undistort"), "-p", images_all.string(), "-t", tracks_idc.string(), "-j",
          poses_json.string(),         "-o", sfm_out.string(),    "-f", feat_dir.string()};
      if (cmd.used("text"))
        ud_cmd.push_back("--text");
      else
        ud_cmd.push_back("--binary");
      run_or_die("undistort", ud_cmd);
      end_pipeline_step("undistort", true);
    }
  }

  // ════════════════════════════════════════════════════════════════════════
  // Done
  // ════════════════════════════════════════════════════════════════════════
  auto pipeline_end = std::chrono::steady_clock::now();
  double total_secs = std::chrono::duration<double>(pipeline_end - pipeline_start).count();

  // ── Per-step timing table (stderr, human-readable) ──────────────────────
  auto fmt_secs = [](double s) -> std::string {
    char buf[32];
    if (s < 60.0)
      snprintf(buf, sizeof(buf), "%.1fs", s);
    else if (s < 3600.0)
      snprintf(buf, sizeof(buf), "%.0fm%.0fs", std::floor(s / 60), std::fmod(s, 60));
    else
      snprintf(buf, sizeof(buf), "%.0fh%.0fm", std::floor(s / 3600),
               std::floor(std::fmod(s, 3600) / 60));
    return buf;
  };

  // Determine column widths
  size_t max_label = 5; // "Step"
  for (const auto& t : g_step_timings)
    max_label = std::max(max_label, t.label.size());

  auto sep = std::string(max_label + 2, '-') + "+" + std::string(10, '-');
  auto hdr_line =
      std::string(" ") + std::string("Step") + std::string(max_label - 4, ' ') + " │ Time";

  LOG(INFO) << "========================================";
  LOG(INFO) << "Pipeline complete in " << fmt_secs(total_secs);
  LOG(INFO) << "";
  LOG(INFO) << hdr_line;
  LOG(INFO) << sep;
  for (const auto& t : g_step_timings) {
    std::string padding(max_label - t.label.size(), ' ');
    LOG(INFO) << " " << t.label << padding << " │ " << fmt_secs(t.secs);
  }
  LOG(INFO) << sep;
  {
    std::string total_label("Total");
    std::string padding(max_label - total_label.size(), ' ');
    LOG(INFO) << " " << total_label << padding << " │ " << fmt_secs(total_secs);
  }
  LOG(INFO) << "";
  if (active_steps.count("incremental_sfm")) {
    LOG(INFO) << "  Poses:  " << (sfm_out / "poses.json").string();
    LOG(INFO) << "  Bundle: " << (sfm_out / "bundler" / "bundle.out").string();
    LOG(INFO) << "  COLMAP: " << (sfm_out / "colmap" / "sparse" / "0").string();
    if (active_steps.count("undistort")) {
      LOG(INFO) << "  Undistorted: " << (sfm_out / "colmap" / "images").string() << "/";
    }
    if (cmd.used("output-interval-sfm")) {
      const std::string iv = fs::absolute(work_path / "sfm_interval").string();
      LOG(INFO) << "  Per-step SfM (Bundlers): " << iv << "/iter_*/";
    }
    LOG(INFO) << "View results:";
    LOG(INFO) << "  isat_sfm_viewer " << (sfm_out / "colmap" / "sparse" / "0").string();
  }
  if (active_steps.count("seed_eval")) {
    LOG(INFO) << "  Seed-eval report: " << (seed_eval_out / "report.json").string();
    LOG(INFO) << "  Seed-eval best : " << (seed_eval_out / "best_seed.json").string();
    LOG(INFO) << "  Seed-eval plot : " << (seed_eval_out / "report_plot.png").string();
  }
  LOG(INFO) << "========================================";

  // ── Build timing JSON (shared by file output + ISAT_EVENT) ─────────────
  json timing_json;
  {
    json steps_arr = json::array();
    for (const auto& t : g_step_timings)
      steps_arr.push_back({{"step", t.label}, {"elapsed_s", t.secs}});

    // ISO-8601 timestamp
    std::time_t now = std::time(nullptr);
    std::tm* lt = std::localtime(&now);
    char ts_buf[32];
    std::strftime(ts_buf, sizeof(ts_buf), "%Y-%m-%dT%H:%M:%S", lt);

    timing_json = {{"total_s", total_secs},
                   {"steps", steps_arr},
                   {"timestamp", ts_buf},
                   {"work_dir", work_path.string()}};
  }

  // ── Write sfm_timing.json into work_dir ──────────────────────────────────
  {
    fs::path timing_path = work_path / "sfm_timing.json";
    std::ofstream f(timing_path);
    if (f.is_open()) {
      f << timing_json.dump(2) << "\n";
      LOG(INFO) << "Timing data: " << timing_path;
    } else {
      LOG(WARNING) << "Failed to write timing file: " << timing_path;
    }
  }

  // ── ISAT_EVENT: pipeline timing (stdout, machine-readable) ───────────────
  const std::string result_status =
      fs::exists(sfm_out / "poses.json") &&
              !(g_stages.enabled && insight::tools::reconstruction_is_stale(g_stages.stale))
          ? "completed"
          : "partial";
  if (!write_pipeline_result(result_status))
    return fail_pipeline("failed to write result.json");
  emit_event({{"type", "sfm.pipeline_timing"}, {"ok", true}, {"data", timing_json}});
  emit_event({{"type", "pipeline.end"},
              {"ok", true},
              {"data",
               {{"run_id", g_run_id},
                {"elapsed_s", total_secs},
                {"result", (work_path / "result.json").string()}}}});
  write_meta_json({{"finished_at", timing_json.value("timestamp", "")},
                   {"exit_code", 0},
                   {"elapsed_s", total_secs},
                   {"work_dir", work_path.string()}});

  return 0;
}
