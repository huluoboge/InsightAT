/**
 * isat_extract.cpp
 * InsightAT Feature Extractor – GPU-accelerated SIFT extraction
 *
 * Reads an image list, extracts SIFT features per image (via SiftGPU),
 * optionally outputs both matching and retrieval features (dual-output),
 * and writes .isat_feat files (IDC format).
 *
 * Pipeline (Stage/chain):
 *   Stage 1  [multi-thread I/O]   Load images (and resize for retrieval if dual-output)
 *   Stage 2  [main thread, GPU]   Extract SIFT features
 *   Stage 3  [multi-thread]      Post-process (normalization, NMS, uint8)
 *   Stage 4  [multi-thread I/O]  Write .isat_feat
 *
 * Output .isat_feat (IDC): keypoints, descriptors, optional colors (uint8 RGB), metadata.
 * Supports --output (matching) and --output-retrieval (dual-output or retrieval-only).
 *
 * Usage:
 *   isat_extract -i image_list.txt -o feat_dir/
 *   isat_extract -i image_list.txt -o feat_dir/ --output-retrieval retrieval_dir/
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <glog/logging.h>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "algorithm/io/idc_writer.h"
#include "algorithm/modules/extraction/fisheye_feature_mask.h"
#include "algorithm/modules/extraction/sift_gpu_extractor.h"
#include "cli_logging.h"
#include "cmdLine/cmdLine.h"
#include "fisheye_mask_cli.h"
#include "task_queue/task_queue.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;

static constexpr const char* kEventPrefix = "ISAT_EVENT ";
static std::mutex g_event_mu;

static void printEvent(const json& j) {
  std::lock_guard<std::mutex> lock(g_event_mu);
  std::cout << kEventPrefix << j.dump() << "\n";
  std::cout.flush();
}

static void emitProgress(int current, int total, const char* message) {
  if (total <= 0)
    return;
  // Throttle: every ~1% or every item when small, always emit first/last.
  const int stride = std::max(1, total / 100);
  if (current != 1 && current != total && (current % stride) != 0)
    return;
  const double fraction = static_cast<double>(current) / static_cast<double>(total);
  printEvent({{"type", "progress"},
              {"ok", true},
              {"data",
               {{"fraction", fraction},
                {"current", current},
                {"total", total},
                {"unit", "images"},
                {"message", message}}}});
}

struct ImageTask {
  uint32_t image_index = 0; ///< Dense index 0..n-1 (output filename: {image_index}.isat_feat)
  uint32_t image_id = 0;    ///< Original id from project (for metadata/check only)
  std::string image_path;
  cv::Mat image;           // Original image
  cv::Mat image_retrieval; // Resized image for retrieval features
  int image_cols;          // cache original image size
  int image_rows;
  int image_retrieval_cols; // cache resized image size
  int image_retrieval_rows;
  float image_coord_scale_back = 1.0f;           // for keypoint remap to original image
  float image_retrieval_coord_scale_back = 1.0f; // for keypoint remap to original image
  int camera_id;
  int index;

  // SIFT features (128-dim)
  std::vector<SiftGPU::SiftKeypoint> keypoints;
  std::vector<float> descriptors;
  std::vector<unsigned char> descriptors_uchar;
  std::vector<uint8_t> colors; // optional RGB, N*3

  std::vector<SiftGPU::SiftKeypoint> keypoints_retrieval;
  std::vector<float> descriptors_retrieval;
  std::vector<unsigned char> descriptors_uchar_retrieval;
  std::vector<uint8_t> colors_retrieval;
};

std::vector<ImageTask> loadImageList(const std::string& json_path) {
  std::ifstream file(json_path);
  if (!file.is_open()) {
    LOG(FATAL) << "Failed to open image list: " << json_path;
  }

  json j;
  file >> j;

  std::vector<ImageTask> tasks;
  int index = 0;
  for (const auto& img : j["images"]) {
    ImageTask task;
    task.image_index = img.value("image_index", static_cast<uint32_t>(index));
    task.image_id = img.value("id", static_cast<uint32_t>(index));

    if (!img.contains("path")) {
      LOG(ERROR) << "Image entry missing 'path' field for index " << task.image_index;
      continue;
    }
    task.image_path = img["path"];
    task.camera_id = img.value("camera_index", img.value("camera_id", 1));
    task.index = index++;
    tasks.push_back(task);
  }

  LOG(INFO) << "Loaded " << tasks.size() << " images from " << json_path;
  return tasks;
}

int main(int argc, char* argv[]) {
  // Initialize glog
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = 1;
  FLAGS_colorlogtostderr = 1;

  // Define command line options with documentation
  CmdLine cmd("InsightAT Feature Extractor - GPU-accelerated SIFT feature extraction");

  // Common options
  std::string input_file;
  std::string output_dir;
  std::string output_retrieval_dir; // Dual-output: retrieval features directory
  std::string image_list_file;

  // SIFT-specific options
  int nfeatures = 10000;
  int nfeatures_retrieval = 1500; // Dual-output: retrieval features count
  int resize_retrieval = 1024;    // Dual-output: retrieval image resize dimension
  float threshold = 0.02f;
  int octaves = 4;
  int levels = 3;
  int image_max_dim = 6000;
  std::string normalization = "l1root";
  float nms_radius = 3.0f;
  int io_threads = 4; ///< Load / post-process / write stages (GPU stage stays single-threaded).

  // ================================================================
  // Required arguments
  // ================================================================
  cmd.add(make_option('i', input_file, "input").doc("Input image list (JSON format)"));
  cmd.add(make_option(0, image_list_file, "image-list")
              .doc("Optional images_all.json with cameras. Enables fisheye imaging-circle "
                   "masking. Independent runs without this flag keep the previous behavior."));
  cmd.add(
      make_option('o', output_dir, "output").doc("Output directory for matching .isat_feat files"));

  // Dual-output options
  cmd.add(make_option(0, output_retrieval_dir, "output-retrieval")
              .doc("Output directory for retrieval features (enables dual-output)"));
  cmd.add(make_option(0, nfeatures_retrieval, "nfeatures-retrieval")
              .doc("Maximum retrieval features (default: 1500)"));
  cmd.add(make_option(0, resize_retrieval, "resize-retrieval")
              .doc("Resize long edge for retrieval features (default: 1024)"));
  cmd.add(make_switch(0, "only-retrieval")
              .doc("Only output retrieval features (skip matching features)"));

  // ================================================================
  // SIFT-specific parameters
  // ================================================================
  cmd.add(make_option('n', nfeatures, "nfeatures")
              .doc("[SIFT] Maximum features per image (default: 10000)"));
  cmd.add(make_option('t', threshold, "threshold").doc("[SIFT] Peak threshold (default: 0.02)"));
  cmd.add(make_option(0, octaves, "octaves").doc("[SIFT] Number of octaves, -1=auto (default: 4)"));
  cmd.add(make_option(0, levels, "levels").doc("[SIFT] Levels per octave (default: 3)"));
  cmd.add(make_option(0, image_max_dim, "image-max-dim")
              .doc("[SIFT] Max input image dimension for extraction (default: 6000)"));
  cmd.add(make_switch(0, "no-adapt").doc("[SIFT] Disable dark image adaptation"));
  std::string extract_backend = "cuda";
  bool use_pop_sift = false;
  bool use_sift_gpu = false;
  cmd.add(make_option(0, extract_backend, "extract-backend")
              .doc("[SIFT] GPU backend: cuda or glsl (default: cuda when built with CUDA)"));
  cmd.add(make_switch(0, "use-pop-sift").doc("[SIFT] Use PopSift extractor implementation"));
  cmd.add(make_switch(0, "use-sift-gpu").doc("[SIFT] Force use SiftGPU extractor implementation"));

  // Descriptor options
  cmd.add(make_option(0, normalization, "norm")
              .doc("[SIFT] Normalization: l1root (RootSIFT) or l2 (default: l1root)"));
  cmd.add(make_switch(0, "uint8").doc("[SIFT] Convert descriptors to uint8 (saves memory)"));
  cmd.add(make_switch(0, "no-store-colors")
              .doc("[SIFT] Do not store per-keypoint RGB colors in .isat_feat (default: store)"));

  // NMS options
  cmd.add(make_switch(0, "nms").doc("[SIFT] Enable non-maximum suppression"));
  cmd.add(
      make_option(0, nms_radius, "nms-radius").doc("[SIFT] NMS radius in pixels (default: 3.0)"));
  int nms_max_per_cell = 4;
  cmd.add(make_option(0, nms_max_per_cell, "nms-max-per-cell")
              .doc("[SIFT] Maximum base features per grid cell (default: 4; "
                   "orientation-preserving mode may keep up to 2x)"));
  cmd.add(make_switch(0, "nms-no-orient")
              .doc("[SIFT] NMS ignores orientation (removes multi-orientation)"));
  cmd.add(
      make_option('j', io_threads, "threads")
          .doc("CPU worker threads for image load, post-process, and feature write (default: 4; "
               "GPU extraction uses one context on the main thread)"));

  // Logging options
  std::string log_level;
  cmd.add(make_option(0, log_level, "log-level").doc("Log level: error|warn|info|debug"));
  cmd.add(make_switch('v', "verbose").doc("Verbose logging (INFO level)"));
  cmd.add(make_switch('q', "quiet").doc("Quiet mode (ERROR level only)"));

  // Help option
  cmd.add(make_switch('h', "help").doc("Show this help message"));

  // Parse command line
  try {
    cmd.process(argc, argv);
  } catch (const std::string& s) {
    std::cerr << "Error: " << s << "\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }

  // Check for help
  if (cmd.checkHelp(argv[0])) {
    return 0;
  }

  // Validate required arguments
  if (input_file.empty() || output_dir.empty()) {
    std::cerr << "Error: -i/--input and -o/--output are required\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (io_threads < 1) {
    std::cerr << "Error: -j/--threads must be >= 1\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }
  if (nms_max_per_cell < 1) {
    std::cerr << "--nms-max-per-cell must be >= 1\n\n";
    cmd.printHelp(std::cerr, argv[0]);
    return 1;
  }

  // Process dual-output options
  bool only_retrieval = cmd.used("only-retrieval");
  bool enable_dual_output = !output_retrieval_dir.empty() && !only_retrieval;
  bool process_matching = !only_retrieval;
  bool process_retrieval = enable_dual_output || only_retrieval;

  // Validation
  if (only_retrieval && output_retrieval_dir.empty()) {
    process_matching = false;
  }

  // Process switches
  bool adapt_darkness = !cmd.used("no-adapt");
  bool use_uint8 = cmd.used("uint8");
  bool store_colors = !cmd.used("no-store-colors");
  bool enable_nms = cmd.used("nms");
  bool nms_keep_orientation = !cmd.used("nms-no-orient");

  // Set logging level
  insight::tools::apply_log_level(cmd.used('v'), cmd.used('q'), log_level);

  bool use_cuda_extract = (extract_backend == "cuda");
  use_pop_sift = cmd.used("use-pop-sift");
  use_sift_gpu = cmd.used("use-sift-gpu");

  if (use_pop_sift && use_sift_gpu) {
    LOG(ERROR) << "Cannot set both --use-pop-sift and --use-sift-gpu";
    return 1;
  }
  if (!use_pop_sift && !use_sift_gpu) {
    use_pop_sift = true;
  }

  // Setup SIFT parameters (pure extraction only)
  insight::modules::SiftGPUParams sift_params;
  sift_params.n_max_features = nfeatures;
  sift_params.d_peak = threshold;
  sift_params.n_octaves = octaves;
  sift_params.n_octave_from = 0;
  sift_params.n_level = levels;
  sift_params.adapt_darkness = adapt_darkness;
  sift_params.use_cuda = use_cuda_extract;
  sift_params.use_sift_gpu = use_sift_gpu;
  sift_params.use_pop_sift = use_pop_sift;
  sift_params.truncate_method = 1;
  sift_params.image_max_dimension = image_max_dim;

  insight::modules::SiftGPUParams lowThreshold_sift_params = sift_params;
  lowThreshold_sift_params.d_peak /= 10.f;

  insight::modules::SiftGPUParams sift_params_retrieval;
  sift_params_retrieval.n_max_features = nfeatures_retrieval;
  sift_params_retrieval.d_peak = threshold;
  sift_params_retrieval.n_octaves = octaves;
  sift_params_retrieval.n_level = levels;
  sift_params_retrieval.adapt_darkness = adapt_darkness;
  sift_params_retrieval.use_cuda = use_cuda_extract;
  sift_params_retrieval.use_sift_gpu = use_sift_gpu;
  sift_params_retrieval.use_pop_sift = use_pop_sift;
  sift_params_retrieval.truncate_method = 1;
  sift_params_retrieval.image_max_dimension = image_max_dim;

  // Log configuration
  LOG(INFO) << "Feature extraction configuration:";
  LOG(INFO) << "  SIFT extract backend: " << (use_cuda_extract ? "cuda" : "glsl");
  LOG(INFO) << "  SIFT implementation: " << (use_pop_sift ? "popsift" : "sift_gpu");
  LOG(INFO) << "  SIFT first octave (-fo): " << sift_params.n_octave_from << " (octaves=" << octaves
            << ", levels per octave=" << levels << ")";
  LOG(INFO) << "  SIFT threshold: " << threshold;
  LOG(INFO) << "  SIFT image max dim: " << image_max_dim;
  LOG(INFO) << "  Normalization: " << normalization;
  LOG(INFO) << "  uint8 format: " << (use_uint8 ? "yes" : "no");
  LOG(INFO) << "  store colors: " << (store_colors ? "yes" : "no");
  LOG(INFO) << "  NMS enabled: " << (enable_nms ? "yes" : "no");
  if (enable_nms) {
    LOG(INFO) << "    NMS radius: " << nms_radius;
    LOG(INFO) << "    NMS max per cell: " << nms_max_per_cell
              << " (orientation mode effective cap up to " << 2 * nms_max_per_cell << ")";
    LOG(INFO) << "    Keep orientations: " << (nms_keep_orientation ? "yes" : "no");
  }

  if (process_matching) {
    LOG(INFO) << "  Matching features:";
    LOG(INFO) << "    Max features: " << nfeatures;
    LOG(INFO) << "    Output: " << output_dir;
  }
  if (process_retrieval) {
    LOG(INFO) << "  Retrieval features:";
    LOG(INFO) << "    Max features: " << nfeatures_retrieval;
    LOG(INFO) << "    Resize dimension: " << resize_retrieval;
    LOG(INFO) << "    Output: " << output_retrieval_dir;
  }
  LOG(INFO) << "  Mode: "
            << (only_retrieval ? "retrieval-only"
                               : (enable_dual_output ? "dual-output" : "matching-only"));
  LOG(INFO) << "  CPU I/O / post threads: " << io_threads;

  // Create output directories
  if (process_matching)
    fs::create_directories(output_dir);
  if (process_retrieval)
    fs::create_directories(output_retrieval_dir);

  insight::tools::ProjectData mask_project;
  const bool enable_fisheye_mask =
      !image_list_file.empty() && insight::tools::load_mask_project(image_list_file, &mask_project);
  if (!image_list_file.empty() && !enable_fisheye_mask)
    return 1;

  // Load image list
  std::vector<ImageTask> image_tasks = loadImageList(input_file);
  int total_images = image_tasks.size();
  int64_t extract_total_time_s = 0;

  if (total_images == 0) {
    LOG(ERROR) << "No images to process";
    printEvent({{"type", "extract.complete"}, {"ok", false}, {"error", "no images to process"}});
    return 1;
  }

  // Snapshot image_index per task order (writeStage clears tasks).
  std::vector<uint32_t> image_index_snapshot(static_cast<size_t>(total_images));
  for (int i = 0; i < total_images; ++i)
    image_index_snapshot[static_cast<size_t>(i)] = image_tasks[static_cast<size_t>(i)].image_index;
  std::vector<uint8_t> matching_used_low_peak(static_cast<size_t>(total_images), 0);

  // Create pipeline stages
  const int IO_QUEUE_SIZE = 10;
  const int GPU_QUEUE_SIZE = 5;

  // Stage 1: Image loading (multi-threaded I/O)
  Stage imageLoadStage("ImageLoad", io_threads, IO_QUEUE_SIZE,
                       [&image_tasks, process_retrieval, resize_retrieval, image_max_dim](int index) {
                         auto& task = image_tasks[index];
                         cv::Mat image = cv::imread(task.image_path, cv::IMREAD_UNCHANGED);
                         if (image.empty()) {
                           LOG(ERROR) << "Failed to load image: " << task.image_path;
                           return;
                         }
                         LOG(INFO) << "Loaded image [" << index << "]: " << task.image_path << " ("
                                   << image.cols << "x" << image.rows << ")";
                         task.image_cols = image.cols;
                         task.image_rows = image.rows;
                         task.image_coord_scale_back = 1.0f;

                         // Prepare matching image for extraction (CPU stage), then remap keypoints later.
                         task.image = image;
                         const int match_max_dim = std::max(task.image.cols, task.image.rows);
                         if (image_max_dim > 0 && match_max_dim > image_max_dim) {
                           const float scale = static_cast<float>(image_max_dim) / match_max_dim;
                           cv::Mat image_resized;
                           cv::resize(task.image, image_resized, cv::Size(), scale, scale, cv::INTER_AREA);
                           task.image = std::move(image_resized);
                           task.image_coord_scale_back = 1.0f / scale;
                           LOG(INFO) << "  Resized for matching: " << task.image.cols << "x"
                                     << task.image.rows << " (scale_back="
                                     << task.image_coord_scale_back << ")";
                         }

                         // Prepare retrieval image if needed (dual-output or retrieval-only)
                         if (process_retrieval) {
                           int max_dim = std::max(image.rows, image.cols);
                           if (max_dim > resize_retrieval) {
                             float scale = static_cast<float>(resize_retrieval) / max_dim;
                             cv::Mat image_resized;
                             cv::resize(image, image_resized, cv::Size(), scale, scale,
                                        cv::INTER_AREA);
                             task.image_retrieval = image_resized;
                             task.image_retrieval_coord_scale_back = 1.0f / scale;
                             LOG(INFO) << "  Resized for retrieval: " << image_resized.cols << "x"
                                       << image_resized.rows << " (scale_back="
                                       << task.image_retrieval_coord_scale_back << ")";
                           } else {
                             task.image_retrieval = image.clone();
                             task.image_retrieval_coord_scale_back = 1.0f;
                             LOG(INFO) << "  Retrieval image (no resize needed): " << image.cols
                                       << "x" << image.rows;
                           }
                         }
                       });

  // Stage 2: Feature extraction (GPU/CPU, backend-specific)
  // SIFT GPU extraction
  {
    insight::modules::SiftGPUExtractor extractor(sift_params);
    if (!extractor.initialize()) {
      LOG(FATAL) << "Failed to initialize SiftGPU";
    }
    LOG(INFO) << "SiftGPU initialized successfully";
    LOG(INFO) << "SiftGPU parameters: " << sift_params.n_octave_from << " " << sift_params.n_octaves
              << " " << sift_params.n_level << " " << sift_params.d_peak << " "
              << sift_params.n_max_features << " " << sift_params.adapt_darkness << " "
              << sift_params.use_cuda << " " << sift_params.truncate_method << " "
              << sift_params.image_max_dimension;
              
    StageCurrent siftGPUStage(
        "SiftGPU", 1, GPU_QUEUE_SIZE,
        [&image_tasks, &extractor, &sift_params, &lowThreshold_sift_params, &sift_params_retrieval,
         process_matching, process_retrieval, store_colors, &matching_used_low_peak,
         enable_fisheye_mask, &mask_project](int index) {
          auto& task = image_tasks[index];
          auto start = std::chrono::high_resolution_clock::now();

          int num_features_matching = 0;
          int num_features_retrieval = 0;

          // Extract matching features from original image
          // 这里期望特征点不少于1w，如果少的话， 就调整threshold
          if (process_matching && !task.image.empty()) {
            // Configure for matching features (high count)
            if (!extractor.reconfigure(sift_params)) {
              LOG(ERROR) << "Failed to reconfigure SiftGPU for matching features";
              exit(1);
            }

            num_features_matching = extractor.extract(task.image, task.keypoints, task.descriptors);
            if (num_features_matching < 10000) {
              if (!extractor.reconfigure(lowThreshold_sift_params)) {
                LOG(ERROR) << "Failed to reconfigure SiftGPU for matching features";
                exit(1);
              }
              num_features_matching =
                  extractor.extract(task.image, task.keypoints, task.descriptors);
              matching_used_low_peak[static_cast<size_t>(index)] = 1;
            }
            // Sample RGB before scale_back / release (extraction-resolution coords)
            if (store_colors && !task.keypoints.empty()) {
              task.colors =
                  insight::modules::sample_keypoint_colors_bgr_to_rgb(task.image, task.keypoints);
            }
            if (task.image_coord_scale_back != 1.0f) {
              for (auto& kp : task.keypoints) {
                kp.x *= task.image_coord_scale_back;
                kp.y *= task.image_coord_scale_back;
                kp.s *= task.image_coord_scale_back;
              }
            }
            if (enable_fisheye_mask) {
              const insight::camera::Intrinsics* K = insight::tools::camera_for_image(
                  mask_project, static_cast<int>(task.image_index));
              if (!K)
                K = insight::tools::camera_for_image(mask_project, task.index);
              if (K) {
                const size_t before = task.keypoints.size();
                insight::modules::filter_sift_features(
                    &task.keypoints, &task.descriptors, nullptr, &task.colors, *K, task.image_cols,
                    task.image_rows);
                num_features_matching = static_cast<int>(task.keypoints.size());
                if (before != task.keypoints.size()) {
                  LOG(INFO) << "Fisheye mask [" << index << "]: kept " << task.keypoints.size()
                            << " / " << before << " matching features";
                }
              }
            }
            task.image.release(); // Free original image memory
          }

          // Extract retrieval features from resized image
          if (process_retrieval && !task.image_retrieval.empty()) {
            // Reconfigure for retrieval features (lower count)
            extractor.reconfigure(sift_params_retrieval);

            num_features_retrieval = extractor.extract(
                task.image_retrieval, task.keypoints_retrieval, task.descriptors_retrieval);
            task.image_retrieval_cols = task.image_cols;
            task.image_retrieval_rows = task.image_rows;
            if (store_colors && !task.keypoints_retrieval.empty()) {
              task.colors_retrieval = insight::modules::sample_keypoint_colors_bgr_to_rgb(
                  task.image_retrieval, task.keypoints_retrieval);
            }
            if (task.image_retrieval_coord_scale_back != 1.0f) {
              for (auto& kp : task.keypoints_retrieval) {
                kp.x *= task.image_retrieval_coord_scale_back;
                kp.y *= task.image_retrieval_coord_scale_back;
                kp.s *= task.image_retrieval_coord_scale_back;
              }
            }
            if (enable_fisheye_mask) {
              const insight::camera::Intrinsics* K = insight::tools::camera_for_image(
                  mask_project, static_cast<int>(task.image_index));
              if (!K)
                K = insight::tools::camera_for_image(mask_project, task.index);
              if (K) {
                insight::modules::filter_sift_features(
                    &task.keypoints_retrieval, &task.descriptors_retrieval, nullptr,
                    &task.colors_retrieval, *K, task.image_cols, task.image_rows);
                num_features_retrieval = static_cast<int>(task.keypoints_retrieval.size());
              }
            }
            task.image_retrieval.release(); // Free resized image memory
          }

          auto end = std::chrono::high_resolution_clock::now();
          int exec_time =
              std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

          if (process_matching && num_features_matching == 0) {
            LOG(WARNING) << "No matching features extracted from [" << index << "] - "
                         << task.image_path;
          }
          if (process_retrieval && num_features_retrieval == 0) {
            LOG(WARNING) << "No retrieval features extracted from [" << index << "] - "
                         << task.image_path;
          }

          if (process_matching && process_retrieval) {
            LOG(INFO) << "Extracted [" << index << "] in " << exec_time
                      << "ms: " << num_features_matching << " matching, " << num_features_retrieval
                      << " retrieval features";
          } else if (process_matching) {
            LOG(INFO) << "Extracted " << num_features_matching << " matching features from ["
                      << index << "] in " << exec_time << "ms";
          } else {
            LOG(INFO) << "Extracted " << num_features_retrieval << " retrieval features from ["
                      << index << "] in " << exec_time << "ms";
          }
        });
    // Stage 3: CPU post-processing (normalization, distribution, uint8 conversion)
    Stage postProcessStage(
        "PostProcess", io_threads, IO_QUEUE_SIZE,
        [&image_tasks, use_uint8, enable_nms, normalization, nms_radius, nms_max_per_cell,
         nms_keep_orientation, nfeatures, nfeatures_retrieval, process_matching,
         process_retrieval](int index) {
          auto& task = image_tasks[index];

          // Process matching features
          if (process_matching && !task.keypoints.empty()) {
            // Step 1: Apply normalization (CPU)
            if (normalization == "l2") {
              insight::modules::l2_normalize_descriptors(task.descriptors, 128);
            } else {
              insight::modules::l1_root_normalize_descriptors(task.descriptors, 128);
            }

            if (enable_nms) {
              insight::modules::apply_feature_distribution(
                  task.keypoints, task.descriptors, task.image_cols, task.image_rows,
                  static_cast<int>(nms_radius * 10), // Grid size ~10x radius
                  nms_max_per_cell,                   // Adaptive spatial capacity
                  nms_keep_orientation, &task.colors, nfeatures);
            }

            // Step 3: Convert to uint8 if needed (CPU)
            if (use_uint8) {
              task.descriptors_uchar =
                  insight::modules::convert_descriptors_to_uchar(task.descriptors, 128);
              // Free float descriptors to save memory
              task.descriptors.clear();
              task.descriptors.shrink_to_fit();
            }
          }

          // Process retrieval features
          if (process_retrieval && !task.keypoints_retrieval.empty()) {
            // Step 1: Apply normalization (CPU)
            if (normalization == "l2") {
              insight::modules::l2_normalize_descriptors(task.descriptors_retrieval, 128);
            } else {
              insight::modules::l1_root_normalize_descriptors(task.descriptors_retrieval, 128);
            }

            if (enable_nms) {
              insight::modules::apply_feature_distribution(
                  task.keypoints_retrieval, task.descriptors_retrieval, task.image_retrieval_cols,
                  task.image_retrieval_rows, static_cast<int>(nms_radius * 10),
                  nms_max_per_cell, nms_keep_orientation, &task.colors_retrieval,
                  nfeatures_retrieval);
            }

            // Step 3: Convert to uint8 if needed (CPU)
            if (use_uint8) {
              task.descriptors_uchar_retrieval =
                  insight::modules::convert_descriptors_to_uchar(task.descriptors_retrieval, 128);
              task.descriptors_retrieval.clear();
              task.descriptors_retrieval.shrink_to_fit();
            }
          }
        });

    // Stage 4: Write IDC files (multi-threaded I/O, dual-output support)
    Stage writeStage(
        "WriteIDC", io_threads, IO_QUEUE_SIZE,
        [&output_dir, &output_retrieval_dir, &image_tasks, use_uint8, enable_nms, normalization,
         nms_radius, nms_max_per_cell, nms_keep_orientation, &sift_params, &sift_params_retrieval,
         process_matching, process_retrieval, use_pop_sift, store_colors,
         total_images](int index) {
          auto& task = image_tasks[index];

          // Use image_index for output filename: {image_index}.isat_feat
          std::string base_filename = std::to_string(task.image_index) + ".isat_feat";

          // Helper lambda to write features to file
          auto write_features = [&](const std::string& output_path,
                                    const std::vector<SiftGPU::SiftKeypoint>& keypoints,
                                    const std::vector<float>& descriptors,
                                    const std::vector<unsigned char>& descriptors_uchar,
                                    const std::vector<uint8_t>& colors,
                                    const insight::modules::SiftGPUParams& params,
                                    const std::string& feature_type) {
            if (keypoints.empty())
              return false;

            insight::io::IDCWriter writer(output_path);

            json params_json;
            params_json["nfeatures"] = params.n_max_features;
            params_json["threshold"] = params.d_peak;
            params_json["octaves"] = params.n_octaves;
            params_json["levels"] = params.n_level;
            params_json["adapt_darkness"] = params.adapt_darkness;
            params_json["normalization"] = normalization;
            params_json["uint8"] = use_uint8;
            params_json["store_colors"] = store_colors;
            params_json["nms_enabled"] = enable_nms;
            params_json["feature_type"] = feature_type; // "matching" or "retrieval"
            params_json["extractor_impl"] = use_pop_sift ? "popsift" : "sift_gpu";
            if (enable_nms) {
              params_json["nms_radius"] = nms_radius;
              params_json["nms_max_per_cell"] = nms_max_per_cell;
              params_json["nms_keep_orientation"] = nms_keep_orientation;
            }

            // Create descriptor schema (v1.1)
            insight::io::DescriptorSchema schema;
            schema.feature_type = "sift";
            schema.descriptor_dim = 128;
            schema.descriptor_dtype = use_uint8 ? "uint8" : "float32";
            schema.normalization = normalization;
            schema.quantization_scale = use_uint8 ? 512.0f : 1.0f;

            const bool has_colors = (colors.size() == keypoints.size() * 3);
            const std::string extractor_name = use_pop_sift ? "POP_SIFT" : "SIFT_GPU";
            auto metadata =
                insight::io::create_feature_metadata(task.image_path, extractor_name,
                                                     "1.3", // Version bump for optional colors
                                                     params_json, schema, 0);
            metadata["has_colors"] = has_colors;

            writer.set_metadata(metadata);

            // Add keypoints (x, y, scale, orientation)
            std::vector<float> kpt_data;
            for (const auto& kp : keypoints) {
              kpt_data.push_back(kp.x);
              kpt_data.push_back(kp.y);
              kpt_data.push_back(kp.s);
              kpt_data.push_back(kp.o);
            }

            writer.add_blob("keypoints", kpt_data.data(), kpt_data.size() * sizeof(float),
                            "float32", {(int)keypoints.size(), 4});

            // Add descriptors (uint8 or float32)
            if (use_uint8) {
              writer.add_blob("descriptors", descriptors_uchar.data(),
                              descriptors_uchar.size() * sizeof(unsigned char), "uint8",
                              {(int)keypoints.size(), 128});
            } else {
              writer.add_blob("descriptors", descriptors.data(), descriptors.size() * sizeof(float),
                              "float32", {(int)keypoints.size(), 128});
            }

            if (has_colors) {
              writer.add_blob("colors", colors.data(), colors.size() * sizeof(uint8_t), "uint8",
                              {(int)keypoints.size(), 3});
            }

            return writer.write();
          };

          // Write matching features
          if (process_matching) {
            std::string output_path = (fs::path(output_dir) / base_filename).string();
            if (write_features(output_path, task.keypoints, task.descriptors,
                               task.descriptors_uchar, task.colors, sift_params, "matching")) {
              LOG(INFO) << "Written matching features [" << index << "]: " << output_path;
            }
          }

          // Write retrieval features
          if (process_retrieval) {
            std::string output_path = (fs::path(output_retrieval_dir) / base_filename).string();
            if (write_features(output_path, task.keypoints_retrieval, task.descriptors_retrieval,
                               task.descriptors_uchar_retrieval, task.colors_retrieval,
                               sift_params_retrieval, "retrieval")) {
              LOG(INFO) << "Written retrieval features [" << index << "]: " << output_path;
            }
          }

          // Progress reporting (ISAT_EVENT)
          emitProgress(index + 1, total_images, "Extracting features");

          // Clear memory
          task = ImageTask(); // release all memory
        });

    // Chain stages
    chain(imageLoadStage, siftGPUStage);
    chain(siftGPUStage, postProcessStage);
    chain(postProcessStage, writeStage);
    // Set task counts
    imageLoadStage.setTaskCount(total_images);
    siftGPUStage.setTaskCount(total_images);
    postProcessStage.setTaskCount(total_images);
    writeStage.setTaskCount(total_images);

    // Start processing
    auto start_time = std::chrono::high_resolution_clock::now();

    // Push tasks in background thread, process GPU in main thread
    std::thread push_thread([&]() {
      for (int i = 0; i < total_images; ++i) {
        imageLoadStage.push(i);
      }
    });

    // Run GPU stage in main thread (OpenGL context requirement)
    siftGPUStage.run();

    // Wait for all stages to complete
    push_thread.join();
    imageLoadStage.wait();
    postProcessStage.wait();
    writeStage.wait();

    auto end_time = std::chrono::high_resolution_clock::now();
    extract_total_time_s =
        std::chrono::duration_cast<std::chrono::seconds>(end_time - start_time).count();

    LOG(INFO) << "Feature extraction completed in " << extract_total_time_s << "s";
    LOG(INFO) << "Average time per image: " << (float)extract_total_time_s / total_images << "s";

    if (process_matching) {
      json meta;
      meta["schema"] = "insightat_matching_extract_meta_v1";
      meta["min_matching_features_for_full_peak"] = 10000;
      json arr = json::array();
      int n_low = 0;
      for (int i = 0; i < total_images; ++i) {
        const bool low = matching_used_low_peak[static_cast<size_t>(i)] != 0;
        if (low)
          ++n_low;
        arr.push_back({{"image_index", image_index_snapshot[static_cast<size_t>(i)]},
                       {"low_peak_matching", low}});
      }
      meta["images"] = arr;
      const fs::path meta_path = fs::path(output_dir) / "matching_extract_meta.json";
      std::ofstream mf(meta_path);
      if (mf) {
        mf << meta.dump(2) << "\n";
        LOG(INFO) << "Wrote matching extract meta (" << n_low
                  << " low-peak images): " << meta_path.string();
      } else {
        LOG(WARNING) << "Could not write " << meta_path.string();
      }
    }
  }

  json extract_data = {{"num_images", total_images},
                       {"output_dir", output_dir},
                       {"total_time_s", extract_total_time_s}};
  if (process_matching) {
    extract_data["matching_extract_meta"] =
        (fs::path(output_dir) / "matching_extract_meta.json").string();
  }
  printEvent({{"type", "extract.complete"}, {"ok", true}, {"data", extract_data}});

  return 0;
}
