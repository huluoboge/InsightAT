#include "ba_snapshot.h"

#include "../../io/idc_reader.h"
#include "../../io/idc_writer.h"
#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <system_error>
#include <vector>

#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

namespace insight {
namespace sfm {
namespace {

using json = nlohmann::json;

constexpr int kSchemaVersion = 2;
constexpr double kInf = std::numeric_limits<double>::infinity();

int current_process_id() {
#if defined(_WIN32)
  return _getpid();
#else
  return static_cast<int>(getpid());
#endif
}

bool fail(std::string* error, const std::string& message) {
  if (error)
    *error = message;
  return false;
}

// ─── Legacy (pre-IDC) manifest + binary payload readers ─────────────────────

class Reader {
public:
  explicit Reader(std::istream& stream) : stream_(stream) {}

  bool u8(uint8_t* value) {
    const int c = stream_.get();
    if (c == EOF)
      return false;
    *value = static_cast<uint8_t>(c);
    return true;
  }
  bool u32(uint32_t* value) {
    uint32_t result = 0;
    for (int i = 0; i < 4; ++i) {
      uint8_t byte = 0;
      if (!u8(&byte))
        return false;
      result |= static_cast<uint32_t>(byte) << (8 * i);
    }
    *value = result;
    return true;
  }
  bool i32(int* value) {
    uint32_t raw = 0;
    if (!u32(&raw))
      return false;
    *value = static_cast<int>(static_cast<int32_t>(raw));
    return true;
  }
  bool f64(double* value) {
    uint64_t bits = 0;
    for (int i = 0; i < 8; ++i) {
      uint8_t byte = 0;
      if (!u8(&byte))
        return false;
      bits |= static_cast<uint64_t>(byte) << (8 * i);
    }
    std::memcpy(value, &bits, sizeof(bits));
    return true;
  }
  bool string(std::string* value) {
    uint32_t size = 0;
    if (!u32(&size) || size > kMaxStringBytes)
      return false;
    value->resize(size);
    stream_.read(value->data(), static_cast<std::streamsize>(size));
    return stream_.good();
  }

  static constexpr uint32_t kMaxStringBytes = 16u * 1024u * 1024u;

private:
  std::istream& stream_;
};

template <typename T, typename Fn>
bool read_vector(Reader* reader, std::vector<T>* values, Fn read_value) {
  uint32_t size = 0;
  if (!reader->u32(&size) || size > 100000000u)
    return false;
  values->resize(size);
  for (T& value : *values) {
    if (!read_value(&value))
      return false;
  }
  return true;
}

bool read_bool_vector(Reader* reader, std::vector<bool>* values) {
  uint32_t size = 0;
  if (!reader->u32(&size) || size > 100000000u)
    return false;
  values->assign(size, false);
  for (uint32_t i = 0; i < size; ++i) {
    uint8_t raw = 0;
    if (!reader->u8(&raw))
      return false;
    (*values)[i] = raw != 0;
  }
  return true;
}

bool read_intrinsics(Reader* reader, camera::Intrinsics* camera) {
  return reader->f64(&camera->fx) && reader->f64(&camera->fy) && reader->f64(&camera->cx) &&
         reader->f64(&camera->cy) && reader->i32(&camera->width) && reader->i32(&camera->height) &&
         reader->f64(&camera->k1) && reader->f64(&camera->k2) && reader->f64(&camera->k3) &&
         reader->f64(&camera->p1) && reader->f64(&camera->p2);
}

bool read_rotation(Reader* reader, Eigen::Matrix3d* rotation) {
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      if (!reader->f64(&(*rotation)(row, col)))
        return false;
  return true;
}

bool read_vector3(Reader* reader, Eigen::Vector3d* vector) {
  return reader->f64(&vector->x()) && reader->f64(&vector->y()) && reader->f64(&vector->z());
}

bool read_observation(Reader* reader, BAObservation* observation) {
  return reader->i32(&observation->image_index) && reader->i32(&observation->point_index) &&
         reader->i32(&observation->observation_id) && reader->f64(&observation->u) &&
         reader->f64(&observation->v) && reader->f64(&observation->std_sigma_obs_px);
}

bool read_distance_prior(Reader* reader, BACameraDistancePrior* prior) {
  return reader->i32(&prior->image_index_a) && reader->i32(&prior->image_index_b) &&
         reader->f64(&prior->distance_m) && reader->f64(&prior->weight);
}

template <typename Problem> bool read_common_arrays(Reader* reader, Problem* problem) {
  return read_vector(reader, &problem->cameras,
                     [&](camera::Intrinsics* camera) { return read_intrinsics(reader, camera); }) &&
         read_vector(reader, &problem->poses_R,
                     [&](Eigen::Matrix3d* rotation) { return read_rotation(reader, rotation); }) &&
         read_vector(reader, &problem->poses_C,
                     [&](Eigen::Vector3d* center) { return read_vector3(reader, center); }) &&
         read_vector(reader, &problem->points3d,
                     [&](Eigen::Vector3d* point) { return read_vector3(reader, point); }) &&
         read_vector(
             reader, &problem->observations,
             [&](BAObservation* observation) { return read_observation(reader, observation); }) &&
         read_vector(reader, &problem->image_camera_index,
                     [&](int* value) { return reader->i32(value); }) &&
         read_bool_vector(reader, &problem->fix_pose) &&
         read_vector(reader, &problem->fix_intrinsics_flags,
                     [&](uint32_t* value) { return reader->u32(value); }) &&
         read_bool_vector(reader, &problem->fix_point) &&
         read_vector(reader, &problem->camera_total_obs,
                     [&](int* value) { return reader->i32(value); }) &&
         read_vector(reader, &problem->camera_distance_priors, [&](BACameraDistancePrior* prior) {
           return read_distance_prior(reader, prior);
         });
}

bool read_problem(Reader* reader, BAProblem* problem) {
  std::string magic;
  if (!reader->string(&magic) || magic != "ISAT_BA_PROBLEM_V1" ||
      !read_common_arrays(reader, problem))
    return false;
  uint8_t optimize = 0;
  if (!reader->u8(&optimize) || !reader->f64(&problem->focal_prior_weight) ||
      !reader->f64(&problem->huber_loss_delta) || !reader->f64(&problem->tikhonov_lambda) ||
      !reader->i32(&problem->relax_intrinsics_obs_threshold))
    return false;
  problem->optimize_intrinsics = optimize != 0;
  return true;
}

// The pre-BAProblem payload also stored solver options; they are discarded.
bool read_legacy_input(Reader* reader, BAInput* input) {
  std::string magic;
  if (!reader->string(&magic) || magic != "ISAT_BA_INPUT_V1" || !read_common_arrays(reader, input))
    return false;
  uint8_t optimize = 0;
  uint8_t ignored_allow = 0;
  int ignored_backend = 0;
  if (!reader->u8(&optimize) || !reader->u8(&ignored_allow) ||
      !reader->f64(&input->focal_prior_weight) || !reader->f64(&input->huber_loss_delta) ||
      !reader->i32(&input->solver_max_num_iterations) ||
      !reader->f64(&input->solver_gradient_tolerance) ||
      !reader->f64(&input->solver_function_tolerance) ||
      !reader->f64(&input->solver_parameter_tolerance) ||
      !reader->i32(&input->solver_dense_schur_max_variable_cams) ||
      !reader->i32(&input->num_threads) || !reader->f64(&input->tikhonov_lambda) ||
      !reader->i32(&input->relax_intrinsics_obs_threshold) || !reader->i32(&ignored_backend))
    return false;
  input->optimize_intrinsics = optimize != 0;
  return true;
}

bool read_result(Reader* reader, BAResult* result) {
  std::string magic;
  uint8_t success = 0;
  if (!reader->string(&magic) || magic != "ISAT_BA_RESULT_V1" || !reader->u8(&success))
    return false;
  result->success = success != 0;
  return read_vector(reader, &result->poses_R,
                     [&](Eigen::Matrix3d* rotation) { return read_rotation(reader, rotation); }) &&
         read_vector(reader, &result->poses_C,
                     [&](Eigen::Vector3d* center) { return read_vector3(reader, center); }) &&
         read_vector(reader, &result->points3d,
                     [&](Eigen::Vector3d* point) { return read_vector3(reader, point); }) &&
         read_vector(reader, &result->cameras,
                     [&](camera::Intrinsics* camera) { return read_intrinsics(reader, camera); }) &&
         reader->f64(&result->rmse_px) && reader->i32(&result->num_residuals);
}

uint64_t fnv1a_file(const std::filesystem::path& path) {
  std::ifstream stream(path, std::ios::binary);
  uint64_t hash = 1469598103934665603ull;
  char buffer[8192];
  while (stream.read(buffer, sizeof(buffer)) || stream.gcount() > 0) {
    for (std::streamsize i = 0; i < stream.gcount(); ++i) {
      hash ^= static_cast<uint8_t>(buffer[i]);
      hash *= 1099511628211ull;
    }
  }
  return hash;
}

bool read_legacy_manifest_snapshot(const std::filesystem::path& directory, BAProblem* problem,
                                   BAResult* reference, BASnapshotMetadata* metadata);

// ─── Metadata ────────────────────────────────────────────────────────────────

json metadata_to_json(const BASnapshotMetadata& metadata) {
  json tags = json::object();
  for (const auto& [key, value] : metadata.tags)
    tags[key] = value;
  return {{"snapshot_id", metadata.snapshot_id},
          {"run_id", metadata.run_id},
          {"problem_kind", metadata.problem_kind},
          {"pipeline_stage", metadata.pipeline_stage},
          {"sfm_iteration", metadata.sfm_iteration},
          {"registered_images", metadata.registered_images},
          {"ba_call", metadata.ba_call},
          {"outlier_round", metadata.outlier_round},
          {"reference_is_ceres", metadata.reference_is_ceres},
          {"tags", std::move(tags)}};
}

void metadata_from_json(const json& value, BASnapshotMetadata* metadata) {
  metadata->snapshot_id = value.value("snapshot_id", "");
  metadata->run_id = value.value("run_id", "");
  metadata->problem_kind = value.value("problem_kind", "");
  metadata->pipeline_stage = value.value("pipeline_stage", "");
  metadata->sfm_iteration = value.value("sfm_iteration", -1);
  metadata->registered_images = value.value("registered_images", -1);
  metadata->ba_call = value.value("ba_call", -1);
  metadata->outlier_round = value.value("outlier_round", -1);
  metadata->reference_is_ceres = value.value("reference_is_ceres", false);
  metadata->tags.clear();
  if (value.contains("tags") && value["tags"].is_object()) {
    for (auto it = value["tags"].begin(); it != value["tags"].end(); ++it)
      metadata->tags[it.key()] = it.value().get<std::string>();
  }
}

// ─── IDC blob helpers ────────────────────────────────────────────────────────

template <typename T>
void add_blob(insight::io::IDCWriter* writer, const std::string& name, const std::vector<T>& values,
              const std::string& dtype, const std::vector<int>& shape) {
  static const uint8_t empty_value = 0;
  const void* data = values.empty() ? static_cast<const void*>(&empty_value)
                                    : static_cast<const void*>(values.data());
  writer->add_blob(name, data, values.size() * sizeof(T), dtype, shape);
}

template <typename T>
bool read_blob(insight::io::IDCReader& reader, const std::string& name, size_t expected_size,
               std::vector<T>* values) {
  if (!reader.has_blob(name)) {
    values->clear();
    return expected_size == 0;
  }
  *values = reader.read_blob<T>(name);
  return values->size() == expected_size;
}

size_t blob_dim0(const insight::io::IDCReader& reader, const std::string& name) {
  if (!reader.has_blob(name))
    return 0;
  const json descriptor = reader.get_blob_descriptor(name);
  if (!descriptor.is_object() || !descriptor.contains("shape") || !descriptor["shape"].is_array() ||
      descriptor["shape"].empty())
    return 0;
  const int dimension = descriptor["shape"][0].get<int>();
  return dimension > 0 ? static_cast<size_t>(dimension) : 0;
}

int as_int(size_t value) { return static_cast<int>(value); }

std::vector<double> flatten_rotations(const std::vector<Eigen::Matrix3d>& rotations) {
  std::vector<double> values;
  values.reserve(rotations.size() * 9);
  for (const auto& rotation : rotations)
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        values.push_back(rotation(row, col));
  return values;
}

std::vector<double> flatten_vectors(const std::vector<Eigen::Vector3d>& vectors) {
  std::vector<double> values;
  values.reserve(vectors.size() * 3);
  for (const auto& vector : vectors)
    values.insert(values.end(), {vector.x(), vector.y(), vector.z()});
  return values;
}

bool unflatten_rotations(const std::vector<double>& values,
                         std::vector<Eigen::Matrix3d>* rotations) {
  if (values.size() != rotations->size() * 9)
    return false;
  for (size_t i = 0; i < rotations->size(); ++i)
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        (*rotations)[i](row, col) = values[i * 9 + row * 3 + col];
  return true;
}

bool unflatten_vectors(const std::vector<double>& values, std::vector<Eigen::Vector3d>* vectors) {
  if (values.size() != vectors->size() * 3)
    return false;
  for (size_t i = 0; i < vectors->size(); ++i)
    (*vectors)[i] = Eigen::Vector3d(values[i * 3], values[i * 3 + 1], values[i * 3 + 2]);
  return true;
}

template <size_t N>
std::vector<double> flatten_arrays(const std::vector<std::array<double, N>>& arrays) {
  std::vector<double> values;
  values.reserve(arrays.size() * N);
  for (const auto& array : arrays)
    values.insert(values.end(), array.begin(), array.end());
  return values;
}

template <typename T, size_t N>
bool unflatten_arrays(const std::vector<T>& values, std::vector<std::array<T, N>>* arrays) {
  if (values.size() != arrays->size() * N)
    return false;
  for (size_t i = 0; i < arrays->size(); ++i)
    for (size_t j = 0; j < N; ++j)
      (*arrays)[i][j] = values[i * N + j];
  return true;
}

BAFactorGraph::IntrinsicsBlock intrinsics_to_block(const camera::Intrinsics& camera) {
  return {camera.fx, camera.fx != 0.0 ? camera.fy / camera.fx : 1.0,
          camera.cx, camera.cy,
          camera.k1, camera.k2,
          camera.k3, camera.p1,
          camera.p2, camera.k4};
}

camera::Intrinsics
block_to_intrinsics(const BAFactorGraph::IntrinsicsBlock& block,
                    const std::array<int, 2>& image_size,
                    camera::CameraModelType model = camera::CameraModelType::kBrownConrady,
                    double theta_max = 0.0) {
  camera::Intrinsics camera;
  camera.fx = block[kFx];
  camera.fy = block[kSigma] * block[kFx];
  camera.cx = block[kCx];
  camera.cy = block[kCy];
  camera.k1 = block[kK1];
  camera.k2 = block[kK2];
  camera.k3 = block[kK3];
  camera.p1 = block[kP1];
  camera.p2 = block[kP2];
  camera.k4 = block[kK4];
  camera.width = image_size[0];
  camera.height = image_size[1];
  camera.model = model;
  camera.theta_max = theta_max;
  return camera;
}

camera::CameraModelType graph_camera_model(const BAFactorGraph& graph, size_t index) {
  if (index < graph.intrinsics_camera_model.size())
    return static_cast<camera::CameraModelType>(graph.intrinsics_camera_model[index]);
  return camera::CameraModelType::kBrownConrady;
}

double graph_theta_max(const BAFactorGraph& graph, size_t index) {
  return index < graph.intrinsics_theta_max.size() ? graph.intrinsics_theta_max[index] : 0.0;
}

size_t blob_dim1(const insight::io::IDCReader& reader, const std::string& name) {
  if (!reader.has_blob(name))
    return 0;
  const json descriptor = reader.get_blob_descriptor(name);
  if (!descriptor.is_object() || !descriptor.contains("shape") || !descriptor["shape"].is_array() ||
      descriptor["shape"].size() < 2)
    return 0;
  const int dimension = descriptor["shape"][1].get<int>();
  return dimension > 0 ? static_cast<size_t>(dimension) : 0;
}

bool expand_intrinsics_columns(const std::vector<double>& values, size_t n_cam, size_t cols,
                               std::vector<BAFactorGraph::IntrinsicsBlock>* blocks) {
  if ((cols != 9 && cols != static_cast<size_t>(kAnalyticIntrCount)) ||
      values.size() != n_cam * cols)
    return false;
  blocks->assign(n_cam, BAFactorGraph::IntrinsicsBlock{});
  for (size_t c = 0; c < n_cam; ++c) {
    for (size_t k = 0; k < cols; ++k)
      (*blocks)[c][k] = values[c * cols + k];
    if (cols == 9)
      (*blocks)[c][kK4] = 0.0;
  }
  return true;
}

BAFactorGraph::IntrinsicsBlock bounds_block(bool relaxed, bool lower) {
  BAFactorGraph::IntrinsicsBlock lo{};
  BAFactorGraph::IntrinsicsBlock hi{};
  analytic_intrinsics_bounds(relaxed, lo.data(), hi.data());
  return lower ? lo : hi;
}

BAFactorGraph::IntrinsicsBlock filled_block(double value) {
  BAFactorGraph::IntrinsicsBlock block{};
  block.fill(value);
  return block;
}

// ─── v2 descriptor ───────────────────────────────────────────────────────────

json graph_descriptor(const BAFactorGraph& graph) {
  json descriptor = {
      {"variables",
       {{"intrinsics",
         {{"count", graph.intrinsics.size()},
          {"parameters", {"fx", "aspect", "cx", "cy", "k1", "k2", "k3", "p1", "p2", "k4"}},
          {"model", "per_camera"},
          {"theta_max", "0 selects the default front hemisphere"},
          {"fixed_mask", "bit i set = parameter i is constant"}}},
        {"poses",
         {{"count", graph.pose_R.size()},
          {"convention", "x_cam = R * (X_world - C)"},
          {"gauge_anchor_added", graph.gauge_anchor_added}}},
        {"points", {{"count", graph.points.size()}}}}},
      {"factors",
       {{"reprojection",
         {{"count", graph.reprojection.size()},
          {"residual_dim", 2},
          {"variables", {"intrinsics", "pose", "point"}},
          {"residual", "(project(intrinsics, pose, point) - measurement) / sigma_px"},
          {"loss", {{"type", "huber"}, {"delta", graph.huber_delta}}}}},
        {"focal_prior",
         {{"count", graph.focal_priors.size()},
          {"residual_dim", 1},
          {"variables", {"intrinsics"}},
          {"residual", "sqrt(weight) * (fx - target_fx)"},
          {"loss", {{"type", "none"}}}}},
        {"center_distance_prior",
         {{"count", graph.center_distance_priors.size()},
          {"residual_dim", 1},
          {"variables", {"pose", "pose"}},
          {"residual", "sqrt(weight) * (||C_a - C_b|| - distance) / distance"},
          {"loss", {{"type", "none"}}}}},
        {"tikhonov_pose",
         {{"count", graph.tikhonov_poses.size()},
          {"residual_dim", 7},
          {"variables", {"pose"}},
          {"lambda", graph.tikhonov_lambda},
          {"parameterization", "[qx, qy, qz, qw, Cx, Cy, Cz]"},
          {"residual", "sqrt(lambda) * (x - x_initial)"},
          {"loss", {{"type", "none"}}}}},
        {"tikhonov_intrinsics",
         {{"count", graph.tikhonov_intrinsics.size()},
          {"residual_dim", kAnalyticIntrCount},
          {"variables", {"intrinsics"}},
          {"lambda", graph.tikhonov_lambda},
          {"parameterization", "[fx, aspect, cx, cy, k1, k2, k3, p1, p2, k4]"},
          {"residual", "sqrt(lambda) * (x - x_initial)"},
          {"loss", {{"type", "none"}}}}}}},
      {"objective", "0.5 * sum(loss(||r||^2))"}};
  if (graph.focal_prior_mode == BAFocalPriorMode::kRelative) {
    auto& focal = descriptor["factors"]["focal_prior"];
    focal["version"] = 1;
    focal["mode"] = "relative";
    focal["residual"] = "sqrt(weight) * (fx - target_fx) / target_fx";
  }
  if (graph.result_mode != BAResultMode::kAuto) {
    descriptor["result_mode"] =
        graph.result_mode == BAResultMode::kCameraAware ? "camera_aware" : "legacy";
  }
  return descriptor;
}

void add_graph_blobs(insight::io::IDCWriter* writer, const BAFactorGraph& graph) {
  const int n_cam = as_int(graph.intrinsics.size());
  const int n_pose = as_int(graph.pose_R.size());
  const int n_point = as_int(graph.points.size());
  const int k = kAnalyticIntrCount;

  add_blob(writer, "variables/intrinsics/values", flatten_arrays(graph.intrinsics), "float64",
           {n_cam, k});
  std::vector<int32_t> image_size;
  for (const auto& size : graph.intrinsics_image_size)
    image_size.insert(image_size.end(), {size[0], size[1]});
  add_blob(writer, "variables/intrinsics/image_size", image_size, "int32", {n_cam, 2});
  std::vector<uint8_t> camera_model = graph.intrinsics_camera_model;
  camera_model.resize(static_cast<size_t>(n_cam),
                      static_cast<uint8_t>(camera::CameraModelType::kBrownConrady));
  add_blob(writer, "variables/intrinsics/camera_model", camera_model, "uint8", {n_cam});
  std::vector<double> theta_max = graph.intrinsics_theta_max;
  theta_max.resize(static_cast<size_t>(n_cam), 0.0);
  add_blob(writer, "variables/intrinsics/theta_max", theta_max, "float64", {n_cam});
  add_blob(writer, "variables/intrinsics/fixed_mask", graph.intrinsics_fixed_mask, "uint32",
           {n_cam});
  add_blob(writer, "variables/intrinsics/lower", flatten_arrays(graph.intrinsics_lower), "float64",
           {n_cam, k});
  add_blob(writer, "variables/intrinsics/upper", flatten_arrays(graph.intrinsics_upper), "float64",
           {n_cam, k});
  if (graph.original_cameras.size() == graph.intrinsics.size() && !graph.original_cameras.empty()) {
    std::vector<double> metadata;
    metadata.reserve(graph.original_cameras.size() * 6);
    for (const auto& c : graph.original_cameras) {
      metadata.insert(metadata.end(),
                      {static_cast<double>(c.source), c.allow_refinement ? 1.0 : 0.0, c.fov_deg,
                       c.image_circle_cx, c.image_circle_cy, c.image_circle_radius});
    }
    add_blob(writer, "variables/intrinsics/camera_metadata", metadata, "float64", {n_cam, 6});
  }

  add_blob(writer, "variables/poses/rotation", flatten_rotations(graph.pose_R), "float64",
           {n_pose, 3, 3});
  add_blob(writer, "variables/poses/center", flatten_vectors(graph.pose_C), "float64", {n_pose, 3});
  std::vector<int32_t> pose_camera(graph.pose_camera.begin(), graph.pose_camera.end());
  add_blob(writer, "variables/poses/camera", pose_camera, "int32", {n_pose});
  add_blob(writer, "variables/poses/fixed", graph.pose_fixed, "uint8", {n_pose});

  add_blob(writer, "variables/points/xyz", flatten_vectors(graph.points), "float64", {n_point, 3});
  add_blob(writer, "variables/points/fixed", graph.point_fixed, "uint8", {n_point});

  const int n_reproj = as_int(graph.reprojection.size());
  std::vector<int32_t> reproj_vars, reproj_ids;
  std::vector<double> reproj_measurement, reproj_sigma, reproj_source_sigma;
  for (const auto& f : graph.reprojection) {
    reproj_vars.insert(reproj_vars.end(), {f.intrinsics, f.pose, f.point});
    reproj_ids.push_back(f.observation_id);
    reproj_measurement.insert(reproj_measurement.end(), {f.u, f.v});
    reproj_sigma.push_back(f.sigma_px);
    reproj_source_sigma.push_back(f.source_sigma_px);
  }
  add_blob(writer, "factors/reprojection/variables", reproj_vars, "int32", {n_reproj, 3});
  add_blob(writer, "factors/reprojection/measurement", reproj_measurement, "float64",
           {n_reproj, 2});
  add_blob(writer, "factors/reprojection/sigma_px", reproj_sigma, "float64", {n_reproj});
  add_blob(writer, "factors/reprojection/source_sigma_px", reproj_source_sigma, "float64",
           {n_reproj});
  add_blob(writer, "factors/reprojection/observation_id", reproj_ids, "int32", {n_reproj});

  const int n_focal = as_int(graph.focal_priors.size());
  std::vector<int32_t> focal_vars;
  std::vector<double> focal_values;
  for (const auto& f : graph.focal_priors) {
    focal_vars.push_back(f.intrinsics);
    focal_values.insert(focal_values.end(), {f.target_fx, f.weight});
  }
  add_blob(writer, "factors/focal_prior/variables", focal_vars, "int32", {n_focal, 1});
  add_blob(writer, "factors/focal_prior/values", focal_values, "float64", {n_focal, 2});

  const int n_dist = as_int(graph.center_distance_priors.size());
  std::vector<int32_t> dist_vars;
  std::vector<double> dist_values;
  for (const auto& f : graph.center_distance_priors) {
    dist_vars.insert(dist_vars.end(), {f.pose_a, f.pose_b});
    dist_values.insert(dist_values.end(), {f.distance, f.weight});
  }
  add_blob(writer, "factors/center_distance_prior/variables", dist_vars, "int32", {n_dist, 2});
  add_blob(writer, "factors/center_distance_prior/values", dist_values, "float64", {n_dist, 2});

  std::vector<int32_t> tik_pose(graph.tikhonov_poses.begin(), graph.tikhonov_poses.end());
  std::vector<int32_t> tik_intr(graph.tikhonov_intrinsics.begin(), graph.tikhonov_intrinsics.end());
  add_blob(writer, "factors/tikhonov_pose/variables", tik_pose, "int32",
           {as_int(tik_pose.size()), 1});
  add_blob(writer, "factors/tikhonov_intrinsics/variables", tik_intr, "int32",
           {as_int(tik_intr.size()), 1});
}

void add_reference_blobs(insight::io::IDCWriter* writer, const BAResult& result) {
  std::vector<uint8_t> success = {static_cast<uint8_t>(result.success ? 1 : 0)};
  std::vector<BAFactorGraph::IntrinsicsBlock> intrinsics;
  for (const auto& camera : result.cameras)
    intrinsics.push_back(intrinsics_to_block(camera));
  add_blob(writer, "reference/success", success, "uint8", {1});
  add_blob(writer, "reference/intrinsics/values", flatten_arrays(intrinsics), "float64",
           {as_int(intrinsics.size()), kAnalyticIntrCount});
  add_blob(writer, "reference/poses/rotation", flatten_rotations(result.poses_R), "float64",
           {as_int(result.poses_R.size()), 3, 3});
  add_blob(writer, "reference/poses/center", flatten_vectors(result.poses_C), "float64",
           {as_int(result.poses_C.size()), 3});
  add_blob(writer, "reference/points/xyz", flatten_vectors(result.points3d), "float64",
           {as_int(result.points3d.size()), 3});
}

bool write_ba_graph_idc(const std::filesystem::path& path, const BAFactorGraph& graph,
                        const BAResult* reference, const BASnapshotMetadata& metadata) {
  insight::io::IDCWriter writer(path.string());
  json descriptor = metadata_to_json(metadata);
  descriptor["format"] = "isat_ba_problem";
  descriptor["schema_version"] = kSchemaVersion;
  descriptor["task_type"] = "bundle_adjustment_problem";
  descriptor["container"] = "isat_idc";
  descriptor.update(graph_descriptor(graph));
  descriptor["reference_present"] = reference != nullptr;
  if (reference) {
    descriptor["reference"] = {
        {"rmse_px", reference->rmse_px},
        {"num_residuals", reference->num_residuals},
        {"rmse_definition", "sqrt(2 * objective / total residual dimension), all factors"}};
  }
  writer.set_metadata(descriptor);
  add_graph_blobs(&writer, graph);
  if (reference)
    add_reference_blobs(&writer, *reference);
  return writer.write();
}

size_t json_count(const json& descriptor, const char* section, const char* name) {
  return descriptor.value(section, json::object()).value(name, json::object()).value("count", 0u);
}

bool read_ba_graph_idc(insight::io::IDCReader& reader, BAFactorGraph* graph, BAResult* reference) {
  const json& descriptor = reader.get_metadata();
  const size_t n_cam = json_count(descriptor, "variables", "intrinsics");
  const size_t n_pose = json_count(descriptor, "variables", "poses");
  const size_t n_point = json_count(descriptor, "variables", "points");
  const size_t k = kAnalyticIntrCount;
  const json factors = descriptor.value("factors", json::object());
  static const std::set<std::string> kKnownFactors = {"reprojection", "focal_prior",
                                                      "center_distance_prior", "tikhonov_pose",
                                                      "tikhonov_intrinsics"};
  for (auto it = factors.begin(); it != factors.end(); ++it) {
    if (!kKnownFactors.count(it.key())) {
      LOG(WARNING) << "BA snapshot uses unknown factor type: " << it.key();
      return false;
    }
  }

  *graph = BAFactorGraph{};
  graph->intrinsics.resize(n_cam);
  graph->intrinsics_image_size.resize(n_cam);
  graph->intrinsics_camera_model.assign(
      n_cam, static_cast<uint8_t>(camera::CameraModelType::kBrownConrady));
  graph->intrinsics_theta_max.assign(n_cam, 0.0);
  graph->intrinsics_lower.resize(n_cam);
  graph->intrinsics_upper.resize(n_cam);
  graph->pose_R.resize(n_pose);
  graph->pose_C.resize(n_pose);
  graph->points.resize(n_point);
  graph->gauge_anchor_added = descriptor.value("variables", json::object())
                                  .value("poses", json::object())
                                  .value("gauge_anchor_added", false);

  std::vector<double> values, lower, upper, rotations, centers, xyz, theta_max;
  std::vector<int32_t> image_size, pose_camera;
  std::vector<uint8_t> camera_model;
  const size_t cols = blob_dim1(reader, "variables/intrinsics/values");
  if (cols != 9 && cols != k)
    return false;
  if (!read_blob(reader, "variables/intrinsics/values", n_cam * cols, &values) ||
      !expand_intrinsics_columns(values, n_cam, cols, &graph->intrinsics) ||
      !read_blob(reader, "variables/intrinsics/image_size", n_cam * 2, &image_size) ||
      !unflatten_arrays(image_size, &graph->intrinsics_image_size) ||
      !read_blob(reader, "variables/intrinsics/fixed_mask", n_cam, &graph->intrinsics_fixed_mask) ||
      !read_blob(reader, "variables/intrinsics/lower",
                 n_cam * blob_dim1(reader, "variables/intrinsics/lower"), &lower) ||
      !expand_intrinsics_columns(lower, n_cam, blob_dim1(reader, "variables/intrinsics/lower"),
                                 &graph->intrinsics_lower) ||
      !read_blob(reader, "variables/intrinsics/upper",
                 n_cam * blob_dim1(reader, "variables/intrinsics/upper"), &upper) ||
      !expand_intrinsics_columns(upper, n_cam, blob_dim1(reader, "variables/intrinsics/upper"),
                                 &graph->intrinsics_upper) ||
      !read_blob(reader, "variables/poses/rotation", n_pose * 9, &rotations) ||
      !unflatten_rotations(rotations, &graph->pose_R) ||
      !read_blob(reader, "variables/poses/center", n_pose * 3, &centers) ||
      !unflatten_vectors(centers, &graph->pose_C) ||
      !read_blob(reader, "variables/poses/camera", n_pose, &pose_camera) ||
      !read_blob(reader, "variables/poses/fixed", n_pose, &graph->pose_fixed) ||
      !read_blob(reader, "variables/points/xyz", n_point * 3, &xyz) ||
      !unflatten_vectors(xyz, &graph->points) ||
      !read_blob(reader, "variables/points/fixed", n_point, &graph->point_fixed))
    return false;
  graph->pose_camera.assign(pose_camera.begin(), pose_camera.end());
  if (reader.has_blob("variables/intrinsics/camera_model")) {
    if (!read_blob(reader, "variables/intrinsics/camera_model", n_cam, &camera_model))
      return false;
    graph->intrinsics_camera_model = camera_model;
  }
  if (reader.has_blob("variables/intrinsics/theta_max")) {
    if (!read_blob(reader, "variables/intrinsics/theta_max", n_cam, &theta_max))
      return false;
    graph->intrinsics_theta_max = theta_max;
  }
  if (descriptor.contains("result_mode")) {
    const auto& mode = descriptor["result_mode"];
    if (mode == "legacy")
      graph->result_mode = BAResultMode::kLegacy;
    else if (mode == "camera_aware")
      graph->result_mode = BAResultMode::kCameraAware;
    else
      return false;
  }
  {
    const json focal = factors.value("focal_prior", json::object());
    if (focal.contains("mode") || focal.contains("version")) {
      if (!focal.contains("version") || focal["version"] != 1 || !focal.contains("mode"))
        return false;
      if (focal["mode"] == "pixels")
        graph->focal_prior_mode = BAFocalPriorMode::kPixels;
      else if (focal["mode"] == "relative")
        graph->focal_prior_mode = BAFocalPriorMode::kRelative;
      else
        return false;
    }
  }
  if (reader.has_blob("variables/intrinsics/camera_metadata")) {
    std::vector<double> metadata;
    if (!read_blob(reader, "variables/intrinsics/camera_metadata", n_cam * 6, &metadata))
      return false;
    graph->original_cameras.resize(n_cam);
    for (size_t c = 0; c < n_cam; ++c) {
      const double* m = metadata.data() + c * 6;
      if (!(m[0] >= 0.0 && m[0] <= static_cast<double>(camera::IntrinsicsSource::kImported)) ||
          m[0] != std::floor(m[0]) || (m[1] != 0.0 && m[1] != 1.0))
        return false;
      auto& original = graph->original_cameras[c];
      original = block_to_intrinsics(graph->intrinsics[c], graph->intrinsics_image_size[c],
                                     graph_camera_model(*graph, c), graph_theta_max(*graph, c));
      original.source = static_cast<camera::IntrinsicsSource>(static_cast<uint8_t>(m[0]));
      original.allow_refinement = m[1] != 0.0;
      original.fov_deg = m[2];
      original.image_circle_cx = m[3];
      original.image_circle_cy = m[4];
      original.image_circle_radius = m[5];
    }
  }
  if (cols == 9) {
    const auto tight_lo = bounds_block(false, true), tight_hi = bounds_block(false, false);
    const auto relax_lo = bounds_block(true, true), relax_hi = bounds_block(true, false);
    for (size_t c = 0; c < n_cam; ++c) {
      graph->intrinsics_fixed_mask[c] |= static_cast<uint32_t>(kFixIntrK4);
      auto match9 = [](const BAFactorGraph::IntrinsicsBlock& a,
                       const BAFactorGraph::IntrinsicsBlock& b) {
        for (int i = 0; i < 9; ++i) {
          if (a[static_cast<size_t>(i)] != b[static_cast<size_t>(i)])
            return false;
        }
        return true;
      };
      if (match9(graph->intrinsics_lower[c], tight_lo) &&
          match9(graph->intrinsics_upper[c], tight_hi)) {
        graph->intrinsics_lower[c] = tight_lo;
        graph->intrinsics_upper[c] = tight_hi;
      } else if (match9(graph->intrinsics_lower[c], relax_lo) &&
                 match9(graph->intrinsics_upper[c], relax_hi)) {
        graph->intrinsics_lower[c] = relax_lo;
        graph->intrinsics_upper[c] = relax_hi;
      } else {
        graph->intrinsics_lower[c][kK4] = graph->intrinsics_lower[c][0];
        graph->intrinsics_upper[c][kK4] = graph->intrinsics_upper[c][0];
      }
    }
  }

  const size_t n_reproj = json_count(descriptor, "factors", "reprojection");
  graph->huber_delta = factors.value("reprojection", json::object())
                           .value("loss", json::object())
                           .value("delta", 4.0);
  std::vector<int32_t> reproj_vars, reproj_ids;
  std::vector<double> measurement, sigma, source_sigma;
  if (!read_blob(reader, "factors/reprojection/variables", n_reproj * 3, &reproj_vars) ||
      !read_blob(reader, "factors/reprojection/measurement", n_reproj * 2, &measurement) ||
      !read_blob(reader, "factors/reprojection/sigma_px", n_reproj, &sigma) ||
      !read_blob(reader, "factors/reprojection/source_sigma_px", n_reproj, &source_sigma) ||
      !read_blob(reader, "factors/reprojection/observation_id", n_reproj, &reproj_ids))
    return false;
  graph->reprojection.resize(n_reproj);
  for (size_t i = 0; i < n_reproj; ++i) {
    auto& f = graph->reprojection[i];
    f.intrinsics = reproj_vars[i * 3];
    f.pose = reproj_vars[i * 3 + 1];
    f.point = reproj_vars[i * 3 + 2];
    f.observation_id = reproj_ids[i];
    f.u = measurement[i * 2];
    f.v = measurement[i * 2 + 1];
    f.sigma_px = sigma[i];
    f.source_sigma_px = source_sigma[i];
  }

  const size_t n_focal = json_count(descriptor, "factors", "focal_prior");
  std::vector<int32_t> focal_vars;
  std::vector<double> focal_values;
  if (!read_blob(reader, "factors/focal_prior/variables", n_focal, &focal_vars) ||
      !read_blob(reader, "factors/focal_prior/values", n_focal * 2, &focal_values))
    return false;
  for (size_t i = 0; i < n_focal; ++i)
    graph->focal_priors.push_back({focal_vars[i], focal_values[i * 2], focal_values[i * 2 + 1]});

  const size_t n_dist = json_count(descriptor, "factors", "center_distance_prior");
  std::vector<int32_t> dist_vars;
  std::vector<double> dist_values;
  if (!read_blob(reader, "factors/center_distance_prior/variables", n_dist * 2, &dist_vars) ||
      !read_blob(reader, "factors/center_distance_prior/values", n_dist * 2, &dist_values))
    return false;
  for (size_t i = 0; i < n_dist; ++i)
    graph->center_distance_priors.push_back(
        {dist_vars[i * 2], dist_vars[i * 2 + 1], dist_values[i * 2], dist_values[i * 2 + 1]});

  graph->tikhonov_lambda = factors.value("tikhonov_pose", json::object()).value("lambda", 0.0);
  std::vector<int32_t> tik_pose, tik_intr;
  if (!read_blob(reader, "factors/tikhonov_pose/variables",
                 json_count(descriptor, "factors", "tikhonov_pose"), &tik_pose) ||
      !read_blob(reader, "factors/tikhonov_intrinsics/variables",
                 json_count(descriptor, "factors", "tikhonov_intrinsics"), &tik_intr))
    return false;
  graph->tikhonov_poses.assign(tik_pose.begin(), tik_pose.end());
  graph->tikhonov_intrinsics.assign(tik_intr.begin(), tik_intr.end());

  if (reference && descriptor.value("reference_present", false)) {
    const json reference_metadata = descriptor.value("reference", json::object());
    const size_t ref_cam = blob_dim0(reader, "reference/intrinsics/values");
    const size_t ref_cols = blob_dim1(reader, "reference/intrinsics/values");
    std::vector<uint8_t> success;
    std::vector<double> ref_intr, ref_rot, ref_center, ref_xyz;
    std::vector<BAFactorGraph::IntrinsicsBlock> blocks;
    reference->poses_R.resize(n_pose);
    reference->poses_C.resize(n_pose);
    reference->points3d.resize(n_point);
    if (!read_blob(reader, "reference/success", 1, &success) ||
        !read_blob(reader, "reference/intrinsics/values", ref_cam * ref_cols, &ref_intr) ||
        !expand_intrinsics_columns(ref_intr, ref_cam, ref_cols, &blocks) ||
        !read_blob(reader, "reference/poses/rotation", n_pose * 9, &ref_rot) ||
        !unflatten_rotations(ref_rot, &reference->poses_R) ||
        !read_blob(reader, "reference/poses/center", n_pose * 3, &ref_center) ||
        !unflatten_vectors(ref_center, &reference->poses_C) ||
        !read_blob(reader, "reference/points/xyz", n_point * 3, &ref_xyz) ||
        !unflatten_vectors(ref_xyz, &reference->points3d))
      return false;
    reference->success = success[0] != 0;
    reference->cameras.clear();
    for (size_t c = 0; c < ref_cam; ++c)
      reference->cameras.push_back(block_to_intrinsics(
          blocks[c], c < n_cam ? graph->intrinsics_image_size[c] : std::array<int, 2>{0, 0},
          graph_camera_model(*graph, c), graph_theta_max(*graph, c)));
    for (size_t c = 0; c < ref_cam && c < graph->original_cameras.size(); ++c) {
      const auto& original = graph->original_cameras[c];
      auto& ref = reference->cameras[c];
      ref.source = original.source;
      ref.allow_refinement = original.allow_refinement;
      ref.fov_deg = original.fov_deg;
      ref.image_circle_cx = original.image_circle_cx;
      ref.image_circle_cy = original.image_circle_cy;
      ref.image_circle_radius = original.image_circle_radius;
    }
    reference->rmse_px = reference_metadata.value("rmse_px", 0.0);
    reference->num_residuals = reference_metadata.value("num_residuals", 0);
  }
  return true;
}

// ─── Schema v1 (BAProblem fields stored verbatim) ────────────────────────────

void unflatten_v1_cameras(const std::vector<double>& values, const std::vector<int32_t>& dims,
                          std::vector<camera::Intrinsics>* cameras, bool* ok) {
  if (values.size() != cameras->size() * 9 || dims.size() != cameras->size() * 2) {
    *ok = false;
    return;
  }
  for (size_t i = 0; i < cameras->size(); ++i) {
    auto& camera = (*cameras)[i];
    camera.fx = values[i * 9 + 0];
    camera.fy = values[i * 9 + 1];
    camera.cx = values[i * 9 + 2];
    camera.cy = values[i * 9 + 3];
    camera.k1 = values[i * 9 + 4];
    camera.k2 = values[i * 9 + 5];
    camera.k3 = values[i * 9 + 6];
    camera.p1 = values[i * 9 + 7];
    camera.p2 = values[i * 9 + 8];
    camera.width = dims[i * 2 + 0];
    camera.height = dims[i * 2 + 1];
  }
}

bool read_ba_problem_idc_v1(insight::io::IDCReader& reader, BAProblem* problem,
                            BAResult* reference) {
  const json& descriptor = reader.get_metadata();
  const auto counts = descriptor.value("counts", json::object());
  const size_t cameras = counts.value("cameras", 0u);
  const size_t poses = counts.value("poses", 0u);
  const size_t points = counts.value("points", 0u);
  const size_t observations = counts.value("observations", 0u);
  problem->cameras.resize(cameras);
  problem->poses_R.resize(poses);
  problem->poses_C.resize(poses);
  problem->points3d.resize(points);
  problem->observations.resize(observations);
  const json problem_metadata = descriptor.value("problem", json::object());
  problem->optimize_intrinsics = problem_metadata.value("optimize_intrinsics", false);
  problem->focal_prior_weight = problem_metadata.value("focal_prior_weight", 0.0);
  problem->huber_loss_delta = problem_metadata.value("huber_loss_delta", 4.0);
  problem->tikhonov_lambda = problem_metadata.value("tikhonov_lambda", 0.0);
  problem->relax_intrinsics_obs_threshold =
      problem_metadata.value("relax_intrinsics_obs_threshold", 50000);

  bool ok = true;
  std::vector<double> camera_values, rotations, centers, points_values;
  std::vector<int32_t> camera_dimensions;
  if (!read_blob(reader, "problem/cameras/parameters", cameras * 9, &camera_values) ||
      !read_blob(reader, "problem/cameras/dimensions", cameras * 2, &camera_dimensions) ||
      !read_blob(reader, "problem/poses/rotation", poses * 9, &rotations) ||
      !read_blob(reader, "problem/poses/center", poses * 3, &centers) ||
      !read_blob(reader, "problem/points/xyz", points * 3, &points_values) ||
      !unflatten_rotations(rotations, &problem->poses_R) ||
      !unflatten_vectors(centers, &problem->poses_C) ||
      !unflatten_vectors(points_values, &problem->points3d))
    return false;
  unflatten_v1_cameras(camera_values, camera_dimensions, &problem->cameras, &ok);
  if (!ok)
    return false;

  std::vector<int32_t> observation_indices;
  std::vector<double> observation_values;
  if (!read_blob(reader, "problem/observations/indices", observations * 3, &observation_indices) ||
      !read_blob(reader, "problem/observations/values", observations * 3, &observation_values))
    return false;
  for (size_t i = 0; i < observations; ++i) {
    auto& observation = problem->observations[i];
    observation.image_index = observation_indices[i * 3];
    observation.point_index = observation_indices[i * 3 + 1];
    observation.observation_id = observation_indices[i * 3 + 2];
    observation.u = observation_values[i * 3];
    observation.v = observation_values[i * 3 + 1];
    observation.std_sigma_obs_px = observation_values[i * 3 + 2];
  }

  std::vector<int32_t> image_camera_index, camera_total_obs;
  std::vector<uint8_t> fix_pose, fix_point;
  if (!read_blob(reader, "problem/image_camera_index", poses, &image_camera_index) ||
      !read_blob(reader, "problem/fix_pose", poses, &fix_pose) ||
      !read_blob(reader, "problem/fix_intrinsics_flags", cameras, &problem->fix_intrinsics_flags) ||
      !read_blob(reader, "problem/fix_point", points, &fix_point) ||
      !read_blob(reader, "problem/camera_total_obs", blob_dim0(reader, "problem/camera_total_obs"),
                 &camera_total_obs))
    return false;
  problem->image_camera_index.assign(image_camera_index.begin(), image_camera_index.end());
  problem->fix_pose.assign(fix_pose.begin(), fix_pose.end());
  problem->fix_point.assign(fix_point.begin(), fix_point.end());
  problem->camera_total_obs.assign(camera_total_obs.begin(), camera_total_obs.end());

  const size_t num_priors = blob_dim0(reader, "problem/distance_priors/indices");
  std::vector<int32_t> prior_indices;
  std::vector<double> prior_values;
  if (!read_blob(reader, "problem/distance_priors/indices", num_priors * 2, &prior_indices) ||
      !read_blob(reader, "problem/distance_priors/values", num_priors * 2, &prior_values))
    return false;
  problem->camera_distance_priors.resize(num_priors);
  for (size_t i = 0; i < num_priors; ++i) {
    problem->camera_distance_priors[i] = {prior_indices[i * 2], prior_indices[i * 2 + 1],
                                          prior_values[i * 2], prior_values[i * 2 + 1]};
  }

  if (reference && descriptor.value("reference_present", false)) {
    const json reference_metadata = descriptor.value("reference", json::object());
    const size_t result_cameras = blob_dim0(reader, "reference/cameras/parameters");
    std::vector<uint8_t> success;
    if (!read_blob(reader, "reference/success", 1, &success))
      return false;
    reference->success = success[0] != 0;
    reference->poses_R.resize(poses);
    reference->poses_C.resize(poses);
    reference->points3d.resize(points);
    reference->cameras.resize(result_cameras);
    std::vector<double> result_rotations, result_centers, result_points, result_camera_values;
    std::vector<int32_t> result_camera_dimensions;
    if (!read_blob(reader, "reference/poses/rotation", poses * 9, &result_rotations) ||
        !read_blob(reader, "reference/poses/center", poses * 3, &result_centers) ||
        !read_blob(reader, "reference/points/xyz", points * 3, &result_points) ||
        !read_blob(reader, "reference/cameras/parameters", result_cameras * 9,
                   &result_camera_values) ||
        !read_blob(reader, "reference/cameras/dimensions", result_cameras * 2,
                   &result_camera_dimensions) ||
        !unflatten_rotations(result_rotations, &reference->poses_R) ||
        !unflatten_vectors(result_centers, &reference->poses_C) ||
        !unflatten_vectors(result_points, &reference->points3d))
      return false;
    unflatten_v1_cameras(result_camera_values, result_camera_dimensions, &reference->cameras, &ok);
    if (!ok)
      return false;
    reference->rmse_px = reference_metadata.value("rmse_px", 0.0);
    reference->num_residuals = reference_metadata.value("num_residuals", 0);
  }
  return true;
}

/// Opens problem.isat_ba and dispatches on schema_version. Exactly one of
/// problem/graph is filled, depending on the stored version.
bool read_idc_snapshot(const std::filesystem::path& path, BAProblem* problem, BAFactorGraph* graph,
                       int* version, BAResult* reference, BASnapshotMetadata* metadata) {
  insight::io::IDCReader reader(path.string());
  if (!reader.is_valid())
    return false;
  const json& descriptor = reader.get_metadata();
  if (descriptor.value("format", "") != "isat_ba_problem")
    return false;
  *version = descriptor.value("schema_version", 0);
  metadata_from_json(descriptor, metadata);
  if (*version == 1)
    return read_ba_problem_idc_v1(reader, problem, reference);
  if (*version == kSchemaVersion)
    return read_ba_graph_idc(reader, graph, reference);
  return false;
}

bool read_legacy_manifest_snapshot(const std::filesystem::path& directory, BAProblem* problem,
                                   BAResult* reference, BASnapshotMetadata* metadata) {
  std::ifstream manifest_stream(directory / "manifest.json");
  if (!manifest_stream.is_open())
    return false;
  json manifest;
  try {
    manifest_stream >> manifest;
  } catch (...) {
    return false;
  }
  const std::string format = manifest.value("format", "");
  if ((format != "isat_ba_problem" && format != "isat_ba_snapshot") ||
      manifest.value("schema_version", 0) != 1)
    return false;
  metadata_from_json(manifest, metadata);

  const bool legacy = format == "isat_ba_snapshot";
  const auto problem_file =
      manifest.value(legacy ? "input_file" : "problem_file", legacy ? "input.bin" : "problem.bin");
  std::ifstream problem_stream(directory / problem_file, std::ios::binary);
  if (!problem_stream.is_open())
    return false;
  Reader problem_reader(problem_stream);
  if (legacy) {
    BAInput legacy_input;
    if (!read_legacy_input(&problem_reader, &legacy_input))
      return false;
    *problem = make_ba_problem(legacy_input);
  } else if (!read_problem(&problem_reader, problem)) {
    return false;
  }
  const char* hash_key = legacy ? "input_fnv1a64" : "problem_fnv1a64";
  if (manifest.contains(hash_key) &&
      manifest[hash_key].get<uint64_t>() != fnv1a_file(directory / problem_file))
    return false;
  if (manifest.contains("counts") && manifest["counts"].is_object()) {
    const json& counts = manifest["counts"];
    if (counts.value("cameras", problem->cameras.size()) != problem->cameras.size() ||
        counts.value("poses", problem->poses_R.size()) != problem->poses_R.size() ||
        counts.value("points", problem->points3d.size()) != problem->points3d.size() ||
        counts.value("observations", problem->observations.size()) != problem->observations.size())
      return false;
  }

  if (reference && manifest.value("reference_present", false)) {
    std::ifstream reference_stream(directory / "reference.bin", std::ios::binary);
    if (!reference_stream.is_open())
      return false;
    Reader reference_reader(reference_stream);
    if (!read_result(&reference_reader, reference))
      return false;
    if (manifest.contains("reference_fnv1a64") &&
        manifest["reference_fnv1a64"].get<uint64_t>() != fnv1a_file(directory / "reference.bin"))
      return false;
  }
  return true;
}

} // namespace

// ─── Session ─────────────────────────────────────────────────────────────────

std::filesystem::path BASnapshotSession::allocate(BASnapshotMetadata* metadata) {
  if (!metadata || !enabled() || (max_cases > 0 && next_case >= max_cases))
    return {};
  ++next_case;
  std::ostringstream name;
  name << "ba_" << std::setw(6) << std::setfill('0') << next_case;
  metadata->snapshot_id = name.str();
  metadata->run_id = run_id;
  metadata->ba_call = next_case;
  if (!run_id.empty())
    metadata->tags["run_id"] = run_id;
  return directory / name.str();
}

std::filesystem::path create_ba_snapshot_run_directory(const std::filesystem::path& root,
                                                       std::string* run_id_out) {
  if (root.empty())
    return {};
  std::error_code error;
  std::filesystem::create_directories(root, error);
  if (error)
    return {};

  const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local_tm{};
#if defined(_WIN32)
  localtime_s(&local_tm, &now);
#else
  localtime_r(&now, &local_tm);
#endif
  char timestamp[32] = {};
  std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &local_tm);
  const std::string base =
      std::string("run_") + timestamp + "_" + std::to_string(current_process_id());

  for (int suffix = 0;; ++suffix) {
    const std::string name = suffix == 0 ? base : base + "_" + std::to_string(suffix);
    const auto candidate = root / name;
    if (std::filesystem::create_directory(candidate, error)) {
      if (run_id_out)
        *run_id_out = name;
      return candidate;
    }
    if (!error || error == std::make_error_code(std::errc::file_exists)) {
      error.clear();
      continue;
    }
    return {};
  }
}

// ─── BAInput <-> BAProblem ───────────────────────────────────────────────────

BAProblem make_ba_problem(const BAInput& input) {
  BAProblem problem;
  problem.cameras = input.cameras;
  problem.poses_R = input.poses_R;
  problem.poses_C = input.poses_C;
  problem.points3d = input.points3d;
  problem.observations = input.observations;
  problem.image_camera_index = input.image_camera_index;
  problem.fix_pose = input.fix_pose;
  problem.fix_intrinsics_flags = input.fix_intrinsics_flags;
  if (problem.fix_intrinsics_flags.size() != problem.cameras.size())
    problem.fix_intrinsics_flags.assign(problem.cameras.size(), static_cast<uint32_t>(kFixIntrAll));
  problem.fix_point = input.fix_point;
  problem.camera_total_obs = input.camera_total_obs;
  problem.camera_distance_priors = input.camera_distance_priors;
  problem.optimize_intrinsics = input.optimize_intrinsics;
  problem.focal_prior_weight = input.focal_prior_weight;
  problem.focal_prior_mode = input.focal_prior_mode;
  problem.result_mode = input.result_mode;
  problem.huber_loss_delta = input.huber_loss_delta;
  problem.tikhonov_lambda = input.tikhonov_lambda;
  problem.relax_intrinsics_obs_threshold = input.relax_intrinsics_obs_threshold;
  return problem;
}

void apply_ba_problem(const BAProblem& problem, BAInput* input) {
  if (!input)
    return;
  input->cameras = problem.cameras;
  input->poses_R = problem.poses_R;
  input->poses_C = problem.poses_C;
  input->points3d = problem.points3d;
  input->observations = problem.observations;
  input->image_camera_index = problem.image_camera_index;
  input->fix_pose = problem.fix_pose;
  input->fix_intrinsics_flags = problem.fix_intrinsics_flags;
  input->fix_point = problem.fix_point;
  input->camera_total_obs = problem.camera_total_obs;
  input->camera_distance_priors = problem.camera_distance_priors;
  input->optimize_intrinsics = problem.optimize_intrinsics;
  input->focal_prior_weight = problem.focal_prior_weight;
  input->focal_prior_mode = problem.focal_prior_mode;
  input->result_mode = problem.result_mode;
  input->huber_loss_delta = problem.huber_loss_delta;
  input->tikhonov_lambda = problem.tikhonov_lambda;
  input->relax_intrinsics_obs_threshold = problem.relax_intrinsics_obs_threshold;
}

// ─── BAProblem <-> BAFactorGraph ─────────────────────────────────────────────
// Every rule below mirrors global_bundle_analytic; keep them in sync.

template <typename Problem>
static bool build_ba_factor_graph_impl(const Problem& problem, BAFactorGraph* graph,
                                       std::string* error, bool normalize_input_flags) {
  if (!graph)
    return fail(error, "null graph");
  const int n_cam = static_cast<int>(problem.cameras.size());
  const int n_pose = static_cast<int>(problem.poses_R.size());
  const int n_point = static_cast<int>(problem.points3d.size());
  if (problem.poses_C.size() != problem.poses_R.size() ||
      problem.image_camera_index.size() != problem.poses_R.size())
    return fail(error, "pose arrays and image_camera_index must have one entry per pose");
  for (int camera : problem.image_camera_index)
    if (camera < 0 || camera >= n_cam)
      return fail(error, "image_camera_index out of range");

  auto& g = *graph;
  // Keep capacity across BA rounds. Reset every factor/constraint, including those
  // absent from the next problem (e.g. local BA after a global solve with priors).
  g.intrinsics.clear();
  g.original_cameras = problem.cameras;
  g.focal_prior_mode = problem.focal_prior_mode;
  g.result_mode = problem.result_mode;
  g.intrinsics_image_size.clear();
  g.intrinsics_camera_model.clear();
  g.intrinsics_theta_max.clear();
  g.intrinsics_fixed_mask.clear();
  g.intrinsics_lower.clear();
  g.intrinsics_upper.clear();
  g.pose_R.clear();
  g.pose_C.clear();
  g.pose_camera.clear();
  g.pose_fixed.clear();
  g.points.clear();
  g.point_fixed.clear();
  g.reprojection.clear();
  g.focal_priors.clear();
  g.center_distance_priors.clear();
  g.tikhonov_poses.clear();
  g.tikhonov_intrinsics.clear();
  g.gauge_anchor_added = false;
  g.tikhonov_lambda = 0.0;
  g.intrinsics.reserve(n_cam);
  g.intrinsics_image_size.reserve(n_cam);
  g.intrinsics_fixed_mask.reserve(n_cam);
  g.intrinsics_lower.reserve(n_cam);
  g.intrinsics_upper.reserve(n_cam);
  g.pose_R.reserve(n_pose);
  g.pose_C.reserve(n_pose);
  g.pose_camera.reserve(n_pose);
  g.pose_fixed.reserve(n_pose);
  g.points.reserve(n_point);
  g.point_fixed.reserve(n_point);
  g.reprojection.reserve(problem.observations.size());

  // Factors referencing out-of-range indices are skipped by Ceres, so they do not exist here.
  std::vector<bool> camera_present(n_cam, false);
  std::vector<bool> pose_present(n_pose, false);
  for (const auto& obs : problem.observations) {
    if (obs.image_index < 0 || obs.image_index >= n_pose || obs.point_index < 0 ||
        obs.point_index >= n_point)
      continue;
    const int camera = problem.image_camera_index[static_cast<size_t>(obs.image_index)];
    BAFactorGraph::Reprojection f;
    f.intrinsics = camera;
    f.pose = obs.image_index;
    f.point = obs.point_index;
    f.observation_id = obs.observation_id;
    f.u = obs.u;
    f.v = obs.v;
    f.source_sigma_px = obs.std_sigma_obs_px;
    f.sigma_px = (kAnalyticWeightsObservationsBySigma && obs.std_sigma_obs_px > 1e-12)
                     ? obs.std_sigma_obs_px
                     : 1.0;
    g.reprojection.push_back(f);
    camera_present[static_cast<size_t>(camera)] = true;
    pose_present[static_cast<size_t>(obs.image_index)] = true;
  }
  g.huber_delta = problem.huber_loss_delta > 0.0 ? problem.huber_loss_delta : 4.0;

  // Intrinsics: optimize_intrinsics=false folds into an all-fixed mask.
  std::vector<int> obs_per_camera(n_cam, 0);
  if (problem.relax_intrinsics_obs_threshold > 0 && problem.camera_total_obs.empty()) {
    for (const auto& obs : problem.observations) {
      if (obs.image_index < 0 || obs.image_index >= n_pose)
        continue;
      ++obs_per_camera[static_cast<size_t>(
          problem.image_camera_index[static_cast<size_t>(obs.image_index)])];
    }
  }
  for (int c = 0; c < n_cam; ++c) {
    const auto& camera = problem.cameras[static_cast<size_t>(c)];
    g.intrinsics.push_back(intrinsics_to_block(camera));
    g.intrinsics_image_size.push_back({camera.width, camera.height});
    g.intrinsics_camera_model.push_back(static_cast<uint8_t>(camera.model));
    g.intrinsics_theta_max.push_back(camera.theta_max);
    uint32_t mask = static_cast<uint32_t>(kFixIntrAll);
    if (problem.optimize_intrinsics &&
        !(normalize_input_flags && problem.fix_intrinsics_flags.size() != problem.cameras.size()))
      mask = problem.fix_intrinsics_flags.size() > static_cast<size_t>(c)
                 ? (problem.fix_intrinsics_flags[static_cast<size_t>(c)] & kFixIntrAll)
                 : 0u;
    mask |= explicit_intrinsics_fix_mask(camera);
    g.intrinsics_fixed_mask.push_back(mask);
    const bool bounded = camera_present[static_cast<size_t>(c)] && mask != kFixIntrAll;
    if (bounded) {
      const int total = problem.camera_total_obs.size() > static_cast<size_t>(c)
                            ? problem.camera_total_obs[static_cast<size_t>(c)]
                            : obs_per_camera[static_cast<size_t>(c)];
      const bool relaxed = problem.relax_intrinsics_obs_threshold > 0 &&
                           total >= problem.relax_intrinsics_obs_threshold;
      g.intrinsics_lower.push_back(bounds_block(relaxed, true));
      g.intrinsics_upper.push_back(bounds_block(relaxed, false));
    } else {
      g.intrinsics_lower.push_back(filled_block(-kInf));
      g.intrinsics_upper.push_back(filled_block(kInf));
    }
  }

  // Poses: Ceres anchors pose 0 when the input fixes no pose at all.
  bool any_pose_fixed = false;
  for (int i = 0; i < n_pose; ++i) {
    const bool fixed = problem.fix_pose.size() > static_cast<size_t>(i) &&
                       problem.fix_pose[static_cast<size_t>(i)];
    any_pose_fixed = any_pose_fixed || fixed;
    g.pose_R.push_back(problem.poses_R[static_cast<size_t>(i)]);
    g.pose_C.push_back(problem.poses_C[static_cast<size_t>(i)]);
    g.pose_camera.push_back(problem.image_camera_index[static_cast<size_t>(i)]);
    g.pose_fixed.push_back(fixed ? 1 : 0);
  }
  if (!any_pose_fixed && n_pose > 0 && pose_present[0]) {
    g.pose_fixed[0] = 1;
    g.gauge_anchor_added = true;
  }

  for (int p = 0; p < n_point; ++p) {
    g.points.push_back(problem.points3d[static_cast<size_t>(p)]);
    g.point_fixed.push_back(problem.fix_point.size() > static_cast<size_t>(p) &&
                                    problem.fix_point[static_cast<size_t>(p)]
                                ? 1
                                : 0);
  }

  if (problem.focal_prior_weight > 0.0) {
    for (int c = 0; c < n_cam; ++c) {
      const double fx0 = g.intrinsics[static_cast<size_t>(c)][kFx];
      if (camera_present[static_cast<size_t>(c)] &&
          !(g.intrinsics_fixed_mask[static_cast<size_t>(c)] & kFixIntrFx) && fx0 > 0.0)
        g.focal_priors.push_back({c, fx0, problem.focal_prior_weight});
    }
  }

  for (const auto& prior : problem.camera_distance_priors) {
    const int a = prior.image_index_a;
    const int b = prior.image_index_b;
    if (prior.weight <= 0.0 || prior.distance_m <= 1e-12 || a < 0 || a >= n_pose || b < 0 ||
        b >= n_pose || a == b || !pose_present[static_cast<size_t>(a)] ||
        !pose_present[static_cast<size_t>(b)])
      continue;
    g.center_distance_priors.push_back({a, b, prior.distance_m, prior.weight});
  }

  if (problem.tikhonov_lambda > 0.0) {
    g.tikhonov_lambda = problem.tikhonov_lambda;
    for (int i = 0; i < n_pose; ++i)
      if (pose_present[static_cast<size_t>(i)] && !g.pose_fixed[static_cast<size_t>(i)])
        g.tikhonov_poses.push_back(i);
    for (int c = 0; c < n_cam; ++c)
      if (camera_present[static_cast<size_t>(c)] &&
          g.intrinsics_fixed_mask[static_cast<size_t>(c)] != kFixIntrAll)
        g.tikhonov_intrinsics.push_back(c);
  }
  return true;
}

bool build_ba_factor_graph(const BAProblem& problem, BAFactorGraph* graph, std::string* error) {
  return build_ba_factor_graph_impl(problem, graph, error, false);
}

bool build_ba_factor_graph(const BAInput& input, BAFactorGraph* graph, std::string* error) {
  return build_ba_factor_graph_impl(input, graph, error, true);
}

bool ba_factor_graph_to_problem(const BAFactorGraph& g, BAProblem* problem, std::string* error) {
  if (!problem)
    return fail(error, "null problem");
  const size_t n_cam = g.intrinsics.size();
  const size_t n_pose = g.pose_R.size();
  const size_t n_point = g.points.size();
  if (g.intrinsics_image_size.size() != n_cam || g.intrinsics_fixed_mask.size() != n_cam ||
      g.intrinsics_lower.size() != n_cam || g.intrinsics_upper.size() != n_cam ||
      (!g.intrinsics_camera_model.empty() && g.intrinsics_camera_model.size() != n_cam) ||
      (!g.intrinsics_theta_max.empty() && g.intrinsics_theta_max.size() != n_cam) ||
      (!g.original_cameras.empty() && g.original_cameras.size() != n_cam) ||
      g.pose_C.size() != n_pose || g.pose_camera.size() != n_pose ||
      g.pose_fixed.size() != n_pose || g.point_fixed.size() != n_point)
    return fail(error, "variable arrays have inconsistent sizes");
  for (int camera : g.pose_camera)
    if (camera < 0 || static_cast<size_t>(camera) >= n_cam)
      return fail(error, "pose camera index out of range");

  *problem = BAProblem{};
  auto& p = *problem;
  std::vector<bool> camera_present(n_cam, false);
  std::vector<bool> pose_present(n_pose, false);
  for (const auto& f : g.reprojection) {
    if (f.pose < 0 || static_cast<size_t>(f.pose) >= n_pose || f.point < 0 ||
        static_cast<size_t>(f.point) >= n_point)
      return fail(error, "reprojection factor index out of range");
    if (f.intrinsics != g.pose_camera[static_cast<size_t>(f.pose)])
      return fail(error, "reprojection intrinsics differ from the pose camera");
    const double applied = (kAnalyticWeightsObservationsBySigma && f.source_sigma_px > 1e-12)
                               ? f.source_sigma_px
                               : 1.0;
    if (f.sigma_px != applied)
      return fail(error, "reprojection sigma_px is not the noise Ceres applies");
    BAObservation obs;
    obs.image_index = f.pose;
    obs.point_index = f.point;
    obs.observation_id = f.observation_id;
    obs.u = f.u;
    obs.v = f.v;
    obs.std_sigma_obs_px = f.source_sigma_px;
    p.observations.push_back(obs);
    camera_present[static_cast<size_t>(f.intrinsics)] = true;
    pose_present[static_cast<size_t>(f.pose)] = true;
  }
  p.huber_loss_delta = g.huber_delta;
  p.focal_prior_mode = g.focal_prior_mode;
  p.result_mode = g.result_mode;

  // Bounds map back onto the tight/relaxed choice via a threshold of 1.
  p.relax_intrinsics_obs_threshold = 1;
  p.camera_total_obs.assign(n_cam, 0);
  const auto tight_lo = bounds_block(false, true), tight_hi = bounds_block(false, false);
  const auto relax_lo = bounds_block(true, true), relax_hi = bounds_block(true, false);
  for (size_t c = 0; c < n_cam; ++c) {
    p.cameras.push_back(block_to_intrinsics(g.intrinsics[c], g.intrinsics_image_size[c],
                                            graph_camera_model(g, c), graph_theta_max(g, c)));
    if (!g.original_cameras.empty()) {
      const auto& original = g.original_cameras[c];
      auto& restored = p.cameras.back();
      restored.source = original.source;
      restored.allow_refinement = original.allow_refinement;
      restored.fov_deg = original.fov_deg;
      restored.image_circle_cx = original.image_circle_cx;
      restored.image_circle_cy = original.image_circle_cy;
      restored.image_circle_radius = original.image_circle_radius;
    }
    p.fix_intrinsics_flags.push_back(g.intrinsics_fixed_mask[c] & kFixIntrAll);
    p.optimize_intrinsics = p.optimize_intrinsics || p.fix_intrinsics_flags.back() != kFixIntrAll;
    if (!camera_present[c] || p.fix_intrinsics_flags.back() == kFixIntrAll)
      continue;
    if (g.intrinsics_lower[c] == relax_lo && g.intrinsics_upper[c] == relax_hi)
      p.camera_total_obs[c] = 1;
    else if (!(g.intrinsics_lower[c] == tight_lo && g.intrinsics_upper[c] == tight_hi))
      return fail(error, "intrinsics bounds are not representable by Ceres replay");
  }

  bool any_pose_fixed = false;
  for (size_t i = 0; i < n_pose; ++i) {
    p.poses_R.push_back(g.pose_R[i]);
    p.poses_C.push_back(g.pose_C[i]);
    p.image_camera_index.push_back(g.pose_camera[i]);
    p.fix_pose.push_back(g.pose_fixed[i] != 0);
    any_pose_fixed = any_pose_fixed || g.pose_fixed[i] != 0;
  }
  if (!any_pose_fixed && n_pose > 0 && pose_present[0])
    return fail(error, "gauge-free graph is not representable by Ceres replay");
  for (size_t i = 0; i < n_point; ++i) {
    p.points3d.push_back(g.points[i]);
    p.fix_point.push_back(g.point_fixed[i] != 0);
  }

  std::set<int> focal_expected;
  for (size_t c = 0; c < n_cam; ++c)
    if (camera_present[c] && !(p.fix_intrinsics_flags[c] & kFixIntrFx) && p.cameras[c].fx > 0.0)
      focal_expected.insert(static_cast<int>(c));
  std::set<int> focal_actual;
  for (const auto& f : g.focal_priors) {
    if (f.intrinsics < 0 || static_cast<size_t>(f.intrinsics) >= n_cam ||
        f.target_fx != p.cameras[static_cast<size_t>(f.intrinsics)].fx || f.weight <= 0.0 ||
        (p.focal_prior_weight > 0.0 && f.weight != p.focal_prior_weight) ||
        !focal_actual.insert(f.intrinsics).second)
      return fail(error, "focal priors are not representable by Ceres replay");
    p.focal_prior_weight = f.weight;
  }
  if (!focal_actual.empty() && focal_actual != focal_expected)
    return fail(error, "focal priors must cover every camera with a free fx");

  for (const auto& f : g.center_distance_priors)
    p.camera_distance_priors.push_back({f.pose_a, f.pose_b, f.distance, f.weight});

  p.tikhonov_lambda = g.tikhonov_lambda;
  if (g.tikhonov_lambda > 0.0) {
    std::vector<int> poses, cameras;
    for (size_t i = 0; i < n_pose; ++i)
      if (pose_present[i] && !p.fix_pose[i])
        poses.push_back(static_cast<int>(i));
    for (size_t c = 0; c < n_cam; ++c)
      if (camera_present[c] && p.fix_intrinsics_flags[c] != kFixIntrAll)
        cameras.push_back(static_cast<int>(c));
    if (poses != g.tikhonov_poses || cameras != g.tikhonov_intrinsics)
      return fail(error, "Tikhonov factors must cover every free pose and intrinsics block");
  } else if (!g.tikhonov_poses.empty() || !g.tikhonov_intrinsics.empty()) {
    return fail(error, "Tikhonov factors without a positive lambda");
  }
  return true;
}

bool ba_focal_prior_pixel_weight(const BAFactorGraph& graph, const BAFactorGraph::FocalPrior& prior,
                                 double* weight) {
  if (!weight || !std::isfinite(prior.target_fx) || !std::isfinite(prior.weight) ||
      prior.weight < 0.0)
    return false;
  if (graph.focal_prior_mode == BAFocalPriorMode::kPixels) {
    *weight = prior.weight;
    return true;
  }
  if (graph.focal_prior_mode != BAFocalPriorMode::kRelative || !(prior.target_fx > 0.0))
    return false;
  *weight = (prior.weight / prior.target_fx) / prior.target_fx;
  return std::isfinite(*weight);
}

bool ba_factor_graph_result_cameras(const BAFactorGraph& graph,
                                    const std::vector<BAFactorGraph::IntrinsicsBlock>& solved,
                                    std::vector<camera::Intrinsics>* cameras, std::string* error) {
  const size_t n = graph.intrinsics.size();
  if (!cameras || solved.size() != n || graph.intrinsics_image_size.size() != n ||
      graph.intrinsics_fixed_mask.size() != n ||
      (!graph.original_cameras.empty() && graph.original_cameras.size() != n))
    return fail(error, "invalid camera arrays for BA result");

  std::vector<camera::Intrinsics> output;
  output.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    camera::Intrinsics c =
        graph.original_cameras.empty()
            ? block_to_intrinsics(graph.intrinsics[i], graph.intrinsics_image_size[i],
                                  graph_camera_model(graph, i), graph_theta_max(graph, i))
            : graph.original_cameras[i];
    uint32_t fixed = graph.intrinsics_fixed_mask[i];
    if (!graph.original_cameras.empty())
      fixed |= explicit_intrinsics_fix_mask(c);
    auto values = solved[i];
    for (int k = 0; k < kAnalyticIntrCount; ++k) {
      if ((fixed >> k) & 1u)
        values[static_cast<size_t>(k)] = graph.intrinsics[i][static_cast<size_t>(k)];
      if (!std::isfinite(values[static_cast<size_t>(k)]))
        return fail(error, "BA returned non-finite calibration values");
    }
    const bool fx_fixed = (fixed & kFixIntrFx) != 0;
    const bool sigma_fixed = (fixed & kFixIntrSigma) != 0;
    if (!fx_fixed)
      c.fx = values[kFx];
    if (!fx_fixed || !sigma_fixed)
      c.fy = values[kSigma] * values[kFx];
    else if (graph.original_cameras.empty())
      c.fy = values[kSigma] * values[kFx];
    if (!(fixed & kFixIntrCx))
      c.cx = values[kCx];
    if (!(fixed & kFixIntrCy))
      c.cy = values[kCy];
    if (!(fixed & kFixIntrK1))
      c.k1 = values[kK1];
    if (!(fixed & kFixIntrK2))
      c.k2 = values[kK2];
    if (!(fixed & kFixIntrK3))
      c.k3 = values[kK3];
    if (!(fixed & kFixIntrP1))
      c.p1 = values[kP1];
    if (!(fixed & kFixIntrP2))
      c.p2 = values[kP2];
    if (!(fixed & kFixIntrK4))
      c.k4 = values[kK4];
    output.push_back(c);
  }
  *cameras = std::move(output);
  return true;
}

// ─── Public I/O ──────────────────────────────────────────────────────────────

bool write_ba_snapshot(const std::filesystem::path& directory, const BAProblem& problem,
                       const BAResult* reference, const BASnapshotMetadata& metadata) {
  BAFactorGraph graph;
  if (!build_ba_factor_graph(problem, &graph))
    return false;
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  if (error)
    return false;
  return write_ba_graph_idc(directory / "problem.isat_ba", graph, reference, metadata);
}

bool write_ba_snapshot(const std::filesystem::path& directory, const BAInput& input,
                       const BAResult* reference, const BASnapshotMetadata& metadata) {
  return write_ba_snapshot(directory, make_ba_problem(input), reference, metadata);
}

bool read_ba_snapshot(const std::filesystem::path& directory, BAProblem* problem,
                      BAResult* reference, BASnapshotMetadata* metadata) {
  if (!problem || !metadata)
    return false;
  const auto idc_path = directory / "problem.isat_ba";
  if (!std::filesystem::exists(idc_path))
    return read_legacy_manifest_snapshot(directory, problem, reference, metadata);
  BAFactorGraph graph;
  int version = 0;
  if (!read_idc_snapshot(idc_path, problem, &graph, &version, reference, metadata))
    return false;
  if (version == 1)
    return true;
  std::string error;
  if (!ba_factor_graph_to_problem(graph, problem, &error)) {
    LOG(WARNING) << "BA snapshot " << directory.string() << ": " << error;
    return false;
  }
  return true;
}

bool read_ba_snapshot(const std::filesystem::path& directory, BAInput* input, BAResult* reference,
                      BASnapshotMetadata* metadata) {
  if (!input)
    return false;
  BAProblem problem;
  if (!read_ba_snapshot(directory, &problem, reference, metadata))
    return false;
  apply_ba_problem(problem, input);
  return true;
}

bool read_ba_factor_graph(const std::filesystem::path& directory, BAFactorGraph* graph,
                          BAResult* reference, BASnapshotMetadata* metadata) {
  if (!graph || !metadata)
    return false;
  const auto idc_path = directory / "problem.isat_ba";
  BAProblem problem;
  int version = 0;
  if (std::filesystem::exists(idc_path)) {
    if (!read_idc_snapshot(idc_path, &problem, graph, &version, reference, metadata))
      return false;
    if (version == kSchemaVersion)
      return true;
  } else if (!read_legacy_manifest_snapshot(directory, &problem, reference, metadata)) {
    return false;
  }
  return build_ba_factor_graph(problem, graph);
}

} // namespace sfm
} // namespace insight
