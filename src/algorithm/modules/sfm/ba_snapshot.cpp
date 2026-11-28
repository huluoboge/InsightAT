#include "ba_snapshot.h"

#include "../../io/idc_reader.h"
#include "../../io/idc_writer.h"
#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <ctime>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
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

int current_process_id() {
#if defined(_WIN32)
  return _getpid();
#else
  return static_cast<int>(getpid());
#endif
}

class Writer {
public:
  explicit Writer(std::ostream& stream) : stream_(stream) {}

  void u8(uint8_t value) { stream_.put(static_cast<char>(value)); }
  void u32(uint32_t value) {
    for (int i = 0; i < 4; ++i)
      u8(static_cast<uint8_t>((value >> (8 * i)) & 0xffu));
  }
  void i32(int value) { u32(static_cast<uint32_t>(static_cast<int32_t>(value))); }
  void f64(double value) {
    static_assert(sizeof(double) == sizeof(uint64_t), "unexpected double representation");
    uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    for (int i = 0; i < 8; ++i)
      u8(static_cast<uint8_t>((bits >> (8 * i)) & 0xffu));
  }
  void string(const std::string& value) {
    u32(static_cast<uint32_t>(value.size()));
    stream_.write(value.data(), static_cast<std::streamsize>(value.size()));
  }
  bool good() const { return stream_.good(); }

private:
  std::ostream& stream_;
};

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
  bool has_more() { return stream_.peek() != EOF; }

private:
  std::istream& stream_;
};

template <typename T, typename Fn>
void write_vector(Writer* writer, const std::vector<T>& values, Fn write_value) {
  writer->u32(static_cast<uint32_t>(values.size()));
  for (const T& value : values)
    write_value(value);
}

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

void write_bool_vector(Writer* writer, const std::vector<bool>& values) {
  writer->u32(static_cast<uint32_t>(values.size()));
  for (bool value : values)
    writer->u8(value ? 1 : 0);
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

void write_intrinsics(Writer* writer, const camera::Intrinsics& camera) {
  writer->f64(camera.fx);
  writer->f64(camera.fy);
  writer->f64(camera.cx);
  writer->f64(camera.cy);
  writer->i32(camera.width);
  writer->i32(camera.height);
  writer->f64(camera.k1);
  writer->f64(camera.k2);
  writer->f64(camera.k3);
  writer->f64(camera.p1);
  writer->f64(camera.p2);
}

bool read_intrinsics(Reader* reader, camera::Intrinsics* camera) {
  return reader->f64(&camera->fx) && reader->f64(&camera->fy) && reader->f64(&camera->cx) &&
         reader->f64(&camera->cy) && reader->i32(&camera->width) &&
         reader->i32(&camera->height) && reader->f64(&camera->k1) && reader->f64(&camera->k2) &&
         reader->f64(&camera->k3) && reader->f64(&camera->p1) && reader->f64(&camera->p2);
}

void write_problem(Writer* writer, const BAProblem& problem) {
  writer->string("ISAT_BA_PROBLEM_V1");
  write_vector(writer, problem.cameras, [&](const camera::Intrinsics& camera) {
    write_intrinsics(writer, camera);
  });
  write_vector(writer, problem.poses_R, [&](const Eigen::Matrix3d& rotation) {
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        writer->f64(rotation(row, col));
  });
  write_vector(writer, problem.poses_C, [&](const Eigen::Vector3d& center) {
    writer->f64(center.x());
    writer->f64(center.y());
    writer->f64(center.z());
  });
  write_vector(writer, problem.points3d, [&](const Eigen::Vector3d& point) {
    writer->f64(point.x());
    writer->f64(point.y());
    writer->f64(point.z());
  });
  write_vector(writer, problem.observations, [&](const BAObservation& observation) {
    writer->i32(observation.image_index);
    writer->i32(observation.point_index);
    writer->i32(observation.observation_id);
    writer->f64(observation.u);
    writer->f64(observation.v);
    writer->f64(observation.std_sigma_obs_px);
  });
  write_vector(writer, problem.image_camera_index, [&](int value) { writer->i32(value); });
  write_bool_vector(writer, problem.fix_pose);
  write_vector(writer, problem.fix_intrinsics_flags,
               [&](uint32_t value) { writer->u32(value); });
  write_bool_vector(writer, problem.fix_point);
  write_vector(writer, problem.camera_total_obs, [&](int value) { writer->i32(value); });
  write_vector(writer, problem.camera_distance_priors,
               [&](const BACameraDistancePrior& prior) {
    writer->i32(prior.image_index_a);
    writer->i32(prior.image_index_b);
    writer->f64(prior.distance_m);
    writer->f64(prior.weight);
  });
  writer->u8(problem.optimize_intrinsics ? 1 : 0);
  writer->f64(problem.focal_prior_weight);
  writer->f64(problem.huber_loss_delta);
  writer->f64(problem.tikhonov_lambda);
  writer->i32(problem.relax_intrinsics_obs_threshold);
}

bool read_problem(Reader* reader, BAProblem* problem) {
  std::string magic;
  if (!reader->string(&magic) || magic != "ISAT_BA_PROBLEM_V1")
    return false;
  if (!read_vector(reader, &problem->cameras,
                   [&](camera::Intrinsics* camera) { return read_intrinsics(reader, camera); }) ||
      !read_vector(reader, &problem->poses_R, [&](Eigen::Matrix3d* rotation) {
        for (int row = 0; row < 3; ++row)
          for (int col = 0; col < 3; ++col)
            if (!reader->f64(&(*rotation)(row, col)))
              return false;
        return true;
      }) ||
      !read_vector(reader, &problem->poses_C, [&](Eigen::Vector3d* center) {
        return reader->f64(&(*center).x()) && reader->f64(&(*center).y()) &&
               reader->f64(&(*center).z());
      }) ||
      !read_vector(reader, &problem->points3d, [&](Eigen::Vector3d* point) {
        return reader->f64(&(*point).x()) && reader->f64(&(*point).y()) &&
               reader->f64(&(*point).z());
      }) ||
      !read_vector(reader, &problem->observations, [&](BAObservation* observation) {
        return reader->i32(&observation->image_index) && reader->i32(&observation->point_index) &&
               reader->i32(&observation->observation_id) && reader->f64(&observation->u) &&
               reader->f64(&observation->v) && reader->f64(&observation->std_sigma_obs_px);
      }) ||
      !read_vector(reader, &problem->image_camera_index,
                   [&](int* value) { return reader->i32(value); }) ||
      !read_bool_vector(reader, &problem->fix_pose) ||
      !read_vector(reader, &problem->fix_intrinsics_flags,
                   [&](uint32_t* value) { return reader->u32(value); }) ||
      !read_bool_vector(reader, &problem->fix_point) ||
      !read_vector(reader, &problem->camera_total_obs,
                   [&](int* value) { return reader->i32(value); }) ||
      !read_vector(reader, &problem->camera_distance_priors,
                   [&](BACameraDistancePrior* prior) {
                     return reader->i32(&prior->image_index_a) &&
                            reader->i32(&prior->image_index_b) &&
                            reader->f64(&prior->distance_m) && reader->f64(&prior->weight);
                   }))
    return false;

  uint8_t optimize = 0;
  return reader->u8(&optimize) &&
         reader->f64(&problem->focal_prior_weight) &&
         reader->f64(&problem->huber_loss_delta) &&
         reader->f64(&problem->tikhonov_lambda) &&
         reader->i32(&problem->relax_intrinsics_obs_threshold) &&
         ((problem->optimize_intrinsics = optimize != 0), true);
}

// Read the pre-BAProblem payload for backwards compatibility only. New
// snapshots never write this format, and the solver-specific fields are
// intentionally discarded by make_ba_problem().
bool read_legacy_input(Reader* reader, BAInput* input) {
  std::string magic;
  if (!reader->string(&magic) || magic != "ISAT_BA_INPUT_V1")
    return false;
  if (!read_vector(reader, &input->cameras,
                   [&](camera::Intrinsics* camera) { return read_intrinsics(reader, camera); }) ||
      !read_vector(reader, &input->poses_R, [&](Eigen::Matrix3d* rotation) {
        for (int row = 0; row < 3; ++row)
          for (int col = 0; col < 3; ++col)
            if (!reader->f64(&(*rotation)(row, col)))
              return false;
        return true;
      }) ||
      !read_vector(reader, &input->poses_C, [&](Eigen::Vector3d* center) {
        return reader->f64(&(*center).x()) && reader->f64(&(*center).y()) &&
               reader->f64(&(*center).z());
      }) ||
      !read_vector(reader, &input->points3d, [&](Eigen::Vector3d* point) {
        return reader->f64(&(*point).x()) && reader->f64(&(*point).y()) &&
               reader->f64(&(*point).z());
      }) ||
      !read_vector(reader, &input->observations, [&](BAObservation* observation) {
        return reader->i32(&observation->image_index) && reader->i32(&observation->point_index) &&
               reader->i32(&observation->observation_id) && reader->f64(&observation->u) &&
               reader->f64(&observation->v) && reader->f64(&observation->std_sigma_obs_px);
      }) ||
      !read_vector(reader, &input->image_camera_index,
                   [&](int* value) { return reader->i32(value); }) ||
      !read_bool_vector(reader, &input->fix_pose) ||
      !read_vector(reader, &input->fix_intrinsics_flags,
                   [&](uint32_t* value) { return reader->u32(value); }) ||
      !read_bool_vector(reader, &input->fix_point) ||
      !read_vector(reader, &input->camera_total_obs,
                   [&](int* value) { return reader->i32(value); }) ||
      !read_vector(reader, &input->camera_distance_priors,
                   [&](BACameraDistancePrior* prior) {
                     return reader->i32(&prior->image_index_a) &&
                            reader->i32(&prior->image_index_b) &&
                            reader->f64(&prior->distance_m) && reader->f64(&prior->weight);
                   }))
    return false;

  uint8_t optimize = 0;
  uint8_t ignored_allow = 0;
  int ignored_backend = 0;
  return reader->u8(&optimize) && reader->u8(&ignored_allow) &&
         reader->f64(&input->focal_prior_weight) && reader->f64(&input->huber_loss_delta) &&
         reader->i32(&input->solver_max_num_iterations) &&
         reader->f64(&input->solver_gradient_tolerance) &&
         reader->f64(&input->solver_function_tolerance) &&
         reader->f64(&input->solver_parameter_tolerance) &&
         reader->i32(&input->solver_dense_schur_max_variable_cams) &&
         reader->i32(&input->num_threads) && reader->f64(&input->tikhonov_lambda) &&
         reader->i32(&input->relax_intrinsics_obs_threshold) &&
         reader->i32(&ignored_backend) &&
         ((input->optimize_intrinsics = optimize != 0), true);
}

void write_result(Writer* writer, const BAResult& result) {
  writer->string("ISAT_BA_RESULT_V1");
  writer->u8(result.success ? 1 : 0);
  write_vector(writer, result.poses_R, [&](const Eigen::Matrix3d& rotation) {
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        writer->f64(rotation(row, col));
  });
  write_vector(writer, result.poses_C, [&](const Eigen::Vector3d& center) {
    writer->f64(center.x());
    writer->f64(center.y());
    writer->f64(center.z());
  });
  write_vector(writer, result.points3d, [&](const Eigen::Vector3d& point) {
    writer->f64(point.x());
    writer->f64(point.y());
    writer->f64(point.z());
  });
  write_vector(writer, result.cameras, [&](const camera::Intrinsics& camera) {
    write_intrinsics(writer, camera);
  });
  writer->f64(result.rmse_px);
  writer->i32(result.num_residuals);
}

bool read_result(Reader* reader, BAResult* result) {
  std::string magic;
  uint8_t success = 0;
  if (!reader->string(&magic) || magic != "ISAT_BA_RESULT_V1" || !reader->u8(&success))
    return false;
  result->success = success != 0;
  if (!read_vector(reader, &result->poses_R, [&](Eigen::Matrix3d* rotation) {
        for (int row = 0; row < 3; ++row)
          for (int col = 0; col < 3; ++col)
            if (!reader->f64(&(*rotation)(row, col)))
              return false;
        return true;
      }) ||
      !read_vector(reader, &result->poses_C, [&](Eigen::Vector3d* center) {
        return reader->f64(&(*center).x()) && reader->f64(&(*center).y()) &&
               reader->f64(&(*center).z());
      }) ||
      !read_vector(reader, &result->points3d, [&](Eigen::Vector3d* point) {
        return reader->f64(&(*point).x()) && reader->f64(&(*point).y()) &&
               reader->f64(&(*point).z());
      }) ||
      !read_vector(reader, &result->cameras,
                   [&](camera::Intrinsics* camera) { return read_intrinsics(reader, camera); }) ||
      !reader->f64(&result->rmse_px) || !reader->i32(&result->num_residuals))
    return false;
  return true;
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

template <typename T>
void add_blob(insight::io::IDCWriter* writer, const std::string& name,
              const std::vector<T>& values, const std::string& dtype,
              const std::vector<int>& shape) {
  static const uint8_t empty_value = 0;
  const void* data = values.empty() ? static_cast<const void*>(&empty_value)
                                    : static_cast<const void*>(values.data());
  writer->add_blob(name, data, values.size() * sizeof(T), dtype, shape);
}

template <typename T>
bool read_blob(insight::io::IDCReader& reader, const std::string& name,
               size_t expected_size, std::vector<T>* values) {
  if (!reader.has_blob(name))
    return expected_size == 0 && values != nullptr;
  *values = reader.read_blob<T>(name);
  return values->size() == expected_size;
}

size_t blob_dim0(const insight::io::IDCReader& reader, const std::string& name) {
  if (!reader.has_blob(name))
    return 0;
  const json descriptor = reader.get_blob_descriptor(name);
  if (!descriptor.is_object() || !descriptor.contains("shape") ||
      !descriptor["shape"].is_array() || descriptor["shape"].empty())
    return 0;
  const int dimension = descriptor["shape"][0].get<int>();
  return dimension > 0 ? static_cast<size_t>(dimension) : 0;
}

std::vector<double> flatten_cameras(const std::vector<camera::Intrinsics>& cameras) {
  std::vector<double> values;
  values.reserve(cameras.size() * 9);
  for (const auto& camera : cameras) {
    values.insert(values.end(),
                  {camera.fx, camera.fy, camera.cx, camera.cy, camera.k1,
                   camera.k2, camera.k3, camera.p1, camera.p2});
  }
  return values;
}

std::vector<int32_t> flatten_camera_dimensions(
    const std::vector<camera::Intrinsics>& cameras) {
  std::vector<int32_t> values;
  values.reserve(cameras.size() * 2);
  for (const auto& camera : cameras)
    values.insert(values.end(), {camera.width, camera.height});
  return values;
}

bool unflatten_cameras(const std::vector<double>& values,
                       const std::vector<int32_t>& dimensions,
                       std::vector<camera::Intrinsics>* cameras) {
  if (values.size() != cameras->size() * 9 || dimensions.size() != cameras->size() * 2)
    return false;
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
    camera.width = dimensions[i * 2 + 0];
    camera.height = dimensions[i * 2 + 1];
  }
  return true;
}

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

bool unflatten_vectors(const std::vector<double>& values,
                       std::vector<Eigen::Vector3d>* vectors) {
  if (values.size() != vectors->size() * 3)
    return false;
  for (size_t i = 0; i < vectors->size(); ++i)
    (*vectors)[i] = Eigen::Vector3d(values[i * 3], values[i * 3 + 1], values[i * 3 + 2]);
  return true;
}

void set_problem_metadata(json* metadata, const BAProblem& problem,
                          const BAResult* reference) {
  (*metadata)["format"] = "isat_ba_problem";
  (*metadata)["schema_version"] = 1;
  (*metadata)["task_type"] = "bundle_adjustment_problem";
  (*metadata)["container"] = "isat_idc";
  (*metadata)["reference_present"] = reference != nullptr;
  (*metadata)["counts"] = {{"cameras", problem.cameras.size()},
                            {"poses", problem.poses_R.size()},
                            {"points", problem.points3d.size()},
                            {"observations", problem.observations.size()}};
  (*metadata)["problem"] = {
      {"optimize_intrinsics", problem.optimize_intrinsics},
      {"focal_prior_weight", problem.focal_prior_weight},
      {"huber_loss_delta", problem.huber_loss_delta},
      {"tikhonov_lambda", problem.tikhonov_lambda},
      {"relax_intrinsics_obs_threshold", problem.relax_intrinsics_obs_threshold}};
}

void add_problem_blobs(insight::io::IDCWriter* writer, const BAProblem& problem) {
  add_blob(writer, "problem/cameras/parameters", flatten_cameras(problem.cameras), "float64",
           {static_cast<int>(problem.cameras.size()), 9});
  add_blob(writer, "problem/cameras/dimensions", flatten_camera_dimensions(problem.cameras),
           "int32", {static_cast<int>(problem.cameras.size()), 2});
  add_blob(writer, "problem/poses/rotation", flatten_rotations(problem.poses_R), "float64",
           {static_cast<int>(problem.poses_R.size()), 3, 3});
  add_blob(writer, "problem/poses/center", flatten_vectors(problem.poses_C), "float64",
           {static_cast<int>(problem.poses_C.size()), 3});
  add_blob(writer, "problem/points/xyz", flatten_vectors(problem.points3d), "float64",
           {static_cast<int>(problem.points3d.size()), 3});

  std::vector<int32_t> observation_indices;
  std::vector<double> observation_values;
  observation_indices.reserve(problem.observations.size() * 3);
  observation_values.reserve(problem.observations.size() * 3);
  for (const auto& observation : problem.observations) {
    observation_indices.insert(observation_indices.end(),
                               {observation.image_index, observation.point_index,
                                observation.observation_id});
    observation_values.insert(observation_values.end(),
                              {observation.u, observation.v, observation.std_sigma_obs_px});
  }
  add_blob(writer, "problem/observations/indices", observation_indices, "int32",
           {static_cast<int>(problem.observations.size()), 3});
  add_blob(writer, "problem/observations/values", observation_values, "float64",
           {static_cast<int>(problem.observations.size()), 3});

  std::vector<int32_t> image_camera_index(problem.image_camera_index.begin(),
                                           problem.image_camera_index.end());
  std::vector<uint8_t> fix_pose(problem.fix_pose.begin(), problem.fix_pose.end());
  std::vector<uint8_t> fix_point(problem.fix_point.begin(), problem.fix_point.end());
  add_blob(writer, "problem/image_camera_index", image_camera_index, "int32",
           {static_cast<int>(image_camera_index.size())});
  add_blob(writer, "problem/fix_pose", fix_pose, "uint8",
           {static_cast<int>(fix_pose.size())});
  add_blob(writer, "problem/fix_intrinsics_flags", problem.fix_intrinsics_flags, "uint32",
           {static_cast<int>(problem.fix_intrinsics_flags.size())});
  add_blob(writer, "problem/fix_point", fix_point, "uint8",
           {static_cast<int>(fix_point.size())});

  std::vector<int32_t> camera_total_obs(problem.camera_total_obs.begin(),
                                         problem.camera_total_obs.end());
  add_blob(writer, "problem/camera_total_obs", camera_total_obs, "int32",
           {static_cast<int>(camera_total_obs.size())});

  std::vector<int32_t> prior_indices;
  std::vector<double> prior_values;
  prior_indices.reserve(problem.camera_distance_priors.size() * 2);
  prior_values.reserve(problem.camera_distance_priors.size() * 2);
  for (const auto& prior : problem.camera_distance_priors) {
    prior_indices.insert(prior_indices.end(), {prior.image_index_a, prior.image_index_b});
    prior_values.insert(prior_values.end(), {prior.distance_m, prior.weight});
  }
  add_blob(writer, "problem/distance_priors/indices", prior_indices, "int32",
           {static_cast<int>(problem.camera_distance_priors.size()), 2});
  add_blob(writer, "problem/distance_priors/values", prior_values, "float64",
           {static_cast<int>(problem.camera_distance_priors.size()), 2});
}

void add_result_blobs(insight::io::IDCWriter* writer, const BAResult& result) {
  std::vector<uint8_t> success = {static_cast<uint8_t>(result.success ? 1 : 0)};
  add_blob(writer, "reference/success", success, "uint8", {1});
  add_blob(writer, "reference/poses/rotation", flatten_rotations(result.poses_R), "float64",
           {static_cast<int>(result.poses_R.size()), 3, 3});
  add_blob(writer, "reference/poses/center", flatten_vectors(result.poses_C), "float64",
           {static_cast<int>(result.poses_C.size()), 3});
  add_blob(writer, "reference/points/xyz", flatten_vectors(result.points3d), "float64",
           {static_cast<int>(result.points3d.size()), 3});
  add_blob(writer, "reference/cameras/parameters", flatten_cameras(result.cameras), "float64",
           {static_cast<int>(result.cameras.size()), 9});
  add_blob(writer, "reference/cameras/dimensions", flatten_camera_dimensions(result.cameras),
           "int32", {static_cast<int>(result.cameras.size()), 2});
}

bool write_ba_problem_idc(const std::filesystem::path& path, const BAProblem& problem,
                          const BAResult* reference, const BASnapshotMetadata& metadata) {
  insight::io::IDCWriter writer(path.string());
  json descriptor = metadata_to_json(metadata);
  set_problem_metadata(&descriptor, problem, reference);
  if (reference) {
    descriptor["reference"] = {
        {"rmse_px", reference->rmse_px},
        {"num_residuals", reference->num_residuals}};
  }
  writer.set_metadata(descriptor);
  add_problem_blobs(&writer, problem);
  if (reference)
    add_result_blobs(&writer, *reference);
  return writer.write();
}

bool read_ba_problem_idc(const std::filesystem::path& path, BAProblem* problem,
                         BAResult* reference, BASnapshotMetadata* metadata) {
  insight::io::IDCReader reader(path.string());
  if (!reader.is_valid() || !problem || !metadata)
    return false;
  const json& descriptor = reader.get_metadata();
  if (descriptor.value("format", "") != "isat_ba_problem" ||
      descriptor.value("schema_version", 0) != 1)
    return false;
  metadata_from_json(descriptor, metadata);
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
  problem->optimize_intrinsics =
      descriptor.value("problem", json::object()).value("optimize_intrinsics", false);
  const json problem_metadata = descriptor.value("problem", json::object());
  problem->focal_prior_weight = problem_metadata.value("focal_prior_weight", 0.0);
  problem->huber_loss_delta = problem_metadata.value("huber_loss_delta", 4.0);
  problem->tikhonov_lambda = problem_metadata.value("tikhonov_lambda", 0.0);
  problem->relax_intrinsics_obs_threshold =
      problem_metadata.value("relax_intrinsics_obs_threshold", 50000);

  std::vector<double> camera_values, rotations, centers, points_values;
  std::vector<int32_t> camera_dimensions;
  if (!read_blob(reader, "problem/cameras/parameters", cameras * 9, &camera_values) ||
      !read_blob(reader, "problem/cameras/dimensions", cameras * 2, &camera_dimensions) ||
      !unflatten_cameras(camera_values, camera_dimensions, &problem->cameras) ||
      !read_blob(reader, "problem/poses/rotation", poses * 9, &rotations) ||
      !read_blob(reader, "problem/poses/center", poses * 3, &centers) ||
      !read_blob(reader, "problem/points/xyz", points * 3, &points_values) ||
      !unflatten_rotations(rotations, &problem->poses_R) ||
      !unflatten_vectors(centers, &problem->poses_C) ||
      !unflatten_vectors(points_values, &problem->points3d))
    return false;

  std::vector<int32_t> observation_indices;
  std::vector<double> observation_values;
  if (!read_blob(reader, "problem/observations/indices", observations * 3,
                 &observation_indices) ||
      !read_blob(reader, "problem/observations/values", observations * 3,
                 &observation_values))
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
  const size_t camera_total_obs_size = blob_dim0(reader, "problem/camera_total_obs");
  if (!read_blob(reader, "problem/image_camera_index", poses,
                 &image_camera_index) ||
      !read_blob(reader, "problem/fix_pose", poses, &fix_pose) ||
      !read_blob(reader, "problem/fix_intrinsics_flags", cameras,
                 &problem->fix_intrinsics_flags) ||
      !read_blob(reader, "problem/fix_point", points, &fix_point) ||
      !read_blob(reader, "problem/camera_total_obs", camera_total_obs_size,
                 &camera_total_obs))
    return false;
  problem->image_camera_index.assign(image_camera_index.begin(), image_camera_index.end());
  problem->fix_pose.assign(fix_pose.begin(), fix_pose.end());
  problem->fix_point.assign(fix_point.begin(), fix_point.end());
  problem->camera_total_obs.assign(camera_total_obs.begin(), camera_total_obs.end());

  const size_t num_priors = blob_dim0(reader, "problem/distance_priors/indices");
  std::vector<int32_t> prior_indices;
  std::vector<double> prior_values;
  if (!read_blob(reader, "problem/distance_priors/indices", num_priors * 2,
                 &prior_indices) ||
      !read_blob(reader, "problem/distance_priors/values", num_priors * 2, &prior_values))
    return false;
  problem->camera_distance_priors.resize(num_priors);
  for (size_t i = 0; i < num_priors; ++i) {
    problem->camera_distance_priors[i] = {
        prior_indices[i * 2], prior_indices[i * 2 + 1], prior_values[i * 2],
        prior_values[i * 2 + 1]};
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
        !unflatten_vectors(result_points, &reference->points3d) ||
        !unflatten_cameras(result_camera_values, result_camera_dimensions,
                           &reference->cameras))
      return false;
    reference->rmse_px = reference_metadata.value("rmse_px", 0.0);
    reference->num_residuals = reference_metadata.value("num_residuals", 0);
  }
  return true;
}

} // namespace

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

  const std::time_t now = std::chrono::system_clock::to_time_t(
      std::chrono::system_clock::now());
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
    problem.fix_intrinsics_flags.assign(problem.cameras.size(),
                                        static_cast<uint32_t>(kFixIntrAll));
  problem.fix_point = input.fix_point;
  problem.camera_total_obs = input.camera_total_obs;
  problem.camera_distance_priors = input.camera_distance_priors;
  problem.optimize_intrinsics = input.optimize_intrinsics;
  problem.focal_prior_weight = input.focal_prior_weight;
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
  input->huber_loss_delta = problem.huber_loss_delta;
  input->tikhonov_lambda = problem.tikhonov_lambda;
  input->relax_intrinsics_obs_threshold = problem.relax_intrinsics_obs_threshold;
}

bool write_ba_snapshot(const std::filesystem::path& directory, const BAProblem& problem,
                       const BAResult* reference, const BASnapshotMetadata& metadata) {
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  if (error)
    return false;
  return write_ba_problem_idc(directory / "problem.isat_ba", problem, reference, metadata);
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
  if (std::filesystem::exists(idc_path))
    return read_ba_problem_idc(idc_path, problem, reference, metadata);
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
      manifest.value(legacy ? "input_file" : "problem_file",
                     legacy ? "input.bin" : "problem.bin");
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
  if (manifest.contains(hash_key)) {
    const uint64_t expected = manifest[hash_key].get<uint64_t>();
    if (expected != fnv1a_file(directory / problem_file))
      return false;
  }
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
    if (manifest.contains("reference_fnv1a64")) {
      const uint64_t expected = manifest["reference_fnv1a64"].get<uint64_t>();
      if (expected != fnv1a_file(directory / "reference.bin"))
        return false;
    }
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

} // namespace sfm
} // namespace insight
