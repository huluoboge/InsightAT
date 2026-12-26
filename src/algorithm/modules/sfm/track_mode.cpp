#include "track_mode.h"

#include <Eigen/LU>
#include <atomic>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>

namespace insight {
namespace sfm {
namespace {
std::atomic<int> g_sfm_random_seed{-1};
}

void set_sfm_random_seed(int seed) { g_sfm_random_seed.store(seed); }
int sfm_random_seed() { return g_sfm_random_seed.load(); }

bool parse_initial_pair(const std::string& text, int* image0, int* image1) {
  const size_t comma = text.find(',');
  if (comma == std::string::npos || comma == 0 || comma + 1 >= text.size())
    return false;
  const auto parse = [](const std::string& s, int* out) {
    if (s.empty() || s.size() > 9)
      return false;
    for (char c : s)
      if (c < '0' || c > '9')
        return false;
    *out = std::stoi(s);
    return true;
  };
  return parse(text.substr(0, comma), image0) && parse(text.substr(comma + 1), image1) &&
         *image0 != *image1;
}

bool load_initial_poses(const std::string& path, InitialPoses* poses, std::string* error) {
  try {
    std::ifstream in(path);
    if (!in)
      throw std::runtime_error("cannot open " + path);
    nlohmann::json j;
    in >> j;
    InitialPoses p;
    p.image0 = j.at("image0").get<int>();
    p.image1 = j.at("image1").get<int>();
    const auto r = j.at("R1").get<std::vector<double>>();
    const auto c = j.at("C1").get<std::vector<double>>();
    if (r.size() != 9 || c.size() != 3)
      throw std::runtime_error("R1 must have 9 row-major values and C1 must have 3 values");
    for (int i = 0; i < 3; ++i) {
      p.C1(i) = c[static_cast<size_t>(i)];
      for (int k = 0; k < 3; ++k)
        p.R1(i, k) = r[static_cast<size_t>(i * 3 + k)];
    }
    if (p.image0 < 0 || p.image1 < 0 || p.image0 == p.image1)
      throw std::runtime_error("invalid initial image indices");
    if (!p.R1.allFinite() || !p.C1.allFinite() || p.C1.norm() <= 1e-12 ||
        (p.R1.transpose() * p.R1 - Eigen::Matrix3d::Identity()).norm() > 1e-4 ||
        std::abs(p.R1.determinant() - 1.0) > 1e-4)
      throw std::runtime_error("invalid initial rotation or camera center");
    *poses = p;
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    return false;
  }
}

bool save_initial_poses(const std::string& path, const InitialPoses& poses) {
  nlohmann::json j;
  j["image0"] = poses.image0;
  j["image1"] = poses.image1;
  std::vector<double> r, c;
  for (int i = 0; i < 3; ++i) {
    c.push_back(poses.C1(i));
    for (int k = 0; k < 3; ++k)
      r.push_back(poses.R1(i, k));
  }
  j["R1"] = r;
  j["C1"] = c;
  std::ofstream out(path);
  out << j.dump(2) << "\n";
  return static_cast<bool>(out);
}

bool load_incremental_track_options(const std::string& path, IncrementalTrackOptions* options,
                                    std::string* error) {
  try {
    std::ifstream in(path);
    if (!in)
      throw std::runtime_error("cannot open " + path);
    nlohmann::json j;
    in >> j;
    if (!j.is_object())
      throw std::runtime_error("track mode config must be a JSON object");
    IncrementalTrackOptions o = *options;
    const std::vector<std::pair<std::string, double*>> doubles = {
        {"create_max_angle_deg", &o.create_max_angle_deg},
        {"continue_max_angle_deg", &o.continue_max_angle_deg},
        {"complete_max_reproj_px", &o.complete_max_reproj_px},
        {"merge_max_reproj_px", &o.merge_max_reproj_px},
        {"retriangulate_max_angle_deg", &o.retriangulate_max_angle_deg},
        {"min_tri_angle_deg", &o.min_tri_angle_deg},
        {"max_tri_angle_deg", &o.max_tri_angle_deg},
        {"create_max_reproj_px", &o.create_max_reproj_px},
        {"continue_max_reproj_px", &o.continue_max_reproj_px}};
    const std::vector<std::pair<std::string, int*>> ints = {
        {"complete_max_transitivity", &o.complete_max_transitivity},
        {"max_completion_edges", &o.max_completion_edges},
        {"ransac_max_pair_samples", &o.ransac_max_pair_samples},
        {"cache_mb", &o.cache_mb}};
    for (auto it = j.begin(); it != j.end(); ++it) {
      bool found = false;
      for (const auto& kv : doubles) {
        if (it.key() == kv.first) {
          *kv.second = it.value().get<double>();
          const bool allow_zero =
              kv.first == "create_max_reproj_px" || kv.first == "continue_max_reproj_px";
          if (!std::isfinite(*kv.second) || *kv.second < 0 || (!allow_zero && *kv.second == 0))
            throw std::runtime_error("invalid value for " + it.key());
          found = true;
        }
      }
      for (const auto& kv : ints) {
        if (it.key() == kv.first) {
          if (!it.value().is_number_integer())
            throw std::runtime_error("expected integer for " + it.key());
          *kv.second = it.value().get<int>();
          if (*kv.second <= 0)
            throw std::runtime_error("invalid value for " + it.key());
          found = true;
        }
      }
      if (it.key() == "pnp") {
        const std::string v = it.value().get<std::string>();
        if (v != "multiple" && v != "voted")
          throw std::runtime_error("pnp must be multiple or voted");
        o.voted_pnp = v == "voted";
        found = true;
      }
      if (!found)
        throw std::runtime_error("unknown track mode config key: " + it.key());
    }
    if (o.min_tri_angle_deg >= o.max_tri_angle_deg)
      throw std::runtime_error("min_tri_angle_deg must be smaller than max_tri_angle_deg");
    *options = o;
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    return false;
  }
}

} // namespace sfm
} // namespace insight
