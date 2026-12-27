#include "fisheye_final_refinement.h"

#include "../../io/geopack.h"
#include "../../io/track_store_idc.h"
#include "../camera/camera_utils.h"
#include "bundle_adjustment_analytic.h"
#include "calibrated_fisheye_geometry.h"
#include "track_mode.h"
#include "verified_matches.h"
#include "view_graph.h"

#include <Eigen/Dense>
#include <PoseLib/robust.h>
#include <algorithm>
#include <array>
#include <bitset>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <glog/logging.h>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace insight {
namespace sfm {
namespace {

using json = nlohmann::json;
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using Clock = std::chrono::steady_clock;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kPi = 3.14159265358979323846;

double seconds(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

template <typename F> void parallel_for(int n, int threads, const F& fn) {
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 16) num_threads(std::max(1, threads))
  for (int i = 0; i < n; ++i)
    fn(i);
#else
  (void)threads;
  for (int i = 0; i < n; ++i)
    fn(i);
#endif
}

double median(std::vector<double> v) {
  if (v.empty())
    return -1.0;
  const size_t m = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(m), v.end());
  return v[m];
}

uint64_t pair_key(int a, int b) {
  if (a > b)
    std::swap(a, b);
  return (static_cast<uint64_t>(static_cast<uint32_t>(a)) << 32) | static_cast<uint32_t>(b);
}

uint64_t mix(uint64_t x) {
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}

int grid_cell(const camera::Intrinsics& K, double u, double v, int cols = 8, int rows = 8) {
  const double w = K.width > 0 ? K.width : std::max(1.0, 2.0 * K.cx);
  const double h = K.height > 0 ? K.height : std::max(1.0, 2.0 * K.cy);
  const int x = std::clamp(static_cast<int>(u / w * cols), 0, cols - 1);
  const int y = std::clamp(static_cast<int>(v / h * rows), 0, rows - 1);
  return y * cols + x;
}

M3 skew(const V3& v) {
  M3 m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

double rotation_angle(const M3& a, const M3& b) {
  const Eigen::AngleAxisd aa(a * b.transpose());
  return std::abs(aa.angle()) * 180.0 / kPi;
}

bool same_camera(const camera::Intrinsics& a, const camera::Intrinsics& b) {
  return a.model == b.model && a.fx == b.fx && a.fy == b.fy && a.cx == b.cx && a.cy == b.cy &&
         a.k1 == b.k1 && a.k2 == b.k2 && a.k3 == b.k3 && a.k4 == b.k4 && a.p1 == b.p1 &&
         a.p2 == b.p2 && a.theta_max == b.theta_max;
}

json camera_json(const camera::Intrinsics& K) {
  return {{"model", static_cast<int>(K.model)},
          {"source", static_cast<int>(K.source)},
          {"allow_refinement", K.allow_refinement},
          {"fx", K.fx},
          {"fy", K.fy},
          {"cx", K.cx},
          {"cy", K.cy},
          {"width", K.width},
          {"height", K.height},
          {"k1", K.k1},
          {"k2", K.k2},
          {"k3", K.k3},
          {"k4", K.k4},
          {"p1", K.p1},
          {"p2", K.p2},
          {"theta_max", K.theta_max},
          {"fov_deg", K.fov_deg},
          {"image_circle_cx", K.image_circle_cx},
          {"image_circle_cy", K.image_circle_cy},
          {"image_circle_radius", K.image_circle_radius}};
}

camera::Intrinsics camera_from_json(const json& j) {
  camera::Intrinsics K;
  K.model = static_cast<camera::CameraModelType>(j.at("model").get<int>());
  K.source = static_cast<camera::IntrinsicsSource>(j.value("source", 1));
  K.allow_refinement = j.value("allow_refinement", false);
  K.fx = j.at("fx");
  K.fy = j.at("fy");
  K.cx = j.at("cx");
  K.cy = j.at("cy");
  K.width = j.value("width", 0);
  K.height = j.value("height", 0);
  K.k1 = j.value("k1", 0.0);
  K.k2 = j.value("k2", 0.0);
  K.k3 = j.value("k3", 0.0);
  K.k4 = j.value("k4", 0.0);
  K.p1 = j.value("p1", 0.0);
  K.p2 = j.value("p2", 0.0);
  K.theta_max = j.value("theta_max", 0.0);
  K.fov_deg = j.value("fov_deg", 0.0);
  K.image_circle_cx = j.value("image_circle_cx", 0.0);
  K.image_circle_cy = j.value("image_circle_cy", 0.0);
  K.image_circle_radius = j.value("image_circle_radius", 0.0);
  return K;
}

struct Feature {
  uint32_t image = 0;
  uint32_t feature = 0;
  float u = 0, v = 0, scale = 1;
  int initial = -1;
  Eigen::Vector3f bearing = Eigen::Vector3f::Zero();
  bool valid = false;
};

struct Point {
  V3 x = V3::Zero();
  std::vector<int> obs;
  bool alive = true;
};

struct Model {
  std::vector<M3> R;
  std::vector<V3> C;
  std::vector<char> reg;
  std::vector<camera::Intrinsics> cameras;
  std::vector<Point> points;
  std::vector<int> assign;

  int point_count() const {
    int n = 0;
    for (const auto& p : points)
      n += p.alive ? 1 : 0;
    return n;
  }
  int observation_count() const {
    return static_cast<int>(
        std::count_if(assign.begin(), assign.end(), [](int a) { return a >= 0; }));
  }
};

struct Corr {
  int f = -1;
  int p = -1;
  int votes = 0;
  V3 x = V3::Zero();
};

struct Score {
  int n2 = 0;
  int n4 = 0;
  int cells = 0;
  double median = kInf;
};

thread_local FisheyeSupportHistory* g_history = nullptr;

} // namespace

FisheyeSupportHistory* fisheye_support_history() { return g_history; }
void set_fisheye_support_history(FisheyeSupportHistory* history) { g_history = history; }

void FisheyeInitialTracks::capture(const TrackStore& store) {
  entries.clear();
  entries.reserve(store.num_observations());
  for (size_t o = 0; o < store.num_observations(); ++o) {
    const int id = static_cast<int>(o);
    Entry e;
    e.image = store.obs_image_index(id);
    e.feature = store.obs_feature_id(id);
    e.u = store.obs_u(id);
    e.v = store.obs_v(id);
    e.scale = store.obs_scale(id);
    e.track = store.obs_track_id(id);
    entries.push_back(e);
  }
}

void FisheyeSupportHistory::before_solve(const TrackStore& store, const BAInput& input,
                                         const std::vector<int>& mapping, bool global) {
  std::vector<int> sampled(mapping.size(), 0);
  for (const auto& o : input.observations)
    if (o.image_index >= 0 && static_cast<size_t>(o.image_index) < mapping.size())
      ++sampled[static_cast<size_t>(o.image_index)];
  auto& pending = global ? pending_global_ : pending_local_;
  for (size_t i = 0; i < mapping.size(); ++i) {
    const int im = mapping[i];
    if (im < 0 || static_cast<size_t>(im) >= images.size() || sampled[i] == 0)
      continue;
    if (i < input.fix_pose.size() && input.fix_pose[i] && !global)
      continue;
    auto& h =
        global ? images[static_cast<size_t>(im)].global : images[static_cast<size_t>(im)].local;
    if (h.before >= 0)
      continue;
    h.before = store.image_tri_count(im);
    h.sampled = sampled[i];
    pending.push_back(im);
  }
}

void FisheyeSupportHistory::after_solve(const TrackStore& store, const BAInput&,
                                        const std::vector<int>&, bool global) {
  const auto& pending = global ? pending_global_ : pending_local_;
  for (int im : pending) {
    auto& h =
        global ? images[static_cast<size_t>(im)].global : images[static_cast<size_t>(im)].local;
    if (h.after < 0)
      h.after = store.image_tri_count(im);
  }
}

void FisheyeSupportHistory::finish_local(const TrackStore& store) {
  for (int im : pending_local_)
    images[static_cast<size_t>(im)].local.finished = store.image_tri_count(im);
  pending_local_.clear();
}

void FisheyeSupportHistory::finish_global(const TrackStore& store,
                                          const std::vector<bool>& registered) {
  for (int im : pending_global_)
    images[static_cast<size_t>(im)].global.finished = store.image_tri_count(im);
  pending_global_.clear();
  for (size_t i = 0; i < images.size() && i < registered.size(); ++i) {
    if (!registered[i])
      continue;
    auto& h = images[i];
    const int n = store.image_tri_count(static_cast<int>(i));
    h.max_observations = std::max(h.max_observations, n);
    if (n < 30 || (h.pnp_inliers > 0 && 2 * n < h.pnp_inliers))
      ++h.consecutive_weak;
    else
      h.consecutive_weak = 0;
  }
}

namespace {

class Engine {
public:
  Engine(const FisheyeFinalRefinementOptions& o, FisheyeRefinementContext& c) : opt(o), ctx(c) {}

  const FisheyeFinalRefinementOptions& opt;
  FisheyeRefinementContext& ctx;
  int n = 0;
  int threads = 1;
  std::vector<Feature> feat;
  std::vector<int> image_begin;
  std::vector<std::vector<int>> lookup;
  std::vector<std::vector<int>> initial_groups;
  std::vector<uint8_t> holdout;
  VerifiedMatchIndex matches;
  std::vector<VerifiedMatchImageView> views;
  Model m;
  std::vector<Eigen::Vector3f> world;
  std::vector<int> attempts;
  std::vector<char> corrected;  ///< Successfully re-registered images.
  std::vector<char> unresolved; ///< Marked images whose pose could not be corrected.
  json report = json::object();

  // Current strict matching state.
  bool strict = false;
  double match_threshold = 16.0;
  double fallback_threshold = 16.0;
  double scene_scale = 1.0;
  std::vector<char> fallback_images;
  std::unordered_set<uint64_t> downgraded_pairs;

  std::vector<camera::Intrinsics> initial_cameras;
  std::vector<uint32_t> auto_final_masks;

  bool auto_camera_adjustable(size_t c) const {
    if (!opt.auto_intrinsics || !ctx.optimize_intrinsics || c >= m.cameras.size())
      return false;
    if (c < ctx.fixed_intrinsics.size() && ctx.fixed_intrinsics[c])
      return false;
    const auto& k = m.cameras[c];
    if (k.is_equirectangular())
      return false;
    const bool explicit_initials = k.source == camera::IntrinsicsSource::kUser ||
                                   k.source == camera::IntrinsicsSource::kImported;
    return !explicit_initials || k.allow_refinement;
  }

  const camera::Intrinsics& K(int im) const {
    return m.cameras[static_cast<size_t>((*ctx.image_to_camera)[static_cast<size_t>(im)])];
  }

  int find(uint32_t im, uint32_t f) const {
    if (im >= lookup.size() || f >= lookup[im].size())
      return -1;
    return lookup[im][f];
  }

  bool init() {
    n = ctx.store->num_images();
    threads = ctx.threads > 0 ? ctx.threads : static_cast<int>(std::thread::hardware_concurrency());
    threads = std::max(1, threads);
    if (!matches.open(ctx.matches_path) || matches.num_images() != n) {
      LOG(ERROR) << "[final_refinement] cannot open verified matches " << ctx.matches_path;
      return false;
    }
    matches.set_cache_bytes(2048ull * 1024 * 1024);
    if (!matches.enable_mapped_reads()) {
      LOG(ERROR) << "[final_refinement] cannot map verified matches";
      return false;
    }
    views.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
      if (!matches.image_view(static_cast<uint32_t>(i), &views[static_cast<size_t>(i)]))
        return false;

    std::vector<Feature> all;
    if (ctx.initial_tracks) {
      all.reserve(ctx.initial_tracks->entries.size());
      for (const auto& e : ctx.initial_tracks->entries) {
        if (e.image >= static_cast<uint32_t>(n))
          continue;
        Feature f;
        f.image = e.image;
        f.feature = e.feature;
        f.u = e.u;
        f.v = e.v;
        f.scale = e.scale;
        f.initial = e.track;
        all.push_back(f);
      }
    }
    const TrackStore& s = *ctx.store;
    for (size_t o = 0; o < s.num_observations(); ++o) {
      const int id = static_cast<int>(o);
      Feature f;
      f.image = s.obs_image_index(id);
      f.feature = s.obs_feature_id(id);
      f.u = s.obs_u(id);
      f.v = s.obs_v(id);
      f.scale = s.obs_scale(id);
      f.initial = -1;
      all.push_back(f);
    }
    // Initial entries precede current entries, so a stable sort keeps the initial grouping.
    std::stable_sort(all.begin(), all.end(), [](const Feature& a, const Feature& b) {
      return a.image != b.image ? a.image < b.image : a.feature < b.feature;
    });
    feat.reserve(all.size());
    int duplicates = 0;
    for (const auto& f : all) {
      if (f.image >= static_cast<uint32_t>(n))
        continue;
      if (!feat.empty() && feat.back().image == f.image && feat.back().feature == f.feature) {
        ++duplicates;
        continue;
      }
      feat.push_back(f);
    }
    all.clear();
    all.shrink_to_fit();
    image_begin.assign(static_cast<size_t>(n) + 1, 0);
    lookup.assign(static_cast<size_t>(n), {});
    for (const auto& f : feat) {
      ++image_begin[f.image + 1];
      auto& l = lookup[f.image];
      if (l.size() <= f.feature)
        l.resize(static_cast<size_t>(f.feature) + 1, -1);
    }
    for (int i = 0; i < n; ++i)
      image_begin[static_cast<size_t>(i) + 1] += image_begin[static_cast<size_t>(i)];
    std::unordered_map<int, int> group_index;
    for (size_t i = 0; i < feat.size(); ++i) {
      lookup[feat[i].image][feat[i].feature] = static_cast<int>(i);
      if (feat[i].initial >= 0) {
        auto it = group_index.emplace(feat[i].initial, static_cast<int>(initial_groups.size()));
        if (it.second)
          initial_groups.emplace_back();
        initial_groups[static_cast<size_t>(it.first->second)].push_back(static_cast<int>(i));
      }
    }
    holdout.assign(feat.size(), 0);
    for (size_t i = 0; i < feat.size(); ++i) {
      const uint64_t key = (static_cast<uint64_t>(feat[i].image) << 32) | feat[i].feature;
      holdout[i] = mix(key) % 50 == 0 ? 1 : 0;
    }

    m.R = *ctx.R;
    m.C = *ctx.C;
    m.cameras = *ctx.cameras;
    m.reg.assign(static_cast<size_t>(n), 0);
    for (int i = 0; i < n; ++i)
      m.reg[static_cast<size_t>(i)] = (*ctx.registered)[static_cast<size_t>(i)] ? 1 : 0;
    m.assign.assign(feat.size(), -1);
    int conflicts = 0;
    for (size_t t = 0; t < s.num_tracks(); ++t) {
      const int tid = static_cast<int>(t);
      if (!s.is_track_valid(tid) || !s.track_has_triangulated_xyz(tid))
        continue;
      float x, y, z;
      s.get_track_xyz(tid, &x, &y, &z);
      Point p;
      p.x = V3(x, y, z);
      const int pid = static_cast<int>(m.points.size());
      std::unordered_set<uint32_t> seen;
      for (int o : s.track_all_obs_ids_view(tid)) {
        if (!s.is_obs_valid(o))
          continue;
        const int f = find(s.obs_image_index(o), s.obs_feature_id(o));
        if (f < 0 || !m.reg[feat[static_cast<size_t>(f)].image])
          continue;
        if (m.assign[static_cast<size_t>(f)] >= 0 ||
            !seen.insert(feat[static_cast<size_t>(f)].image).second) {
          ++conflicts;
          continue;
        }
        m.assign[static_cast<size_t>(f)] = pid;
        p.obs.push_back(f);
      }
      if (p.obs.size() >= 2 && p.x.allFinite()) {
        m.points.push_back(std::move(p));
      } else {
        for (int f : p.obs)
          m.assign[static_cast<size_t>(f)] = -1;
      }
    }
    initial_cameras = m.cameras;
    const bool has_brown =
        std::any_of(m.cameras.begin(), m.cameras.end(), [](const camera::Intrinsics& k) {
          return k.model == camera::CameraModelType::kBrownConrady;
        });
    if (has_brown) {
      original_holdout = holdout;
      select_multiview_holdout();
    }
    update_bearings();
    update_world();
    attempts.assign(static_cast<size_t>(n), 0);
    corrected.assign(static_cast<size_t>(n), 0);
    unresolved.assign(static_cast<size_t>(n), 0);
    fallback_images.assign(static_cast<size_t>(n), 0);
    report["catalog"] = {{"features", feat.size()},
                         {"initial_tracks", initial_groups.size()},
                         {"duplicate_records", duplicates},
                         {"conflicting_observations_removed", conflicts}};
    return true;
  }

  std::vector<uint8_t> original_holdout;

  void select_multiview_holdout() {
    auto hash = [&](int f) {
      const auto& ft = feat[static_cast<size_t>(f)];
      return mix((static_cast<uint64_t>(ft.image) << 32) | ft.feature);
    };
    std::vector<std::pair<uint64_t, int>> preferred, fallback;
    size_t observations = 0;
    for (const auto& p : m.points) {
      if (!p.alive || p.obs.size() < 2)
        continue;
      observations += p.obs.size();
      int chosen = p.obs.front();
      for (int f : p.obs)
        if (hash(f) < hash(chosen))
          chosen = f;
      const uint64_t order = mix(hash(chosen) ^ 0xd1b54a32d192ed03ULL);
      (p.obs.size() >= 3 ? preferred : fallback).emplace_back(order, chosen);
    }
    std::sort(preferred.begin(), preferred.end());
    const size_t target = std::max<size_t>(
        20, static_cast<size_t>(std::ceil(0.02 * static_cast<double>(observations))));
    holdout.assign(feat.size(), 0);
    const size_t multi = std::min(target, preferred.size());
    for (size_t i = 0; i < multi; ++i)
      holdout[static_cast<size_t>(preferred[i].second)] = 1;
    size_t fallback_count = 0;
    if (multi < 20) {
      std::sort(fallback.begin(), fallback.end());
      fallback_count = std::min(size_t(20) - multi, fallback.size());
      for (size_t i = 0; i < fallback_count; ++i)
        holdout[static_cast<size_t>(fallback[i].second)] = 1;
    }
    report["holdout_selection"] = {{"policy", "prefer_multiview_tracks"},
                                   {"selected", multi + fallback_count},
                                   {"multiview", multi},
                                   {"two_view_fallback", fallback_count},
                                   {"available_multiview_tracks", preferred.size()},
                                   {"available_two_view_tracks", fallback.size()}};
  }

  void update_bearings() {
    parallel_for(static_cast<int>(feat.size()), threads, [&](int i) {
      auto& f = feat[static_cast<size_t>(i)];
      V3 b;
      f.valid = camera::pixel_to_bearing(K(static_cast<int>(f.image)), V2(f.u, f.v), &b);
      f.bearing = f.valid ? V3(b).cast<float>().eval() : Eigen::Vector3f::Zero().eval();
    });
  }

  void update_world() {
    world.resize(feat.size());
    parallel_for(n, threads, [&](int im) {
      const Eigen::Matrix3f rt = m.R[static_cast<size_t>(im)].transpose().cast<float>();
      for (int f = image_begin[static_cast<size_t>(im)];
           f < image_begin[static_cast<size_t>(im) + 1]; ++f)
        world[static_cast<size_t>(f)] = rt * feat[static_cast<size_t>(f)].bearing;
    });
    std::vector<int> ids;
    for (int i = 0; i < n; ++i)
      if (m.reg[static_cast<size_t>(i)])
        ids.push_back(i);
    std::mt19937 rng(1);
    std::vector<double> dist;
    if (ids.size() >= 2) {
      const int samples = std::min(20000, static_cast<int>(ids.size()) * 20);
      for (int k = 0; k < samples; ++k) {
        const int a = ids[rng() % ids.size()], b = ids[rng() % ids.size()];
        const double d = (m.C[static_cast<size_t>(a)] - m.C[static_cast<size_t>(b)]).norm();
        if (d > 0 && std::isfinite(d))
          dist.push_back(d);
      }
    }
    if (!dist.empty()) {
      const size_t q = std::min(dist.size() - 1, static_cast<size_t>(0.95 * (dist.size() - 1)));
      std::nth_element(dist.begin(), dist.begin() + static_cast<std::ptrdiff_t>(q), dist.end());
      scene_scale = dist[q];
    }
  }

  double pose_error(int f, const V3& x, const M3& R, const V3& C) const {
    const auto& ft = feat[static_cast<size_t>(f)];
    if (!ft.valid)
      return kInf;
    const V3 pc = R * (x - C);
    if (pc.dot(ft.bearing.cast<double>()) <= 0)
      return kInf;
    V2 px;
    if (!camera::project_camera_point(K(static_cast<int>(ft.image)), pc, &px))
      return kInf;
    const double e = (px - V2(ft.u, ft.v)).norm();
    return std::isfinite(e) ? e : kInf;
  }

  double error(int f, const V3& x) const {
    const size_t im = feat[static_cast<size_t>(f)].image;
    return pose_error(f, x, m.R[im], m.C[im]);
  }

  std::vector<int> sampled(const std::vector<int>& obs, size_t limit) const {
    if (obs.size() <= limit)
      return obs;
    std::vector<int> out;
    out.reserve(limit);
    for (size_t i = 0; i < limit; ++i)
      out.push_back(obs[i * (obs.size() - 1) / (limit - 1)]);
    return out;
  }

  bool linear_triangulate(const std::vector<int>& obs, V3* out, double threshold = -1) const {
    if (obs.size() < 2)
      return false;
    const V3 origin = m.C[feat[static_cast<size_t>(obs.front())].image];
    M3 A = M3::Zero();
    V3 b = V3::Zero();
    for (int f : obs) {
      const auto& ft = feat[static_cast<size_t>(f)];
      if (!ft.valid)
        continue;
      const V3 d = world[static_cast<size_t>(f)].cast<double>().normalized();
      double w = 1.0;
      if (threshold > 0 && out) {
        const double e = error(f, *out);
        if (e > threshold)
          w = std::isfinite(e) ? threshold / e : 0.0;
      }
      const M3 P = M3::Identity() - d * d.transpose();
      A += w * P;
      b += w * (P * (m.C[ft.image] - origin));
    }
    Eigen::LDLT<M3> ldlt(A);
    if (ldlt.info() != Eigen::Success)
      return false;
    const V3 x = origin + ldlt.solve(b);
    if (!x.allFinite())
      return false;
    *out = x;
    return true;
  }

  double max_angle(const std::vector<int>& obs, const V3& x) const {
    const auto s = sampled(obs, 16);
    std::vector<V3> d;
    d.reserve(s.size());
    for (int f : s) {
      const V3 v = x - m.C[feat[static_cast<size_t>(f)].image];
      if (v.norm() > 0)
        d.push_back(v.normalized());
    }
    double best = 1.0;
    for (size_t i = 0; i < d.size(); ++i)
      for (size_t j = i + 1; j < d.size(); ++j)
        best = std::min(best, d[i].dot(d[j]));
    return std::acos(std::clamp(best, -1.0, 1.0)) * 180.0 / kPi;
  }

  bool angle_ok(const std::vector<int>& obs, const V3& x, double min_angle) const {
    const double a = max_angle(obs, x);
    return a >= min_angle && a <= 120.0;
  }

  void refine_point(const std::vector<int>& obs, V3* x, int iterations = 3) const {
    if (obs.size() < 2)
      return;
    const auto s = sampled(obs, 24);
    double lambda = 1e-6;
    auto cost = [&](const V3& p) {
      double c = 0;
      for (int f : s) {
        const double e = error(f, p);
        c += std::isfinite(e) ? std::min(e * e, 100.0) : 100.0;
      }
      return c;
    };
    double current = cost(*x);
    for (int it = 0; it < iterations; ++it) {
      M3 H = M3::Zero();
      V3 g = V3::Zero();
      for (int f : s) {
        const auto& ft = feat[static_cast<size_t>(f)];
        const M3& R = m.R[ft.image];
        V2 px;
        Eigen::Matrix<double, 2, 3> J;
        if (!camera::project_camera_point_with_jacobian(K(static_cast<int>(ft.image)),
                                                        R * (*x - m.C[ft.image]), &px, &J))
          continue;
        const V2 r = px - V2(ft.u, ft.v);
        const double e = r.norm();
        const double w = e > 2.0 ? 2.0 / e : 1.0;
        const Eigen::Matrix<double, 2, 3> A = J * R;
        H += w * A.transpose() * A;
        g += w * A.transpose() * r;
      }
      const double tr = H.trace();
      if (!(tr > 0))
        break;
      H.diagonal().array() += lambda * tr;
      const V3 delta = -H.ldlt().solve(g);
      if (!delta.allFinite())
        break;
      const V3 next = *x + delta;
      const double c = cost(next);
      if (c <= current) {
        *x = next;
        const double improvement = current - c;
        current = c;
        lambda = std::max(1e-9, lambda * 0.3);
        if (improvement < 1e-6)
          break;
      } else {
        lambda *= 10.0;
      }
    }
  }

  bool triangulate(const std::vector<int>& obs, V3* out, double min_angle = 0.5,
                   bool refine = true) const {
    if (obs.size() < 2)
      return false;
    const auto s = sampled(obs, 32);
    V3 x;
    if (!linear_triangulate(s, &x))
      return false;
    if (refine)
      refine_point(s, &x, 2);
    if (!x.allFinite() || !angle_ok(s, x, min_angle))
      return false;
    *out = x;
    return true;
  }

  bool has_image(const Point& p, uint32_t image) const {
    for (int f : p.obs)
      if (feat[static_cast<size_t>(f)].image == image)
        return true;
    return false;
  }

  // Select a consistent subset with at most one observation per image.
  std::vector<int> consensus(const std::vector<int>& obs, const V3& x, double threshold,
                             const Point* existing = nullptr) const {
    std::vector<std::pair<double, int>> good;
    good.reserve(obs.size());
    for (int f : obs) {
      const double e = error(f, x);
      if (e <= threshold)
        good.emplace_back(e, f);
    }
    std::sort(good.begin(), good.end());
    std::vector<int> out;
    std::unordered_set<uint32_t> seen;
    if (existing)
      for (int f : existing->obs)
        seen.insert(feat[static_cast<size_t>(f)].image);
    // Preserve input order when there are no image conflicts, avoiding unnecessary sorting effects.
    std::vector<char> take(good.size(), 0);
    for (size_t i = 0; i < good.size(); ++i)
      take[i] = seen.insert(feat[static_cast<size_t>(good[i].second)].image).second ? 1 : 0;
    for (size_t i = 0; i < good.size(); ++i)
      if (take[i])
        out.push_back(good[i].second);
    std::sort(out.begin(), out.end());
    return out;
  }

  int add_point(Model& model, const V3& x, const std::vector<int>& obs) {
    Point p;
    p.x = x;
    p.obs = obs;
    const int id = static_cast<int>(model.points.size());
    model.points.push_back(std::move(p));
    for (int f : obs)
      model.assign[static_cast<size_t>(f)] = id;
    return id;
  }

  void delete_point(Model& model, int p) {
    auto& pt = model.points[static_cast<size_t>(p)];
    for (int f : pt.obs)
      if (model.assign[static_cast<size_t>(f)] == p)
        model.assign[static_cast<size_t>(f)] = -1;
    pt.obs.clear();
    pt.alive = false;
  }

  void remove_image(Model& model, int im, std::vector<int>* affected = nullptr) {
    for (int f = image_begin[static_cast<size_t>(im)]; f < image_begin[static_cast<size_t>(im) + 1];
         ++f) {
      const int p = model.assign[static_cast<size_t>(f)];
      if (p < 0)
        continue;
      auto& obs = model.points[static_cast<size_t>(p)].obs;
      obs.erase(std::remove(obs.begin(), obs.end(), f), obs.end());
      model.assign[static_cast<size_t>(f)] = -1;
      if (affected)
        affected->push_back(p);
    }
  }

  void compact(Model& model) {
    std::vector<Point> out;
    out.reserve(model.points.size());
    for (auto& p : model.points) {
      if (!p.alive || p.obs.size() < 2) {
        for (int f : p.obs)
          model.assign[static_cast<size_t>(f)] = -1;
        continue;
      }
      const int id = static_cast<int>(out.size());
      for (int f : p.obs)
        model.assign[static_cast<size_t>(f)] = id;
      out.push_back(std::move(p));
    }
    model.points.swap(out);
  }

  std::vector<int> image_counts(const Model& model) const {
    std::vector<int> c(static_cast<size_t>(n), 0);
    for (int im = 0; im < n; ++im)
      for (int f = image_begin[static_cast<size_t>(im)];
           f < image_begin[static_cast<size_t>(im) + 1]; ++f)
        c[static_cast<size_t>(im)] += model.assign[static_cast<size_t>(f)] >= 0 ? 1 : 0;
    return c;
  }

  // ── Matching ─────────────────────────────────────────────────────────────

  struct PairGeometry {
    Eigen::Vector3f baseline = Eigen::Vector3f::Zero();
    bool small = false;
    bool computed = false;
  };

  double epipolar(int a, int b, const PairGeometry& g) const {
    const auto& fa = feat[static_cast<size_t>(a)];
    const auto& fb = feat[static_cast<size_t>(b)];
    if (!fa.valid || !fb.valid)
      return kInf;
    const Eigen::Vector3f& wa = world[static_cast<size_t>(a)];
    const Eigen::Vector3f& wb = world[static_cast<size_t>(b)];
    const double focal =
        0.5 * (K(static_cast<int>(fa.image)).fx + K(static_cast<int>(fb.image)).fx);
    if (g.small) {
      const double c = std::clamp(static_cast<double>(wa.dot(wb)), -1.0, 1.0);
      return std::acos(c) * focal;
    }
    const float triple = wa.cross(wb).dot(g.baseline);
    const float denom = wa.cross(g.baseline).squaredNorm() + wb.cross(g.baseline).squaredNorm();
    if (denom < 1e-12f)
      return std::abs(triple) < 1e-6f ? 0.0 : kInf;
    return std::abs(triple) / std::sqrt(denom) * focal;
  }

  PairGeometry pair_geometry(int a, int b) const {
    PairGeometry g;
    const V3 d = m.C[static_cast<size_t>(b)] - m.C[static_cast<size_t>(a)];
    const double len = d.norm();
    g.computed = true;
    if (!(len > scene_scale * 1e-4)) {
      g.small = true;
    } else {
      g.baseline = (d / len).cast<float>();
    }
    return g;
  }

  bool deferred(int a, int b) const {
    return !m.reg[static_cast<size_t>(a)] || !m.reg[static_cast<size_t>(b)] ||
           unresolved[static_cast<size_t>(a)] || unresolved[static_cast<size_t>(b)];
  }

  // Returns 0 rejected, 1 accepted, 2 accepted only with multi-view support.
  int edge_status(int a, int b, std::vector<PairGeometry>& cache) const {
    if (!strict)
      return 1;
    const int ia = static_cast<int>(feat[static_cast<size_t>(a)].image);
    const int ib = static_cast<int>(feat[static_cast<size_t>(b)].image);
    if (deferred(ia, ib))
      return 2;
    auto& g = cache[static_cast<size_t>(ib)];
    if (!g.computed)
      g = pair_geometry(ia, ib);
    const double e = epipolar(a, b, g);
    int status = 0;
    if (e <= match_threshold)
      status = 1;
    else if ((fallback_images[static_cast<size_t>(ia)] ||
              fallback_images[static_cast<size_t>(ib)]) &&
             e <= fallback_threshold)
      status = 2;
    if (status == 1 && !downgraded_pairs.empty() && downgraded_pairs.count(pair_key(ia, ib)))
      status = 2;
    return status;
  }

  template <typename F> void for_neighbors(int f, const F& fn) const {
    const auto& ft = feat[static_cast<size_t>(f)];
    const auto& v = views[ft.image];
    const uint32_t b = v.begin(ft.feature), e = v.end(ft.feature);
    if (b > e || e > v.edge_count)
      return;
    for (uint32_t k = b; k < e; ++k) {
      const auto edge = v.edge(k);
      const int o = find(edge.other_image, edge.other_feature);
      if (o >= 0 && o != f)
        fn(o);
    }
  }

  // ── Correspondences and PnP ──────────────────────────────────────────────

  std::vector<int> support_counts(const std::vector<char>& allowed) const {
    std::vector<int> s(m.points.size(), 0);
    for (size_t p = 0; p < m.points.size(); ++p) {
      if (!m.points[p].alive)
        continue;
      for (int f : m.points[p].obs)
        s[p] += allowed[feat[static_cast<size_t>(f)].image] ? 1 : 0;
    }
    return s;
  }

  std::vector<Corr> correspondences(int im, const std::vector<char>& allowed,
                                    const std::vector<int>& support) const {
    std::vector<Corr> candidates;
    std::vector<int> votes;
    std::vector<PairGeometry> cache;
    if (strict)
      cache.resize(static_cast<size_t>(n));
    for (int f = image_begin[static_cast<size_t>(im)]; f < image_begin[static_cast<size_t>(im) + 1];
         ++f) {
      if (!feat[static_cast<size_t>(f)].valid)
        continue;
      votes.clear();
      for_neighbors(f, [&](int o) {
        const int other = static_cast<int>(feat[static_cast<size_t>(o)].image);
        if (other == im || !allowed[static_cast<size_t>(other)])
          return;
        const int p = m.assign[static_cast<size_t>(o)];
        if (p < 0)
          return;
        int s = support[static_cast<size_t>(p)];
        if (m.assign[static_cast<size_t>(f)] == p && allowed[static_cast<size_t>(im)])
          --s;
        if (s < 2)
          return;
        if (strict && edge_status(f, o, cache) == 0)
          return;
        votes.push_back(p);
      });
      if (votes.empty())
        continue;
      std::sort(votes.begin(), votes.end());
      int best = -1, best_n = 0;
      for (size_t i = 0; i < votes.size();) {
        size_t j = i + 1;
        while (j < votes.size() && votes[j] == votes[i])
          ++j;
        if (static_cast<int>(j - i) > best_n) {
          best = votes[i];
          best_n = static_cast<int>(j - i);
        }
        i = j;
      }
      candidates.push_back({f, best, best_n, m.points[static_cast<size_t>(best)].x});
    }
    std::sort(candidates.begin(), candidates.end(), [](const Corr& a, const Corr& b) {
      if (a.p != b.p)
        return a.p < b.p;
      if (a.votes != b.votes)
        return a.votes > b.votes;
      return a.f < b.f;
    });
    std::vector<Corr> out;
    out.reserve(candidates.size());
    for (const auto& c : candidates)
      if (out.empty() || out.back().p != c.p)
        out.push_back(c);
    std::sort(out.begin(), out.end(), [](const Corr& a, const Corr& b) { return a.f < b.f; });
    return out;
  }

  Score score(int im, const std::vector<Corr>& c, const M3& R, const V3& C) const {
    Score s;
    std::bitset<64> cells;
    std::vector<double> errors;
    errors.reserve(c.size());
    for (const auto& q : c) {
      const double e = pose_error(q.f, q.x, R, C);
      if (e <= 2.0)
        ++s.n2;
      if (e <= 4.0) {
        ++s.n4;
        const auto& f = feat[static_cast<size_t>(q.f)];
        cells.set(static_cast<size_t>(grid_cell(K(im), f.u, f.v)));
      }
      errors.push_back(std::isfinite(e) ? e : 1e6);
    }
    s.cells = static_cast<int>(cells.count());
    if (!errors.empty())
      s.median = median(std::move(errors));
    return s;
  }

  void refine_pose(int im, const std::vector<Corr>& c, M3* R, V3* C, double threshold) const {
    double lambda = 1e-4;
    for (int it = 0; it < 12; ++it) {
      Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
      int used = 0;
      double current = 0;
      double scale = 0;
      for (const auto& q : c) {
        const auto& f = feat[static_cast<size_t>(q.f)];
        const V3 pc = *R * (q.x - *C);
        V2 px;
        Eigen::Matrix<double, 2, 3> J;
        if (!camera::project_camera_point_with_jacobian(K(im), pc, &px, &J))
          continue;
        const V2 r = px - V2(f.u, f.v);
        const double e = r.norm();
        if (e > threshold)
          continue;
        Eigen::Matrix<double, 2, 6> A;
        // Left perturbation of rotation: pc' = exp(w) R (X - C - dC).
        A.block<2, 3>(0, 0) = -J * skew(pc);
        A.block<2, 3>(0, 3) = -J * (*R);
        const double w = e > 1.0 ? 1.0 / e : 1.0;
        H += w * A.transpose() * A;
        g += w * A.transpose() * r;
        current += e * e;
        scale += pc.norm();
        ++used;
      }
      if (used < 6)
        return;
      scale = std::max(1e-9, scale / used);
      Eigen::Matrix<double, 6, 1> S;
      S << 1, 1, 1, scale, scale, scale;
      Eigen::Matrix<double, 6, 6> Hs = S.asDiagonal() * H * S.asDiagonal();
      Eigen::Matrix<double, 6, 1> gs = S.asDiagonal() * g;
      for (int k = 0; k < 6; ++k)
        Hs(k, k) += lambda * (Hs(k, k) + 1e-9);
      Eigen::Matrix<double, 6, 1> d = -Hs.ldlt().solve(gs);
      d = S.asDiagonal() * d;
      if (!d.allFinite())
        return;
      const V3 w = d.head<3>();
      M3 dR = M3::Identity();
      if (w.norm() > 0)
        dR = Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
      const M3 nextR = dR * (*R);
      const V3 nextC = *C + d.tail<3>();
      double next = 0;
      for (const auto& q : c) {
        const double e0 = pose_error(q.f, q.x, *R, *C);
        if (e0 > threshold)
          continue;
        const double e1 = pose_error(q.f, q.x, nextR, nextC);
        next += std::isfinite(e1) ? e1 * e1 : 1e6;
      }
      if (next <= current) {
        *R = nextR;
        *C = nextC;
        lambda = std::max(1e-8, lambda * 0.3);
        if (current - next < 1e-5)
          return;
      } else {
        lambda *= 10.0;
        if (lambda > 1e4)
          return;
      }
    }
  }

  bool solve(int im, const std::vector<Corr>& c, M3* R, V3* C) const {
    if (c.size() < 6)
      return false;
    const auto& k = K(im);
    std::vector<poselib::Point2D> p2;
    std::vector<poselib::Point3D> p3;
    p2.reserve(c.size());
    p3.reserve(c.size());
    for (const auto& q : c) {
      const auto& f = feat[static_cast<size_t>(q.f)];
      p2.emplace_back(f.u, f.v);
      p3.push_back(q.x);
    }
    poselib::AbsolutePoseOptions o;
    o.max_error = 12.0;
    o.ransac.max_iterations = 2000;
    o.ransac.min_iterations = 100;
    o.ransac.seed = static_cast<unsigned long>(std::max(0, sfm_random_seed()) + im);
    o.bundle.max_iterations = 50;
    poselib::Image image;
    if (k.model == camera::CameraModelType::kBrownConrady) {
      if (k.has_distortion())
        image.camera =
            poselib::Camera(poselib::CameraModelId::OPENCV,
                            {k.fx, k.fy, k.cx, k.cy, k.k1, k.k2, k.p2, k.p1}, k.width, k.height);
      else
        image.camera = poselib::Camera(poselib::CameraModelId::PINHOLE, {k.fx, k.fy, k.cx, k.cy},
                                       k.width, k.height);
    } else {
      image.camera =
          poselib::Camera(poselib::CameraModelId::OPENCV_FISHEYE,
                          {k.fx, k.fy, k.cx, k.cy, k.k1, k.k2, k.k3, k.k4}, k.width, k.height);
    }
    std::vector<char> mask;
    poselib::estimate_absolute_pose(p2, p3, o, &image, &mask);
    M3 rr = image.pose.R();
    V3 cc = -rr.transpose() * image.pose.t;
    if (!rr.allFinite() || !cc.allFinite())
      return false;
    refine_pose(im, c, &rr, &cc, 4.0);
    *R = rr;
    *C = cc;
    return true;
  }

  std::vector<char> coincident_cameras() const {
    std::vector<char> out(static_cast<size_t>(n), 0);
    const double radius = scene_scale * 1e-4;
    if (!(radius > 0))
      return out;
    using Cell = std::array<long long, 3>;
    std::map<Cell, std::vector<int>> grid;
    auto cell = [&](int i) {
      Cell c{};
      for (int k = 0; k < 3; ++k)
        c[static_cast<size_t>(k)] =
            static_cast<long long>(std::floor(m.C[static_cast<size_t>(i)][k] / radius));
      return c;
    };
    for (int i = 0; i < n; ++i)
      if (m.reg[static_cast<size_t>(i)] && m.C[static_cast<size_t>(i)].allFinite())
        grid[cell(i)].push_back(i);
    for (int i = 0; i < n; ++i) {
      if (!m.reg[static_cast<size_t>(i)] || !m.C[static_cast<size_t>(i)].allFinite())
        continue;
      const Cell c = cell(i);
      int count = 0;
      for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
          for (int z = -1; z <= 1; ++z) {
            auto it = grid.find(Cell{c[0] + x, c[1] + y, c[2] + z});
            if (it == grid.end())
              continue;
            for (int j : it->second)
              if ((m.C[static_cast<size_t>(i)] - m.C[static_cast<size_t>(j)]).norm() <= radius)
                ++count;
          }
      out[static_cast<size_t>(i)] = count >= 3 ? 1 : 0;
    }
    return out;
  }

  std::vector<FisheyeConfidence> detect(const std::vector<char>* subset = nullptr) {
    update_world();
    const auto support = support_counts(m.reg);
    const auto counts = image_counts(m);
    const auto coincident = coincident_cameras();
    std::vector<FisheyeConfidence> out(static_cast<size_t>(n));
    // Detection always uses the original direct matches, as in the approved offline analysis.
    const bool saved_strict = strict;
    strict = false;
    parallel_for(n, threads, [&](int im) {
      if (!m.reg[static_cast<size_t>(im)] || (subset && !(*subset)[static_cast<size_t>(im)]))
        return;
      auto& d = out[static_cast<size_t>(im)];
      d.observations = counts[static_cast<size_t>(im)];
      d.coincident = coincident[static_cast<size_t>(im)] != 0;
      std::vector<double> residuals;
      for (int f = image_begin[static_cast<size_t>(im)];
           f < image_begin[static_cast<size_t>(im) + 1]; ++f) {
        const int p = m.assign[static_cast<size_t>(f)];
        if (p >= 0) {
          const double e = error(f, m.points[static_cast<size_t>(p)].x);
          residuals.push_back(std::isfinite(e) ? e : 1e6);
        }
      }
      d.median_reprojection = median(std::move(residuals));
      const auto c = correspondences(im, m.reg, support);
      d.candidates = static_cast<int>(c.size());
      const Score old = score(im, c, m.R[static_cast<size_t>(im)], m.C[static_cast<size_t>(im)]);
      d.current_inliers2 = old.n2;
      d.current_inliers4 = old.n4;
      d.solved = solve(im, c, &d.R, &d.C);
      if (d.solved) {
        const Score now = score(im, c, d.R, d.C);
        d.new_inliers2 = now.n2;
        d.new_inliers4 = now.n4;
        d.cells = now.cells;
        d.gain =
            c.empty() ? 0.0 : static_cast<double>(now.n2 - old.n2) / static_cast<double>(c.size());
        d.pnp_inconsistent = now.n4 >= 30 && now.cells >= 8 && d.gain >= opt.gain;
      }
      int initial_inliers = 0;
      if (ctx.history && ctx.history->images.size() == static_cast<size_t>(n))
        initial_inliers = ctx.history->images[static_cast<size_t>(im)].pnp_inliers;
      d.weak = d.observations < 30 || (initial_inliers > 0 && 2 * d.observations < initial_inliers);
      if (opt.criterion == "coincident")
        d.marked = d.coincident || d.median_reprojection > 1.5 || d.observations == 0 || d.weak;
      else if (opt.criterion == "count")
        d.marked = d.weak;
      else
        d.marked = d.pnp_inconsistent || d.weak;
    });
    strict = saved_strict;
    return out;
  }

  // Recompute a point from its observations. Returns false if the point was removed.
  bool refresh_point(int p, double threshold, bool retriangulate = true) {
    auto& pt = m.points[static_cast<size_t>(p)];
    if (!pt.alive)
      return false;
    if (pt.obs.size() < 2) {
      delete_point(m, p);
      return false;
    }
    V3 x = pt.x;
    if (retriangulate) {
      V3 candidate;
      if (triangulate(pt.obs, &candidate, 0.5, true))
        x = candidate;
    }
    std::vector<int> keep;
    keep.reserve(pt.obs.size());
    for (int f : pt.obs) {
      if (error(f, x) <= threshold)
        keep.push_back(f);
      else
        m.assign[static_cast<size_t>(f)] = -1;
    }
    pt.obs.swap(keep);
    pt.x = x;
    if (pt.obs.size() < 2) {
      delete_point(m, p);
      return false;
    }
    return true;
  }

  // Attach unassigned features of one image to existing points through direct matches.
  int attach_image(int im, double threshold, const std::vector<char>& allowed,
                   bool require_multiview_for_fallback = true) {
    int attached = 0;
    std::vector<PairGeometry> cache(strict ? static_cast<size_t>(n) : 0);
    std::vector<std::pair<int, int>> votes;
    for (int f = image_begin[static_cast<size_t>(im)]; f < image_begin[static_cast<size_t>(im) + 1];
         ++f) {
      if (m.assign[static_cast<size_t>(f)] >= 0 || !feat[static_cast<size_t>(f)].valid)
        continue;
      votes.clear();
      for_neighbors(f, [&](int o) {
        const int other = static_cast<int>(feat[static_cast<size_t>(o)].image);
        if (other == im || !allowed[static_cast<size_t>(other)])
          return;
        const int p = m.assign[static_cast<size_t>(o)];
        if (p < 0)
          return;
        const int st = edge_status(f, o, cache);
        if (st == 0)
          return;
        if (st == 2 && require_multiview_for_fallback &&
            m.points[static_cast<size_t>(p)].obs.size() < 3)
          return;
        votes.emplace_back(p, 1);
      });
      if (votes.empty())
        continue;
      std::sort(votes.begin(), votes.end());
      int best = -1, best_votes = 0;
      double best_error = kInf;
      for (size_t i = 0; i < votes.size();) {
        size_t j = i + 1;
        while (j < votes.size() && votes[j].first == votes[i].first)
          ++j;
        const int p = votes[i].first;
        const int count = static_cast<int>(j - i);
        i = j;
        const auto& pt = m.points[static_cast<size_t>(p)];
        if (!pt.alive)
          continue;
        const double e = error(f, pt.x);
        if (e > threshold || has_image(pt, static_cast<uint32_t>(im)))
          continue;
        if (count > best_votes || (count == best_votes && e < best_error)) {
          best = p;
          best_votes = count;
          best_error = e;
        }
      }
      if (best >= 0) {
        m.points[static_cast<size_t>(best)].obs.push_back(f);
        m.assign[static_cast<size_t>(f)] = best;
        ++attached;
      }
    }
    return attached;
  }

  int anchor_camera(const std::vector<char>* excluded = nullptr) const {
    auto usable = [&](int i) {
      return i >= 0 && i < n && m.reg[static_cast<size_t>(i)] &&
             !unresolved[static_cast<size_t>(i)] &&
             (!excluded || !(*excluded)[static_cast<size_t>(i)]);
    };
    if (usable(ctx.initial0) && !corrected[static_cast<size_t>(ctx.initial0)])
      return ctx.initial0;
    const auto counts = image_counts(m);
    int best = -1;
    for (int i = 0; i < n; ++i)
      if (usable(i) && !corrected[static_cast<size_t>(i)] &&
          (best < 0 || counts[static_cast<size_t>(i)] > counts[static_cast<size_t>(best)]))
        best = i;
    if (best < 0)
      for (int i = 0; i < n; ++i)
        if (m.reg[static_cast<size_t>(i)]) {
          best = i;
          break;
        }
    return best;
  }

  // Align the current reconstruction to a reference using reliable camera centres.
  void restore_gauge(const Model& reference) {
    std::vector<int> ids;
    for (int i = 0; i < n; ++i)
      if (m.reg[static_cast<size_t>(i)] && reference.reg[static_cast<size_t>(i)] &&
          !corrected[static_cast<size_t>(i)] && !unresolved[static_cast<size_t>(i)])
        ids.push_back(i);
    if (ids.size() < 3)
      return;
    Eigen::MatrixXd src(3, ids.size()), dst(3, ids.size());
    for (size_t k = 0; k < ids.size(); ++k) {
      src.col(static_cast<Eigen::Index>(k)) = m.C[static_cast<size_t>(ids[k])];
      dst.col(static_cast<Eigen::Index>(k)) = reference.C[static_cast<size_t>(ids[k])];
    }
    const Eigen::Matrix4d T = Eigen::umeyama(src, dst, true);
    if (!T.allFinite())
      return;
    const M3 L = T.block<3, 3>(0, 0);
    const double s = std::cbrt(L.determinant());
    if (!(s > 0) || !std::isfinite(s))
      return;
    const M3 Q = L / s;
    const V3 t = T.block<3, 1>(0, 3);
    for (int i = 0; i < n; ++i) {
      if (!m.reg[static_cast<size_t>(i)])
        continue;
      m.C[static_cast<size_t>(i)] = s * Q * m.C[static_cast<size_t>(i)] + t;
      m.R[static_cast<size_t>(i)] = m.R[static_cast<size_t>(i)] * Q.transpose();
    }
    for (auto& p : m.points)
      if (p.alive)
        p.x = s * Q * p.x + t;
    update_world();
  }

  bool bundle(const std::string& name, const std::vector<char>* variable, double huber,
              double threshold, bool refine_intrinsics = false) {
    const auto start = Clock::now();
    const auto counts = image_counts(m);
    BAInput in;
    std::vector<int> image_map;
    std::vector<int> image_to_ba(static_cast<size_t>(n), -1);
    for (int i = 0; i < n; ++i) {
      if (!m.reg[static_cast<size_t>(i)])
        continue;
      image_to_ba[static_cast<size_t>(i)] = static_cast<int>(image_map.size());
      image_map.push_back(i);
      in.poses_R.push_back(m.R[static_cast<size_t>(i)]);
      in.poses_C.push_back(m.C[static_cast<size_t>(i)]);
      in.image_camera_index.push_back((*ctx.image_to_camera)[static_cast<size_t>(i)]);
    }
    if (image_map.size() < 2)
      return false;

    std::vector<char> selected(m.points.size(), 1);
    if (ctx.grid_subset && image_map.size() > 50) {
      std::fill(selected.begin(), selected.end(), 0);
      for (int im : image_map) {
        const auto& k = K(im);
        const int w = k.width > 0 ? k.width : static_cast<int>(2 * k.cx);
        const int h = k.height > 0 ? k.height : static_cast<int>(2 * k.cy);
        const int target = std::max(1, ctx.grid_target);
        const int cell =
            std::max(1, static_cast<int>(std::sqrt(static_cast<double>(std::max(1, w)) *
                                                   std::max(1, h) / target)));
        const int gw = std::max(1, (w + cell - 1) / cell);
        const int gh = std::max(1, (h + cell - 1) / cell);
        std::vector<int> winner(static_cast<size_t>(gw * gh), -1);
        for (int f = image_begin[static_cast<size_t>(im)];
             f < image_begin[static_cast<size_t>(im) + 1]; ++f) {
          const int p = m.assign[static_cast<size_t>(f)];
          if (p < 0 || holdout[static_cast<size_t>(f)])
            continue;
          const auto& ft = feat[static_cast<size_t>(f)];
          const int x = std::clamp(static_cast<int>(ft.u / cell), 0, gw - 1);
          const int y = std::clamp(static_cast<int>(ft.v / cell), 0, gh - 1);
          int& win = winner[static_cast<size_t>(y * gw + x)];
          if (win < 0 || m.points[static_cast<size_t>(p)].obs.size() >
                             m.points[static_cast<size_t>(win)].obs.size())
            win = p;
        }
        for (int p : winner)
          if (p >= 0)
            selected[static_cast<size_t>(p)] = 1;
      }
    }
    if (ctx.skip_2degree) {
      for (size_t p = 0; p < m.points.size(); ++p) {
        const auto& pt = m.points[p];
        if (pt.alive && pt.obs.size() == 2) {
          const int a = static_cast<int>(feat[static_cast<size_t>(pt.obs[0])].image);
          const int b = static_cast<int>(feat[static_cast<size_t>(pt.obs[1])].image);
          if (counts[static_cast<size_t>(a)] >= 50 && counts[static_cast<size_t>(b)] >= 50)
            selected[p] = 0;
        }
      }
    }

    const int limit =
        opt.max_observations > 0 ? opt.max_observations : ctx.max_observations_per_track;
    std::vector<uint8_t> use(feat.size(), 0);
    std::vector<int> ba_counts(static_cast<size_t>(n), 0);

    auto point_relevant = [&](const Point& pt) {
      if (!pt.alive)
        return false;
      if (!variable)
        return true;
      for (int f : pt.obs)
        if ((*variable)[feat[static_cast<size_t>(f)].image])
          return true;
      return false;
    };

    for (size_t p = 0; p < m.points.size(); ++p) {
      const auto& pt = m.points[p];
      if (!selected[p] || !point_relevant(pt))
        continue;
      std::vector<int> available;
      available.reserve(pt.obs.size());
      for (int f : pt.obs)
        if (!holdout[static_cast<size_t>(f)] && error(f, pt.x) <= std::max(threshold, 4.0))
          available.push_back(f);
      if (available.size() < 2)
        continue;
      std::vector<int> chosen;
      if (limit <= 0 || static_cast<int>(available.size()) <= limit) {
        chosen = available;
      } else {
        // Farthest-point sampling over viewing directions preserves parallax.
        auto direction = [&](int f) -> V3 {
          return (pt.x - m.C[feat[static_cast<size_t>(f)].image]).normalized();
        };
        std::vector<double> distance(available.size(), kInf);
        int first = 0;
        if (variable) {
          for (size_t k = 0; k < available.size(); ++k)
            if ((*variable)[feat[static_cast<size_t>(available[k])].image]) {
              first = static_cast<int>(k);
              break;
            }
        }
        int next = first;
        for (int c = 0; c < limit; ++c) {
          chosen.push_back(available[static_cast<size_t>(next)]);
          const V3 d = direction(available[static_cast<size_t>(next)]);
          double farthest = -1;
          int arg = -1;
          for (size_t k = 0; k < available.size(); ++k) {
            distance[k] = std::min(distance[k], 1.0 - d.dot(direction(available[k])));
          }
          distance[static_cast<size_t>(next)] = -1;
          // Mark all previously chosen entries.
          for (int previous : chosen)
            for (size_t k = 0; k < available.size(); ++k)
              if (available[k] == previous) {
                distance[k] = -1;
                break;
              }
          for (size_t k = 0; k < available.size(); ++k) {
            double value = distance[k];
            if (value < 0)
              continue;
            const int im = static_cast<int>(feat[static_cast<size_t>(available[k])].image);
            if (variable && (*variable)[static_cast<size_t>(im)])
              value += 0.01;
            if (value > farthest) {
              farthest = value;
              arg = static_cast<int>(k);
            }
          }
          if (arg < 0)
            break;
          next = arg;
        }
      }
      for (int f : chosen) {
        use[static_cast<size_t>(f)] = 1;
        ++ba_counts[feat[static_cast<size_t>(f)].image];
      }
    }

    int supplemented = 0;
    if (opt.supplement_ba) {
      std::vector<double> registered_counts;
      for (int im : image_map)
        registered_counts.push_back(counts[static_cast<size_t>(im)]);
      const double med = median(std::move(registered_counts));
      for (int im : image_map) {
        if (variable && !(*variable)[static_cast<size_t>(im)])
          continue;
        const bool weak_region = counts[static_cast<size_t>(im)] < 0.6 * med;
        if (!corrected[static_cast<size_t>(im)] && !weak_region &&
            ba_counts[static_cast<size_t>(im)] >= 80)
          continue;
        for (int f = image_begin[static_cast<size_t>(im)];
             f < image_begin[static_cast<size_t>(im) + 1] &&
             ba_counts[static_cast<size_t>(im)] < 80;
             ++f) {
          const int p = m.assign[static_cast<size_t>(f)];
          if (p < 0 || use[static_cast<size_t>(f)] || holdout[static_cast<size_t>(f)])
            continue;
          const auto& pt = m.points[static_cast<size_t>(p)];
          if (error(f, pt.x) > std::max(threshold, 4.0))
            continue;
          // Add supporting observations if this point is not yet in the problem.
          int present = 0;
          for (int o : pt.obs)
            present += use[static_cast<size_t>(o)] ? 1 : 0;
          if (present < 2) {
            for (int o : pt.obs) {
              if (present >= 3)
                break;
              if (o == f || use[static_cast<size_t>(o)] || holdout[static_cast<size_t>(o)])
                continue;
              if (error(o, pt.x) <= std::max(threshold, 4.0)) {
                use[static_cast<size_t>(o)] = 1;
                ++ba_counts[feat[static_cast<size_t>(o)].image];
                ++present;
              }
            }
          }
          if (present >= 1) {
            use[static_cast<size_t>(f)] = 1;
            ++ba_counts[static_cast<size_t>(im)];
            ++supplemented;
          }
        }
      }
    }

    std::vector<int> point_map;
    for (size_t p = 0; p < m.points.size(); ++p) {
      const auto& pt = m.points[p];
      if (!pt.alive)
        continue;
      int used = 0;
      for (int f : pt.obs)
        used += use[static_cast<size_t>(f)] ? 1 : 0;
      if (used < 2)
        continue;
      const int pi = static_cast<int>(point_map.size());
      point_map.push_back(static_cast<int>(p));
      in.points3d.push_back(pt.x);
      for (int f : pt.obs) {
        if (!use[static_cast<size_t>(f)])
          continue;
        const auto& ft = feat[static_cast<size_t>(f)];
        BAObservation o;
        o.image_index = image_to_ba[ft.image];
        o.point_index = pi;
        o.u = ft.u;
        o.v = ft.v;
        in.observations.push_back(o);
      }
    }
    if (in.observations.empty())
      return false;

    in.cameras = m.cameras;
    in.optimize_intrinsics = false;
    in.fix_intrinsics_flags.assign(m.cameras.size(), static_cast<uint32_t>(kFixIntrAll));
    if (refine_intrinsics && ctx.optimize_intrinsics && opt.auto_intrinsics) {
      std::vector<bool> registered(static_cast<size_t>(n), false);
      for (int i = 0; i < n; ++i)
        registered[static_cast<size_t>(i)] = m.reg[static_cast<size_t>(i)] != 0;
      std::vector<uint32_t> masks(m.cameras.size(), static_cast<uint32_t>(kFixIntrAll));
      if (ctx.intrinsics_schedule) {
        TrackStore current;
        current.set_num_images(n);
        in.camera_total_obs.assign(m.cameras.size(), 0);
        for (const auto& pt : m.points) {
          if (!pt.alive || pt.obs.size() < 2)
            continue;
          const int tid = current.create_triangulated_track(static_cast<float>(pt.x.x()),
                                                            static_cast<float>(pt.x.y()),
                                                            static_cast<float>(pt.x.z()));
          for (int f : pt.obs) {
            if (holdout[static_cast<size_t>(f)])
              continue;
            const auto& ft = feat[static_cast<size_t>(f)];
            current.add_observation(tid, ft.image, ft.feature, ft.u, ft.v, ft.scale);
            const int c = (*ctx.image_to_camera)[ft.image];
            if (c >= 0 && static_cast<size_t>(c) < m.cameras.size())
              ++in.camera_total_obs[static_cast<size_t>(c)];
          }
        }
        masks = ctx.intrinsics_schedule(current, registered, m.cameras, m.R, m.C);
      }
      for (size_t c = 0; c < m.cameras.size() && c < masks.size(); ++c) {
        if (!auto_camera_adjustable(c))
          continue;
        uint32_t mask = masks[c];
        if (m.cameras[c].is_fisheye())
          mask |= kFixIntrP1 | kFixIntrP2;
        else
          mask |= kFixIntrK4;
        in.fix_intrinsics_flags[c] = mask;
        if ((mask & static_cast<uint32_t>(kFixIntrAll)) != static_cast<uint32_t>(kFixIntrAll))
          in.optimize_intrinsics = true;
      }
      in.focal_prior_weight = ctx.focal_prior_weight;
      in.intrinsics_prior = initial_cameras;
      auto_final_masks = in.fix_intrinsics_flags;
    } else if (refine_intrinsics && ctx.optimize_intrinsics) {
      for (size_t c = 0; c < m.cameras.size(); ++c) {
        if (m.cameras[c].allow_refinement) {
          in.fix_intrinsics_flags[c] = 0;
          in.optimize_intrinsics = true;
        }
      }
    }
    in.fix_pose.assign(image_map.size(), false);
    std::vector<char> excluded(static_cast<size_t>(n), 0);
    if (variable)
      excluded = *variable;
    int anchor = anchor_camera(&excluded);
    if (anchor < 0 || image_to_ba[static_cast<size_t>(anchor)] < 0)
      anchor = image_map.front();
    // Ensure the anchor participates in the BA problem.
    if (ba_counts[static_cast<size_t>(anchor)] == 0) {
      for (int im : image_map)
        if (ba_counts[static_cast<size_t>(im)] > 0 && !excluded[static_cast<size_t>(im)] &&
            !unresolved[static_cast<size_t>(im)]) {
          anchor = im;
          break;
        }
    }
    for (size_t i = 0; i < image_map.size(); ++i) {
      const int im = image_map[i];
      if (variable && !(*variable)[static_cast<size_t>(im)])
        in.fix_pose[i] = true;
      if (im == anchor)
        in.fix_pose[i] = true;
    }
    if (!variable) {
      int second = -1;
      double best = 0;
      for (int im : image_map) {
        if (im == anchor || corrected[static_cast<size_t>(im)] ||
            unresolved[static_cast<size_t>(im)] || ba_counts[static_cast<size_t>(im)] == 0)
          continue;
        const double d = (m.C[static_cast<size_t>(im)] - m.C[static_cast<size_t>(anchor)]).norm();
        if (d > best) {
          best = d;
          second = im;
        }
      }
      if (second >= 0) {
        BACameraDistancePrior prior;
        prior.image_index_a = image_to_ba[static_cast<size_t>(anchor)];
        prior.image_index_b = image_to_ba[static_cast<size_t>(second)];
        prior.distance_m = best;
        prior.weight = 1e4;
        in.camera_distance_priors.push_back(prior);
      }
    }
    in.huber_loss_delta = huber;
    in.num_threads = ctx.ba_threads;
    in.solver_function_tolerance = 1e-6;

    // Trial steps near the fisheye boundary otherwise produce a discontinuous 1e6 px residual,
    // which stops the solver. Extend only the solver's copy of the camera domain; the stored
    // intrinsics and subsequent filtering keep the user's original domain.
    for (auto& k : in.cameras) {
      if (!k.is_fisheye() || k.is_equirectangular())
        continue;
      const double original = camera::fisheye_effective_theta_max(k);
      for (double degrees : {30.0, 10.0, 5.0, 1.0}) {
        const double extended = std::min(kPi, original + degrees * kPi / 180.0);
        if (extended > original && camera::is_valid_fisheye_domain(k, extended)) {
          k.theta_max = extended;
          break;
        }
      }
    }

    BAResult result;
    bool ok = false;
    for (int retry = 0; retry < 3; ++retry) {
      result = BAResult{};
      ok = global_bundle_ceres(in, &result, 100);
      if (ok || result.invalid_observation_indices.empty())
        break;
      std::vector<char> remove(in.observations.size(), 0);
      for (int i : result.invalid_observation_indices)
        if (i >= 0 && static_cast<size_t>(i) < remove.size())
          remove[static_cast<size_t>(i)] = 1;
      std::vector<BAObservation> kept;
      for (size_t i = 0; i < in.observations.size(); ++i)
        if (!remove[i])
          kept.push_back(in.observations[i]);
      in.observations.swap(kept);
    }
    json entry = {{"stage", name},
                  {"success", ok},
                  {"images", image_map.size()},
                  {"points", in.points3d.size()},
                  {"observations", in.observations.size()},
                  {"supplemented_observations", supplemented},
                  {"huber_px", huber},
                  {"anchor", anchor},
                  {"seconds", seconds(start)}};
    if (opt.auto_intrinsics) {
      entry["optimized_intrinsics"] = in.optimize_intrinsics;
      entry["fixed_intrinsics_masks"] = in.fix_intrinsics_flags;
      if (in.optimize_intrinsics)
        entry["focal_prior_weight"] = in.focal_prior_weight;
    }
    if (ok) {
      entry["rmse_px"] = result.rmse_px;
      int changed_cameras = 0;
      for (size_t i = 0; i < image_map.size(); ++i) {
        if (in.fix_pose[i])
          continue;
        const int im = image_map[i];
        if ((m.C[static_cast<size_t>(im)] - result.poses_C[i]).norm() > 0 ||
            (m.R[static_cast<size_t>(im)] - result.poses_R[i]).norm() > 0)
          ++changed_cameras;
        m.R[static_cast<size_t>(im)] = result.poses_R[i];
        m.C[static_cast<size_t>(im)] = result.poses_C[i];
      }
      for (size_t p = 0; p < point_map.size(); ++p)
        m.points[static_cast<size_t>(point_map[p])].x = result.points3d[p];
      entry["changed_cameras"] = changed_cameras;
      if (in.optimize_intrinsics && opt.auto_intrinsics) {
        for (size_t c = 0; c < result.cameras.size() && c < m.cameras.size(); ++c) {
          const uint32_t mask = in.fix_intrinsics_flags[c];
          if (mask == static_cast<uint32_t>(kFixIntrAll))
            continue;
          const camera::Intrinsics previous = m.cameras[c];
          camera::Intrinsics next = previous;
          const auto& solved = result.cameras[c];
          if (!(mask & kFixIntrFx) || !(mask & kFixIntrSigma)) {
            if (!(mask & kFixIntrFx))
              next.fx = solved.fx;
            if (!(mask & kFixIntrSigma))
              next.fy = solved.fy;
            else
              next.fy = previous.fy / previous.fx * next.fx;
          }
          if (!(mask & kFixIntrCx))
            next.cx = solved.cx;
          if (!(mask & kFixIntrCy))
            next.cy = solved.cy;
          if (!(mask & kFixIntrK1))
            next.k1 = solved.k1;
          if (!(mask & kFixIntrK2))
            next.k2 = solved.k2;
          if (!(mask & kFixIntrK3))
            next.k3 = solved.k3;
          if (!(mask & kFixIntrP1))
            next.p1 = solved.p1;
          if (!(mask & kFixIntrP2))
            next.p2 = solved.p2;
          if (!(mask & kFixIntrK4))
            next.k4 = solved.k4;
          m.cameras[c] = next;
        }
        update_bearings();
      } else if (in.optimize_intrinsics) {
        for (size_t c = 0; c < result.cameras.size() && c < m.cameras.size(); ++c)
          result.cameras[c].theta_max = m.cameras[c].theta_max;
        m.cameras = result.cameras;
        update_bearings();
      }
      update_world();
      // Optimize points that were omitted by sub BA with fixed cameras.
      std::vector<char> optimized(m.points.size(), 0);
      for (int p : point_map)
        optimized[static_cast<size_t>(p)] = 1;
      parallel_for(static_cast<int>(m.points.size()), threads, [&](int p) {
        auto& pt = m.points[static_cast<size_t>(p)];
        if (!pt.alive || optimized[static_cast<size_t>(p)])
          return;
        if (variable && !point_relevant(pt))
          return;
        std::vector<int> obs;
        for (int f : pt.obs)
          if (!holdout[static_cast<size_t>(f)])
            obs.push_back(f);
        if (obs.size() >= 2)
          refine_point(obs, &pt.x, 2);
      });
    }
    entry["total_seconds"] = seconds(start);
    report["bundle_adjustments"].push_back(entry);
    LOG(INFO) << "[final_refinement] BA " << name << " success=" << ok
              << " points=" << in.points3d.size() << " obs=" << in.observations.size()
              << " seconds=" << seconds(start);
    return ok;
  }

  // Remove the marked images together and register them against the remaining cameras.
  // Returns the number of successfully re-registered images.
  int reregister(std::vector<char> marked, const std::string& stage, bool optimize = true) {
    const auto start = Clock::now();
    int marked_count = 0;
    for (int i = 0; i < n; ++i) {
      if (marked[static_cast<size_t>(i)] &&
          (!m.reg[static_cast<size_t>(i)] || attempts[static_cast<size_t>(i)] >= 2))
        marked[static_cast<size_t>(i)] = 0;
      marked_count += marked[static_cast<size_t>(i)] ? 1 : 0;
    }
    if (marked_count == 0)
      return 0;
    const int registered_count =
        static_cast<int>(std::count(m.reg.begin(), m.reg.end(), static_cast<char>(1)));
    if (registered_count - marked_count < 2) {
      report["reregistration"].push_back(
          {{"stage", stage}, {"marked", marked_count}, {"error", "too few reliable cameras"}});
      return 0;
    }

    const Model original = m;
    std::vector<char> reliable(static_cast<size_t>(n), 0);
    for (int i = 0; i < n; ++i)
      reliable[static_cast<size_t>(i)] =
          m.reg[static_cast<size_t>(i)] && !marked[static_cast<size_t>(i)] ? 1 : 0;

    std::vector<int> affected;
    for (int i = 0; i < n; ++i)
      if (marked[static_cast<size_t>(i)]) {
        ++attempts[static_cast<size_t>(i)];
        remove_image(m, i, &affected);
      }
    std::sort(affected.begin(), affected.end());
    affected.erase(std::unique(affected.begin(), affected.end()), affected.end());

    update_world();
    struct Result {
      V3 x = V3::Zero();
      std::vector<int> keep;
      bool ok = false;
    };
    std::vector<Result> results(affected.size());
    parallel_for(static_cast<int>(affected.size()), threads, [&](int k) {
      const auto& pt = m.points[static_cast<size_t>(affected[static_cast<size_t>(k)])];
      auto& r = results[static_cast<size_t>(k)];
      if (pt.obs.size() < 2)
        return;
      V3 x;
      if (!triangulate(pt.obs, &x, 0.5, true))
        x = pt.x;
      r.keep = consensus(pt.obs, x, 4.0);
      if (r.keep.size() >= 2) {
        r.x = x;
        r.ok = true;
      }
    });
    for (size_t k = 0; k < affected.size(); ++k) {
      const int p = affected[k];
      auto& r = results[k];
      if (!r.ok) {
        delete_point(m, p);
        continue;
      }
      auto& pt = m.points[static_cast<size_t>(p)];
      for (int f : pt.obs)
        m.assign[static_cast<size_t>(f)] = -1;
      pt.obs = std::move(r.keep);
      pt.x = r.x;
      for (int f : pt.obs)
        m.assign[static_cast<size_t>(f)] = p;
    }

    const bool saved_strict = strict;
    strict = false;
    std::vector<char> accepted(static_cast<size_t>(n), 0);
    std::vector<char> support_images = reliable;
    json images = json::array();
    std::map<int, std::string> reasons;

    for (int pass = 0; pass < 2; ++pass) {
      const auto support = support_counts(support_images);
      std::vector<int> pending;
      for (int i = 0; i < n; ++i)
        if (marked[static_cast<size_t>(i)] && !accepted[static_cast<size_t>(i)])
          pending.push_back(i);
      if (pending.empty())
        break;
      struct Trial {
        std::vector<Corr> c;
        M3 R = M3::Identity();
        V3 C = V3::Zero();
        bool ok = false;
        Score old_score, new_score;
      };
      std::vector<Trial> trials(pending.size());
      parallel_for(static_cast<int>(pending.size()), threads, [&](int k) {
        const int im = pending[static_cast<size_t>(k)];
        auto& t = trials[static_cast<size_t>(k)];
        t.c = correspondences(im, support_images, support);
        t.ok = solve(im, t.c, &t.R, &t.C);
        if (t.ok) {
          t.old_score = score(im, t.c, original.R[static_cast<size_t>(im)],
                              original.C[static_cast<size_t>(im)]);
          t.new_score = score(im, t.c, t.R, t.C);
        }
      });
      std::vector<int> order(pending.size());
      std::iota(order.begin(), order.end(), 0);
      std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        return trials[static_cast<size_t>(a)].new_score.n4 >
               trials[static_cast<size_t>(b)].new_score.n4;
      });
      for (int k : order) {
        const int im = pending[static_cast<size_t>(k)];
        const auto& t = trials[static_cast<size_t>(k)];
        if (!t.ok) {
          reasons[im] = "pnp_failed";
          continue;
        }
        if (t.new_score.n4 < 30 || t.new_score.cells < 8) {
          reasons[im] = "insufficient_inliers_or_coverage";
          continue;
        }
        const bool better =
            t.new_score.n2 > t.old_score.n2 || t.new_score.n4 > t.old_score.n4 ||
            (t.new_score.n4 >= 0.95 * t.old_score.n4 && t.new_score.median < t.old_score.median);
        if (!better) {
          reasons[im] = "no_improvement";
          continue;
        }
        m.R[static_cast<size_t>(im)] = t.R;
        m.C[static_cast<size_t>(im)] = t.C;
        accepted[static_cast<size_t>(im)] = 1;
        reasons.erase(im);
        for (const auto& q : t.c) {
          auto& pt = m.points[static_cast<size_t>(q.p)];
          if (pt.alive && !has_image(pt, static_cast<uint32_t>(im)) && error(q.f, pt.x) <= 4.0) {
            pt.obs.push_back(q.f);
            m.assign[static_cast<size_t>(q.f)] = q.p;
          }
        }
      }
      // Second pass may use cameras accepted in the first pass.
      for (int i = 0; i < n; ++i)
        if (accepted[static_cast<size_t>(i)])
          support_images[static_cast<size_t>(i)] = 1;
    }

    update_world();
    int restored_observations = 0;
    for (int i = 0; i < n; ++i) {
      if (accepted[static_cast<size_t>(i)]) {
        restored_observations += attach_image(i, 4.0, support_images);
        corrected[static_cast<size_t>(i)] = 1;
        unresolved[static_cast<size_t>(i)] = 0;
      }
    }

    int failed = 0;
    for (int i = 0; i < n; ++i) {
      if (!marked[static_cast<size_t>(i)])
        continue;
      if (!accepted[static_cast<size_t>(i)]) {
        ++failed;
        unresolved[static_cast<size_t>(i)] = 1;
        m.R[static_cast<size_t>(i)] = original.R[static_cast<size_t>(i)];
        m.C[static_cast<size_t>(i)] = original.C[static_cast<size_t>(i)];
        // Restore the original observations wherever they remain consistent.
        std::unordered_set<int> visited;
        for (int f = image_begin[static_cast<size_t>(i)];
             f < image_begin[static_cast<size_t>(i) + 1]; ++f) {
          const int p = original.assign[static_cast<size_t>(f)];
          if (p < 0 || m.assign[static_cast<size_t>(f)] >= 0)
            continue;
          auto& pt = m.points[static_cast<size_t>(p)];
          if (pt.alive) {
            if (!has_image(pt, static_cast<uint32_t>(i)) && error(f, pt.x) <= 4.0) {
              pt.obs.push_back(f);
              m.assign[static_cast<size_t>(f)] = p;
            }
          } else if (visited.insert(p).second) {
            std::vector<int> obs;
            const auto& old = original.points[static_cast<size_t>(p)];
            for (int o : old.obs)
              if (m.assign[static_cast<size_t>(o)] < 0)
                obs.push_back(o);
            if (obs.size() >= 2)
              add_point(m, old.x, obs);
          }
        }
      }
      images.push_back({{"image", i},
                        {"accepted", accepted[static_cast<size_t>(i)] != 0},
                        {"reason", accepted[static_cast<size_t>(i)] ? "" : reasons[i]},
                        {"attempt", attempts[static_cast<size_t>(i)]}});
    }
    update_world();
    strict = saved_strict;
    const int accepted_count = marked_count - failed;
    json entry = {{"stage", stage},
                  {"marked", marked_count},
                  {"accepted", accepted_count},
                  {"failed", failed},
                  {"additional_observations", restored_observations},
                  {"images", images}};

    if (optimize && accepted_count > 0) {
      const Model after_registration = m;
      if (!bundle(stage + "_fixed_reliable", &accepted, 4.0, 4.0)) {
        m = after_registration;
        update_world();
      }
      filter_model(4.0);
      const Model before_global = m;
      bool global_ok = bundle(stage + "_global", nullptr, 4.0, 4.0);
      if (global_ok) {
        restore_gauge(original);
        filter_model(4.0);
        std::vector<char> check(static_cast<size_t>(n), 0);
        for (int i = 0; i < n; ++i)
          check[static_cast<size_t>(i)] = accepted[static_cast<size_t>(i)];
        const auto d = detect(&check);
        int inconsistent = 0;
        for (const auto& x : d)
          inconsistent += x.pnp_inconsistent ? 1 : 0;
        std::string reason;
        if (!accept(before_global, &reason, stage + "_global"))
          global_ok = false;
        if (inconsistent > std::max(2, accepted_count / 3)) {
          global_ok = false;
          reason = "re-registered images became inconsistent";
          save_rejected(before_global, stage + "_global", reason);
        }
        entry["global_ba_reason"] = reason;
      }
      if (!global_ok) {
        m = before_global;
        update_world();
      }
      entry["global_ba_accepted"] = global_ok;
    }
    entry["seconds"] = seconds(start);
    report["reregistration"].push_back(entry);
    LOG(INFO) << "[final_refinement] " << stage << " marked=" << marked_count
              << " accepted=" << accepted_count << " failed=" << failed
              << " seconds=" << seconds(start);
    return accepted_count;
  }

  int filter_model(double threshold) {
    int removed = 0;
    for (size_t p = 0; p < m.points.size(); ++p) {
      auto& pt = m.points[p];
      if (!pt.alive)
        continue;
      size_t w = 0;
      for (int f : pt.obs) {
        if (pt.x.allFinite() && error(f, pt.x) <= threshold)
          pt.obs[w++] = f;
        else {
          m.assign[static_cast<size_t>(f)] = -1;
          ++removed;
        }
      }
      pt.obs.resize(w);
      if (pt.obs.size() < 2) {
        removed += static_cast<int>(pt.obs.size());
        delete_point(m, static_cast<int>(p));
      }
    }
    return removed;
  }

  std::pair<int, int> connectivity(const Model& model) const {
    std::vector<int> parent(static_cast<size_t>(n));
    std::iota(parent.begin(), parent.end(), 0);
    std::function<int(int)> root = [&](int a) {
      while (parent[static_cast<size_t>(a)] != a) {
        parent[static_cast<size_t>(a)] =
            parent[static_cast<size_t>(parent[static_cast<size_t>(a)])];
        a = parent[static_cast<size_t>(a)];
      }
      return a;
    };
    std::vector<char> connected(static_cast<size_t>(n), 0);
    for (const auto& p : model.points) {
      if (!p.alive || p.obs.size() < 2)
        continue;
      const int a = static_cast<int>(feat[static_cast<size_t>(p.obs.front())].image);
      for (int f : p.obs) {
        const int b = static_cast<int>(feat[static_cast<size_t>(f)].image);
        connected[static_cast<size_t>(b)] = 1;
        const int ra = root(a), rb = root(b);
        if (ra != rb)
          parent[static_cast<size_t>(rb)] = ra;
      }
    }
    int components = 0, isolated = 0;
    for (int i = 0; i < n; ++i) {
      if (!model.reg[static_cast<size_t>(i)])
        continue;
      if (!connected[static_cast<size_t>(i)])
        ++isolated;
      if (root(i) == i)
        ++components;
    }
    return {components, isolated};
  }

  double model_error(const Model& model, int f, const V3& x) const {
    const auto& ft = feat[static_cast<size_t>(f)];
    const V3 pc = model.R[ft.image] * (x - model.C[ft.image]);
    V2 px;
    if (!camera::project_camera_point(
            model.cameras[static_cast<size_t>((*ctx.image_to_camera)[ft.image])], pc, &px))
      return kInf;
    const double e = (px - V2(ft.u, ft.v)).norm();
    return std::isfinite(e) ? e : kInf;
  }

  // Predict a held-out observation from the other observations of its track.
  double predictive_error(const Model& model, int f, const std::vector<int>& obs,
                          const V3& initial) const {
    const V3 origin = model.C[feat[static_cast<size_t>(obs.front())].image];
    M3 A = M3::Zero();
    V3 b = V3::Zero();
    auto camera_of = [&](int o) -> const camera::Intrinsics& {
      return model
          .cameras[static_cast<size_t>((*ctx.image_to_camera)[feat[static_cast<size_t>(o)].image])];
    };
    for (int o : obs) {
      const auto& ft = feat[static_cast<size_t>(o)];
      V3 bearing;
      if (!camera::pixel_to_bearing(camera_of(o), V2(ft.u, ft.v), &bearing))
        continue;
      const V3 d = (model.R[ft.image].transpose() * bearing).normalized();
      const M3 P = M3::Identity() - d * d.transpose();
      A += P;
      b += P * (model.C[ft.image] - origin);
    }
    V3 x = initial;
    Eigen::LDLT<M3> ldlt(A);
    if (ldlt.info() == Eigen::Success) {
      const V3 linear = origin + ldlt.solve(b);
      if (linear.allFinite() && std::isfinite(model_error(model, obs.front(), linear)))
        x = linear;
    }
    auto cost = [&](const V3& p) {
      double c = 0;
      for (int o : obs) {
        const double e = model_error(model, o, p);
        c += std::isfinite(e) ? std::min(e * e, 100.0) : 100.0;
      }
      return c;
    };
    double current = cost(x);
    if (cost(initial) < current) {
      x = initial;
      current = cost(initial);
    }
    double lambda = 1e-6;
    for (int it = 0; it < 10; ++it) {
      M3 H = M3::Zero();
      V3 g = V3::Zero();
      for (int o : obs) {
        const auto& ft = feat[static_cast<size_t>(o)];
        const M3& R = model.R[ft.image];
        V2 px;
        Eigen::Matrix<double, 2, 3> J;
        if (!camera::project_camera_point_with_jacobian(camera_of(o), R * (x - model.C[ft.image]),
                                                        &px, &J))
          continue;
        const V2 r = px - V2(ft.u, ft.v);
        const double e = r.norm();
        const double w = e > 2.0 ? 2.0 / e : 1.0;
        const Eigen::Matrix<double, 2, 3> Jw = J * R;
        H += w * Jw.transpose() * Jw;
        g += w * Jw.transpose() * r;
      }
      const double tr = H.trace();
      if (!(tr > 0))
        break;
      H.diagonal().array() += lambda * tr;
      const V3 delta = -H.ldlt().solve(g);
      if (!delta.allFinite())
        break;
      const V3 next = x + delta;
      const double c = cost(next);
      if (c <= current) {
        x = next;
        const double improvement = current - c;
        current = c;
        lambda = std::max(1e-9, lambda * 0.3);
        if (improvement < 1e-6)
          break;
      } else {
        lambda *= 10.0;
      }
    }
    const auto& ft = feat[static_cast<size_t>(f)];
    V3 bearing;
    if (!x.allFinite() || !camera::pixel_to_bearing(camera_of(f), V2(ft.u, ft.v), &bearing))
      return 16.0;
    if ((model.R[ft.image] * (x - model.C[ft.image])).dot(bearing) <= 0)
      return 16.0;
    const double e = model_error(model, f, x);
    return std::isfinite(e) ? std::min(e, 16.0) : 16.0;
  }

  // The initial reconstruction was fitted to every observation. Refit both models without the
  // held-out observation, using the same supporting observations, so the comparison is symmetric.
  json predictive_metrics(const Model& before) const {
    std::vector<int> ids;
    for (size_t f = 0; f < feat.size(); ++f)
      if (holdout[f] && before.assign[f] >= 0 && m.assign[f] >= 0)
        ids.push_back(static_cast<int>(f));
    std::vector<std::pair<double, double>> values(ids.size(), {-1.0, -1.0});
    parallel_for(static_cast<int>(ids.size()), threads, [&](int i) {
      const int f = ids[static_cast<size_t>(i)];
      const Point& a = before.points[static_cast<size_t>(before.assign[static_cast<size_t>(f)])];
      const Point& b = m.points[static_cast<size_t>(m.assign[static_cast<size_t>(f)])];
      std::vector<int> support;
      for (int o : a.obs) {
        if (o == f || holdout[static_cast<size_t>(o)])
          continue;
        if (m.assign[static_cast<size_t>(o)] == m.assign[static_cast<size_t>(f)] &&
            before.reg[feat[static_cast<size_t>(o)].image] &&
            m.reg[feat[static_cast<size_t>(o)].image])
          support.push_back(o);
      }
      if (support.size() < 2)
        return;
      support = sampled(support, 24);
      values[static_cast<size_t>(i)] = {predictive_error(before, f, support, a.x),
                                        predictive_error(m, f, support, b.x)};
    });
    std::vector<double> eb, ea;
    double sb = 0, sa = 0;
    for (const auto& v : values) {
      if (v.first < 0)
        continue;
      eb.push_back(v.first);
      ea.push_back(v.second);
      sb += v.first;
      sa += v.second;
    }
    if (eb.empty())
      return {
          {"count", 0}, {"before_px", nullptr}, {"after_px", nullptr}, {"unsupported", ids.size()}};
    const double count = static_cast<double>(eb.size());
    return {{"count", eb.size()},
            {"before_px", sb / count},
            {"after_px", sa / count},
            {"limit_px", sb / count * 1.10 + 0.10},
            {"median_before_px", median(eb)},
            {"median_after_px", median(ea)},
            {"unsupported", ids.size() - eb.size()}};
  }

  json candidate_metrics(const Model& before) const {
    struct Errors {
      std::vector<double> before, after;
      double sum_before = 0, sum_after = 0;
      void add(double a, double b) {
        before.push_back(a);
        after.push_back(b);
        sum_before += a;
        sum_after += b;
      }
      json to_json() const {
        if (before.empty())
          return {{"count", 0}, {"before_px", nullptr}, {"after_px", nullptr}};
        const double count = static_cast<double>(before.size());
        return {{"count", before.size()},
                {"before_px", sum_before / count},
                {"after_px", sum_after / count},
                {"limit_px", sum_before / count * 1.10 + 0.10},
                {"median_before_px", median(before)},
                {"median_after_px", median(after)}};
      }
    };
    Errors held, common, held_two, held_multi, original_two, original_multi;
    auto capped = [](double e) { return std::isfinite(e) ? std::min(e, 16.0) : 16.0; };
    for (size_t f = 0; f < feat.size(); ++f) {
      const int a = before.assign[f], b = m.assign[f];
      if (a < 0 || b < 0)
        continue;
      const bool original = f < original_holdout.size() && original_holdout[f];
      if (!holdout[f] && !original && f % 5 != 0)
        continue;
      const double ea =
          capped(model_error(before, static_cast<int>(f), before.points[static_cast<size_t>(a)].x));
      const double eb =
          capped(model_error(m, static_cast<int>(f), m.points[static_cast<size_t>(b)].x));
      const bool multi = before.points[static_cast<size_t>(a)].obs.size() >= 3;
      if (holdout[f]) {
        held.add(ea, eb);
        (multi ? held_multi : held_two).add(ea, eb);
      } else if (f % 5 == 0) {
        common.add(ea, eb);
      }
      if (original)
        (multi ? original_multi : original_two).add(ea, eb);
    }
    auto state = [&](const Model& model) {
      json cameras_json = json::array();
      for (const auto& k : model.cameras) {
        json c = camera_json(k);
        c["parameter_source"] = camera::intrinsics_source_name(k.source);
        cameras_json.push_back(std::move(c));
      }
      const auto conn = connectivity(model);
      return json{{"registered_images",
                   std::count(model.reg.begin(), model.reg.end(), static_cast<char>(1))},
                  {"points", model.point_count()},
                  {"observations", model.observation_count()},
                  {"connected_components", conn.first},
                  {"isolated_images", conn.second},
                  {"cameras", std::move(cameras_json)}};
    };
    std::vector<double> rotations, translations;
    for (int i = 0; i < n; ++i) {
      const size_t k = static_cast<size_t>(i);
      if (!before.reg[k] || !m.reg[k])
        continue;
      const double angle = rotation_angle(m.R[k], before.R[k]);
      const double distance = (m.C[k] - before.C[k]).norm();
      if (std::isfinite(angle))
        rotations.push_back(angle);
      if (std::isfinite(distance))
        translations.push_back(distance);
    }
    json out = {
        {"before", state(before)},
        {"after", state(m)},
        {"held_out", held.to_json()},
        {"held_out_two_view", held_two.to_json()},
        {"held_out_multiview", held_multi.to_json()},
        {"common", common.to_json()},
        {"pose_change",
         {{"median_rotation_deg", median(rotations)},
          {"max_rotation_deg",
           rotations.empty() ? -1.0 : *std::max_element(rotations.begin(), rotations.end())},
          {"median_translation", median(translations)},
          {"max_translation", translations.empty()
                                  ? -1.0
                                  : *std::max_element(translations.begin(), translations.end())},
          {"scene_scale", scene_scale}}}};
    if (!original_holdout.empty()) {
      // These observations are mostly optimized under the new selection policy; diagnostic only.
      out["held_out_predictive"] = predictive_metrics(before);
      out["original_hash_holdout_two_view"] = original_two.to_json();
      out["original_hash_holdout_multiview"] = original_multi.to_json();
    }
    return out;
  }

  void save_rejected(const Model& before, const std::string& stage, const std::string& reason) {
    json entry = candidate_metrics(before);
    entry["stage"] = stage;
    entry["reason"] = reason;
    const size_t index =
        report.contains("rejected_candidates") ? report["rejected_candidates"].size() : 0;
    if (!opt.output_dir.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(opt.output_dir, ec);
      const std::string name = "rejected_candidate_" + std::to_string(index + 1) + ".json";
      entry["file"] = name;
      json detail = entry;
      detail["candidate_poses"] = json::array();
      for (int i = 0; i < n; ++i) {
        const size_t k = static_cast<size_t>(i);
        if (!m.reg[k])
          continue;
        std::vector<double> r;
        r.reserve(9);
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b)
            r.push_back(m.R[k](a, b));
        detail["candidate_poses"].push_back({{"image_index", i},
                                             {"R", r},
                                             {"C", {m.C[k].x(), m.C[k].y(), m.C[k].z()}},
                                             {"observations", image_counts_for_diagnostic(m, i)}});
      }
      const auto path = std::filesystem::path(opt.output_dir) / name;
      std::ofstream out(path);
      out << detail.dump(2) << "\n";
      if (!out)
        LOG(WARNING) << "[final_refinement] cannot write " << path;
    }
    report["rejected_candidates"].push_back(std::move(entry));
  }

  int image_counts_for_diagnostic(const Model& model, int image) const {
    int count = 0;
    for (int f = image_begin[static_cast<size_t>(image)];
         f < image_begin[static_cast<size_t>(image) + 1]; ++f)
      count += model.assign[static_cast<size_t>(f)] >= 0 ? 1 : 0;
    return count;
  }

  bool accept(const Model& before, std::string* reason, const std::string& stage) {
    std::string why;
    const bool ok = accept_candidate(before, &why);
    if (reason)
      *reason = why;
    if (!ok) {
      save_rejected(before, stage, why);
    } else if (!original_holdout.empty()) {
      json metrics = candidate_metrics(before);
      report["acceptance_checks"].push_back(
          {{"stage", stage},
           {"accepted", true},
           {"held_out", metrics["held_out"]},
           {"held_out_predictive", metrics["held_out_predictive"]},
           {"held_out_two_view", metrics["held_out_two_view"]},
           {"held_out_multiview", metrics["held_out_multiview"]},
           {"common", metrics["common"]},
           {"original_hash_holdout_two_view", metrics["original_hash_holdout_two_view"]},
           {"original_hash_holdout_multiview", metrics["original_hash_holdout_multiview"]}});
    }
    return ok;
  }

  // Compare a candidate with the previous state on identical observations.
  bool accept_candidate(const Model& before, std::string* reason) {
    auto fail = [&](const std::string& s) {
      if (reason)
        *reason = s;
      return false;
    };
    for (int i = 0; i < n; ++i) {
      if (before.reg[static_cast<size_t>(i)] && !m.reg[static_cast<size_t>(i)])
        return fail("registered image lost");
      if (m.reg[static_cast<size_t>(i)] &&
          (!m.R[static_cast<size_t>(i)].allFinite() || !m.C[static_cast<size_t>(i)].allFinite()))
        return fail("non-finite camera pose");
    }
    for (const auto& p : m.points)
      if (p.alive && !p.x.allFinite())
        return fail("non-finite 3D point");
    for (size_t c = 0; c < m.cameras.size(); ++c) {
      if (!m.cameras[c].is_valid())
        return fail("invalid camera intrinsics");
      const bool adjustable = opt.auto_intrinsics
                                  ? auto_camera_adjustable(c)
                                  : (ctx.optimize_intrinsics && before.cameras[c].allow_refinement);
      if (!adjustable && !same_camera(before.cameras[c], m.cameras[c]))
        return fail("fixed camera intrinsics changed");
      if (opt.auto_intrinsics) {
        const auto& a = before.cameras[c];
        const auto& b = m.cameras[c];
        if (a.source != b.source || a.allow_refinement != b.allow_refinement || a.model != b.model)
          return fail("camera metadata changed");
        if (adjustable) {
          const auto pa = a.ba_parameters(), pb = b.ba_parameters();
          for (size_t k = 0; k < pa.size(); ++k) {
            const bool fixed = c >= auto_final_masks.size() || ((auto_final_masks[c] >> k) & 1u);
            if (fixed && std::abs(pa[k] - pb[k]) > 1e-9 * std::max(1.0, std::abs(pa[k])))
              return fail("fixed camera intrinsic parameter changed");
          }
        }
      }
    }
    const int before_obs = before.observation_count();
    const int after_obs = m.observation_count();
    if (after_obs < 0.7 * before_obs)
      return fail("more than 30% of observations lost");
    const auto cb = connectivity(before), ca = connectivity(m);
    if (ca.second > cb.second + std::max(2, n / 100))
      return fail("isolated cameras increased");
    if (ca.first > cb.first + std::max(2, n / 100))
      return fail("reconstruction connectivity decreased");

    // Evaluate both reconstructions on the same held-out features and on common observations.
    double hold_before = 0, hold_after = 0, common_before = 0, common_after = 0;
    int hold_n = 0, common_n = 0;
    auto capped = [](double e) { return std::isfinite(e) ? std::min(e, 16.0) : 16.0; };
    for (size_t f = 0; f < feat.size(); ++f) {
      const int a = before.assign[f], b = m.assign[f];
      if (a < 0 || b < 0)
        continue;
      const double ea =
          capped(model_error(before, static_cast<int>(f), before.points[static_cast<size_t>(a)].x));
      const double eb =
          capped(model_error(m, static_cast<int>(f), m.points[static_cast<size_t>(b)].x));
      if (holdout[f]) {
        hold_before += ea;
        hold_after += ea * 0 + eb;
        ++hold_n;
      } else if (f % 5 == 0) {
        common_before += ea;
        common_after += eb;
        ++common_n;
      }
    }
    if (hold_n >= 20 && hold_after / hold_n > hold_before / hold_n * 1.10 + 0.10) {
      bool fair_pass = false;
      if (!original_holdout.empty()) {
        const json predictive = predictive_metrics(before);
        const int count = predictive["count"].get<int>();
        if (count >= 20 && count >= 0.8 * hold_n) {
          const double pb = predictive["before_px"].get<double>();
          const double pa = predictive["after_px"].get<double>();
          const double mb = predictive["median_before_px"].get<double>();
          const double ma = predictive["median_after_px"].get<double>();
          fair_pass = pa <= pb * 1.10 + 0.10 && ma <= mb * 1.10 + 0.10;
        }
      }
      if (!fair_pass)
        return fail("held-out reprojection error increased");
    }
    if (common_n >= 20 && common_after / common_n > common_before / common_n * 1.10 + 0.10)
      return fail("common reprojection error increased");

    const auto before_counts = image_counts(before);
    const auto after_counts = image_counts(m);
    int weak_loss = 0;
    for (int i = 0; i < n; ++i)
      if (before.reg[static_cast<size_t>(i)] && before_counts[static_cast<size_t>(i)] >= 30 &&
          after_counts[static_cast<size_t>(i)] < 0.3 * before_counts[static_cast<size_t>(i)])
        ++weak_loss;
    if (weak_loss > std::max(5, n / 50))
      return fail("too many images lost most of their observations");
    if (reason)
      reason->clear();
    return true;
  }

  // ── Match re-verification ────────────────────────────────────────────────

  void reverify(double threshold, double previous, bool check_pairs) {
    update_world();
    strict = opt.reverify;
    match_threshold = threshold;
    fallback_threshold = std::max(previous, threshold);
    std::fill(fallback_images.begin(), fallback_images.end(), 0);
    if (!strict)
      return;
    const auto start = Clock::now();

    struct PairStats {
      int total = 0;
      int kept = 0;
      int shared = 0;
    };
    std::vector<std::vector<std::pair<int, PairStats>>> suspicious(static_cast<size_t>(n));
    std::vector<int> kept_per_image(static_cast<size_t>(n), 0);
    std::vector<uint64_t> total_per_image(static_cast<size_t>(n), 0);

    parallel_for(n, threads, [&](int im) {
      std::vector<PairGeometry> cache(static_cast<size_t>(n));
      std::unordered_map<int, PairStats> stats;
      for (int f = image_begin[static_cast<size_t>(im)];
           f < image_begin[static_cast<size_t>(im) + 1]; ++f) {
        for_neighbors(f, [&](int o) {
          ++total_per_image[static_cast<size_t>(im)];
          const int other = static_cast<int>(feat[static_cast<size_t>(o)].image);
          bool keep = true;
          if (!deferred(im, other)) {
            auto& g = cache[static_cast<size_t>(other)];
            if (!g.computed)
              g = pair_geometry(im, other);
            keep = epipolar(f, o, g) <= threshold;
          }
          kept_per_image[static_cast<size_t>(im)] += keep ? 1 : 0;
          if (check_pairs && im < other && !deferred(im, other)) {
            auto& s = stats[other];
            ++s.total;
            s.kept += keep ? 1 : 0;
            const int p = m.assign[static_cast<size_t>(o)];
            if (p >= 0 && p == m.assign[static_cast<size_t>(f)] &&
                m.points[static_cast<size_t>(p)].obs.size() >= 3)
              ++s.shared;
          }
        });
      }
      if (check_pairs)
        for (const auto& kv : stats)
          if (kv.second.total >= 30 && kv.second.kept < 0.6 * kv.second.total)
            suspicious[static_cast<size_t>(im)].emplace_back(kv.first, kv.second);
      if (kept_per_image[static_cast<size_t>(im)] < 30 && m.reg[static_cast<size_t>(im)])
        fallback_images[static_cast<size_t>(im)] = 1;
    });

    int checked = 0, disagreed = 0, supported = 0;
    if (check_pairs) {
      struct Candidate {
        int a, b;
        PairStats s;
      };
      std::vector<Candidate> candidates;
      for (int a = 0; a < n; ++a)
        for (const auto& kv : suspicious[static_cast<size_t>(a)])
          candidates.push_back({a, kv.first, kv.second});
      std::stable_sort(
          candidates.begin(), candidates.end(),
          [](const Candidate& a, const Candidate& b) { return a.s.total > b.s.total; });
      // The geometry packs store pair status, not relative poses. Re-estimate a bounded
      // number of pairs whose matches disagree with the current reconstruction.
      constexpr size_t kMaxPairChecks = 200;
      if (candidates.size() > kMaxPairChecks)
        candidates.resize(kMaxPairChecks);

      std::unordered_map<uint64_t, const PairGeoInfo*> graph;
      if (ctx.view_graph && !candidates.empty()) {
        std::unordered_set<uint64_t> wanted;
        for (const auto& c : candidates)
          wanted.insert(pair_key(c.a, c.b));
        for (size_t i = 0; i < ctx.view_graph->num_pairs(); ++i) {
          const auto& p = ctx.view_graph->pair_at(i);
          const uint64_t key =
              pair_key(static_cast<int>(p.image1_index), static_cast<int>(p.image2_index));
          if (wanted.count(key))
            graph[key] = &p;
        }
      }
      io::GeoPackIndex geo;
      const bool have_geo =
          !ctx.geo_dir.empty() && !candidates.empty() && geo.load_from_dir(ctx.geo_dir);

      downgraded_pairs.clear();
      std::vector<char> outcome(candidates.size(), 0);
      parallel_for(static_cast<int>(candidates.size()), threads, [&](int k) {
        const auto& c = candidates[static_cast<size_t>(k)];
        std::vector<float> coords;
        std::vector<std::pair<int, int>> edges;
        for (int f = image_begin[static_cast<size_t>(c.a)];
             f < image_begin[static_cast<size_t>(c.a) + 1]; ++f)
          for_neighbors(f, [&](int o) {
            if (static_cast<int>(feat[static_cast<size_t>(o)].image) == c.b)
              edges.emplace_back(f, o);
          });
        const size_t limit = 300;
        const size_t stride = std::max<size_t>(1, (edges.size() + limit - 1) / limit);
        for (size_t i = 0; i < edges.size(); i += stride) {
          const auto& a = feat[static_cast<size_t>(edges[i].first)];
          const auto& b = feat[static_cast<size_t>(edges[i].second)];
          coords.insert(coords.end(), {a.u, a.v, b.u, b.v});
        }
        CalibratedFisheyeRelativePose rel;
        const auto estimate_relative =
            K(c.a).model == camera::CameraModelType::kBrownConrady ||
                    K(c.b).model == camera::CameraModelType::kBrownConrady
                ? estimate_calibrated_model_relative_pose
                : estimate_calibrated_fisheye_relative_pose;
        if (!estimate_relative(coords, static_cast<int>(coords.size() / 4), K(c.a), K(c.b),
                               static_cast<float>(threshold), 200, &rel))
          return;
        const M3 R = m.R[static_cast<size_t>(c.b)] * m.R[static_cast<size_t>(c.a)].transpose();
        const V3 t = m.R[static_cast<size_t>(c.b)] *
                     (m.C[static_cast<size_t>(c.a)] - m.C[static_cast<size_t>(c.b)]);
        bool disagree = rotation_angle(R, rel.R) > 5.0;
        if (t.norm() > scene_scale * 0.01 && rel.t.norm() > 0) {
          const double cosine = std::clamp(t.normalized().dot(rel.t.normalized()), -1.0, 1.0);
          if (std::acos(cosine) * 180.0 / kPi > 30.0)
            disagree = true;
        }
        if (disagree)
          outcome[static_cast<size_t>(k)] = c.s.shared >= 10 ? 1 : 2;
      });
      int stored_e = 0, stored_twoview = 0;
      for (size_t k = 0; k < candidates.size(); ++k) {
        const auto& c = candidates[k];
        ++checked;
        const uint64_t key = pair_key(c.a, c.b);
        auto it = graph.find(key);
        if (it != graph.end()) {
          stored_e += it->second->E_ok ? 1 : 0;
          stored_twoview += it->second->twoview_ok ? 1 : 0;
        } else if (have_geo) {
          const auto* p = geo.find(static_cast<uint32_t>(c.a), static_cast<uint32_t>(c.b));
          if (p) {
            stored_e += p->E_ok ? 1 : 0;
            stored_twoview += p->twoview_ok ? 1 : 0;
          }
        }
        if (outcome[k])
          ++disagreed;
        if (outcome[k] == 1)
          ++supported;
        if (outcome[k] == 2)
          downgraded_pairs.insert(key);
      }
      report["two_view_status"] = {{"stored_essential", stored_e},
                                   {"stored_two_view", stored_twoview}};
    }

    uint64_t total = 0, kept = 0;
    for (int i = 0; i < n; ++i) {
      total += total_per_image[static_cast<size_t>(i)];
      kept += static_cast<uint64_t>(kept_per_image[static_cast<size_t>(i)]);
    }
    report["match_verification"].push_back(
        {{"threshold_px", threshold},
         {"directed_matches", total},
         {"retained_directed_matches", kept},
         {"fallback_images",
          std::count(fallback_images.begin(), fallback_images.end(), static_cast<char>(1))},
         {"reestimated_pairs", checked},
         {"disagreeing_pairs", disagreed},
         {"disagreements_supported_by_multiview", supported},
         {"downgraded_pairs", downgraded_pairs.size()},
         {"seconds", seconds(start)}});
    LOG(INFO) << "[final_refinement] verified matches threshold=" << threshold
              << " retained=" << kept << "/" << total << " seconds=" << seconds(start);
  }

  void write_verified_matches() {
    if (!strict || opt.output_dir.empty())
      return;
    const auto start = Clock::now();
    std::error_code ec;
    std::filesystem::create_directories(opt.output_dir, ec);
    int current = -1;
    std::vector<PairGeometry> cache(static_cast<size_t>(n));
    const std::string path =
        (std::filesystem::path(opt.output_dir) / "verified_matches.isat_cg").string();
    const bool ok = write_filtered_verified_matches(
        matches, path, [&](uint32_t im, uint32_t feature, const VerifiedMatchEdge& e) {
          if (current != static_cast<int>(im)) {
            current = static_cast<int>(im);
            std::fill(cache.begin(), cache.end(), PairGeometry{});
          }
          const int a = find(im, feature);
          const int b = find(e.other_image, e.other_feature);
          if (a < 0 || b < 0)
            return false;
          return edge_status(a, b, cache) != 0;
        });
    report["filtered_matches"] = {{"path", path}, {"written", ok}, {"seconds", seconds(start)}};
    if (!ok)
      LOG(WARNING) << "[final_refinement] failed to write filtered matches to " << path;
  }

  // ── Track reconstruction ─────────────────────────────────────────────────

  std::vector<Point> extract(std::vector<int> remaining, double threshold, const V3* seed,
                             int min_views, int max_models = 8) const {
    std::vector<Point> out;
    auto remove = [&](const std::vector<int>& selected) {
      std::vector<int> sorted = selected;
      std::sort(sorted.begin(), sorted.end());
      std::vector<int> rest;
      rest.reserve(remaining.size());
      for (int f : remaining)
        if (!std::binary_search(sorted.begin(), sorted.end(), f))
          rest.push_back(f);
      remaining.swap(rest);
    };
    auto take = [&](const V3& x, std::vector<int> keep) {
      remove(keep);
      Point p;
      p.x = x;
      p.obs = std::move(keep);
      out.push_back(std::move(p));
    };

    if (seed) {
      auto keep = consensus(remaining, *seed, threshold);
      if (keep.size() >= 2) {
        V3 x = *seed;
        if (keep.size() != remaining.size()) {
          V3 fitted;
          if (triangulate(keep, &fitted, 0.5, true)) {
            auto again = consensus(remaining, fitted, threshold);
            if (again.size() >= keep.size()) {
              x = fitted;
              keep.swap(again);
            }
          }
        }
        take(x, std::move(keep));
      }
    }

    uint64_t rng = remaining.empty() ? 1 : static_cast<uint64_t>(remaining.front()) + 17;
    auto random = [&]() {
      rng = mix(rng);
      return rng;
    };
    for (int model = 0; model < max_models && static_cast<int>(remaining.size()) >= min_views;
         ++model) {
      const int count = static_cast<int>(remaining.size());
      int best_count = 0;
      V3 best_x = V3::Zero();
      const int trials = count <= 3 ? 3 : std::min(16, 4 + count / 8);
      const auto evaluation = sampled(remaining, 96);

      auto consider = [&](const V3& x) {
        int c = 0;
        for (int f : evaluation)
          c += error(f, x) <= threshold ? 1 : 0;
        if (c > best_count) {
          best_count = c;
          best_x = x;
        }
      };

      if (model == 0 && count <= 64) {
        V3 x;
        if (linear_triangulate(remaining, &x))
          consider(x);
      }
      for (int t = 0; t < trials; ++t) {
        if (best_count == static_cast<int>(evaluation.size()))
          break;
        int i, j;
        if (count <= 3) {
          static constexpr int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
          i = pairs[t][0];
          j = pairs[t][1];
          if (j >= count)
            continue;
        } else {
          i = static_cast<int>(random() % static_cast<uint64_t>(count));
          j = static_cast<int>(random() % static_cast<uint64_t>(count - 1));
          if (j >= i)
            ++j;
        }
        const int a = remaining[static_cast<size_t>(i)];
        const int b = remaining[static_cast<size_t>(j)];
        if (feat[static_cast<size_t>(a)].image == feat[static_cast<size_t>(b)].image)
          continue;
        const V3 da = world[static_cast<size_t>(a)].cast<double>();
        const V3 db = world[static_cast<size_t>(b)].cast<double>();
        if (da.cross(db).norm() < std::sin(0.5 * kPi / 180.0))
          continue;
        V3 x;
        if (linear_triangulate({a, b}, &x))
          consider(x);
      }
      if (best_count < std::max(2, min_views))
        break;
      auto keep = consensus(remaining, best_x, threshold);
      if (static_cast<int>(keep.size()) < min_views)
        break;
      V3 fitted;
      if (triangulate(keep, &fitted, 0.5, true)) {
        auto again = consensus(remaining, fitted, threshold);
        if (again.size() >= keep.size()) {
          best_x = fitted;
          keep.swap(again);
        }
      }
      const double min_angle = keep.size() == 2 ? 2.0 : 1.5;
      if (static_cast<int>(keep.size()) < min_views || !angle_ok(keep, best_x, min_angle)) {
        if (keep.empty())
          break;
        remove(keep);
        continue;
      }
      take(best_x, std::move(keep));
    }
    return out;
  }

  double last_change_ratio = 1.0;

  int complete_all(double threshold, const std::vector<char>& allowed) {
    struct Proposal {
      int f, p;
    };
    std::vector<std::vector<Proposal>> proposals(static_cast<size_t>(n));
    parallel_for(n, threads, [&](int im) {
      if (!m.reg[static_cast<size_t>(im)] || !allowed[static_cast<size_t>(im)])
        return;
      std::vector<PairGeometry> cache(strict ? static_cast<size_t>(n) : 0);
      std::vector<int> votes;
      for (int f = image_begin[static_cast<size_t>(im)];
           f < image_begin[static_cast<size_t>(im) + 1]; ++f) {
        if (m.assign[static_cast<size_t>(f)] >= 0 || !feat[static_cast<size_t>(f)].valid)
          continue;
        votes.clear();
        for_neighbors(f, [&](int o) {
          const int other = static_cast<int>(feat[static_cast<size_t>(o)].image);
          if (!allowed[static_cast<size_t>(other)])
            return;
          const int p = m.assign[static_cast<size_t>(o)];
          if (p < 0)
            return;
          const int st = edge_status(f, o, cache);
          if (st == 0)
            return;
          if (st == 2 && m.points[static_cast<size_t>(p)].obs.size() < 3)
            return;
          votes.push_back(p);
        });
        if (votes.empty())
          continue;
        std::sort(votes.begin(), votes.end());
        int best = -1, best_count = 0;
        double best_error = kInf;
        for (size_t i = 0; i < votes.size();) {
          size_t j = i + 1;
          while (j < votes.size() && votes[j] == votes[i])
            ++j;
          const int p = votes[i];
          const int count = static_cast<int>(j - i);
          i = j;
          const double e = error(f, m.points[static_cast<size_t>(p)].x);
          if (e <= threshold && (count > best_count || (count == best_count && e < best_error))) {
            best = p;
            best_count = count;
            best_error = e;
          }
        }
        if (best >= 0)
          proposals[static_cast<size_t>(im)].push_back({f, best});
      }
    });
    int added = 0;
    for (int im = 0; im < n; ++im) {
      for (const auto& q : proposals[static_cast<size_t>(im)]) {
        auto& pt = m.points[static_cast<size_t>(q.p)];
        if (!pt.alive || m.assign[static_cast<size_t>(q.f)] >= 0 ||
            has_image(pt, static_cast<uint32_t>(im)))
          continue;
        pt.obs.push_back(q.f);
        m.assign[static_cast<size_t>(q.f)] = q.p;
        ++added;
      }
    }
    return added;
  }

  int merge_tracks(double threshold) {
    std::vector<std::vector<uint64_t>> links(static_cast<size_t>(n));
    parallel_for(n, threads, [&](int im) {
      if (!m.reg[static_cast<size_t>(im)])
        return;
      std::vector<PairGeometry> cache(strict ? static_cast<size_t>(n) : 0);
      for (int f = image_begin[static_cast<size_t>(im)];
           f < image_begin[static_cast<size_t>(im) + 1]; ++f) {
        const int p = m.assign[static_cast<size_t>(f)];
        if (p < 0)
          continue;
        const auto& ft = feat[static_cast<size_t>(f)];
        const auto& v = views[ft.image];
        const uint32_t b = v.begin(ft.feature), e = v.end(ft.feature);
        if (b > e || e > v.edge_count)
          continue;
        const uint32_t stride = std::max<uint32_t>(1, (e - b + 31) / 32);
        for (uint32_t k = b; k < e; k += stride) {
          const auto edge = v.edge(k);
          if (static_cast<int>(edge.other_image) <= im)
            continue;
          const int o = find(edge.other_image, edge.other_feature);
          if (o < 0)
            continue;
          const int q = m.assign[static_cast<size_t>(o)];
          if (q < 0 || q == p)
            continue;
          if (edge_status(f, o, cache) != 1)
            continue;
          links[static_cast<size_t>(im)].push_back(pair_key(p, q));
        }
      }
    });
    std::vector<uint64_t> flat;
    size_t total = 0;
    for (const auto& l : links)
      total += l.size();
    flat.reserve(total);
    for (auto& l : links) {
      flat.insert(flat.end(), l.begin(), l.end());
      std::vector<uint64_t>().swap(l);
    }
    std::sort(flat.begin(), flat.end());
    std::vector<std::pair<int, uint64_t>> ordered;
    for (size_t i = 0; i < flat.size();) {
      size_t j = i + 1;
      while (j < flat.size() && flat[j] == flat[i])
        ++j;
      ordered.emplace_back(static_cast<int>(j - i), flat[i]);
      i = j;
    }
    std::vector<uint64_t>().swap(flat);
    std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
      return a.first != b.first ? a.first > b.first : a.second < b.second;
    });

    std::vector<int> parent(m.points.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](int a) {
      while (parent[static_cast<size_t>(a)] != a) {
        parent[static_cast<size_t>(a)] =
            parent[static_cast<size_t>(parent[static_cast<size_t>(a)])];
        a = parent[static_cast<size_t>(a)];
      }
      return a;
    };
    int merged = 0;
    for (const auto& item : ordered) {
      int a = root(static_cast<int>(item.second >> 32));
      int b = root(static_cast<int>(item.second & 0xffffffffu));
      if (a == b)
        continue;
      if (m.points[static_cast<size_t>(a)].obs.size() < m.points[static_cast<size_t>(b)].obs.size())
        std::swap(a, b);
      auto& pa = m.points[static_cast<size_t>(a)];
      auto& pb = m.points[static_cast<size_t>(b)];
      if (!pa.alive || !pb.alive)
        continue;
      std::vector<uint32_t> images;
      images.reserve(pa.obs.size() + pb.obs.size());
      for (int f : pa.obs)
        images.push_back(feat[static_cast<size_t>(f)].image);
      for (int f : pb.obs)
        images.push_back(feat[static_cast<size_t>(f)].image);
      std::sort(images.begin(), images.end());
      if (std::adjacent_find(images.begin(), images.end()) != images.end())
        continue;
      std::vector<int> combined = pa.obs;
      combined.insert(combined.end(), pb.obs.begin(), pb.obs.end());
      V3 x;
      if (!triangulate(combined, &x, 0.5, false))
        continue;
      bool consistent = true;
      for (int f : combined)
        if (error(f, x) > threshold) {
          consistent = false;
          break;
        }
      if (!consistent)
        continue;
      pa.x = x;
      pa.obs = std::move(combined);
      for (int f : pb.obs)
        m.assign[static_cast<size_t>(f)] = a;
      pb.obs.clear();
      pb.alive = false;
      parent[static_cast<size_t>(b)] = a;
      ++merged;
    }
    return merged;
  }

  void rebuild(double threshold, const std::string& stage) {
    const auto start = Clock::now();
    update_world();
    std::vector<char> reliable(static_cast<size_t>(n), 0);
    for (int i = 0; i < n; ++i)
      reliable[static_cast<size_t>(i)] =
          m.reg[static_cast<size_t>(i)] && !unresolved[static_cast<size_t>(i)] ? 1 : 0;

    if (!opt.rebuild_tracks) {
      // Control experiment: retain existing membership and only filter observations.
      filter_model(threshold);
      report["track_rebuild"].push_back({{"stage", stage},
                                         {"rebuilt", false},
                                         {"points", m.point_count()},
                                         {"observations", m.observation_count()},
                                         {"seconds", seconds(start)}});
      return;
    }

    std::vector<Point> previous_points;
    previous_points.swap(m.points);
    std::vector<int> previous_assign = m.assign;
    std::fill(m.assign.begin(), m.assign.end(), -1);
    const int before_obs = static_cast<int>(std::count_if(
        previous_assign.begin(), previous_assign.end(), [](int a) { return a >= 0; }));

    // 1. Retain consistent observations of the final logical tracks.
    int retained = 0;
    {
      std::vector<std::vector<Point>> pieces(previous_points.size());
      parallel_for(static_cast<int>(previous_points.size()), threads, [&](int p) {
        const auto& pt = previous_points[static_cast<size_t>(p)];
        if (!pt.alive)
          return;
        std::vector<int> obs;
        obs.reserve(pt.obs.size());
        for (int f : pt.obs)
          if (reliable[feat[static_cast<size_t>(f)].image])
            obs.push_back(f);
        if (obs.size() >= 2)
          pieces[static_cast<size_t>(p)] = extract(std::move(obs), threshold, &pt.x, 2, 3);
      });
      for (auto& list : pieces)
        for (auto& p : list) {
          if (!angle_ok(p.obs, p.x, 0.5))
            continue;
          retained += static_cast<int>(p.obs.size());
          add_point(m, p.x, p.obs);
        }
    }

    // 2. Extract points from initial union-find tracks, including previously deleted observations.
    int from_initial = 0;
    {
      std::vector<std::vector<Point>> pieces(initial_groups.size());
      parallel_for(static_cast<int>(initial_groups.size()), threads, [&](int g) {
        std::vector<int> obs;
        for (int f : initial_groups[static_cast<size_t>(g)])
          if (m.assign[static_cast<size_t>(f)] < 0 &&
              reliable[feat[static_cast<size_t>(f)].image] && feat[static_cast<size_t>(f)].valid)
            obs.push_back(f);
        if (obs.size() >= 3)
          pieces[static_cast<size_t>(g)] = extract(std::move(obs), threshold, nullptr, 3, 6);
      });
      for (auto& list : pieces)
        for (auto& p : list) {
          from_initial += static_cast<int>(p.obs.size());
          add_point(m, p.x, p.obs);
        }
    }

    // 3. Complete existing tracks along one layer of direct matches.
    const int completed = complete_all(threshold, reliable);

    // 4. Create tracks from remaining direct matches.
    int from_direct = 0;
    constexpr int kBatch = 4096;
    std::vector<int> candidates;
    for (size_t f = 0; f < feat.size(); ++f)
      if (m.assign[f] < 0 && feat[f].valid && reliable[feat[f].image])
        candidates.push_back(static_cast<int>(f));

    for (size_t begin = 0; begin < candidates.size(); begin += kBatch) {
      const size_t end = std::min(candidates.size(), begin + kBatch);
      std::vector<Point> proposed(end - begin);
      parallel_for(static_cast<int>(end - begin), threads, [&](int k) {
        const int f = candidates[begin + static_cast<size_t>(k)];
        if (m.assign[static_cast<size_t>(f)] >= 0)
          return;
        std::vector<int> group{f};
        const auto& ft = feat[static_cast<size_t>(f)];
        const auto& v = views[ft.image];
        const uint32_t b = v.begin(ft.feature), e = v.end(ft.feature);
        if (b > e || e > v.edge_count)
          return;
        const uint32_t degree = e - b;
        const uint32_t stride = std::max<uint32_t>(1, (degree + 63) / 64);
        for (uint32_t q = b; q < e; q += stride) {
          const auto edge = v.edge(q);
          const int o = find(edge.other_image, edge.other_feature);
          if (o < 0 || m.assign[static_cast<size_t>(o)] >= 0 ||
              !reliable[feat[static_cast<size_t>(o)].image])
            continue;
          if (strict) {
            const int ia = static_cast<int>(ft.image);
            const int ib = static_cast<int>(feat[static_cast<size_t>(o)].image);
            if (deferred(ia, ib) || epipolar(f, o, pair_geometry(ia, ib)) > match_threshold)
              continue;
            if (!downgraded_pairs.empty() && downgraded_pairs.count(pair_key(ia, ib)))
              continue;
          }
          group.push_back(o);
        }
        if (group.size() < 2)
          return;
        auto extracted = extract(std::move(group), threshold, nullptr, 2, 1);
        if (!extracted.empty()) {
          auto& p = extracted.front();
          if (std::find(p.obs.begin(), p.obs.end(), f) != p.obs.end())
            proposed[static_cast<size_t>(k)] = std::move(p);
        }
      });
      for (auto& p : proposed) {
        if (p.obs.size() < 2)
          continue;
        std::vector<int> free;
        for (int f : p.obs)
          if (m.assign[static_cast<size_t>(f)] < 0)
            free.push_back(f);
        if (free.size() < 2 || !angle_ok(free, p.x, free.size() == 2 ? 2.0 : 1.5))
          continue;
        from_direct += static_cast<int>(free.size());
        add_point(m, p.x, free);
      }
    }

    // 5. Merge tracks from different sources connected by direct matches.
    const int merged = merge_tracks(threshold);

    // 6. Attach images whose poses remain unresolved.
    int attached_unresolved = 0;
    for (int i = 0; i < n; ++i)
      if (m.reg[static_cast<size_t>(i)] && unresolved[static_cast<size_t>(i)])
        attached_unresolved += attach_image(i, threshold, reliable);

    compact(m);

    int recovered = 0;
    int changed = 0;
    for (size_t f = 0; f < feat.size(); ++f) {
      if (previous_assign[f] < 0 && m.assign[f] >= 0)
        ++recovered;
      if ((previous_assign[f] < 0) != (m.assign[f] < 0))
        ++changed;
    }
    for (const auto& p : previous_points) {
      if (!p.alive || p.obs.empty())
        continue;
      int representative = -1;
      for (int f : p.obs)
        if (m.assign[static_cast<size_t>(f)] >= 0) {
          representative = m.assign[static_cast<size_t>(f)];
          break;
        }
      if (representative < 0)
        continue;
      for (int f : p.obs) {
        const int q = m.assign[static_cast<size_t>(f)];
        if (q >= 0 && q != representative)
          ++changed;
      }
    }
    last_change_ratio =
        static_cast<double>(changed) / std::max(1, std::max(before_obs, m.observation_count()));
    report["track_rebuild"].push_back({{"stage", stage},
                                       {"rebuilt", true},
                                       {"threshold_px", threshold},
                                       {"retained_observations", retained},
                                       {"initial_track_observations", from_initial},
                                       {"completed_observations", completed},
                                       {"direct_match_observations", from_direct},
                                       {"merged_tracks", merged},
                                       {"unresolved_image_observations", attached_unresolved},
                                       {"recovered_observations", recovered},
                                       {"points", m.point_count()},
                                       {"observations", m.observation_count()},
                                       {"change_ratio", last_change_ratio},
                                       {"seconds", seconds(start)}});
    LOG(INFO) << "[final_refinement] rebuilt tracks " << stage << " points=" << m.point_count()
              << " observations=" << m.observation_count() << " seconds=" << seconds(start);
  }

  // ── Orchestration ────────────────────────────────────────────────────────

  struct State {
    Model model;
    std::vector<int> attempts;
    std::vector<char> corrected, unresolved, fallback;
    std::unordered_set<uint64_t> downgraded;
    bool strict = false;
    double match = 16, previous = 16;
  };

  State snapshot() const {
    return {m,          attempts,        corrected,
            unresolved, fallback_images, downgraded_pairs,
            strict,     match_threshold, fallback_threshold};
  }

  void restore(State&& s) {
    bool cameras_changed = false;
    for (size_t c = 0; c < m.cameras.size(); ++c)
      cameras_changed |= !same_camera(m.cameras[c], s.model.cameras[c]);
    m = std::move(s.model);
    attempts = std::move(s.attempts);
    corrected = std::move(s.corrected);
    unresolved = std::move(s.unresolved);
    fallback_images = std::move(s.fallback);
    downgraded_pairs = std::move(s.downgraded);
    strict = s.strict;
    match_threshold = s.match;
    fallback_threshold = s.previous;
    if (cameras_changed)
      update_bearings();
    update_world();
  }

  std::vector<char> marked_images(const std::vector<FisheyeConfidence>& d) const {
    std::vector<char> out(static_cast<size_t>(n), 0);
    for (int i = 0; i < n; ++i)
      out[static_cast<size_t>(i)] = d[static_cast<size_t>(i)].marked ? 1 : 0;
    return out;
  }

  json confidence_json(const std::vector<FisheyeConfidence>& d, bool details) const {
    int pnp = 0, weak = 0, coincident = 0, legacy = 0, marked = 0;
    json images = json::array();
    json anomalies = json::array();
    for (int i = 0; i < n; ++i) {
      if (!m.reg[static_cast<size_t>(i)])
        continue;
      const auto& c = d[static_cast<size_t>(i)];
      pnp += c.pnp_inconsistent;
      weak += c.weak;
      coincident += c.coincident;
      legacy += c.coincident || c.median_reprojection > 1.5 || c.observations == 0 || c.weak;
      marked += c.marked;
      if (!c.pnp_inconsistent && c.median_reprojection > 1.5)
        anomalies.push_back(i);
      if (details || c.marked)
        images.push_back({{"image", i},
                          {"candidates", c.candidates},
                          {"current_inliers_2px", c.current_inliers2},
                          {"new_inliers_2px", c.new_inliers2},
                          {"current_inliers_4px", c.current_inliers4},
                          {"new_inliers_4px", c.new_inliers4},
                          {"cells", c.cells},
                          {"observations", c.observations},
                          {"gain", c.gain},
                          {"median_reprojection_px", c.median_reprojection},
                          {"solved", c.solved},
                          {"coincident", c.coincident},
                          {"pnp_inconsistent", c.pnp_inconsistent},
                          {"weak", c.weak},
                          {"marked", c.marked}});
    }
    return {{"criterion", opt.criterion},
            {"marked", marked},
            {"pnp_inconsistent", pnp},
            {"weak", weak},
            {"coincident_centers", coincident},
            {"coincident_or_reprojection_control", legacy},
            {"possible_map_anomalies", anomalies},
            {"images", images}};
  }

  json summary() const {
    double sum2 = 0;
    int count = 0;
    std::vector<double> residuals;
    residuals.reserve(feat.size() / 4);
    for (size_t f = 0; f < feat.size(); ++f) {
      const int p = m.assign[f];
      if (p < 0)
        continue;
      const double e = error(static_cast<int>(f), m.points[static_cast<size_t>(p)].x);
      if (std::isfinite(e)) {
        sum2 += e * e;
        ++count;
        if (f % 4 == 0)
          residuals.push_back(e);
      }
    }
    const auto c = connectivity(m);
    const auto coincident = coincident_cameras();
    return {{"registered", std::count(m.reg.begin(), m.reg.end(), static_cast<char>(1))},
            {"points", m.point_count()},
            {"observations", m.observation_count()},
            {"reprojection_rmse_px", count ? std::sqrt(sum2 / count) : 0.0},
            {"reprojection_median_px", median(std::move(residuals))},
            {"components", c.first},
            {"isolated_images", c.second},
            {"coincident_centers",
             std::count(coincident.begin(), coincident.end(), static_cast<char>(1))}};
  }

  void record_stage(const std::string& name, Clock::time_point start) {
    json j = summary();
    j["stage"] = name;
    j["seconds"] = seconds(start);
    report["stages"].push_back(j);
    LOG(INFO) << "[final_refinement] stage=" << name << " seconds=" << seconds(start)
              << " registered=" << j["registered"] << " points=" << j["points"]
              << " observations=" << j["observations"];
  }

  json history_json() const {
    json out = json::array();
    const auto counts = image_counts(m);
    for (int i = 0; i < n; ++i) {
      if (!m.reg[static_cast<size_t>(i)])
        continue;
      json h;
      h["image"] = i;
      std::bitset<64> cells;
      std::vector<double> residuals;
      std::unordered_set<uint32_t> active;
      for (int f = image_begin[static_cast<size_t>(i)]; f < image_begin[static_cast<size_t>(i) + 1];
           ++f) {
        const int p = m.assign[static_cast<size_t>(f)];
        if (p < 0)
          continue;
        const auto& ft = feat[static_cast<size_t>(f)];
        cells.set(static_cast<size_t>(grid_cell(K(i), ft.u, ft.v)));
        const double e = error(f, m.points[static_cast<size_t>(p)].x);
        residuals.push_back(std::isfinite(e) ? e : 1e6);
        active.insert(ft.feature);
      }
      h["final_observations"] = counts[static_cast<size_t>(i)];
      h["final_points"] = counts[static_cast<size_t>(i)];
      h["final_cells"] = cells.count();
      h["final_median_reprojection_px"] = median(std::move(residuals));
      if (ctx.history && ctx.history->images.size() == static_cast<size_t>(n)) {
        const auto& x = ctx.history->images[static_cast<size_t>(i)];
        auto ba = [](const FisheyeBAHistory& b) {
          return json{{"before", b.before},
                      {"after", b.after},
                      {"sampled", b.sampled},
                      {"finished", b.finished}};
        };
        int retained = 0;
        for (uint32_t f : x.inlier_features)
          retained += active.count(f) ? 1 : 0;
        h["initial_pair"] = x.initial_pair;
        h["pnp_correspondences"] = x.pnp_correspondences;
        h["pnp_inliers"] = x.pnp_inliers;
        h["pnp_ratio"] = x.pnp_ratio;
        h["pnp_rmse_px"] = x.pnp_rmse;
        h["committed"] = x.committed;
        h["committed_points"] = x.committed_points;
        h["committed_cells"] = x.committed_cells;
        h["first_local_ba"] = ba(x.local);
        h["first_global_ba"] = ba(x.global);
        h["max_observations"] = x.max_observations;
        h["consecutive_weak"] = x.consecutive_weak;
        h["retained_pnp_inliers"] = retained;
      }
      out.push_back(std::move(h));
    }
    return out;
  }

  void guarded_filter(double threshold, const std::string& stage) {
    std::vector<int> total(static_cast<size_t>(n), 0), bad(static_cast<size_t>(n), 0);
    parallel_for(n, threads, [&](int i) {
      for (int f = image_begin[static_cast<size_t>(i)]; f < image_begin[static_cast<size_t>(i) + 1];
           ++f) {
        const int p = m.assign[static_cast<size_t>(f)];
        if (p < 0)
          continue;
        ++total[static_cast<size_t>(i)];
        if (error(f, m.points[static_cast<size_t>(p)].x) > threshold)
          ++bad[static_cast<size_t>(i)];
      }
    });
    std::vector<char> suspicious(static_cast<size_t>(n), 0);
    bool any = false;
    if (opt.reregistration == "on") {
      for (int i = 0; i < n; ++i)
        if (total[static_cast<size_t>(i)] >= 30 &&
            bad[static_cast<size_t>(i)] > 0.3 * total[static_cast<size_t>(i)] &&
            attempts[static_cast<size_t>(i)] < 2) {
          suspicious[static_cast<size_t>(i)] = 1;
          any = true;
        }
    }
    if (any) {
      const auto d = detect(&suspicious);
      std::vector<char> marked(static_cast<size_t>(n), 0);
      bool retry = false;
      for (int i = 0; i < n; ++i)
        if (suspicious[static_cast<size_t>(i)] && d[static_cast<size_t>(i)].marked) {
          marked[static_cast<size_t>(i)] = 1;
          retry = true;
        }
      if (retry)
        reregister(marked, stage + "_before_filter", false);
    }
    const int removed = filter_model(threshold);
    report["filtering"].push_back(
        {{"stage", stage}, {"threshold_px", threshold}, {"removed_observations", removed}});
  }

  int register_remaining(double threshold) {
    int registered = 0;
    const int initial_registered =
        static_cast<int>(std::count(m.reg.begin(), m.reg.end(), static_cast<char>(1)));
    for (int i = 0; i < n; ++i) {
      if (ctx.max_registered_images > 0 &&
          initial_registered + registered >= ctx.max_registered_images)
        break;
      if (m.reg[static_cast<size_t>(i)])
        continue;
      const bool saved = strict;
      strict = false;
      const auto support = support_counts(m.reg);
      const auto c = correspondences(i, m.reg, support);
      M3 R;
      V3 C;
      bool ok = solve(i, c, &R, &C);
      if (ok) {
        const auto s = score(i, c, R, C);
        ok = s.n4 >= 30 && s.cells >= 8;
      }
      if (ok) {
        m.R[static_cast<size_t>(i)] = R;
        m.C[static_cast<size_t>(i)] = C;
        m.reg[static_cast<size_t>(i)] = 1;
        update_world();
        attach_image(i, threshold, m.reg);
        ++registered;
      }
      strict = saved;
    }
    return registered;
  }

  void high_precision() {
    struct Round {
      double match, track, huber;
    };
    std::vector<Round> rounds;
    if (opt.schedule == "4px")
      rounds = {{4, 4, 4}, {4, 4, 4}, {4, 4, 2}};
    else if (opt.schedule == "2px")
      rounds = {{8, 4, 4}, {4, 4, 2}, {2, 3, 1}};
    else
      rounds = {{8, 4, 4}, {4, 4, 4}, {4, 4, 2}};

    double previous = 16.0;
    bool global_done = false;
    double previous_huber = kInf;
    for (size_t r = 0; r < rounds.size(); ++r) {
      const auto start = Clock::now();
      const std::string stage = "high_precision_" + std::to_string(r + 1);
      State before = snapshot();
      reverify(rounds[r].match, previous, r == 0);
      rebuild(rounds[r].track, stage);

      bool ok = true;
      const bool last = r + 1 == rounds.size();
      std::vector<char> variable(static_cast<size_t>(n), 0);
      int variables = 0;
      for (int i = 0; i < n; ++i)
        if (m.reg[static_cast<size_t>(i)] && corrected[static_cast<size_t>(i)]) {
          variable[static_cast<size_t>(i)] = 1;
          ++variables;
        }
      if (r == 0 && variables > 0 && variables < n - 1) {
        ok = bundle(stage + "_fixed_reliable", &variable, rounds[r].huber, rounds[r].track);
      } else {
        ok = bundle(stage + "_global", nullptr, rounds[r].huber, rounds[r].track,
                    last && ctx.optimize_intrinsics);
        if (ok)
          restore_gauge(before.model);
      }
      if (ok)
        guarded_filter(rounds[r].track, stage);

      std::string reason;
      if (!ok) {
        reason = "bundle adjustment failed";
        save_rejected(before.model, stage, reason);
      }
      if (ok)
        ok = accept(before.model, &reason, stage);

      // Detect again after an accepted global optimization. At most one additional
      // registration is allowed per image.
      if (ok && !(r == 0 && variables > 0 && variables < n - 1) && opt.reregistration == "on") {
        const auto d = detect();
        report["detection_" + stage] = confidence_json(d, false);
        auto marked = marked_images(d);
        bool retry = false;
        for (int i = 0; i < n; ++i) {
          if (attempts[static_cast<size_t>(i)] >= 2)
            marked[static_cast<size_t>(i)] = 0;
          retry |= marked[static_cast<size_t>(i)] != 0;
        }
        if (retry) {
          State detected = snapshot();
          const int changed = reregister(marked, stage + "_reregistration", false);
          std::string why;
          if (changed > 0 && !accept(detected.model, &why, stage + "_reregistration")) {
            const auto used = attempts;
            restore(std::move(detected));
            attempts = used;
          }
        }
      }

      report["high_precision_rounds"].push_back({{"round", r + 1},
                                                 {"match_threshold_px", rounds[r].match},
                                                 {"track_threshold_px", rounds[r].track},
                                                 {"huber_px", rounds[r].huber},
                                                 {"accepted", ok},
                                                 {"reason", reason}});
      if (!ok) {
        LOG(WARNING) << "[final_refinement] rolling back " << stage << ": " << reason;
        restore(std::move(before));
        record_stage(stage + "_rolled_back", start);
        break;
      }
      if (!(r == 0 && variables > 0 && variables < n - 1))
        global_done = true;
      record_stage(stage, start);
      const bool same_thresholds = previous <= rounds[r].match && previous_huber <= rounds[r].huber;
      previous = rounds[r].match;
      previous_huber = rounds[r].huber;
      if (global_done && r >= 1 && last_change_ratio < 0.01 && same_thresholds && !last &&
          !(ctx.optimize_intrinsics)) {
        // The final round still tightens the loss unless the current round already used it.
        if (rounds.back().huber >= rounds[r].huber && rounds.back().match >= rounds[r].match &&
            rounds.back().track >= rounds[r].track) {
          report["early_stop"] = static_cast<int>(r + 1);
          break;
        }
      }
    }
  }

  TrackStore export_store() const {
    TrackStore out;
    out.set_num_images(n);
    out.reserve_tracks(m.points.size() + initial_groups.size());
    out.reserve_observations(feat.size());
    auto add = [&](int tid, int f) {
      const auto& ft = feat[static_cast<size_t>(f)];
      return out.add_observation(tid, ft.image, ft.feature, ft.u, ft.v, ft.scale);
    };
    for (const auto& p : m.points) {
      if (!p.alive || p.obs.size() < 2)
        continue;
      const int tid = out.create_triangulated_track(
          static_cast<float>(p.x.x()), static_cast<float>(p.x.y()), static_cast<float>(p.x.z()));
      for (int f : p.obs)
        add(tid, f);
    }
    // Keep unused measurements as deleted observations so that a later refinement can
    // still recover them. They do not contribute to the triangulated reconstruction.
    std::vector<char> stored(feat.size(), 0);
    for (size_t f = 0; f < feat.size(); ++f)
      stored[f] = m.assign[f] >= 0 ? 1 : 0;
    auto preserve = [&](const std::vector<int>& group) {
      int tid = -1;
      for (int f : group) {
        if (stored[static_cast<size_t>(f)])
          continue;
        if (tid < 0)
          tid = out.add_track(0, 0, 0);
        const int o = add(tid, f);
        if (m.reg[feat[static_cast<size_t>(f)].image])
          out.mark_observation_deleted(o);
        stored[static_cast<size_t>(f)] = 1;
      }
    };
    for (const auto& g : initial_groups)
      preserve(g);
    for (size_t f = 0; f < feat.size(); ++f)
      if (!stored[f])
        preserve({static_cast<int>(f)});
    out.set_twoview_neighbors(ctx.store->twoview_neighbors());
    return out;
  }

  bool write_report() {
    if (opt.output_dir.empty())
      return true;
    std::error_code ec;
    std::filesystem::create_directories(opt.output_dir, ec);
    const auto path = std::filesystem::path(opt.output_dir) / "report.json";
    std::ofstream out(path);
    out << report.dump(2) << "\n";
    if (!out) {
      LOG(ERROR) << "[final_refinement] cannot write " << path;
      return false;
    }
    return true;
  }

  bool run() {
    const auto start = Clock::now();
    if (!init())
      return false;
    report["options"] = fisheye_refinement_options_json(opt);
    report["history"] = history_json();
    record_stage("incremental", start);

    if (opt.ba_only) {
      const auto t = Clock::now();
      State before = snapshot();
      bool ok = bundle("control_global", nullptr, 4.0, 4.0);
      std::string reason;
      if (ok) {
        restore_gauge(before.model);
        filter_model(4.0);
        ok = accept(before.model, &reason, "control_global");
      } else {
        reason = "bundle adjustment failed";
        save_rejected(before.model, "control_global", reason);
      }
      if (!ok)
        restore(std::move(before));
      report["control_ba"] = {{"accepted", ok}, {"reason", reason}};
      record_stage("control_global", t);
    } else {
      if (opt.reregistration != "off" || opt.high_precision == "on") {
        const auto t = Clock::now();
        auto d = detect();
        report["detection_initial"] = confidence_json(d, opt.reregistration == "record");
        record_stage("detection", t);

        if (opt.reregistration == "on") {
          const auto tr = Clock::now();
          State before = snapshot();
          int changed = reregister(marked_images(d), "final_reregistration", true);
          std::string reason;
          bool ok = accept(before.model, &reason, "final_reregistration");
          if (!ok) {
            LOG(WARNING) << "[final_refinement] rolling back re-registration: " << reason;
            restore(std::move(before));
            changed = 0;
          }
          report["reregistration_acceptance"] = {{"accepted", ok}, {"reason", reason}};
          if (changed > 0) {
            d = detect();
            report["detection_after_reregistration"] = confidence_json(d, false);
            auto marked = marked_images(d);
            State second = snapshot();
            if (reregister(marked, "final_reregistration_second", true) > 0) {
              if (!accept(second.model, &reason, "final_reregistration_second")) {
                restore(std::move(second));
                report["second_reregistration_rollback"] = reason;
              }
            }
          }
          record_stage("reregistration", tr);
        }
      }
      if (opt.high_precision == "on") {
        high_precision();
        const auto t = Clock::now();
        report["newly_registered"] = register_remaining(4.0);
        record_stage("register_remaining", t);
      }
    }

    const bool modify = opt.ba_only || opt.reregistration == "on" || opt.high_precision == "on";
    if (modify) {
      compact(m);
      update_world();
      TrackStore out = export_store();
      std::string why;
      if (!validate_fisheye_final_tracks(out, &why)) {
        LOG(ERROR) << "[final_refinement] invalid output tracks: " << why;
        report["export_error"] = why;
        write_report();
        return false;
      }
      *ctx.store = std::move(out);
      *ctx.R = m.R;
      *ctx.C = m.C;
      for (int i = 0; i < n; ++i)
        (*ctx.registered)[static_cast<size_t>(i)] = m.reg[static_cast<size_t>(i)] != 0;
      *ctx.cameras = m.cameras;
    }
    if (opt.high_precision == "on") {
      const auto t = Clock::now();
      write_verified_matches();
      record_stage("write_verified_matches", t);
    }
    report["final"] = summary();
    report["total_seconds"] = seconds(start);
    return write_report();
  }
};

} // namespace

bool check_fisheye_final_refinement(const std::vector<camera::Intrinsics>& cameras, bool prebuilt,
                                    std::string* error, bool allow_pinhole) {
  auto fail = [&](const char* s) {
    if (error)
      *error = s;
    return false;
  };
  if (!prebuilt)
    return fail("Final fisheye refinement requires --track-mode prebuilt");
  if (cameras.empty())
    return fail("Final fisheye refinement requires fisheye cameras");
  for (const auto& c : cameras) {
    if (allow_pinhole) {
      if (c.model != camera::CameraModelType::kBrownConrady || !c.is_valid())
        return fail(
            "--pinhole-direct-match requires a project with only valid pinhole/Brown cameras");
      continue;
    }
    if (!c.is_fisheye() || c.is_equirectangular())
      return fail("Final fisheye refinement requires a project with only fisheye cameras");
  }
  return check_default_sfm_camera_contract(cameras, nullptr, nullptr, error);
}

bool check_final_postprocessing(const std::vector<camera::Intrinsics>& cameras, bool prebuilt,
                                std::string* error) {
  auto fail = [&](const std::string& s) {
    if (error)
      *error = s;
    return false;
  };
  for (const auto& c : cameras)
    if (c.is_equirectangular())
      return fail("Final re-registration and high-precision refinement do not support "
                  "equirectangular panoramas");
  if (!prebuilt)
    return fail("Final fisheye refinement requires --track-mode prebuilt");
  if (cameras.empty())
    return fail("Final refinement requires pinhole/Brown or fisheye cameras");
  bool brown = false, fish = false;
  for (const auto& c : cameras) {
    brown |= c.model == camera::CameraModelType::kBrownConrady;
    fish |= c.is_fisheye() && !c.is_equirectangular();
  }
  if (!brown)
    return check_fisheye_final_refinement(cameras, prebuilt, error);
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& c = cameras[i];
    if (!c.is_valid())
      return fail("Final refinement requires valid camera intrinsics; camera " + std::to_string(i) +
                  " is invalid");
    if (fish && c.is_fisheye()) {
      std::string why;
      if (!fisheye_user_intrinsics_ready(c, &why))
        return fail("Final refinement: fisheye camera " + std::to_string(i) +
                    " is missing usable user initials: " + why);
    }
  }
  return check_default_sfm_camera_contract(cameras, nullptr, nullptr, error);
}

namespace {

json ba_history_json(const FisheyeBAHistory& h) {
  return json::array({h.before, h.after, h.sampled, h.finished});
}

FisheyeBAHistory ba_history_from_json(const json& j) {
  FisheyeBAHistory h;
  if (j.is_array() && j.size() == 4) {
    h.before = j[0];
    h.after = j[1];
    h.sampled = j[2];
    h.finished = j[3];
  }
  return h;
}

bool read_json(const std::filesystem::path& path, json* out) {
  std::ifstream in(path);
  if (!in)
    return false;
  *out = json::parse(in);
  return true;
}

} // namespace

bool save_fisheye_refinement_checkpoint(const std::string& path, FisheyeRefinementContext& ctx) {
  namespace fs = std::filesystem;
  try {
    fs::create_directories(path);
    const fs::path dir(path);
    std::vector<uint32_t> indices(static_cast<size_t>(ctx.store->num_images()));
    std::iota(indices.begin(), indices.end(), 0u);
    TrackSaveOptions save;
    save.is_sfm_result = true;
    save.num_registered_images =
        static_cast<int>(std::count(ctx.registered->begin(), ctx.registered->end(), true));
    if (!save_track_store_to_idc(*ctx.store, indices, (dir / "tracks.isat_tracks").string(),
                                 nullptr, &save))
      return false;
    json j;
    j["format"] = "isat_fisheye_final_refinement_checkpoint_v1";
    j["initial_pair"] = {ctx.initial0, ctx.initial1};
    j["image_to_camera"] = *ctx.image_to_camera;
    j["poses"] = json::array();
    for (size_t i = 0; i < ctx.R->size(); ++i) {
      json r = json::array();
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          r.push_back((*ctx.R)[i](a, b));
      const auto& c = (*ctx.C)[i];
      j["poses"].push_back({{"R", r},
                            {"C", {c.x(), c.y(), c.z()}},
                            {"registered", static_cast<bool>((*ctx.registered)[i])}});
    }
    j["cameras"] = json::array();
    for (const auto& c : *ctx.cameras)
      j["cameras"].push_back(camera_json(c));
    if (ctx.history) {
      j["history"] = json::array();
      for (const auto& h : ctx.history->images) {
        j["history"].push_back({{"initial_pair", h.initial_pair},
                                {"pnp_correspondences", h.pnp_correspondences},
                                {"pnp_inliers", h.pnp_inliers},
                                {"pnp_ratio", h.pnp_ratio},
                                {"pnp_rmse", h.pnp_rmse},
                                {"committed", h.committed},
                                {"committed_points", h.committed_points},
                                {"committed_cells", h.committed_cells},
                                {"max_observations", h.max_observations},
                                {"consecutive_weak", h.consecutive_weak},
                                {"local", ba_history_json(h.local)},
                                {"global", ba_history_json(h.global)},
                                {"inlier_features", h.inlier_features}});
      }
    }
    if (ctx.initial_tracks) {
      std::ofstream out(dir / "initial_tracks.bin", std::ios::binary);
      const uint64_t count = ctx.initial_tracks->entries.size();
      out.write(reinterpret_cast<const char*>(&count), sizeof(count));
      for (const auto& e : ctx.initial_tracks->entries) {
        out.write(reinterpret_cast<const char*>(&e.image), sizeof(e.image));
        out.write(reinterpret_cast<const char*>(&e.feature), sizeof(e.feature));
        out.write(reinterpret_cast<const char*>(&e.u), sizeof(e.u));
        out.write(reinterpret_cast<const char*>(&e.v), sizeof(e.v));
        out.write(reinterpret_cast<const char*>(&e.scale), sizeof(e.scale));
        out.write(reinterpret_cast<const char*>(&e.track), sizeof(e.track));
      }
      if (!out)
        return false;
    }
    std::ofstream out(dir / "checkpoint.json");
    out << j.dump() << "\n";
    return static_cast<bool>(out);
  } catch (const std::exception& e) {
    LOG(ERROR) << "[final_refinement] cannot save checkpoint " << path << ": " << e.what();
    return false;
  }
}

bool load_fisheye_refinement_checkpoint(const std::string& path, FisheyeRefinementContext& ctx) {
  namespace fs = std::filesystem;
  try {
    const fs::path dir(path);
    const bool checkpoint = fs::exists(dir / "checkpoint.json");
    json j;
    if (!read_json(dir / (checkpoint ? "checkpoint.json" : "poses.json"), &j)) {
      LOG(ERROR) << "[final_refinement] no checkpoint or poses.json in " << path;
      return false;
    }
    if (checkpoint && j.value("format", "") != "isat_fisheye_final_refinement_checkpoint_v1")
      return false;
    const size_t n = static_cast<size_t>(ctx.store->num_images());
    // Previous output directories store only registered images.
    if (!j.contains("poses") || (checkpoint ? j["poses"].size() != n : j["poses"].size() > n)) {
      LOG(ERROR) << "[final_refinement] checkpoint image count differs from input";
      return false;
    }
    const auto mapping_key = checkpoint ? "image_to_camera" : "image_to_camera_index";
    if (j.contains(mapping_key) && j[mapping_key].get<std::vector<int>>() != *ctx.image_to_camera) {
      LOG(ERROR) << "[final_refinement] checkpoint camera mapping differs from input";
      return false;
    }
    TrackStore store;
    if (!load_track_store_from_idc((dir / "tracks.isat_tracks").string(), &store) ||
        store.num_images() != static_cast<int>(n)) {
      LOG(ERROR) << "[final_refinement] cannot load checkpoint tracks from " << path;
      return false;
    }
    std::vector<M3> R(n, M3::Identity());
    std::vector<V3> C(n, V3::Zero());
    std::vector<bool> registered(n, false);
    for (size_t k = 0; k < j["poses"].size(); ++k) {
      const auto& p = j["poses"][k];
      const size_t i = checkpoint ? k : p.at("image_index").get<size_t>();
      if (i >= n)
        return false;
      if (!checkpoint && p.is_null())
        continue;
      if (!p.contains("R") || !p.contains("C"))
        continue;
      if (p["R"].size() != 9 || p["C"].size() != 3)
        return false;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          R[i](a, b) = p["R"][static_cast<size_t>(a * 3 + b)].get<double>();
      C[i] = V3(p["C"][0].get<double>(), p["C"][1].get<double>(), p["C"][2].get<double>());
      registered[i] = p.value("registered", true);
    }
    std::vector<camera::Intrinsics> cameras = *ctx.cameras;
    if (checkpoint) {
      if (j.at("cameras").size() != cameras.size())
        return false;
      for (size_t c = 0; c < cameras.size(); ++c)
        cameras[c] = camera_from_json(j["cameras"][c]);
      ctx.initial0 = j.at("initial_pair")[0];
      ctx.initial1 = j.at("initial_pair")[1];
    } else {
      // Legacy output: retain the user's camera metadata and use the saved calibration.
      if (j.at("cameras").size() != cameras.size())
        return false;
      for (size_t c = 0; c < cameras.size(); ++c) {
        json merged = camera_json(cameras[c]);
        for (auto it = j["cameras"][c].begin(); it != j["cameras"][c].end(); ++it)
          if (merged.contains(it.key()))
            merged[it.key()] = it.value();
        cameras[c] = camera_from_json(merged);
      }
      json config;
      if (fs::exists(dir / "run_config.json") && read_json(dir / "run_config.json", &config) &&
          config.contains("initial_pair") && config["initial_pair"].size() == 2) {
        ctx.initial0 = config["initial_pair"][0];
        ctx.initial1 = config["initial_pair"][1];
      }
    }
    if (checkpoint && ctx.history && j.contains("history")) {
      if (j["history"].size() != n)
        return false;
      ctx.history->init(static_cast<int>(n));
      for (size_t i = 0; i < n; ++i) {
        const auto& x = j["history"][i];
        auto& h = ctx.history->images[i];
        h.initial_pair = x.value("initial_pair", false);
        h.pnp_correspondences = x.value("pnp_correspondences", 0);
        h.pnp_inliers = x.value("pnp_inliers", 0);
        h.pnp_ratio = x.value("pnp_ratio", 0.0);
        h.pnp_rmse = x.value("pnp_rmse", 0.0);
        h.committed = x.value("committed", 0);
        h.committed_points = x.value("committed_points", 0);
        h.committed_cells = x.value("committed_cells", 0);
        h.max_observations = x.value("max_observations", 0);
        h.consecutive_weak = x.value("consecutive_weak", 0);
        h.local = ba_history_from_json(x.at("local"));
        h.global = ba_history_from_json(x.at("global"));
        h.inlier_features = x.at("inlier_features").get<std::vector<uint32_t>>();
      }
    }
    if (checkpoint && ctx.initial_tracks && fs::exists(dir / "initial_tracks.bin")) {
      std::ifstream in(dir / "initial_tracks.bin", std::ios::binary);
      uint64_t count = 0;
      in.read(reinterpret_cast<char*>(&count), sizeof(count));
      constexpr uint64_t kRecord = 24;
      if (!in || count > fs::file_size(dir / "initial_tracks.bin") / kRecord)
        return false;
      std::vector<FisheyeInitialTracks::Entry> entries(static_cast<size_t>(count));
      for (auto& e : entries) {
        in.read(reinterpret_cast<char*>(&e.image), sizeof(e.image));
        in.read(reinterpret_cast<char*>(&e.feature), sizeof(e.feature));
        in.read(reinterpret_cast<char*>(&e.u), sizeof(e.u));
        in.read(reinterpret_cast<char*>(&e.v), sizeof(e.v));
        in.read(reinterpret_cast<char*>(&e.scale), sizeof(e.scale));
        in.read(reinterpret_cast<char*>(&e.track), sizeof(e.track));
      }
      if (!in)
        return false;
      ctx.initial_tracks->entries.swap(entries);
    }
    *ctx.store = std::move(store);
    ctx.store->rebuild_image_n_tri();
    *ctx.R = std::move(R);
    *ctx.C = std::move(C);
    *ctx.registered = std::move(registered);
    *ctx.cameras = std::move(cameras);
    return true;
  } catch (const std::exception& e) {
    LOG(ERROR) << "[final_refinement] cannot load checkpoint " << path << ": " << e.what();
    return false;
  }
}

bool run_fisheye_final_refinement(const FisheyeFinalRefinementOptions& options,
                                  FisheyeRefinementContext& ctx) {
  if (!options.enabled())
    return true;
  Engine engine(options, ctx);
  const auto original_cameras = *ctx.cameras;
  if (!engine.run())
    return false;
  bool unchanged = original_cameras.size() == ctx.cameras->size();
  for (size_t c = 0; unchanged && c < original_cameras.size(); ++c)
    unchanged = same_camera(original_cameras[c], (*ctx.cameras)[c]);
  if (!options.output_dir.empty()) {
    engine.report["intrinsics_unchanged"] = unchanged;
    return engine.write_report();
  }
  return true;
}

bool detect_fisheye_low_confidence(const FisheyeFinalRefinementOptions& options,
                                   FisheyeRefinementContext& ctx,
                                   std::vector<FisheyeConfidence>* out) {
  Engine engine(options, ctx);
  if (!engine.init())
    return false;
  *out = engine.detect();
  return true;
}

bool validate_fisheye_final_tracks(const TrackStore& store, std::string* error) {
  auto fail = [&](const std::string& s) {
    if (error)
      *error = s;
    return false;
  };
  std::unordered_set<uint64_t> features;
  std::vector<int> reverse(store.num_observations(), -1);
  for (int im = 0; im < store.num_images(); ++im)
    for (int o : store.image_all_obs_ids_view(im)) {
      if (o < 0 || static_cast<size_t>(o) >= reverse.size())
        return fail("invalid reverse index");
      reverse[static_cast<size_t>(o)] = im;
    }
  for (size_t t = 0; t < store.num_tracks(); ++t) {
    const int tid = static_cast<int>(t);
    if (!store.is_track_valid(tid) || !store.track_has_triangulated_xyz(tid))
      continue;
    float x, y, z;
    store.get_track_xyz(tid, &x, &y, &z);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      return fail("non-finite track " + std::to_string(tid));
    std::unordered_set<uint32_t> images;
    for (int o : store.track_all_obs_ids_view(tid)) {
      if (!store.is_obs_valid(o))
        continue;
      const uint32_t im = store.obs_image_index(o);
      if (store.obs_track_id(o) != tid)
        return fail("observation track mismatch");
      if (!images.insert(im).second)
        return fail("multiple observations of one image in track " + std::to_string(tid));
      const uint64_t key = (static_cast<uint64_t>(im) << 32) | store.obs_feature_id(o);
      if (!features.insert(key).second)
        return fail("duplicate feature in image " + std::to_string(im));
      if (im >= static_cast<uint32_t>(store.num_images()))
        return fail("invalid image index");
      if (reverse[static_cast<size_t>(o)] != static_cast<int>(im))
        return fail("missing reverse index");
    }
  }
  return true;
}

const std::vector<FisheyeRefinementCliOption>& fisheye_refinement_cli_options() {
  static const std::vector<FisheyeRefinementCliOption> options = {
      {"final-reregistration", "off", "Final fisheye re-registration: off, record or on."},
      {"high-precision-refinement", "off", "Final fisheye high-precision refinement: off or on."},
      {"reregistration-criterion", "pnp",
       "Low-confidence criterion: pnp (default), coincident or count (controls)."},
      {"reregistration-gain", "0.15", "Minimum PnP inlier gain for low-confidence images."},
      {"refinement-reverify", "on", "Re-verify matches during high-precision refinement: on|off."},
      {"refinement-rebuild-tracks", "on",
       "Rebuild tracks during high-precision refinement: on|off."},
      {"refinement-supplement-ba", "on", "Supplement BA observations for weak images: on|off."},
      {"refinement-schedule", "default", "High-precision thresholds: default, 4px or 2px."},
      {"refinement-max-observations", "0",
       "Maximum observations per track in final refinement BA (0: global BA setting)."},
      {"final-refinement-ba-only", "off",
       "Run only one additional global BA as a control: on|off."},
      {"final-refinement-save", "", "Save the incremental result to this checkpoint directory."},
      {"final-refinement-resume", "",
       "Run final refinement from a checkpoint or a previous output directory."},
      {"final-refinement-stop-after-save", "off",
       "Stop after saving the incremental checkpoint: on|off."}};
  return options;
}

bool set_fisheye_refinement_option(FisheyeFinalRefinementOptions* o, const std::string& name,
                                   const std::string& value, std::string* error) {
  auto fail = [&]() {
    if (error)
      *error = "invalid value for --" + name + ": " + value;
    return false;
  };
  auto choice = [&](std::string* target, std::initializer_list<const char*> allowed) {
    for (const char* a : allowed)
      if (value == a) {
        *target = value;
        return true;
      }
    return fail();
  };
  auto boolean = [&](bool* target) {
    if (value == "on" || value == "1" || value == "true") {
      *target = true;
      return true;
    }
    if (value == "off" || value == "0" || value == "false") {
      *target = false;
      return true;
    }
    return fail();
  };
  if (name == "final-reregistration")
    return choice(&o->reregistration, {"off", "record", "on"});
  if (name == "high-precision-refinement")
    return choice(&o->high_precision, {"off", "on"});
  if (name == "reregistration-criterion")
    return choice(&o->criterion, {"pnp", "coincident", "count"});
  if (name == "refinement-schedule")
    return choice(&o->schedule, {"default", "4px", "2px"});
  if (name == "refinement-reverify")
    return boolean(&o->reverify);
  if (name == "refinement-rebuild-tracks")
    return boolean(&o->rebuild_tracks);
  if (name == "refinement-supplement-ba")
    return boolean(&o->supplement_ba);
  if (name == "final-refinement-ba-only")
    return boolean(&o->ba_only);
  if (name == "final-refinement-stop-after-save")
    return boolean(&o->stop_after_checkpoint);
  if (name == "final-refinement-auto-intrinsics")
    return boolean(&o->auto_intrinsics);
  if (name == "final-refinement-save" || name == "final-refinement-resume") {
    if (value.empty())
      return fail();
    (name == "final-refinement-save" ? o->save_checkpoint : o->resume_checkpoint) = value;
    return true;
  }
  try {
    size_t used = 0;
    if (name == "reregistration-gain") {
      const double v = std::stod(value, &used);
      if (used != value.size() || !std::isfinite(v) || v <= 0 || v > 1)
        return fail();
      o->gain = v;
      return true;
    }
    if (name == "refinement-max-observations") {
      const int v = std::stoi(value, &used);
      if (used != value.size() || v < 0 || v == 1)
        return fail();
      o->max_observations = v;
      return true;
    }
  } catch (const std::exception&) {
    return fail();
  }
  return fail();
}

nlohmann::json fisheye_refinement_options_json(const FisheyeFinalRefinementOptions& o) {
  json result = {{"final_reregistration", o.reregistration},
                 {"high_precision_refinement", o.high_precision},
                 {"criterion", o.criterion},
                 {"gain", o.gain},
                 {"reverify", o.reverify},
                 {"rebuild_tracks", o.rebuild_tracks},
                 {"supplement_ba", o.supplement_ba},
                 {"schedule", o.schedule},
                 {"max_observations", o.max_observations},
                 {"ba_only", o.ba_only},
                 {"save_checkpoint", o.save_checkpoint},
                 {"resume_checkpoint", o.resume_checkpoint},
                 {"stop_after_checkpoint", o.stop_after_checkpoint}};
  if (o.auto_intrinsics)
    result["auto_intrinsics"] = true;
  return result;
}

} // namespace sfm
} // namespace insight
