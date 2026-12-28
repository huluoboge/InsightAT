#include "incremental_track_strategy.h"

#include "../camera/camera_utils.h"
#include "resection.h"
#include "two_view_reconstruction.h"
#include "view_graph.h"
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <PoseLib/robust.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <glog/logging.h>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <unordered_map>

namespace insight {
namespace sfm {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

double to_rad(double deg) { return deg * kPi / 180.0; }

double angle_between(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  return std::atan2(a.cross(b).norm(), a.dot(b));
}

struct Timer {
  explicit Timer(double* acc) : acc_(acc), start_(std::chrono::steady_clock::now()) {}
  ~Timer() {
    *acc_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
  }
  double* acc_;
  std::chrono::steady_clock::time_point start_;
};

struct Ray {
  uint32_t image = 0;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d direction = Eigen::Vector3d::Zero();
};

bool intersect(const std::vector<Ray>& rays, const std::vector<int>& ids, Eigen::Vector3d* X) {
  if (ids.size() < 2)
    return false;
  // Solve relative to the first camera for numerical stability.
  const Eigen::Vector3d origin = rays[static_cast<size_t>(ids.front())].center;
  Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
  Eigen::Vector3d b = Eigen::Vector3d::Zero();
  for (int id : ids) {
    const Ray& r = rays[static_cast<size_t>(id)];
    const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() - r.direction * r.direction.transpose();
    A += P;
    b += P * (r.center - origin);
  }
  const double det = A.determinant();
  if (!std::isfinite(det) || std::abs(det) < 1e-14)
    return false;
  *X = origin + A.inverse() * b;
  return X->allFinite();
}

bool same_camera(const camera::Intrinsics& a, const camera::Intrinsics& b) {
  return a.model == b.model && a.fx == b.fx && a.fy == b.fy && a.cx == b.cx && a.cy == b.cy &&
         a.k1 == b.k1 && a.k2 == b.k2 && a.k3 == b.k3 && a.k4 == b.k4 &&
         a.theta_max == b.theta_max && a.fov_deg == b.fov_deg;
}

uint64_t pair_key(uint32_t a, uint32_t b) {
  if (a > b)
    std::swap(a, b);
  return (static_cast<uint64_t>(a) << 32) | b;
}

poselib::Camera fisheye_poselib_camera(const camera::Intrinsics& K) {
  return poselib::Camera(poselib::CameraModelId::OPENCV_FISHEYE,
                         {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.k3, K.k4}, K.width, K.height);
}

std::vector<std::pair<int, int>> direct_pair_matches(const FeatureCatalog& catalog,
                                                     const VerifiedMatchIndex& matches, int image0,
                                                     int image1) {
  std::vector<std::pair<int, int>> out;
  if (image0 < 0 || image1 < 0 || image0 == image1 || image0 >= catalog.num_images() ||
      image1 >= catalog.num_images())
    return out;
  matches.for_each_image_edge(static_cast<uint32_t>(image0),
                              [&](uint32_t f, const VerifiedMatchEdge& e) {
                                if (e.other_image != static_cast<uint32_t>(image1))
                                  return;
                                const int a = catalog.find(static_cast<uint32_t>(image0), f);
                                const int b = catalog.find(e.other_image, e.other_feature);
                                if (a >= 0 && b >= 0)
                                  out.emplace_back(a, b);
                              });
  return out;
}

void append_update(TrackUpdate* dst, const TrackUpdate& src) {
  if (!dst)
    return;
  dst->new_tracks.insert(dst->new_tracks.end(), src.new_tracks.begin(), src.new_tracks.end());
  dst->attached_observations.insert(dst->attached_observations.end(),
                                    src.attached_observations.begin(),
                                    src.attached_observations.end());
  dst->added_observations += src.added_observations;
  dst->merged_tracks += src.merged_tracks;
  dst->released_observations += src.released_observations;
}

void finish_score(const TrackStore& store, TrackUpdate* u) {
  std::vector<int> alive;
  for (int t : u->new_tracks)
    if (store.is_track_valid(t) && store.track_has_triangulated_xyz(t))
      alive.push_back(t);
  u->new_tracks.swap(alive);
  u->score = u->added_observations + u->merged_tracks;
}

} // namespace

bool estimate_direct_initial_pose(const FeatureCatalog& catalog, const VerifiedMatchIndex& matches,
                                  const std::vector<camera::Intrinsics>& cameras,
                                  const std::vector<int>& image_to_camera, int image0, int image1,
                                  InitialPoses* pose, int* num_inliers) {
  if (!pose)
    return false;
  const auto pairs = direct_pair_matches(catalog, matches, image0, image1);
  if (pairs.size() < 8)
    return false;
  std::vector<poselib::Point2D> x0, x1;
  for (const auto& p : pairs) {
    const Observation a = catalog.observation(p.first);
    const Observation b = catalog.observation(p.second);
    x0.push_back({a.u, a.v});
    x1.push_back({b.u, b.v});
  }
  const auto& K0 = cameras[static_cast<size_t>(image_to_camera[static_cast<size_t>(image0)])];
  const auto& K1 = cameras[static_cast<size_t>(image_to_camera[static_cast<size_t>(image1)])];
  poselib::RelativePoseOptions opt;
  opt.max_error = 4.0;
  opt.ransac.max_iterations = 2000;
  opt.ransac.min_iterations = 100;
  opt.bundle.max_iterations = 250;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = 4.0;
  if (sfm_random_seed() >= 0)
    opt.ransac.seed = static_cast<unsigned long>(sfm_random_seed());
  poselib::CameraPose result;
  std::vector<char> inliers;
  const auto stats = poselib::estimate_relative_pose(
      x0, x1, fisheye_poselib_camera(K0), fisheye_poselib_camera(K1), opt, &result, &inliers);
  if (num_inliers)
    *num_inliers = static_cast<int>(stats.num_inliers);
  if (stats.num_inliers < 8 || !result.t.allFinite() || result.t.norm() <= 1e-12)
    return false;
  pose->image0 = image0;
  pose->image1 = image1;
  pose->R1 = result.R();
  pose->C1 = -pose->R1.transpose() * result.t;
  return true;
}

IncrementalTrackStrategy::IncrementalTrackStrategy(FeatureCatalog catalog,
                                                   VerifiedMatchIndex* matches,
                                                   const TrackModeOptions& options,
                                                   const IncrementalInitializationOptions& init,
                                                   double final_filter_px)
    : catalog_(std::move(catalog)), matches_(matches), mode_(options), init_(init),
      final_filter_px_(final_filter_px > 0 ? final_filter_px : 4.0) {}

bool IncrementalTrackStrategy::prepare(TrackContext& ctx) {
  if (prepared_)
    return true;
  if (!validate(ctx) || !matches_ || !matches_->is_open() ||
      matches_->num_images() != catalog_.num_images())
    return false;
  TrackStore empty;
  empty.set_num_images(catalog_.num_images());
  if (!empty.enable_unique_features())
    return false;
  *ctx.store = std::move(empty);
  const size_t n = static_cast<size_t>(catalog_.size());
  bearings_.assign(n, Eigen::Vector3d::Zero());
  bearing_images_.assign(static_cast<size_t>(catalog_.num_images()), 0);
  support_.assign(n, 0);
  image_visible_.assign(static_cast<size_t>(catalog_.num_images()), 0);
  failed_version_.assign(n, 0);
  completion_seen_.assign(n, -1);
  merge_seen_.assign(n, -1);
  bearing_cameras_ = *ctx.cameras;
  prepared_ = true;
  return true;
}

void IncrementalTrackStrategy::update_bearings(const TrackContext& ctx) {
  bool changed = bearing_cameras_.size() != ctx.cameras->size();
  for (size_t i = 0; !changed && i < bearing_cameras_.size(); ++i)
    changed = !same_camera(bearing_cameras_[i], (*ctx.cameras)[i]);
  if (changed) {
    std::fill(bearing_images_.begin(), bearing_images_.end(), 0);
    bearing_cameras_ = *ctx.cameras;
  }
  for (int im = 0; im < catalog_.num_images(); ++im) {
    if (!is_registered(ctx, static_cast<uint32_t>(im)) || bearing_images_[static_cast<size_t>(im)])
      continue;
    const auto& K = cam(ctx, static_cast<uint32_t>(im));
    for (int f = catalog_.begin(static_cast<uint32_t>(im));
         f < catalog_.end(static_cast<uint32_t>(im)); ++f) {
      const Observation o = catalog_.observation(f);
      Eigen::Vector3d b;
      if (camera::pixel_to_bearing(K, Eigen::Vector2d(o.u, o.v), &b) && b.allFinite() &&
          b.norm() > 0)
        bearings_[static_cast<size_t>(f)] = b.normalized();
      else
        bearings_[static_cast<size_t>(f)].setZero();
    }
    bearing_images_[static_cast<size_t>(im)] = 1;
  }
}

void IncrementalTrackStrategy::ensure_bearings(const TrackContext& ctx) { update_bearings(ctx); }

const camera::Intrinsics& IncrementalTrackStrategy::cam(const TrackContext& ctx,
                                                        uint32_t image) const {
  return (*ctx.cameras)[static_cast<size_t>((*ctx.image_to_camera)[image])];
}

bool IncrementalTrackStrategy::is_registered(const TrackContext& ctx, uint32_t image) const {
  return image < ctx.registered->size() && (*ctx.registered)[image];
}

int IncrementalTrackStrategy::track_of(const TrackContext& ctx, int feature) const {
  if (feature < 0 || feature >= catalog_.size())
    return -1;
  const int oid = catalog_.observation_id(feature);
  if (oid < 0 || !ctx.store->is_obs_valid(oid))
    return -1;
  const int tid = ctx.store->obs_track_id(oid);
  if (!ctx.store->is_track_valid(tid) || !ctx.store->track_has_triangulated_xyz(tid))
    return -1;
  return tid;
}

bool IncrementalTrackStrategy::free_feature(const TrackContext& ctx, int feature) const {
  if (feature < 0 || feature >= catalog_.size())
    return false;
  const int oid = catalog_.observation_id(feature);
  return oid < 0 || ctx.store->obs_track_id(oid) < 0;
}

Eigen::Vector3d IncrementalTrackStrategy::point(const TrackContext& ctx, int track) const {
  float x = 0, y = 0, z = 0;
  ctx.store->get_track_xyz(track, &x, &y, &z);
  return Eigen::Vector3d(x, y, z);
}

double IncrementalTrackStrategy::angle_error(const TrackContext& ctx, int feature,
                                             const Eigen::Vector3d& X) const {
  const uint32_t im = catalog_.image(feature);
  const Eigen::Vector3d& b = bearings_[static_cast<size_t>(feature)];
  if (b.squaredNorm() == 0)
    return kInf;
  const Eigen::Vector3d p = (*ctx.R)[im] * (X - (*ctx.C)[im]);
  const double n = p.norm();
  if (!std::isfinite(n) || n <= 1e-12)
    return kInf;
  return angle_between(b, p / n) * 180.0 / kPi;
}

double IncrementalTrackStrategy::pixel_error(const TrackContext& ctx, int feature,
                                             const Eigen::Vector3d& X) const {
  const uint32_t im = catalog_.image(feature);
  const Eigen::Vector3d p = (*ctx.R)[im] * (X - (*ctx.C)[im]);
  const Eigen::Vector3d& b = bearings_[static_cast<size_t>(feature)];
  if (bearing_images_[im] && (b.squaredNorm() == 0 || p.dot(b) <= 0))
    return kInf;
  Eigen::Vector2d pixel;
  if (!p.allFinite() || !camera::project_camera_point(cam(ctx, im), p, &pixel))
    return kInf;
  const Observation o = catalog_.observation(feature);
  return (pixel - Eigen::Vector2d(o.u, o.v)).norm();
}

bool IncrementalTrackStrategy::accepts(const TrackContext& ctx, int feature,
                                       const Eigen::Vector3d& X, const Threshold& threshold,
                                       double* score) const {
  const double e =
      threshold.pixel > 0 ? pixel_error(ctx, feature, X) : angle_error(ctx, feature, X);
  const double limit = threshold.pixel > 0 ? threshold.pixel : threshold.angle_deg;
  if (score)
    *score = e;
  return std::isfinite(e) && e <= limit;
}

void IncrementalTrackStrategy::neighbors(int feature, std::vector<int>* out) const {
  out->clear();
  const Observation o = catalog_.observation(feature);
  matches_->for_each_feature_edge(o.image_index, o.feature_id, [&](const VerifiedMatchEdge& e) {
    if (e.other_image == o.image_index)
      return;
    const int n = catalog_.find(e.other_image, e.other_feature);
    if (n >= 0)
      out->push_back(n);
  });
}

void IncrementalTrackStrategy::visibility_delta(int feature, int delta) {
  const Observation o = catalog_.observation(feature);
  matches_->for_each_feature_edge(o.image_index, o.feature_id, [&](const VerifiedMatchEdge& e) {
    if (e.other_image == o.image_index)
      return;
    const int n = catalog_.find(e.other_image, e.other_feature);
    if (n < 0)
      return;
    uint32_t& s = support_[static_cast<size_t>(n)];
    if (delta > 0) {
      if (s++ == 0)
        ++image_visible_[e.other_image];
    } else if (s > 0) {
      if (--s == 0)
        --image_visible_[e.other_image];
    }
  });
}

void IncrementalTrackStrategy::mark_modified(int track) {
  if (track >= 0)
    modified_.insert(track);
}

std::vector<int> IncrementalTrackStrategy::take_modified() {
  std::vector<int> out(modified_.begin(), modified_.end());
  modified_.clear();
  return out;
}

bool IncrementalTrackStrategy::attach(TrackContext& ctx, int track, int feature,
                                      TrackUpdate* update) {
  if (!free_feature(ctx, feature) || !is_registered(ctx, catalog_.image(feature)))
    return false;
  // The shared BA requires every observation to project into the fisheye domain.
  if (!std::isfinite(pixel_error(ctx, feature, point(ctx, track))))
    return false;
  const int oid = ctx.store->attach_feature(track, catalog_.observation(feature));
  if (oid < 0)
    return false;
  catalog_.set_observation_id(feature, oid);
  if (obs_to_catalog_.size() <= static_cast<size_t>(oid))
    obs_to_catalog_.resize(static_cast<size_t>(oid) + 1, -1);
  obs_to_catalog_[static_cast<size_t>(oid)] = feature;
  visibility_delta(feature, +1);
  released_.erase(feature);
  mark_modified(track);
  if (update) {
    update->attached_observations.push_back(oid);
    ++update->added_observations;
  }
  return true;
}

void IncrementalTrackStrategy::release_observation(TrackContext& ctx, int obs,
                                                   TrackUpdate* update) {
  if (obs < 0 || static_cast<size_t>(obs) >= obs_to_catalog_.size())
    return;
  const int f = obs_to_catalog_[static_cast<size_t>(obs)];
  const int tid = ctx.store->obs_track_id(obs);
  if (f < 0 || tid < 0)
    return;
  ctx.store->detach_observation(obs);
  visibility_delta(f, -1);
  completion_seen_[static_cast<size_t>(f)] = -1;
  merge_seen_[static_cast<size_t>(f)] = -1;
  released_.insert(f);
  failed_version_[static_cast<size_t>(f)] = 0;
  ++stats_.released_observations;
  mark_modified(tid);
  if (update)
    ++update->released_observations;
}

void IncrementalTrackStrategy::release_track(TrackContext& ctx, int track, TrackUpdate* update) {
  if (track < 0 || static_cast<size_t>(track) >= ctx.store->num_tracks())
    return;
  const std::vector<int> ids = ctx.store->track_all_obs_ids_view(track);
  for (int oid : ids)
    release_observation(ctx, oid, update);
  ctx.store->mark_track_deleted(track);
  ctx.store->set_track_retriangulation_flag(track, false);
  modified_.erase(track);
}

TrackUpdate IncrementalTrackStrategy::synchronize(TrackContext& ctx) {
  TrackUpdate u;
  if (!prepared_)
    return u;
  auto changes = ctx.store->take_feature_changes();
  std::set<int> affected;
  for (int oid : changes.deleted_observations) {
    if (oid < 0 || static_cast<size_t>(oid) >= ctx.store->num_observations())
      continue;
    const int tid = ctx.store->obs_track_id(oid);
    if (tid < 0 || ctx.store->is_obs_valid(oid))
      continue;
    affected.insert(tid);
    release_observation(ctx, oid, &u);
  }
  for (int tid : changes.cleared_tracks) {
    if (!ctx.store->is_track_valid(tid) || !ctx.store->track_has_triangulated_xyz(tid))
      release_track(ctx, tid, &u);
  }
  for (int tid : affected) {
    const auto& ids = ctx.store->track_all_obs_ids_view(tid);
    if (ids.size() < 2)
      release_track(ctx, tid, &u);
  }
  ctx.store->take_feature_changes();
  return u;
}

bool IncrementalTrackStrategy::initialize(TrackContext& ctx, const ViewGraph& graph,
                                          InitialState* state) {
  if (!state || !prepare(ctx))
    return false;
  std::fill(ctx.registered->begin(), ctx.registered->end(), false);
  std::vector<std::pair<int, int>> candidates;
  if (mode_.has_initial_poses) {
    candidates.emplace_back(mode_.initial_poses.image0, mode_.initial_poses.image1);
  } else if (mode_.fixed_initial_pair()) {
    candidates.emplace_back(mode_.initial_image0, mode_.initial_image1);
  } else {
    for (size_t i : graph.get_candidate_pair_indices_sorted({})) {
      const auto& p = graph.pair_at(i);
      candidates.emplace_back(static_cast<int>(p.image1_index), static_cast<int>(p.image2_index));
      if (static_cast<int>(candidates.size()) >= init_.max_trials)
        break;
    }
  }
  std::vector<double> medians{init_.min_median_angle_deg};
  if (!init_.median_angle_schedule.empty())
    medians = init_.median_angle_schedule;

  for (double median : medians) {
    for (const auto& candidate : candidates) {
      const int im0 = candidate.first, im1 = candidate.second;
      const auto pairs = direct_pair_matches(catalog_, *matches_, im0, im1);
      if (static_cast<int>(pairs.size()) < std::max(8, init_.min_tracks))
        continue;
      TrackStore temp;
      temp.set_num_images(catalog_.num_images());
      for (const auto& p : pairs) {
        const int tid = temp.add_track(0, 0, 0);
        for (int f : {p.first, p.second}) {
          const Observation o = catalog_.observation(f);
          temp.add_observation(tid, o.image_index, o.feature_id, o.u, o.v, o.scale);
        }
      }
      Eigen::Matrix3d R1 = Eigen::Matrix3d::Identity();
      Eigen::Vector3d C1 = Eigen::Vector3d::Zero();
      std::vector<std::pair<int, Eigen::Vector3d>> points;
      bool ok = false;
      if (state->direct_initialize) {
        ok = state->direct_initialize(temp, im0, im1, median, &R1, &C1, &points);
      } else {
        InitialPoses pose = mode_.initial_poses;
        int inliers = 0;
        ok = mode_.has_initial_poses ||
             estimate_direct_initial_pose(catalog_, *matches_, *ctx.cameras, *ctx.image_to_camera,
                                          im0, im1, &pose, &inliers);
        if (ok && !mode_.has_initial_poses && inliers < init_.min_num_inliers)
          ok = false;
        if (ok) {
          R1 = pose.R1;
          C1 = pose.C1;
          const Eigen::Vector3d t = -R1 * C1;
          if (init_.max_forward_motion > 0 &&
              std::abs(t.z()) / t.norm() >= init_.max_forward_motion)
            ok = false;
        }
        if (ok) {
          const auto& K0 = cam(ctx, static_cast<uint32_t>(im0));
          const auto& K1 = cam(ctx, static_cast<uint32_t>(im1));
          std::vector<double> angles;
          for (size_t i = 0; i < pairs.size(); ++i) {
            const Observation a = catalog_.observation(pairs[i].first);
            const Observation b = catalog_.observation(pairs[i].second);
            Eigen::Vector3d b0, b1, X;
            Eigen::Vector2d p0, p1;
            if (!camera::pixel_to_bearing(K0, Eigen::Vector2d(a.u, a.v), &b0) ||
                !camera::pixel_to_bearing(K1, Eigen::Vector2d(b.u, b.v), &b1) ||
                !triangulate_bearings(b0, b1, R1, -R1 * C1, &X))
              continue;
            const double ang = angle_between(X.normalized(), (X - C1).normalized()) * 180 / kPi;
            if (ang < init_.min_angle_deg || ang > mode_.incremental.max_tri_angle_deg)
              continue;
            if (!camera::project_camera_point(K0, X, &p0) ||
                !camera::project_camera_point(K1, R1 * (X - C1), &p1))
              continue;
            if ((p0 - Eigen::Vector2d(a.u, a.v)).norm() > 4.0 ||
                (p1 - Eigen::Vector2d(b.u, b.v)).norm() > 4.0)
              continue;
            points.emplace_back(static_cast<int>(i), X);
            angles.push_back(ang);
          }
          ok = static_cast<int>(points.size()) >= init_.min_tracks && !angles.empty();
          if (ok) {
            std::nth_element(angles.begin(), angles.begin() + angles.size() / 2, angles.end());
            ok = angles[angles.size() / 2] >= median;
          }
        }
      }
      if (!ok)
        continue;

      (*ctx.R)[static_cast<size_t>(im0)] = Eigen::Matrix3d::Identity();
      (*ctx.C)[static_cast<size_t>(im0)] = Eigen::Vector3d::Zero();
      (*ctx.R)[static_cast<size_t>(im1)] = R1;
      (*ctx.C)[static_cast<size_t>(im1)] = C1;
      (*ctx.registered)[static_cast<size_t>(im0)] = true;
      (*ctx.registered)[static_cast<size_t>(im1)] = true;
      update_bearings(ctx);
      for (const auto& p : points) {
        if (p.first < 0 || static_cast<size_t>(p.first) >= pairs.size())
          continue;
        const auto& fs = pairs[static_cast<size_t>(p.first)];
        if (!free_feature(ctx, fs.first) || !free_feature(ctx, fs.second))
          continue;
        const int tid = ctx.store->create_triangulated_track(static_cast<float>(p.second.x()),
                                                             static_cast<float>(p.second.y()),
                                                             static_cast<float>(p.second.z()));
        attach(ctx, tid, fs.first, nullptr);
        attach(ctx, tid, fs.second, nullptr);
        ++stats_.created_tracks;
      }
      if (ctx.store->num_triangulated_tracks() < init_.min_tracks) {
        for (size_t t = 0; t < ctx.store->num_tracks(); ++t)
          if (ctx.store->is_track_valid(static_cast<int>(t)))
            release_track(ctx, static_cast<int>(t), nullptr);
        ctx.store->take_feature_changes();
        (*ctx.registered)[static_cast<size_t>(im0)] = false;
        (*ctx.registered)[static_cast<size_t>(im1)] = false;
        continue;
      }
      state->image0 = static_cast<uint32_t>(im0);
      state->image1 = static_cast<uint32_t>(im1);
      LOG(INFO) << "Incremental initialization from direct matches: pair (" << im0 << ", " << im1
                << "), matches=" << pairs.size()
                << ", points=" << ctx.store->num_triangulated_tracks();
      return true;
    }
  }
  return false;
}

std::vector<ResectionCandidate>
IncrementalTrackStrategy::choose_candidates(TrackContext& ctx, const CandidateOptions& o) {
  if (!prepare(ctx) || o.max_candidates <= 0)
    return {};
  synchronize(ctx);
  update_bearings(ctx);
  int n_registered = 0;
  for (bool r : *ctx.registered)
    n_registered += r ? 1 : 0;
  std::vector<ResectionCandidate> out;
  std::vector<Eigen::Vector2f> pixels;
  for (int im = 0; im < catalog_.num_images(); ++im) {
    if (is_registered(ctx, static_cast<uint32_t>(im)))
      continue;
    if (o.excluded && static_cast<size_t>(im) < o.excluded->size() &&
        (*o.excluded)[static_cast<size_t>(im)])
      continue;
    if (image_visible_[static_cast<size_t>(im)] < o.min_3d2d)
      continue;
    pixels.clear();
    for (int f = catalog_.begin(static_cast<uint32_t>(im));
         f < catalog_.end(static_cast<uint32_t>(im)); ++f) {
      if (support_[static_cast<size_t>(f)] > 0) {
        const Observation obs = catalog_.observation(f);
        pixels.emplace_back(obs.u, obs.v);
      }
    }
    out.push_back(score_fisheye_feature_candidate(im, pixels, cam(ctx, static_cast<uint32_t>(im)),
                                                  o.pyramid_levels));
  }
  rank_fisheye_candidates(&out, n_registered, o.max_candidates, o.min_coverage);
  return out;
}

bool IncrementalTrackStrategy::trial_pose(const TrackContext& ctx, int image,
                                          PoseTrial* trial) const {
  if (!trial || !prepared_ || image < 0 || image >= catalog_.num_images())
    return false;
  trial->correspondences.clear();
  trial->inlier_mask.clear();
  trial->inliers = 0;
  trial->collected = 0;
  const uint32_t im = static_cast<uint32_t>(image);
  const auto& K = cam(ctx, im);

  struct Vote {
    int feature = -1;
    int track = -1;
    int votes = 0;
  };
  std::vector<Vote> votes;
  std::vector<int> nbrs, tracks;
  for (int f = catalog_.begin(im); f < catalog_.end(im); ++f) {
    if (support_[static_cast<size_t>(f)] == 0)
      continue;
    neighbors(f, &nbrs);
    tracks.clear();
    for (int n : nbrs) {
      if (!is_registered(ctx, catalog_.image(n)))
        continue;
      const int tid = track_of(ctx, n);
      if (tid >= 0)
        tracks.push_back(tid);
    }
    if (tracks.empty())
      continue;
    std::sort(tracks.begin(), tracks.end());
    size_t start = votes.size();
    for (size_t i = 0; i < tracks.size();) {
      size_t j = i + 1;
      while (j < tracks.size() && tracks[j] == tracks[i])
        ++j;
      votes.push_back({f, tracks[i], static_cast<int>(j - i)});
      i = j;
    }
    if (mode_.incremental.voted_pnp) {
      size_t best = start;
      for (size_t i = start + 1; i < votes.size(); ++i)
        if (votes[i].votes > votes[best].votes)
          best = i;
      const Vote chosen = votes[best];
      votes.resize(start);
      votes.push_back(chosen);
    }
  }
  if (mode_.incremental.voted_pnp) {
    std::vector<Vote> unique;
    std::unordered_map<int, size_t> by_track;
    for (const auto& v : votes) {
      auto it = by_track.find(v.track);
      if (it == by_track.end()) {
        by_track.emplace(v.track, unique.size());
        unique.push_back(v);
      } else if (v.votes > unique[it->second].votes) {
        unique[it->second] = v;
      }
    }
    votes.swap(unique);
  }

  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector2d> pixels;
  std::vector<PoseCorrespondence> all;
  points.reserve(votes.size());
  pixels.reserve(votes.size());
  all.reserve(votes.size());
  for (const auto& v : votes) {
    const Observation o = catalog_.observation(v.feature);
    PoseCorrespondence c;
    c.key = {o.image_index, o.feature_id};
    c.u = o.u;
    c.v = o.v;
    c.obs_id = catalog_.observation_id(v.feature);
    c.track_id = v.track;
    c.catalog_id = v.feature;
    all.push_back(c);
    points.push_back(point(ctx, v.track));
    pixels.emplace_back(o.u, o.v);
  }
  trial->collected = static_cast<int>(all.size());
  trial->correspondences = all;
  trial->inlier_mask.assign(all.size(), 0);
  if (static_cast<int>(all.size()) < trial->min_inliers)
    return false;
  std::vector<char> mask;
  int raw_inliers = 0;
  if (!resection_fisheye_points(K, points, pixels, trial->min_inliers, trial->ransac_max_error_px,
                                &trial->R, &trial->t, &raw_inliers, &trial->rmse_px, &mask))
    return false;

  struct Choice {
    size_t index;
    double error;
    int votes;
  };
  std::vector<Choice> choices;
  for (size_t i = 0; i < all.size(); ++i) {
    const Eigen::Vector3d p = trial->R * points[i] + trial->t;
    Eigen::Vector2d projected;
    if (!camera::project_camera_point(K, p, &projected))
      continue;
    const double e = (projected - pixels[i]).norm();
    if (std::isfinite(e) && e <= trial->ransac_max_error_px)
      choices.push_back({i, e, votes[i].votes});
  }
  std::sort(choices.begin(), choices.end(), [](const Choice& a, const Choice& b) {
    if (a.error != b.error)
      return a.error < b.error;
    return a.index < b.index;
  });
  std::unordered_set<int> used_features, used_tracks;
  std::vector<PoseCorrespondence> selected;
  double sum = 0;
  for (const auto& c : choices) {
    const auto& corr = all[c.index];
    if (used_features.count(corr.catalog_id) || used_tracks.count(corr.track_id))
      continue;
    used_features.insert(corr.catalog_id);
    used_tracks.insert(corr.track_id);
    selected.push_back(corr);
    sum += c.error * c.error;
  }
  std::sort(selected.begin(), selected.end(),
            [](const PoseCorrespondence& a, const PoseCorrespondence& b) {
              return a.catalog_id < b.catalog_id;
            });
  trial->inliers = static_cast<int>(selected.size());
  trial->rmse_px = selected.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(selected.size()));

  // The pipeline computes the inlier ratio from the correspondence list. Keep one entry per
  // distinct feature so multiple candidate points do not reduce that ratio.
  std::vector<PoseCorrespondence> output = std::move(selected);
  trial->inlier_mask.assign(output.size(), 1);
  std::unordered_set<int> emitted = used_features;
  for (const auto& c : all) {
    if (emitted.insert(c.catalog_id).second) {
      output.push_back(c);
      trial->inlier_mask.push_back(0);
    }
  }
  trial->correspondences = std::move(output);
  return trial->inliers >= trial->min_inliers;
}

bool IncrementalTrackStrategy::commit_pose(TrackContext& ctx, int image, const PoseTrial& trial,
                                           TrackUpdate* update) {
  if (!prepare(ctx) || image < 0 || image >= catalog_.num_images() ||
      is_registered(ctx, static_cast<uint32_t>(image)) ||
      trial.correspondences.size() != trial.inlier_mask.size() || !trial.R.allFinite() ||
      !trial.t.allFinite())
    return false;
  synchronize(ctx);
  std::unordered_set<int> features, tracks;
  for (size_t i = 0; i < trial.correspondences.size(); ++i) {
    if (!trial.inlier_mask[i])
      continue;
    const auto& c = trial.correspondences[i];
    if (c.catalog_id < 0 || c.catalog_id >= catalog_.size() ||
        catalog_.image(c.catalog_id) != static_cast<uint32_t>(image) ||
        !free_feature(ctx, c.catalog_id) || !features.insert(c.catalog_id).second ||
        !tracks.insert(c.track_id).second ||
        !ctx.store->can_attach_feature(c.track_id, catalog_.observation(c.catalog_id))) {
      LOG(WARNING) << "Incremental pose commit rejected inconsistent correspondence for image "
                   << image;
      return false;
    }
  }
  const size_t im = static_cast<size_t>(image);
  (*ctx.R)[im] = trial.R;
  (*ctx.C)[im] = -trial.R.transpose() * trial.t;
  (*ctx.registered)[im] = true;
  update_bearings(ctx);
  TrackUpdate u;
  for (size_t i = 0; i < trial.correspondences.size(); ++i) {
    if (!trial.inlier_mask[i])
      continue;
    const auto& c = trial.correspondences[i];
    if (trial.post_reproj_thresh_px > 0 &&
        pixel_error(ctx, c.catalog_id, point(ctx, c.track_id)) > trial.post_reproj_thresh_px)
      continue;
    attach(ctx, c.track_id, c.catalog_id, &u);
  }
  u.attached_mask.assign(u.attached_observations.size(), 1);
  finish_score(*ctx.store, &u);
  if (update)
    *update = std::move(u);
  return true;
}

bool IncrementalTrackStrategy::triangulate_features(const TrackContext& ctx,
                                                    const std::vector<int>& features,
                                                    const Threshold& threshold, double min_angle,
                                                    Eigen::Vector3d* X,
                                                    std::vector<char>* mask) const {
  const int n = static_cast<int>(features.size());
  mask->assign(features.size(), 0);
  if (n < 2)
    return false;
  std::vector<Ray> rays(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    const int f = features[static_cast<size_t>(i)];
    Ray& r = rays[static_cast<size_t>(i)];
    r.image = catalog_.image(f);
    r.center = (*ctx.C)[r.image];
    r.direction = (*ctx.R)[r.image].transpose() * bearings_[static_cast<size_t>(f)];
  }
  if (image_slot_.size() != static_cast<size_t>(catalog_.num_images()))
    image_slot_.assign(static_cast<size_t>(catalog_.num_images()), -1);

  const double limit = threshold.pixel > 0 ? threshold.pixel : threshold.angle_deg;
  const double cos_limit = std::cos(to_rad(std::min(180.0, threshold.angle_deg)));
  std::vector<double> errors(static_cast<size_t>(n), kInf);

  const auto consensus = [&](const Eigen::Vector3d& P, std::vector<int>* inliers, double* cost) {
    inliers->clear();
    *cost = 0;
    for (int i = 0; i < n; ++i) {
      const Ray& r = rays[static_cast<size_t>(i)];
      const Eigen::Vector3d v = P - r.center;
      double e = kInf;
      if (threshold.pixel > 0) {
        e = pixel_error(ctx, features[static_cast<size_t>(i)], P);
      } else {
        const double d = r.direction.dot(v);
        const double n2 = v.squaredNorm();
        if (d > 0 && n2 > 1e-24) {
          if (d * d >= cos_limit * cos_limit * n2 || cos_limit < 0) {
            e = angle_between(r.direction, v) * 180.0 / kPi;
          }
        }
      }
      errors[static_cast<size_t>(i)] = e;
      if (!(e <= limit))
        continue;
      int& slot = image_slot_[r.image];
      if (slot < 0) {
        slot = static_cast<int>(inliers->size());
        inliers->push_back(i);
      } else if (e < errors[static_cast<size_t>((*inliers)[static_cast<size_t>(slot)])]) {
        (*inliers)[static_cast<size_t>(slot)] = i;
      }
    }
    for (int i : *inliers) {
      image_slot_[rays[static_cast<size_t>(i)].image] = -1;
      *cost += errors[static_cast<size_t>(i)];
    }
  };

  const double max_angle = mode_.incremental.max_tri_angle_deg;
  const auto angle_valid = [&](const Eigen::Vector3d& P, const std::vector<int>& ids) {
    if (ids.size() < 2)
      return false;
    std::vector<Eigen::Vector3d> dirs;
    dirs.reserve(ids.size());
    for (int i : ids)
      dirs.push_back((P - rays[static_cast<size_t>(i)].center).normalized());
    double largest = 0;
    if (dirs.size() <= 24) {
      for (size_t i = 0; i < dirs.size(); ++i)
        for (size_t j = i + 1; j < dirs.size(); ++j)
          largest = std::max(largest, angle_between(dirs[i], dirs[j]));
    } else {
      // Approximate the diameter by repeatedly expanding from the farthest direction.
      size_t a = 0;
      for (int pass = 0; pass < 3; ++pass) {
        size_t far = a;
        double far_angle = -1;
        for (size_t j = 0; j < dirs.size(); ++j) {
          const double ang = angle_between(dirs[a], dirs[j]);
          if (ang > far_angle) {
            far_angle = ang;
            far = j;
          }
        }
        largest = std::max(largest, far_angle);
        a = far;
      }
    }
    largest *= 180.0 / kPi;
    return largest >= min_angle && largest <= max_angle;
  };

  std::vector<std::pair<int, int>> samples;
  const int limit_samples = std::max(1, mode_.incremental.ransac_max_pair_samples);
  const long long total = static_cast<long long>(n) * (n - 1) / 2;
  std::mt19937 rng(static_cast<uint32_t>(sfm_random_seed() >= 0 ? sfm_random_seed() : 0) +
                   static_cast<uint32_t>(features.front()) * 2654435761u);
  if (total <= limit_samples) {
    for (int i = 0; i < n; ++i)
      for (int j = i + 1; j < n; ++j)
        samples.emplace_back(i, j);
  } else {
    // Prefer pairs containing the reference feature, then sample other pairs.
    std::vector<int> others(static_cast<size_t>(n - 1));
    std::iota(others.begin(), others.end(), 1);
    std::shuffle(others.begin(), others.end(), rng);
    const int first_count = std::min(n - 1, std::max(1, limit_samples / 2));
    for (int k = 0; k < first_count; ++k)
      samples.emplace_back(0, others[static_cast<size_t>(k)]);
    for (int k = first_count; k < limit_samples; ++k) {
      int i = static_cast<int>(rng() % static_cast<uint32_t>(n));
      int j = static_cast<int>(rng() % static_cast<uint32_t>(n - 1));
      if (j >= i)
        ++j;
      samples.emplace_back(i, j);
    }
  }

  std::vector<int> best, current;
  double best_cost = kInf;
  Eigen::Vector3d best_X = Eigen::Vector3d::Zero();
  int required = limit_samples;
  for (size_t s = 0; s < samples.size(); ++s) {
    if (static_cast<int>(s) >= required && best.size() >= 2)
      break;
    const int i = samples[s].first, j = samples[s].second;
    const Ray& a = rays[static_cast<size_t>(i)];
    const Ray& b = rays[static_cast<size_t>(j)];
    if (a.image == b.image || a.direction.squaredNorm() == 0 || b.direction.squaredNorm() == 0)
      continue;
    Eigen::Vector3d P;
    if (!intersect(rays, {i, j}, &P))
      continue;
    const double ang =
        angle_between((P - a.center).normalized(), (P - b.center).normalized()) * 180.0 / kPi;
    if (ang < min_angle || ang > max_angle)
      continue;
    double cost = 0;
    consensus(P, &current, &cost);
    if (current.size() < 2)
      continue;
    if (current.size() > best.size() || (current.size() == best.size() && cost < best_cost)) {
      best.swap(current);
      best_cost = cost;
      best_X = P;
      if (static_cast<int>(best.size()) == n)
        break;
      const double w = static_cast<double>(best.size()) / n;
      const double p = w * w;
      if (p >= 1.0)
        required = 1;
      else if (p > 0)
        required = std::max(4, static_cast<int>(std::ceil(std::log(0.01) / std::log(1.0 - p))));
    }
  }
  if (best.size() < 2)
    return false;

  Eigen::Vector3d refined;
  if (best.size() > 2 && intersect(rays, best, &refined)) {
    double cost = 0;
    consensus(refined, &current, &cost);
    if (current.size() > best.size() || (current.size() == best.size() && cost <= best_cost)) {
      best.swap(current);
      best_X = refined;
    }
  }
  if (!angle_valid(best_X, best))
    return false;
  *X = best_X;
  for (int i : best)
    (*mask)[static_cast<size_t>(i)] = 1;
  return true;
}

bool IncrementalTrackStrategy::continue_feature(TrackContext& ctx, int feature,
                                                const std::vector<int>& nbrs,
                                                const Threshold& threshold, TrackUpdate* update) {
  if (!free_feature(ctx, feature))
    return false;
  int best = -1;
  double best_error = kInf;
  const Observation o = catalog_.observation(feature);
  int previous = -1;
  std::vector<int> seen;
  for (int n : nbrs) {
    if (!is_registered(ctx, catalog_.image(n)))
      continue;
    const int tid = track_of(ctx, n);
    if (tid < 0 || tid == previous)
      continue;
    previous = tid;
    if (std::find(seen.begin(), seen.end(), tid) != seen.end())
      continue;
    seen.push_back(tid);
    double e = kInf;
    if (!accepts(ctx, feature, point(ctx, tid), threshold, &e) || e >= best_error)
      continue;
    if (!ctx.store->can_attach_feature(tid, o))
      continue;
    best = tid;
    best_error = e;
  }
  if (best < 0)
    return false;
  if (attach(ctx, best, feature, update)) {
    ++stats_.continued_observations;
    return true;
  }
  return false;
}

void IncrementalTrackStrategy::create_tracks(TrackContext& ctx, int reference,
                                             const std::vector<int>& nbrs,
                                             const Threshold& threshold, double min_angle,
                                             TrackUpdate* update) {
  std::vector<int> remaining;
  remaining.reserve(nbrs.size() + 1);
  if (free_feature(ctx, reference))
    remaining.push_back(reference);
  for (int n : nbrs) {
    if (is_registered(ctx, catalog_.image(n)) && free_feature(ctx, n))
      remaining.push_back(n);
  }
  if (remaining.size() < 2)
    return;
  // Remove duplicate edges while preserving the reference at the front.
  {
    std::vector<int> sorted = remaining;
    std::sort(sorted.begin(), sorted.end());
    if (std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end()) {
      std::unordered_set<int> seen;
      std::vector<int> unique;
      for (int f : remaining)
        if (seen.insert(f).second)
          unique.push_back(f);
      remaining.swap(unique);
    }
  }

  bool first = true;
  while (remaining.size() >= (first ? 2u : 3u)) {
    first = false;
    Eigen::Vector3d X;
    std::vector<char> mask;
    if (!triangulate_features(ctx, remaining, threshold, min_angle, &X, &mask))
      break;
    const int tid = ctx.store->create_triangulated_track(
        static_cast<float>(X.x()), static_cast<float>(X.y()), static_cast<float>(X.z()));
    int attached = 0;
    std::vector<int> rest;
    for (size_t i = 0; i < remaining.size(); ++i) {
      if (mask[i] && attach(ctx, tid, remaining[i], update))
        ++attached;
      else
        rest.push_back(remaining[i]);
    }
    if (attached < 2) {
      release_track(ctx, tid, update);
      ctx.store->take_feature_changes();
      break;
    }
    ++stats_.created_tracks;
    if (update)
      update->new_tracks.push_back(tid);
    if (rest.size() >= remaining.size())
      break;
    remaining.swap(rest);
  }
}

void IncrementalTrackStrategy::process_feature(TrackContext& ctx, int feature,
                                               const Threshold& create,
                                               const Threshold& continuation, double min_angle,
                                               TrackUpdate* update) {
  std::vector<int> nbrs;
  neighbors(feature, &nbrs);
  if (nbrs.empty())
    return;
  continue_feature(ctx, feature, nbrs, continuation, update);
  create_tracks(ctx, feature, nbrs, create, min_angle, update);
}

TrackUpdate IncrementalTrackStrategy::triangulate(TrackContext& ctx,
                                                  const std::vector<int>& images) {
  TrackUpdate u;
  if (!prepare(ctx))
    return u;
  append_update(&u, synchronize(ctx));
  update_bearings(ctx);
  Timer timer(&stats_.triangulation_s);
  const auto& o = mode_.incremental;
  const Threshold create{o.create_max_angle_deg, o.create_max_reproj_px};
  const Threshold continuation{o.continue_max_angle_deg, o.continue_max_reproj_px};
  for (int im : images) {
    if (im < 0 || im >= catalog_.num_images() || !is_registered(ctx, static_cast<uint32_t>(im)))
      continue;
    for (int f = catalog_.begin(static_cast<uint32_t>(im));
         f < catalog_.end(static_cast<uint32_t>(im)); ++f)
      process_feature(ctx, f, create, continuation, o.min_tri_angle_deg, &u);
  }
  finish_score(*ctx.store, &u);
  return u;
}

void IncrementalTrackStrategy::complete(TrackContext& ctx, const std::vector<int>& tracks,
                                        TrackUpdate* update) {
  Timer timer(&stats_.completion_s);
  const auto& o = mode_.incremental;
  std::vector<int> nbrs;
  for (int tid : tracks) {
    if (!ctx.store->is_track_valid(tid) || !ctx.store->track_has_triangulated_xyz(tid))
      continue;
    const Eigen::Vector3d X = point(ctx, tid);
    std::vector<int> queue;
    std::unordered_set<int> visited;
    for (int oid : ctx.store->track_all_obs_ids_view(tid)) {
      const int f = obs_to_catalog_[static_cast<size_t>(oid)];
      if (f >= 0 && visited.insert(f).second) {
        if (full_refinement_ || completion_seen_[static_cast<size_t>(f)] != tid)
          queue.push_back(f);
        completion_seen_[static_cast<size_t>(f)] = tid;
      }
    }
    if (queue.empty())
      continue;
    int edges = 0;
    bool exhausted = false;
    for (int level = 1; level <= o.complete_max_transitivity && !queue.empty() && !exhausted;
         ++level) {
      std::vector<int> next;
      for (int f : queue) {
        neighbors(f, &nbrs);
        for (int n : nbrs) {
          if (edges >= o.max_completion_edges) {
            exhausted = true;
            break;
          }
          ++edges;
          if (!visited.insert(n).second)
            continue;
          if (!is_registered(ctx, catalog_.image(n)) || !free_feature(ctx, n))
            continue;
          if (!ctx.store->can_attach_feature(tid, catalog_.observation(n)))
            continue;
          if (pixel_error(ctx, n, X) > o.complete_max_reproj_px)
            continue;
          if (attach(ctx, tid, n, update)) {
            ++stats_.completed_observations;
            next.push_back(n);
            // The last level does not expand further; leave that feature for the next pass.
            if (level < o.complete_max_transitivity)
              completion_seen_[static_cast<size_t>(n)] = tid;
          }
        }
        if (exhausted)
          break;
      }
      queue.swap(next);
    }
    if (exhausted)
      ++stats_.completion_budget_hits;
  }
}

bool IncrementalTrackStrategy::try_merge(TrackContext& ctx, int a, int b, TrackUpdate* update) {
  TrackStore& s = *ctx.store;
  if (a == b || !s.is_track_valid(a) || !s.is_track_valid(b) || !s.track_has_triangulated_xyz(a) ||
      !s.track_has_triangulated_xyz(b))
    return false;
  const auto& ia = s.track_all_obs_ids_view(a);
  const auto& ib = s.track_all_obs_ids_view(b);
  if (ia.empty() || ib.empty())
    return false;
  for (int x : ia)
    for (int y : ib)
      if (s.obs_image_index(x) == s.obs_image_index(y))
        return false;
  const double na = static_cast<double>(ia.size());
  const double nb = static_cast<double>(ib.size());
  const Eigen::Vector3d X = (na * point(ctx, a) + nb * point(ctx, b)) / (na + nb);
  for (const auto* ids : {&ia, &ib}) {
    for (int oid : *ids) {
      const int f = obs_to_catalog_[static_cast<size_t>(oid)];
      if (f < 0 || pixel_error(ctx, f, X) > mode_.incremental.merge_max_reproj_px)
        return false;
    }
  }
  const int keep = std::min(a, b), release = std::max(a, b);
  if (!s.merge_triangulated_tracks(keep, release, static_cast<float>(X.x()),
                                   static_cast<float>(X.y()), static_cast<float>(X.z())))
    return false;
  s.take_feature_changes();
  for (int oid : s.track_all_obs_ids_view(keep)) {
    const int f = obs_to_catalog_[static_cast<size_t>(oid)];
    if (f < 0)
      continue;
    if (completion_seen_[static_cast<size_t>(f)] == release)
      completion_seen_[static_cast<size_t>(f)] = keep;
    if (merge_seen_[static_cast<size_t>(f)] == release)
      merge_seen_[static_cast<size_t>(f)] = keep;
  }
  modified_.erase(release);
  mark_modified(keep);
  ++stats_.merged_tracks;
  if (update)
    ++update->merged_tracks;
  return true;
}

void IncrementalTrackStrategy::merge(TrackContext& ctx, const std::vector<int>& tracks,
                                     TrackUpdate* update) {
  Timer timer(&stats_.merge_s);
  std::unordered_set<uint64_t> tried;
  std::vector<int> nbrs;
  for (int original : tracks) {
    int tid = original;
    if (!ctx.store->is_track_valid(tid) || !ctx.store->track_has_triangulated_xyz(tid))
      continue;
    // Iterate over a growing copy because successful merges append observations.
    std::vector<int> obs = ctx.store->track_all_obs_ids_view(tid);
    for (size_t k = 0; k < obs.size(); ++k) {
      const int f = obs_to_catalog_[static_cast<size_t>(obs[k])];
      if (f < 0)
        continue;
      // A newly attached neighboring feature searches the same connection from its own side.
      if (!full_refinement_ && merge_seen_[static_cast<size_t>(f)] == tid)
        continue;
      merge_seen_[static_cast<size_t>(f)] = tid;
      neighbors(f, &nbrs);
      for (int n : nbrs) {
        if (!is_registered(ctx, catalog_.image(n)))
          continue;
        const int other = track_of(ctx, n);
        if (other < 0 || other == tid)
          continue;
        const uint64_t key = pair_key(static_cast<uint32_t>(tid), static_cast<uint32_t>(other));
        if (!tried.insert(key).second)
          continue;
        if (try_merge(ctx, tid, other, update)) {
          tid = std::min(tid, other);
          const auto& ids = ctx.store->track_all_obs_ids_view(tid);
          std::unordered_set<int> known(obs.begin(), obs.end());
          for (int oid : ids)
            if (!known.count(oid))
              obs.push_back(oid);
        }
      }
    }
  }
}

void IncrementalTrackStrategy::complete_and_merge(TrackContext& ctx, TrackUpdate* update,
                                                  bool full) {
  if (!completion_enabled_)
    return;
  std::vector<int> tracks = take_modified();
  retry_refinement_.insert(tracks.begin(), tracks.end());
  if (full) {
    tracks.assign(retry_refinement_.begin(), retry_refinement_.end());
    retry_refinement_.clear();
  }
  if (tracks.empty())
    return;
  full_refinement_ = full;
  complete(ctx, tracks, update);
  merge(ctx, tracks, update);
  full_refinement_ = false;
  retry_refinement_.insert(modified_.begin(), modified_.end());
  // Merging and completion mark their own changes. Those changes have been processed in this
  // pass; retain only tracks that were merged so the next pass can complete them.
  std::set<int> remaining;
  for (int t : modified_) {
    if (!ctx.store->is_track_valid(t))
      continue;
    if (!std::binary_search(tracks.begin(), tracks.end(), t))
      remaining.insert(t);
  }
  modified_.swap(remaining);
}

void IncrementalTrackStrategy::retriangulate_released(TrackContext& ctx, bool full,
                                                      double min_angle, TrackUpdate* update) {
  Timer timer(&stats_.triangulation_s);
  const auto& o = mode_.incremental;
  const Threshold create{o.create_max_angle_deg, o.create_max_reproj_px};
  const Threshold continuation{o.retriangulate_max_angle_deg,
                               o.continue_max_reproj_px > 0 ? o.continue_max_reproj_px : 0.0};
  std::vector<int> pending(released_.begin(), released_.end());
  released_.clear();
  std::unordered_set<int> processed;
  for (int f : pending) {
    if (!free_feature(ctx, f) || !is_registered(ctx, catalog_.image(f)))
      continue;
    processed.insert(f);
    process_feature(ctx, f, create, continuation, min_angle, update);
  }
  if (!full)
    return;

  int registered_count = 0;
  for (bool r : *ctx.registered)
    registered_count += r ? 1 : 0;
  const bool rescue = min_angle < o.min_tri_angle_deg;
  if (!rescue && last_pair_scan_registered_ > 0 &&
      registered_count - last_pair_scan_registered_ < std::max(10, registered_count / 10))
    return;
  last_pair_scan_registered_ = registered_count;

  // Find registered image pairs whose verified matches are mostly untriangulated.
  struct Counts {
    int total = 0;
    int triangulated = 0;
  };
  std::unordered_map<uint64_t, Counts> counts;
  for (int im = 0; im < catalog_.num_images(); ++im) {
    if (!is_registered(ctx, static_cast<uint32_t>(im)))
      continue;
    matches_->for_each_image_edge(
        static_cast<uint32_t>(im), [&](uint32_t feature, const VerifiedMatchEdge& e) {
          if (e.other_image <= static_cast<uint32_t>(im) || !is_registered(ctx, e.other_image))
            return;
          const int a = catalog_.find(static_cast<uint32_t>(im), feature);
          const int b = catalog_.find(e.other_image, e.other_feature);
          if (a < 0 || b < 0)
            return;
          Counts& c = counts[pair_key(static_cast<uint32_t>(im), e.other_image)];
          ++c.total;
          const int ta = track_of(ctx, a);
          if (ta >= 0 && ta == track_of(ctx, b))
            ++c.triangulated;
        });
  }
  std::vector<uint64_t> pairs;
  for (const auto& kv : counts) {
    if (kv.second.total > 0 &&
        static_cast<double>(kv.second.triangulated) / kv.second.total < 0.2) {
      int& trials = pair_trials_[kv.first];
      if (trials < 2 || rescue) {
        ++trials;
        pairs.push_back(kv.first);
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  std::unordered_set<uint64_t> selected(pairs.begin(), pairs.end());
  std::vector<int> candidates;
  if (!selected.empty()) {
    for (int im = 0; im < catalog_.num_images(); ++im) {
      if (!is_registered(ctx, static_cast<uint32_t>(im)))
        continue;
      matches_->for_each_image_edge(
          static_cast<uint32_t>(im), [&](uint32_t feature, const VerifiedMatchEdge& e) {
            if (e.other_image <= static_cast<uint32_t>(im))
              return;
            if (!selected.count(pair_key(static_cast<uint32_t>(im), e.other_image)))
              return;
            const int a = catalog_.find(static_cast<uint32_t>(im), feature);
            const int b = catalog_.find(e.other_image, e.other_feature);
            if (a >= 0 && free_feature(ctx, a))
              candidates.push_back(a);
            if (b >= 0 && free_feature(ctx, b))
              candidates.push_back(b);
          });
    }
  }
  if (rescue) {
    // When registration stalls, retry every unassigned feature of registered images.
    for (int im = 0; im < catalog_.num_images(); ++im) {
      if (!is_registered(ctx, static_cast<uint32_t>(im)))
        continue;
      for (int f = catalog_.begin(static_cast<uint32_t>(im));
           f < catalog_.end(static_cast<uint32_t>(im)); ++f)
        if (free_feature(ctx, f))
          candidates.push_back(f);
    }
  }
  std::sort(candidates.begin(), candidates.end());
  candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
  for (int f : candidates) {
    if (!free_feature(ctx, f))
      continue;
    if (!rescue && failed_version_[static_cast<size_t>(f)] == pose_version_)
      continue;
    process_feature(ctx, f, create, continuation, min_angle, update);
    if (free_feature(ctx, f))
      failed_version_[static_cast<size_t>(f)] = pose_version_;
  }
}

TrackUpdate IncrementalTrackStrategy::refine(TrackContext& ctx, const RefineRequest& request) {
  TrackUpdate u;
  if (!prepare(ctx))
    return u;
  append_update(&u, synchronize(ctx));
  update_bearings(ctx);
  if (last_global_failed_ && request.scope != RefineScope::kNewImages) {
    finish_score(*ctx.store, &u);
    return u;
  }
  const auto& o = mode_.incremental;
  const double min_angle = request.min_tri_angle_deg > 0
                               ? std::min(request.min_tri_angle_deg, o.min_tri_angle_deg)
                               : o.min_tri_angle_deg;
  switch (request.scope) {
  case RefineScope::kNewImages: {
    Timer timer(&stats_.triangulation_s);
    const Threshold create{o.create_max_angle_deg, o.create_max_reproj_px};
    const Threshold continuation{o.continue_max_angle_deg, o.continue_max_reproj_px};
    for (int im : request.images) {
      if (im < 0 || im >= catalog_.num_images() || !is_registered(ctx, static_cast<uint32_t>(im)))
        continue;
      for (int f = catalog_.begin(static_cast<uint32_t>(im));
           f < catalog_.end(static_cast<uint32_t>(im)); ++f) {
        if (free_feature(ctx, f))
          process_feature(ctx, f, create, continuation, min_angle, &u);
      }
    }
    break;
  }
  case RefineScope::kPending:
    retriangulate_released(ctx, false, min_angle, &u);
    break;
  case RefineScope::kFullScan:
    retriangulate_released(ctx, true, min_angle, &u);
    break;
  case RefineScope::kFinal:
    retriangulate_released(ctx, false, min_angle, &u);
    break;
  }
  if (request.scope == RefineScope::kNewImages)
    complete_and_merge(ctx, &u);
  finish_score(*ctx.store, &u);
  return u;
}

void IncrementalTrackStrategy::strict_filter(TrackContext& ctx, TrackUpdate* update) {
  for (size_t t = 0; t < ctx.store->num_tracks(); ++t) {
    const int tid = static_cast<int>(t);
    if (!ctx.store->is_track_valid(tid) || !ctx.store->track_has_triangulated_xyz(tid))
      continue;
    const Eigen::Vector3d X = point(ctx, tid);
    const std::vector<int> ids = ctx.store->track_all_obs_ids_view(tid);
    for (int oid : ids) {
      const int f = obs_to_catalog_[static_cast<size_t>(oid)];
      if (f < 0 || !X.allFinite() || pixel_error(ctx, f, X) > final_filter_px_)
        release_observation(ctx, oid, update);
    }
    if (ctx.store->track_all_obs_ids_view(tid).size() < 2)
      release_track(ctx, tid, update);
  }
  ctx.store->take_feature_changes();
}

TrackUpdate IncrementalTrackStrategy::after_ba(TrackContext& ctx, bool global, bool success) {
  TrackUpdate u;
  if (!prepare(ctx))
    return u;
  append_update(&u, synchronize(ctx));
  update_bearings(ctx);
  ++pose_version_;
  if (global)
    last_global_failed_ = !success;
  else if (success)
    last_global_failed_ = false;
  if (global && !success)
    strict_filter(ctx, &u);
  if (!global && success && !final_stage_) {
    // Completion runs once after the post-local-BA triangulation of the new image.
  }
  finish_score(*ctx.store, &u);
  return u;
}

TrackUpdate IncrementalTrackStrategy::refine_after_global_ba(TrackContext& ctx) {
  TrackUpdate u;
  if (!prepare(ctx))
    return u;
  append_update(&u, synchronize(ctx));
  update_bearings(ctx);
  if (!last_global_failed_) {
    // This function is also called after ordinary iterations. Retry full searches only when
    // the reconstruction has grown substantially.
    const int registered_count =
        static_cast<int>(std::count(ctx.registered->begin(), ctx.registered->end(), true));
    const bool full = registered_count - last_full_refinement_registered_ >=
                      std::max(100, last_full_refinement_registered_ / 2);
    if (full)
      last_full_refinement_registered_ = registered_count;
    complete_and_merge(ctx, &u, full);
  }
  finish_score(*ctx.store, &u);
  return u;
}

TrackUpdate IncrementalTrackStrategy::restore_after_intrinsics_change(
    TrackContext& ctx, const std::unordered_set<int>& changed, double threshold_px) {
  TrackUpdate u;
  if (!prepare(ctx))
    return u;
  append_update(&u, synchronize(ctx));
  update_bearings(ctx);
  const auto& o = mode_.incremental;
  const Threshold create{o.create_max_angle_deg, o.create_max_reproj_px};
  const Threshold continuation{o.continue_max_angle_deg,
                               threshold_px > 0 ? threshold_px : o.continue_max_reproj_px};
  for (int im = 0; im < catalog_.num_images(); ++im) {
    if (!is_registered(ctx, static_cast<uint32_t>(im)) ||
        !changed.count((*ctx.image_to_camera)[static_cast<size_t>(im)]))
      continue;
    for (int f = catalog_.begin(static_cast<uint32_t>(im));
         f < catalog_.end(static_cast<uint32_t>(im)); ++f)
      if (free_feature(ctx, f))
        process_feature(ctx, f, create, continuation, o.min_tri_angle_deg, &u);
  }
  finish_score(*ctx.store, &u);
  return u;
}

TrackUpdate IncrementalTrackStrategy::finish(TrackContext& ctx) {
  TrackUpdate u;
  if (!prepare(ctx))
    return u;
  append_update(&u, synchronize(ctx));
  update_bearings(ctx);
  complete_and_merge(ctx, &u, true);
  final_stage_ = true;
  finish_score(*ctx.store, &u);
  return u;
}

TrackUpdate IncrementalTrackStrategy::before_ba(TrackContext& ctx) {
  TrackUpdate u = synchronize(ctx);
  if (!prepared_)
    return u;
  update_bearings(ctx);
  for (size_t t = 0; t < ctx.store->num_tracks(); ++t) {
    const int tid = static_cast<int>(t);
    if (!ctx.store->is_track_valid(tid) || !ctx.store->track_has_triangulated_xyz(tid))
      continue;
    const Eigen::Vector3d X = point(ctx, tid);
    bool invalid = !X.allFinite();
    const auto& view = ctx.store->track_all_obs_ids_view(tid);
    for (size_t k = 0; !invalid && k < view.size(); ++k) {
      const int f = obs_to_catalog_[static_cast<size_t>(view[k])];
      invalid = f < 0 || !std::isfinite(pixel_error(ctx, f, X));
    }
    if (!invalid)
      continue;
    const std::vector<int> ids = view;
    for (int oid : ids) {
      const int f = obs_to_catalog_[static_cast<size_t>(oid)];
      if (f < 0 || !X.allFinite() || !std::isfinite(pixel_error(ctx, f, X)))
        release_observation(ctx, oid, &u);
    }
    if (ctx.store->track_all_obs_ids_view(tid).size() < 2)
      release_track(ctx, tid, &u);
  }
  ctx.store->take_feature_changes();
  return u;
}

TrackUpdate IncrementalTrackStrategy::final_cleanup(TrackContext& ctx) {
  TrackUpdate u = synchronize(ctx);
  update_bearings(ctx);
  return u;
}

TrackUpdate IncrementalTrackStrategy::release_image(TrackContext& ctx, int image) {
  TrackUpdate u = synchronize(ctx);
  if (image < 0 || image >= catalog_.num_images())
    return u;
  const std::vector<int> ids = ctx.store->image_all_obs_ids_view(image);
  std::set<int> affected;
  for (int oid : ids) {
    affected.insert(ctx.store->obs_track_id(oid));
    release_observation(ctx, oid, &u);
  }
  for (int tid : affected)
    if (tid >= 0 && ctx.store->track_all_obs_ids_view(tid).size() < 2)
      release_track(ctx, tid, &u);
  ctx.store->take_feature_changes();
  (*ctx.registered)[static_cast<size_t>(image)] = false;
  return u;
}

bool IncrementalTrackStrategy::validate(const TrackContext& ctx) const {
  if (!ctx.store || !ctx.R || !ctx.C || !ctx.registered || !ctx.cameras || !ctx.image_to_camera)
    return false;
  if (!prepared_)
    return true;
  std::string error;
  if (!ctx.store->validate_unique_features(&error)) {
    LOG(ERROR) << "Incremental track validation failed: " << error;
    return false;
  }
  for (size_t oid = 0; oid < ctx.store->num_observations(); ++oid) {
    if (!ctx.store->is_obs_valid(static_cast<int>(oid)))
      continue;
    if (oid >= obs_to_catalog_.size() || obs_to_catalog_[oid] < 0 ||
        catalog_.observation_id(obs_to_catalog_[oid]) != static_cast<int>(oid) ||
        !is_registered(ctx, ctx.store->obs_image_index(static_cast<int>(oid)))) {
      LOG(ERROR) << "Incremental track validation failed for observation " << oid;
      return false;
    }
  }
  return true;
}

int IncrementalTrackStrategy::inlier_grid_coverage(const TrackContext&, const PoseTrial& trial,
                                                   int width, int height) const {
  if (width <= 0 || height <= 0 || trial.correspondences.size() != trial.inlier_mask.size())
    return 0;
  std::array<bool, 16> cells{};
  for (size_t i = 0; i < trial.correspondences.size(); ++i) {
    const auto& c = trial.correspondences[i];
    if (!trial.inlier_mask[i] || !std::isfinite(c.u) || !std::isfinite(c.v) || c.u < 0 || c.v < 0 ||
        c.u >= static_cast<float>(width) || c.v >= static_cast<float>(height))
      continue;
    const int col = std::min(3, static_cast<int>(c.u / static_cast<float>(width) * 4));
    const int row = std::min(3, static_cast<int>(c.v / static_cast<float>(height) * 4));
    cells[static_cast<size_t>(row * 4 + col)] = true;
  }
  return static_cast<int>(std::count(cells.begin(), cells.end(), true));
}

} // namespace sfm
} // namespace insight
