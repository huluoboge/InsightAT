#include "calibrated_pinhole_geometry.h"

#include "../camera/camera_utils.h"
#include "track_mode.h"
#include "two_view_reconstruction.h"

#include <PoseLib/robust.h>
#include <PoseLib/robust/bundle.h>
#include <PoseLib/robust/ransac_impl.h>
#include <PoseLib/robust/sampling.h>
#include <PoseLib/robust/utils.h>
#include <PoseLib/solvers/relpose_5pt.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace insight {
namespace sfm {
namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& t) {
  Eigen::Matrix3d s;
  s << 0, -t.z(), t.y(), t.z(), 0, -t.x(), -t.y(), t.x(), 0;
  return s;
}

bool same_camera(const camera::Intrinsics& a, const camera::Intrinsics& b) {
  return a.model == b.model && a.fx == b.fx && a.fy == b.fy && a.cx == b.cx && a.cy == b.cy &&
         a.width == b.width && a.height == b.height && a.k1 == b.k1 && a.k2 == b.k2 &&
         a.k3 == b.k3 && a.k4 == b.k4 && a.p1 == b.p1 && a.p2 == b.p2 && a.theta_max == b.theta_max;
}

// The fixed-point inverse used by the default camera path can diverge for
// strong barrel distortion. Solve the same Brown model with damped Newton.
bool inverse_brown(const camera::Intrinsics& K, const Eigen::Vector2d& pixel,
                   Eigen::Vector3d* bearing) {
  if (!K.is_valid() || !pixel.allFinite())
    return false;
  Eigen::Vector2d x((pixel.x() - K.cx) / K.fx, (pixel.y() - K.cy) / K.fy);
  for (int i = 0; i < 50; ++i) {
    Eigen::Vector2d projected;
    Eigen::Matrix<double, 2, 3> jp;
    if (!camera::project_camera_point_with_jacobian(K, Eigen::Vector3d(x.x(), x.y(), 1),
                                                    &projected, &jp))
      return false;
    const Eigen::Vector2d error = projected - pixel;
    if (error.norm() <= 1e-9) {
      *bearing = Eigen::Vector3d(x.x(), x.y(), 1).normalized();
      return bearing->allFinite();
    }
    const Eigen::Matrix2d j = jp.leftCols<2>();
    const double det = j.determinant();
    if (!std::isfinite(det) || std::abs(det) < 1e-12)
      return false;
    const Eigen::Vector2d step = j.inverse() * error;
    double scale = 1.0;
    bool accepted = false;
    for (int line = 0; line < 10; ++line) {
      const Eigen::Vector2d candidate = x - scale * step;
      Eigen::Vector2d q;
      if (candidate.allFinite() &&
          camera::project_camera_point(K, Eigen::Vector3d(candidate.x(), candidate.y(), 1), &q) &&
          (q - pixel).norm() < error.norm()) {
        x = candidate;
        accepted = true;
        break;
      }
      scale *= 0.5;
    }
    if (!accepted)
      return false;
  }
  return false;
}

bool inverse_camera(const camera::Intrinsics& K, const Eigen::Vector2d& pixel,
                    Eigen::Vector3d* bearing) {
  if (K.model == camera::CameraModelType::kBrownConrady)
    return inverse_brown(K, pixel, bearing);
  return camera::pixel_to_bearing(K, pixel, bearing);
}

double camera_change_pixels(const camera::Intrinsics& a, const camera::Intrinsics& b) {
  if (a.model != b.model || a.width != b.width || a.height != b.height || !b.is_valid())
    return std::numeric_limits<double>::infinity();
  double change = 0.0;
  for (int y = 0; y <= 4; ++y) {
    for (int x = 0; x <= 4; ++x) {
      const Eigen::Vector2d p(a.width * x / 4.0, a.height * y / 4.0);
      Eigen::Vector3d ra, rb;
      const bool oka = inverse_camera(a, p, &ra);
      const bool okb = inverse_camera(b, p, &rb);
      if (oka != okb)
        return std::numeric_limits<double>::infinity();
      if (!oka)
        continue;
      Eigen::Vector2d projected;
      if (!camera::bearing_to_pixel(a, rb, &projected))
        return std::numeric_limits<double>::infinity();
      change = std::max(change, (projected - p).norm());
    }
  }
  return change;
}

poselib::RelativePoseOptions options(float threshold_px, int iterations) {
  poselib::RelativePoseOptions opt;
  if (sfm_random_seed() >= 0)
    opt.ransac.seed = static_cast<unsigned long>(sfm_random_seed());
  opt.max_error = std::max(0.25f, threshold_px);
  opt.ransac.max_iterations = static_cast<size_t>(std::max(100, iterations));
  opt.ransac.min_iterations =
      static_cast<size_t>(std::min(std::max(50, iterations / 4), std::max(100, iterations)));
  opt.bundle.max_iterations = 25;
  opt.bundle.loss_type = poselib::BundleOptions::CAUCHY;
  opt.bundle.loss_scale = std::max(1.0f, threshold_px);
  return opt;
}

using Jac = Eigen::Matrix<double, 3, 2>;

struct ValidRays {
  std::vector<Eigen::Vector3d> d1, d2;
  std::vector<Jac> m1, m2;
  std::vector<Eigen::Vector2d> n1, n2;
};

ValidRays valid_rays(const CalibratedPairRays& rays) {
  ValidRays v;
  const size_t n = std::min(rays.first.size(), rays.second.size());
  v.d1.reserve(n);
  v.d2.reserve(n);
  v.m1.reserve(n);
  v.m2.reserve(n);
  v.n1.reserve(n);
  v.n2.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    if (!rays.first[i].valid || !rays.second[i].valid)
      continue;
    v.d1.push_back(rays.first[i].bearing);
    v.d2.push_back(rays.second[i].bearing);
    v.m1.push_back(rays.first[i].jacobian);
    v.m2.push_back(rays.second[i].jacobian);
    v.n1.push_back(rays.first[i].normalized);
    v.n2.push_back(rays.second[i].normalized);
  }
  return v;
}

// Same model generation, scoring and refinement as PoseLib's camera-aware estimator.
class CachedRelativePoseEstimator {
public:
  CachedRelativePoseEstimator(const poselib::RelativePoseOptions& opt, const ValidRays& v)
      : num_data(v.d1.size()), opt_(opt), v_(v), sampler_(num_data, sample_sz, opt.ransac),
        x1_(sample_sz), x2_(sample_sz), sample_(sample_sz) {}

  void generate_models(std::vector<poselib::CameraPose>* models) {
    models->clear();
    sampler_.generate_sample(&sample_);
    for (size_t k = 0; k < sample_sz; ++k) {
      x1_[k] = v_.d1[sample_[k]];
      x2_[k] = v_.d2[sample_[k]];
    }
    poselib::relpose_5pt(x1_, x2_, models);
  }

  double score_model(const poselib::CameraPose& pose, size_t* inlier_count) const {
    return poselib::compute_tangent_sampson_msac_score(
        pose, v_.d1, v_.d2, v_.m1, v_.m2, opt_.max_error * opt_.max_error, inlier_count);
  }

  void refine_model(poselib::CameraPose* pose) const {
    poselib::BundleOptions bundle;
    bundle.loss_type = poselib::BundleOptions::LossType::TRUNCATED;
    bundle.loss_scale = opt_.max_error;
    bundle.max_iterations = 25;
    poselib::refine_relpose(v_.d1, v_.d2, v_.m1, v_.m2, pose, bundle);
  }

  const size_t sample_sz = 5;
  const size_t num_data;

private:
  const poselib::RelativePoseOptions& opt_;
  const ValidRays& v_;
  poselib::RandomSampler sampler_;
  std::vector<Eigen::Vector3d> x1_, x2_;
  std::vector<size_t> sample_;
};

bool finish(const poselib::CameraPose& pose, const CalibratedPairRays& rays, float threshold,
            CalibratedFisheyeRelativePose* out) {
  out->R = pose.R();
  out->t = pose.t;
  out->E = skew(out->t) * out->R;
  if (!out->E.allFinite() || !out->R.allFinite() || !out->t.allFinite()) {
    *out = CalibratedFisheyeRelativePose{};
    return false;
  }
  out->inlier_mask = calibrated_pair_mask(out->E, rays, threshold);
  out->num_inliers =
      static_cast<int>(std::count(out->inlier_mask.begin(), out->inlier_mask.end(), uint8_t{1}));
  out->ok = out->num_inliers > 0;
  return out->ok;
}

} // namespace

Eigen::Matrix3d calibrated_matrix_from_array(const float m[9]) {
  Eigen::Matrix3d out;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      out(r, c) = m[r * 3 + c];
  return out;
}

void calibrated_matrix_to_array(const Eigen::Matrix3d& m, float out[9]) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      out[r * 3 + c] = static_cast<float>(m(r, c));
}

bool calibrated_pinhole_cameras_ready(const std::vector<camera::Intrinsics>& cameras,
                                      std::string* reason) {
  if (cameras.empty()) {
    if (reason)
      *reason = "--calibrated-pinhole requires an image list with camera intrinsics";
    return false;
  }
  for (size_t i = 0; i < cameras.size(); ++i) {
    if (!cameras[i].is_valid() || cameras[i].model != camera::CameraModelType::kBrownConrady) {
      if (reason)
        *reason = "--calibrated-pinhole requires valid pinhole/Brown intrinsics for every image; "
                  "image " +
                  std::to_string(i) + " is invalid or uses another camera model";
      return false;
    }
  }
  return true;
}

bool bearing_cameras_ready(const std::vector<camera::Intrinsics>& cameras, std::string* reason) {
  if (cameras.empty()) {
    if (reason)
      *reason = "--bearing-cuda requires an image list with camera intrinsics";
    return false;
  }
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& K = cameras[i];
    if (!K.is_valid() || (K.model != camera::CameraModelType::kBrownConrady &&
                          K.model != camera::CameraModelType::kOpenCVFisheye)) {
      if (reason)
        *reason = "--bearing-cuda requires valid pinhole/Brown or fisheye intrinsics for every "
                  "image; image " + std::to_string(i) + " is invalid or uses another camera model";
      return false;
    }
  }
  return true;
}

CalibratedFeatureRay map_calibrated_feature(const camera::Intrinsics& K,
                                            const Eigen::Vector2d& pixel) {
  CalibratedFeatureRay out;
  out.pixel = pixel;
  if (!pixel.allFinite() || !inverse_camera(K, pixel, &out.bearing) ||
      !out.bearing.allFinite())
    return out;
  if (K.model == camera::CameraModelType::kBrownConrady) {
    if (out.bearing.z() <= 1e-12)
      return out;
    out.normalized = out.bearing.head<2>() / out.bearing.z();
  }
  Eigen::Vector2d projected;
  Eigen::Matrix<double, 2, 3> jp;
  if (!camera::project_camera_point_with_jacobian(K, out.bearing, &projected, &jp))
    return out;
  const Eigen::Matrix2d b = jp * jp.transpose();
  const double det = b.determinant();
  if (!std::isfinite(det) || std::abs(det) < 1e-18)
    return out;
  out.jacobian = jp.transpose() * b.inverse();
  out.valid = out.jacobian.allFinite() && out.normalized.allFinite();
  return out;
}

void CalibratedFeatureCache::update_camera(uint32_t image, const camera::Intrinsics& K) {
  Shard& s = shards_[image % shards_.size()];
  std::lock_guard<std::mutex> lock(s.mutex);
  ImageCache& c = s.images[image];
  if (!c.initialized) {
    c.initialized = true;
    c.camera = K;
    return;
  }
  if (same_camera(c.camera, K))
    return;
  if (camera_change_pixels(c.camera, K) > kRefreshPixels) {
    c.features.clear();
    c.coordinates.clear();
    c.camera = K;
    ++s.stats.invalidations;
  }
}

CalibratedFeatureRay CalibratedFeatureCache::get(uint32_t image, int feature,
                                                 const Eigen::Vector2d& pixel,
                                                 const camera::Intrinsics& K) {
  Shard& s = shards_[image % shards_.size()];
  std::lock_guard<std::mutex> lock(s.mutex);
  ImageCache& c = s.images[image];
  if (!c.initialized) {
    c.initialized = true;
    c.camera = K;
  } else if (!same_camera(c.camera, K) && camera_change_pixels(c.camera, K) > kRefreshPixels) {
    c.features.clear();
    c.coordinates.clear();
    c.camera = K;
    ++s.stats.invalidations;
  }
  auto lookup = [&](auto& map, auto key) -> CalibratedFeatureRay {
    auto it = map.find(key);
    if (it != map.end() && it->second.pixel == pixel) {
      ++s.stats.hits;
      return it->second;
    }
    ++s.stats.misses;
    CalibratedFeatureRay ray = map_calibrated_feature(c.camera, pixel);
    map[key] = ray;
    return ray;
  };
  if (feature >= 0)
    return lookup(c.features, static_cast<uint32_t>(feature));
  const float x = static_cast<float>(pixel.x()), y = static_cast<float>(pixel.y());
  uint32_t bx = 0, by = 0;
  std::memcpy(&bx, &x, sizeof(bx));
  std::memcpy(&by, &y, sizeof(by));
  return lookup(c.coordinates, (static_cast<uint64_t>(bx) << 32) | by);
}

CalibratedPairRays CalibratedFeatureCache::pair(uint32_t image1, uint32_t image2,
                                                const std::vector<float>& coords, int num_matches,
                                                const std::vector<uint16_t>& indices,
                                                const camera::Intrinsics& K1,
                                                const camera::Intrinsics& K2) {
  CalibratedPairRays out;
  if (num_matches <= 0 || coords.size() < static_cast<size_t>(num_matches) * 4)
    return out;
  const size_t n = static_cast<size_t>(num_matches);
  const bool indexed = indices.size() == n * 2;
  out.first.resize(n);
  out.second.resize(n);
  update_camera(image1, K1);
  update_camera(image2, K2);

  // Fill one image at a time under a single lock.
  auto fill = [&](uint32_t image, int side, std::vector<CalibratedFeatureRay>* dst) {
    Shard& s = shards_[image % shards_.size()];
    std::lock_guard<std::mutex> lock(s.mutex);
    ImageCache& c = s.images[image];
    for (size_t i = 0; i < n; ++i) {
      const Eigen::Vector2d p(coords[i * 4 + side * 2], coords[i * 4 + side * 2 + 1]);
      auto lookup = [&](auto& map, auto key) {
        auto inserted = map.try_emplace(key);
        CalibratedFeatureRay& ray = inserted.first->second;
        if (!inserted.second && ray.pixel == p) {
          ++s.stats.hits;
        } else {
          ++s.stats.misses;
          ray = map_calibrated_feature(c.camera, p);
        }
        (*dst)[i] = ray;
      };
      if (indexed) {
        lookup(c.features, static_cast<uint32_t>(indices[i * 2 + side]));
      } else {
        const float x = coords[i * 4 + side * 2], y = coords[i * 4 + side * 2 + 1];
        uint32_t bx = 0, by = 0;
        std::memcpy(&bx, &x, sizeof(bx));
        std::memcpy(&by, &y, sizeof(by));
        lookup(c.coordinates, (static_cast<uint64_t>(bx) << 32) | by);
      }
    }
  };
  fill(image1, 0, &out.first);
  fill(image2, 1, &out.second);
  return out;
}

CalibratedCacheStats CalibratedFeatureCache::stats() const {
  CalibratedCacheStats total;
  for (const auto& s : shards_) {
    std::lock_guard<std::mutex> lock(s.mutex);
    total.hits += s.stats.hits;
    total.misses += s.stats.misses;
    total.invalidations += s.stats.invalidations;
  }
  return total;
}

std::vector<uint8_t> calibrated_pair_mask(const Eigen::Matrix3d& E, const CalibratedPairRays& rays,
                                          double threshold_px) {
  const size_t n = std::min(rays.first.size(), rays.second.size());
  std::vector<uint8_t> mask(n, 0);
  if (!E.allFinite())
    return mask;
  const double t2 = threshold_px * threshold_px;
  for (size_t i = 0; i < n; ++i) {
    const auto& a = rays.first[i];
    const auto& b = rays.second[i];
    if (!a.valid || !b.valid)
      continue;
    const Eigen::Vector3d ex1 = E * a.bearing;
    const Eigen::Vector3d etx2 = E.transpose() * b.bearing;
    const double r = b.bearing.dot(ex1);
    const Eigen::Vector2d g1 = a.jacobian.transpose() * etx2;
    const Eigen::Vector2d g2 = b.jacobian.transpose() * ex1;
    const double den = g1.squaredNorm() + g2.squaredNorm();
    if (std::isfinite(r) && std::isfinite(den) && den > 1e-18 && r * r / den <= t2)
      mask[i] = 1;
  }
  return mask;
}

bool estimate_cached_calibrated_pose(const CalibratedPairRays& rays, float threshold_px,
                                     int iterations, CalibratedFisheyeRelativePose* out) {
  if (!out)
    return false;
  *out = CalibratedFisheyeRelativePose{};
  const ValidRays v = valid_rays(rays);
  out->num_valid_rays = static_cast<int>(v.d1.size());
  if (v.d1.size() < 5)
    return false;
  const auto opt = options(threshold_px, iterations);
  poselib::CameraPose pose;
  CachedRelativePoseEstimator estimator(opt, v);
  poselib::ransac(estimator, opt.ransac, &pose);
  const bool ok = finish(pose, rays, threshold_px, out);
  out->num_valid_rays = static_cast<int>(v.d1.size());
  return ok;
}

bool recover_calibrated_pose_from_fundamental(const CalibratedPairRays& rays,
                                              const camera::Intrinsics& K1,
                                              const camera::Intrinsics& K2, float threshold_px,
                                              int iterations, CalibratedFisheyeRelativePose* out) {
  if (!out)
    return false;
  *out = CalibratedFisheyeRelativePose{};
  const ValidRays v = valid_rays(rays);
  out->num_valid_rays = static_cast<int>(v.d1.size());
  if (v.d1.size() < 8)
    return false;

  const double f1 = std::sqrt(K1.fx * K1.fy);
  const double f2 = std::sqrt(K2.fx * K2.fy);
  std::vector<poselib::Point2D> p1(v.n1.size()), p2(v.n2.size());
  for (size_t i = 0; i < v.n1.size(); ++i) {
    p1[i] = v.n1[i] * f1;
    p2[i] = v.n2[i] * f2;
  }
  auto opt = options(threshold_px, iterations);
  Eigen::Matrix3d F = Eigen::Matrix3d::Zero();
  std::vector<char> inliers;
  const auto stats = poselib::estimate_fundamental(p1, p2, opt, &F, &inliers);
  if (stats.num_inliers < 8 || !F.allFinite() || F.norm() == 0.0)
    return false;

  Eigen::Matrix3d s1 = Eigen::Vector3d(f1, f1, 1.0).asDiagonal();
  Eigen::Matrix3d s2 = Eigen::Vector3d(f2, f2, 1.0).asDiagonal();
  const Eigen::Matrix3d candidate = s2 * F * s1;
  if (!candidate.allFinite() || candidate.norm() == 0.0)
    return false;
  const Eigen::Matrix3d E = enforce_essential(candidate);
  if (!E.allFinite())
    return false;

  const auto initial_mask = calibrated_pair_mask(E, rays, threshold_px);
  std::vector<Eigen::Vector3d> a, b;
  for (size_t i = 0; i < initial_mask.size(); ++i) {
    if (initial_mask[i]) {
      a.push_back(rays.first[i].bearing);
      b.push_back(rays.second[i].bearing);
    }
  }
  if (a.size() < 5)
    return false;
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  if (decompose_essential_bearings(E, a, b, R, t) < 5)
    return false;
  poselib::CameraPose pose(R, t);
  CalibratedFisheyeRelativePose initial;
  finish(pose, rays, threshold_px, &initial);

  std::vector<Eigen::Vector3d> d1, d2;
  std::vector<Jac> m1, m2;
  for (size_t i = 0; i < initial.inlier_mask.size(); ++i) {
    if (initial.inlier_mask[i]) {
      d1.push_back(rays.first[i].bearing);
      d2.push_back(rays.second[i].bearing);
      m1.push_back(rays.first[i].jacobian);
      m2.push_back(rays.second[i].jacobian);
    }
  }
  if (d1.size() >= 5) {
    poselib::CameraPose refined = pose;
    poselib::refine_relpose(d1, d2, m1, m2, &refined, opt.bundle);
    finish(refined, rays, threshold_px, out);
  }
  if (initial.num_inliers > out->num_inliers)
    *out = std::move(initial);
  out->num_valid_rays = static_cast<int>(v.d1.size());
  return out->ok;
}

} // namespace sfm
} // namespace insight
