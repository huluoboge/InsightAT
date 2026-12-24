#include "gcp_alignment.h"

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <random>

namespace insight {
namespace sfm {

bool estimate_sim3_umeyama(const std::vector<Eigen::Vector3d>& source,
                           const std::vector<Eigen::Vector3d>& destination, Sim3* sim3) {
  if (!sim3 || source.size() != destination.size() || source.size() < 3)
    return false;

  const int n = static_cast<int>(source.size());
  Eigen::Matrix<double, 3, Eigen::Dynamic> src(3, n);
  Eigen::Matrix<double, 3, Eigen::Dynamic> dst(3, n);
  for (int i = 0; i < n; ++i) {
    src.col(i) = source[static_cast<size_t>(i)];
    dst.col(i) = destination[static_cast<size_t>(i)];
  }

  const Eigen::Matrix4d t = Eigen::umeyama(src, dst, true);
  sim3->scale = t.block<3, 3>(0, 0).col(0).norm();
  if (!(sim3->scale > 1e-12) || !std::isfinite(sim3->scale))
    return false;
  sim3->rotation = t.block<3, 3>(0, 0) / sim3->scale;
  sim3->translation = t.block<3, 1>(0, 3);
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(sim3->rotation, Eigen::ComputeFullU | Eigen::ComputeFullV);
  sim3->rotation = svd.matrixU() * svd.matrixV().transpose();
  if (sim3->rotation.determinant() < 0.0) {
    Eigen::Matrix3d u = svd.matrixU();
    u.col(2) *= -1.0;
    sim3->rotation = u * svd.matrixV().transpose();
  }
  return sim3->rotation.allFinite() && sim3->translation.allFinite();
}

bool ransac_sim3(const std::vector<Eigen::Vector3d>& source,
                 const std::vector<Eigen::Vector3d>& destination, const Sim3RansacOptions& options,
                 Sim3RansacResult* result) {
  if (!result)
    return false;
  *result = Sim3RansacResult{};
  if (source.size() != destination.size() || source.size() < 3)
    return false;

  double thresh = options.inlier_threshold;
  if (!(thresh > 0.0)) {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& p : destination)
      mean += p;
    mean /= static_cast<double>(destination.size());
    double rms = 0.0;
    for (const auto& p : destination)
      rms += (p - mean).squaredNorm();
    rms = std::sqrt(rms / static_cast<double>(destination.size()));
    thresh = std::max(1e-3, 0.02 * std::max(rms, 1e-6));
  }

  std::mt19937 rng(options.seed);
  std::uniform_int_distribution<int> dist(0, static_cast<int>(source.size()) - 1);
  Sim3 best;
  int best_inliers = 0;
  std::vector<char> best_mask(source.size(), 0);

  const int iterations = std::max(options.max_iterations, 1);
  for (int it = 0; it < iterations; ++it) {
    int i0 = dist(rng);
    int i1 = dist(rng);
    int i2 = dist(rng);
    if (i0 == i1 || i0 == i2 || i1 == i2)
      continue;
    std::vector<Eigen::Vector3d> src_s = {source[static_cast<size_t>(i0)],
                                         source[static_cast<size_t>(i1)],
                                         source[static_cast<size_t>(i2)]};
    std::vector<Eigen::Vector3d> dst_s = {destination[static_cast<size_t>(i0)],
                                         destination[static_cast<size_t>(i1)],
                                         destination[static_cast<size_t>(i2)]};
    Sim3 sample;
    if (!estimate_sim3_umeyama(src_s, dst_s, &sample))
      continue;
    int inliers = 0;
    std::vector<char> mask(source.size(), 0);
    for (size_t i = 0; i < source.size(); ++i) {
      const double err = (sample.transform_point(source[i]) - destination[i]).norm();
      if (err <= thresh) {
        mask[i] = 1;
        ++inliers;
      }
    }
    if (inliers > best_inliers) {
      best_inliers = inliers;
      best = sample;
      best_mask.swap(mask);
    }
  }

  if (best_inliers < options.min_inliers)
    return false;

  std::vector<Eigen::Vector3d> src_in;
  std::vector<Eigen::Vector3d> dst_in;
  src_in.reserve(static_cast<size_t>(best_inliers));
  dst_in.reserve(static_cast<size_t>(best_inliers));
  for (size_t i = 0; i < source.size(); ++i) {
    if (!best_mask[i])
      continue;
    src_in.push_back(source[i]);
    dst_in.push_back(destination[i]);
  }
  Sim3 refined;
  if (!estimate_sim3_umeyama(src_in, dst_in, &refined))
    return false;

  double sse = 0.0;
  int inliers = 0;
  std::vector<char> mask(source.size(), 0);
  for (size_t i = 0; i < source.size(); ++i) {
    const double err = (refined.transform_point(source[i]) - destination[i]).norm();
    if (err <= thresh) {
      mask[i] = 1;
      ++inliers;
      sse += err * err;
    }
  }
  if (inliers < options.min_inliers)
    return false;

  result->success = true;
  result->sim3 = refined;
  result->inlier_mask = std::move(mask);
  result->num_inliers = inliers;
  result->rmse = std::sqrt(sse / static_cast<double>(inliers));
  return true;
}

void apply_sim3_to_camera(const Sim3& sim3, Eigen::Matrix3d* R, Eigen::Vector3d* C) {
  if (!R || !C)
    return;
  *C = sim3.transform_point(*C);
  *R = (*R) * sim3.rotation.transpose();
}

} // namespace sfm
} // namespace insight
