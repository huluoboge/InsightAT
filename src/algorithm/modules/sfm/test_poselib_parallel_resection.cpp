// Concurrent PoseLib dry runs must agree with serial solves and leave the map intact.
#include "resection.h"
#include "../camera/camera_utils.h"

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <random>
#include <vector>

using namespace insight;

struct Result {
  bool ok = false;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  int inliers = 0;
  double rmse = 0.0;
  std::vector<int> obs;
  std::vector<char> mask;
};

int main() {
  constexpr int kImages = 8;
  constexpr int kPoints = 600;
  sfm::TrackStore store;
  store.set_num_images(kImages);
  std::vector<camera::Intrinsics> cameras(kImages);
  std::vector<Eigen::Matrix3d> rotations(kImages);
  std::vector<Eigen::Vector3d> translations(kImages);
  for (int im = 0; im < kImages; ++im) {
    auto& K = cameras[im];
    K.fx = K.fy = 1200.0;
    K.cx = 800.0;
    K.cy = 600.0;
    K.width = 1600;
    K.height = 1200;
    // Exercise both resection paths against the same shared track data.
    K.k1 = im % 2 ? -0.04 : 0.0;
    K.k2 = im % 2 ? 0.003 : 0.0;
    rotations[im] = Eigen::AngleAxisd(0.015 * im, Eigen::Vector3d::UnitY()).toRotationMatrix();
    translations[im] = -rotations[im] * Eigen::Vector3d(0.15 * im, 0.0, 0.0);
  }
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> xy(-2.5, 2.5), depth(8.0, 15.0);
  std::uniform_real_distribution<double> pixel_x(0.0, 1600.0), pixel_y(0.0, 1200.0);
  std::normal_distribution<double> noise(0.0, 0.1);
  for (int pt = 0; pt < kPoints; ++pt) {
    const Eigen::Vector3f X(static_cast<float>(xy(rng)), static_cast<float>(xy(rng)),
                            static_cast<float>(depth(rng)));
    const int tid = store.add_track(X.x(), X.y(), X.z());
    store.set_track_xyz(tid, X.x(), X.y(), X.z());
    for (int im = 0; im < kImages; ++im) {
      if (im == 7 && pt >= 10)
        continue; // Insufficient-correspondence failure, alongside an actual RANSAC failure.
      const auto& K = cameras[im];
      const Eigen::Vector3d p = rotations[im] * X.cast<double>() + translations[im];
      double xd, yd;
      camera::apply_distortion(p.x() / p.z(), p.y() / p.z(), K, &xd, &yd);
      double u = K.fx * xd + K.cx + noise(rng);
      double v = K.fy * yd + K.cy + noise(rng);
      if (im == 6 || pt % 5 == 0) {
        u = pixel_x(rng);
        v = pixel_y(rng);
      }
      store.add_observation(tid, im, pt, static_cast<float>(u), static_cast<float>(v));
    }
  }
  // Include deleted observations, so concurrent extraction also exercises validity filtering.
  store.mark_observation_deleted(1);
  store.clear_dirty_sets();
  const auto obs_epoch = store.obs_epoch();
  const auto xyz_epoch = store.xyz_epoch();
  const auto registration_epoch = store.registration_epoch();
  const auto tri_epoch = store.tri_status_epoch();
  const int valid_obs = store.num_valid_observations();

  sfm::set_resection_backend(sfm::ResectionBackend::kPoseLib);
  auto solve = [&](int im) {
    Result r;
    r.ok = sfm::resection_single_image(cameras[im], store, im, &r.R, &r.t, 30, 4.0,
                                      &r.inliers, &r.rmse, 0.0, false, &r.obs, &r.mask);
    return r;
  };
  const auto t0 = std::chrono::steady_clock::now();
  std::vector<Result> serial;
  for (int im = 0; im < kImages; ++im)
    serial.push_back(solve(im));
  const auto t1 = std::chrono::steady_clock::now();
  for (int repeat = 0; repeat < 3; ++repeat) {
    std::vector<std::future<Result>> workers;
    for (int im = 0; im < kImages; ++im)
      workers.push_back(std::async(std::launch::async, solve, im));
    for (int im = 0; im < kImages; ++im) {
      const Result actual = workers[im].get();
      const Result& expected = serial[im];
      if (actual.ok != expected.ok || actual.inliers != expected.inliers ||
          actual.obs != expected.obs || actual.mask != expected.mask ||
          (actual.R - expected.R).norm() > 1e-12 ||
          (actual.t - expected.t).norm() > 1e-12 ||
          (actual.ok && std::abs(actual.rmse - expected.rmse) > 1e-12)) {
        std::cerr << "Serial/parallel mismatch for image " << im << '\n';
        return 1;
      }
      if (actual.ok != (im < 6) ||
          (actual.ok && (actual.inliers < 450 || actual.rmse > 0.5 ||
                         (actual.R - rotations[im]).norm() > 0.005 ||
                         (actual.t - translations[im]).norm() > 0.05))) {
        std::cerr << "Unexpected pose quality for image " << im << '\n';
        return 1;
      }
    }
  }
  if (store.obs_epoch() != obs_epoch || store.xyz_epoch() != xyz_epoch ||
      store.registration_epoch() != registration_epoch || store.tri_status_epoch() != tri_epoch ||
      store.num_valid_observations() != valid_obs || store.num_triangulated_tracks() != kPoints ||
      store.is_obs_valid(1)) {
    std::cerr << "Dry-run resection modified the shared map\n";
    return 1;
  }
  std::vector<int> dirty;
  if (store.consume_dirty_tracks(&dirty) != 0 || store.consume_dirty_images(&dirty) != 0) {
    std::cerr << "Dry-run resection dirtied tracks/images\n";
    return 1;
  }
  const auto t2 = std::chrono::steady_clock::now();
  std::cout << "PASS: serial/parallel poses and masks match; shared map unchanged. Serial="
            << std::chrono::duration<double, std::milli>(t1 - t0).count()
            << "ms, parallel mean="
            << std::chrono::duration<double, std::milli>(t2 - t1).count() / 3.0 << "ms\n";
  return 0;
}
