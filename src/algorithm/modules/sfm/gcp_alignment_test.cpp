#include "gcp_alignment.h"

#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <vector>

using insight::sfm::Sim3;
using insight::sfm::Sim3RansacOptions;
using insight::sfm::Sim3RansacResult;

namespace {

int g_fails = 0;

void expect(bool cond, const char* msg) {
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    ++g_fails;
  }
}

} // namespace

int main() {
  Sim3 truth;
  truth.scale = 2.5;
  truth.rotation = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  truth.translation = Eigen::Vector3d(10.0, -4.0, 1.5);

  std::vector<Eigen::Vector3d> src = {
      {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 0.2}, {0.4, -0.3, 0.8}};
  std::vector<Eigen::Vector3d> dst;
  for (const auto& p : src)
    dst.push_back(truth.transform_point(p));

  Sim3 estimated;
  expect(insight::sfm::estimate_sim3_umeyama(src, dst, &estimated), "umeyama succeeds");
  expect(std::abs(estimated.scale - truth.scale) < 1e-9, "umeyama scale");
  expect((estimated.rotation - truth.rotation).norm() < 1e-8, "umeyama rotation");
  expect((estimated.translation - truth.translation).norm() < 1e-8, "umeyama translation");

  dst[5] += Eigen::Vector3d(20, 20, 20);
  Sim3RansacOptions opt;
  opt.inlier_threshold = 1e-4;
  opt.seed = 7;
  Sim3RansacResult ransac;
  expect(insight::sfm::ransac_sim3(src, dst, opt, &ransac), "ransac succeeds");
  expect(ransac.num_inliers >= 5, "ransac rejects outlier");
  expect(std::abs(ransac.sim3.scale - truth.scale) < 1e-6, "ransac scale");

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d C(1, 2, 3);
  insight::sfm::apply_sim3_to_camera(truth, &R, &C);
  expect((C - truth.transform_point(Eigen::Vector3d(1, 2, 3))).norm() < 1e-12, "camera centre");

  if (g_fails) {
    std::cerr << g_fails << " failures\n";
    return 1;
  }
  std::cout << "gcp_alignment tests passed\n";
  return 0;
}
