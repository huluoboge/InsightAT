#include "bundle_adjustment_analytic.h"

#include <cmath>
#include <iostream>
#include <vector>

using insight::camera::Intrinsics;
using namespace insight::sfm;

namespace {

int g_fails = 0;

void expect(bool cond, const char* msg) {
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    ++g_fails;
  }
}

bool project_pinhole(const Intrinsics& K, const Eigen::Matrix3d& R, const Eigen::Vector3d& C,
                     const Eigen::Vector3d& X, double* u, double* v) {
  const Eigen::Vector3d xc = R * (X - C);
  if (xc.z() <= 1e-9)
    return false;
  *u = K.fx * (xc.x() / xc.z()) + K.cx;
  *v = K.fy * (xc.y() / xc.z()) + K.cy;
  return true;
}

} // namespace

int main() {
  Intrinsics K;
  K.fx = 800;
  K.fy = 800;
  K.cx = 400;
  K.cy = 300;
  K.width = 800;
  K.height = 600;

  std::vector<Eigen::Vector3d> points = {{0, 0, 5}, {1, 0, 5}, {0, 1, 5}, {0.4, -0.3, 5.5}};
  std::vector<Eigen::Matrix3d> Rs(2, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> Cs = {{-1.0, 0.0, 0.0}, {1.0, 0.2, 0.0}};

  BAInput input;
  input.poses_R = Rs;
  input.poses_C = Cs;
  input.points3d = points;
  input.points3d[0] += Eigen::Vector3d(0.4, -0.2, 0.3);
  input.cameras = {K};
  input.image_camera_index = {0, 0};
  input.optimize_intrinsics = false;
  input.fix_pose = {true, true};

  for (int i = 0; i < 2; ++i) {
    for (int p = 0; p < static_cast<int>(points.size()); ++p) {
      BAObservation obs;
      obs.image_index = i;
      obs.point_index = p;
      if (!project_pinhole(K, Rs[static_cast<size_t>(i)], Cs[static_cast<size_t>(i)],
                           points[static_cast<size_t>(p)], &obs.u, &obs.v)) {
        std::cerr << "projection failed\n";
        return 1;
      }
      input.observations.push_back(obs);
    }
  }

  BAControlConstraint gcp;
  gcp.point_index = 0;
  gcp.type = BAControlType::kFull;
  gcp.xyz = points[0];
  gcp.covariance = Eigen::Matrix3d::Identity() * 1e-6;
  input.control_constraints.push_back(gcp);

  BAControlConstraint check = gcp;
  check.point_index = 1;
  check.type = BAControlType::kCheck;
  check.xyz = points[1];
  input.control_constraints.push_back(check);

  BAResult result;
  expect(global_bundle_ceres(input, &result, 50) && result.success, "ceres BA with GCP");
  expect((result.points3d[0] - points[0]).norm() < 1e-3, "full GCP pulls point 0");

  BAInput horiz = input;
  horiz.points3d = points;
  horiz.points3d[2].z() += 0.8;
  horiz.control_constraints.clear();
  BAControlConstraint h;
  h.point_index = 2;
  h.type = BAControlType::kHorizontal;
  h.xyz = points[2];
  h.default_sigma = 1e-3;
  horiz.control_constraints.push_back(h);
  BAResult horiz_result;
  expect(global_bundle_ceres(horiz, &horiz_result, 50) && horiz_result.success, "horizontal BA");
  expect(std::abs(horiz_result.points3d[2].x() - points[2].x()) < 0.05, "horizontal X");
  expect(std::abs(horiz_result.points3d[2].y() - points[2].y()) < 0.05, "horizontal Y");

  BAInput vert = input;
  vert.points3d = points;
  vert.points3d[3].z() += 0.7;
  vert.control_constraints.clear();
  BAControlConstraint v;
  v.point_index = 3;
  v.type = BAControlType::kVertical;
  v.xyz = points[3];
  v.default_sigma = 1e-3;
  vert.control_constraints.push_back(v);
  BAResult vert_result;
  expect(global_bundle_ceres(vert, &vert_result, 50) && vert_result.success, "vertical BA");
  expect(std::abs(vert_result.points3d[3].z() - points[3].z()) < 0.05, "vertical Z");

  if (g_fails) {
    std::cerr << g_fails << " failures\n";
    return 1;
  }
  std::cout << "gcp BA tests passed\n";
  return 0;
}
