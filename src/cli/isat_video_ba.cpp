// Fixed-calibration BA worker for scripts/video_global.py. Input and output
// are whitespace-separated, in the same order as the supplied track table.
#include "algorithm/modules/camera/camera_types.h"
#include "algorithm/modules/sfm/bundle_adjustment_analytic.h"

#include <iomanip>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
  if (argc > 2 || (argc == 2 && std::string_view(argv[1]) != "--serial"))
    return 1;
  using namespace insight::sfm;
  BAInput input;
  int images, points, measurements, baseline, model = 0;
  if (!(std::cin >> images >> points >> measurements >> baseline >> input.huber_loss_delta) ||
      images < 2 || points < 1 || measurements < 2 || baseline <= 0 || baseline >= images ||
      !(input.huber_loss_delta > 0))
    return 1;
  // Older callers omit the model flag and stay on the Brown layout.
  if (std::cin.peek() != '\n' && !(std::cin >> model))
    return 1;
  if (model != 0 && model != 1)
    return 1;
  auto& c = input.cameras.emplace_back();
  if (model == 1) {
    c.model = insight::camera::CameraModelType::kOpenCVFisheye;
    if (!(std::cin >> c.fx >> c.fy >> c.cx >> c.cy >> c.k1 >> c.k2 >> c.k3 >> c.k4 >>
          c.width >> c.height) ||
        c.fx <= 0 || c.fy <= 0)
      return 1;
  } else if (!(std::cin >> c.fx >> c.fy >> c.cx >> c.cy >> c.k1 >> c.k2 >> c.p2 >> c.p1 >> c.k3 >>
               c.width >> c.height) ||
             c.fx <= 0 || c.fy <= 0) {
    // OpenCV's p1 and p2 are reversed in the native Brown model.
    return 1;
  }
  for (int i = 0; i < images; ++i) {
    auto& r = input.poses_R.emplace_back();
    for (int j = 0; j < 9; ++j)
      std::cin >> r(j / 3, j % 3);
    auto& x = input.poses_C.emplace_back();
    if (!(std::cin >> x.x() >> x.y() >> x.z()))
      return 1;
  }
  for (int i = 0; i < points; ++i) {
    auto& x = input.points3d.emplace_back();
    if (!(std::cin >> x.x() >> x.y() >> x.z()))
      return 1;
  }
  for (int i = 0; i < measurements; ++i) {
    auto& o = input.observations.emplace_back();
    if (!(std::cin >> o.image_index >> o.point_index >> o.u >> o.v) || o.image_index < 0 ||
        o.image_index >= images || o.point_index < 0 || o.point_index >= points)
      return 1;
  }
  input.num_threads = argc == 2 ? 1 : 6;
  input.image_camera_index.assign(images, 0);
  input.fix_intrinsics_flags = {kFixIntrAll};
  input.fix_pose.assign(images, false);
  input.fix_pose[0] = true;
  const double distance = (input.poses_C[baseline] - input.poses_C[0]).norm();
  if (!(distance > 0))
    return 1;
  input.camera_distance_priors.push_back({0, baseline, distance, 1.e6});
  BAResult result;
  if (!global_bundle_ceres(input, &result, 50) || !result.success)
    return 2;
  std::cout << std::setprecision(17);
  for (int i = 0; i < images; ++i) {
    for (int j = 0; j < 9; ++j)
      std::cout << result.poses_R[i](j / 3, j % 3) << ' ';
    std::cout << result.poses_C[i].transpose() << '\n';
  }
  for (const auto& x : result.points3d)
    std::cout << x.transpose() << '\n';
  return 0;
}
