// Fixed mounts. Each pose maps world points into the chosen body frame.
#include <array>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

struct Camera {
  int fish;
  double k[9], rotation[9], t[3];
};

struct Pixel {
  Camera cam;
  double u, v;
  template <typename T> bool operator()(const T* pose, const T* point, T* residual) const {
    T left[3], local[3];
    ceres::AngleAxisRotatePoint(pose, point, left);
    for (int i = 0; i < 3; ++i) {
      local[i] = T(cam.t[i]);
      for (int j = 0; j < 3; ++j)
        local[i] += T(cam.rotation[3 * i + j]) * (left[j] + pose[3 + j]);
    }
    if (local[2] <= T(1e-6))
      return false;
    T x = local[0] / local[2], y = local[1] / local[2];
    T r2 = x * x + y * y, a = x, b = y;
    const auto& k = cam.k;
    if (cam.fish) {
      T r = sqrt(r2 + T(1e-24)), theta = atan(r), q = theta * theta;
      T factor = theta / r * (1.0 + q * (k[4] + q * (k[5] + q * (k[6] + q * k[7]))));
      a = x * factor;
      b = y * factor;
    } else {
      T factor = 1.0 + r2 * (k[4] + r2 * (k[5] + r2 * k[8]));
      a = x * factor + 2.0 * k[6] * x * y + k[7] * (r2 + 2.0 * x * x);
      b = y * factor + 2.0 * k[7] * x * y + k[6] * (r2 + 2.0 * y * y);
    }
    residual[0] = k[0] * a + k[2] - u;
    residual[1] = k[1] * b + k[3] - v;
    return true;
  }
};

int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  int n, m, count;
  if (!(std::cin >> n >> m >> count) || n < 2 || m < 6 || count < 2 * m)
    return 1;
  int slots = 2;
  std::string tail;
  std::getline(std::cin, tail);
  std::istringstream header(tail);
  header >> std::ws;
  const bool multimap = !header.eof();
  if (multimap && (!(header >> slots) || slots < 2 || slots > 65536))
    return 1;
  std::vector<Camera> cameras(slots);
  for (auto& camera : cameras) {
    std::cin >> camera.fish;
    for (auto& value : camera.k)
      std::cin >> value;
    for (auto& value : camera.rotation)
      std::cin >> value;
    for (auto& value : camera.t)
      std::cin >> value;
  }
  std::vector<std::array<double, 6>> poses(n);
  std::vector<std::array<double, 3>> points(m);
  for (auto& p : poses)
    for (auto& v : p)
      std::cin >> v;
  for (auto& p : points)
    for (auto& v : p)
      std::cin >> v;
  ceres::Problem problem;
  auto* loss = new ceres::HuberLoss(1.0);
  for (int i = 0; i < count; ++i) {
    int frame, slot, id;
    double u, v;
    if (!(std::cin >> frame >> slot >> id >> u >> v) || frame < 0 || frame >= n || slot < 0 ||
        slot >= slots || id < 0 || id >= m)
      return 1;
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<Pixel, 2, 6, 3>(new Pixel{cameras[slot], u, v}), loss,
        poses[frame].data(), points[id].data());
  }
  if (!problem.HasParameterBlock(poses.front().data()))
    return 1;
  problem.SetParameterBlockConstant(poses.front().data());
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.num_threads = 6;
  options.max_num_iterations = multimap ? 50 : 18;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  std::cerr << summary.BriefReport() << "\n";
  if (!summary.IsSolutionUsable())
    return 2;
  std::cout << std::setprecision(17);
  for (const auto& p : poses)
    for (auto v : p)
      std::cout << v << " ";
  for (const auto& p : points)
    for (auto v : p)
      std::cout << v << " ";
}
