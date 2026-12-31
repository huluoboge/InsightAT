// Internal trajectory solver for scripts/imu_fusion.py.
#include <algorithm>
#include <array>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include <iostream>
#include <vector>

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <nlohmann/json.hpp>

namespace {
using Json = nlohmann::json;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
template <typename T> using V = Eigen::Matrix<T, 3, 1>;
template <typename T> using Q = Eigen::Quaternion<T>;

Vec vec(const Json& a) {
  return {a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()};
}

Mat mat(const Json& a) {
  Mat m;
  for (int i = 0; i < 3; ++i)
    m.row(i) = vec(a.at(i)).transpose();
  return m;
}

template <typename T> Q<T> corrected(const Quat& q, const T* delta) {
  T d[4];
  ceres::AngleAxisToQuaternion(delta, d);
  return q.cast<T>() * Q<T>(d[0], d[1], d[2], d[3]);
}

// Local rotation correction, IMU position and velocity in world coordinates.
// Global block contains gravity, gyro bias correction, accel bias and scale.
struct Visual {
  Quat q;
  Vec center, lever;
  template <typename T> bool operator()(const T* x, const T* g, T* out) const {
    Eigen::Map<V<T>> angle(out), pos(out + 3);
    angle = V<T>(x) / T(.003);
    pos = (V<T>(x + 3) - corrected(q, x) * lever.cast<T>() - g[9] * center.cast<T>()) / T(.005);
    return true;
  }
};

struct Motion {
  Quat first, second, delta;
  Vec dv, dp;
  Mat jv, jp;
  double dt;
  Mat gv = Mat::Zero(), gp = Mat::Zero();
  Vec dr_dt = Vec::Zero(), dv_dt = Vec::Zero(), dp_dt = Vec::Zero();
  bool joint_bias = false;
  double gyro_noise = .003, accel_noise = .04;
  template <typename T> bool operator()(const T* a, const T* b, const T* g, T* out) const {
    const Q<T> inv = corrected(first, a).conjugate();
    const Q<T> error = delta.cast<T>().conjugate() * inv * corrected(second, b);
    const T h(dt), root(std::sqrt(dt));
    Eigen::Map<V<T>> angle(out), vel(out + 3), pos(out + 6);
    const V<T> gravity(g), bg(g + 3), ba(g + 6);
    // First-order gyro correction around the robust sequence bias.
    V<T> correction = h * bg;
    if (joint_bias)
      correction = delta.conjugate().cast<T>() * (jv.cast<T>() * bg);
    if (joint_bias)
      correction -= g[9] * dr_dt.cast<T>();
    angle = (T(error.w() < T(0) ? -2 : 2) * error.vec() + correction) / (T(gyro_noise) * root);
    V<T> measured = dv.cast<T>() - jv.cast<T>() * ba + gv.cast<T>() * bg;
    V<T> displacement = dp.cast<T>() - jp.cast<T>() * ba + gp.cast<T>() * bg;
    if (joint_bias) {
      measured += g[9] * dv_dt.cast<T>() + g[10] * dv.cast<T>();
      displacement += g[9] * dp_dt.cast<T>() + g[10] * dp.cast<T>();
    }
    const V<T> predicted = inv * (V<T>(b + 6) - V<T>(a + 6) - h * gravity);
    vel = (predicted - measured) / (T(accel_noise) * root);
    // Remove position/velocity correlation of integrated white acceleration.
    const V<T> travel =
        inv * (V<T>(b + 3) - V<T>(a + 3) - h * V<T>(a + 6) - T(.5) * h * h * gravity);
    pos = (travel - displacement - T(.5) * h * (predicted - measured)) /
          (T(accel_noise / std::sqrt(12.)) * h * root);
    return true;
  }
};

struct Prior {
  template <typename T> bool operator()(const T* g, T* out) const {
    out[0] = (V<T>(g).norm() - T(9.81)) / T(.01);
    for (int i = 0; i < 3; ++i) {
      out[1 + i] = g[3 + i] / T(.03);
      out[4 + i] = g[6 + i] / T(.2);
    }
    return true;
  }
};

#include "imu_joint.h"

Json solve(const Json& input) {
  const auto& centers = input.at("centers");
  const size_t n = centers.size();
  if (n < 2 || input.at("edges").size() != n - 1)
    throw std::runtime_error("invalid trajectory");
  std::vector<std::array<double, 9>> states(n);
  std::array<double, 10> global{};
  double* g = global.data();
  Eigen::Map<Vec> gravity(g);
  gravity = vec(input.at("gravity"));
  const double scale = input.at("scale").get<double>();
  g[9] = scale;
  ceres::Problem problem;
  problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Prior, 7, 10>(new Prior), nullptr, g);
  if (input.at("mono").get<bool>()) {
    problem.SetParameterLowerBound(g, 9, .7 * scale);
    problem.SetParameterUpperBound(g, 9, 1.3 * scale);
  } else {
    problem.SetManifold(g, new ceres::SubsetManifold(10, {9}));
  }
  const Vec lever = vec(input.at("lever"));
  Quat previous = Quat::Identity();
  for (size_t i = 0; i < n; ++i) {
    const Vec c = vec(centers.at(i));
    const Quat q(mat(input.at("rotations").at(i)));
    double* x = states[i].data();
    Eigen::Map<Vec> position(x + 3);
    position = scale * c + q * lever;
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<Visual, 6, 9, 10>(new Visual{q, c, lever}),
        new ceres::HuberLoss(3.), x, g);
    if (i > 0) {
      const auto& e = input.at("edges").at(i - 1);
      const double dt = e.at(0).get<double>();
      if (!(dt > 0 && dt < .501))
        throw std::runtime_error("invalid interval");
      double* a = states[i - 1].data();
      Eigen::Map<Vec> va(a + 6), vb(x + 6);
      va = (position - Vec(a + 3) - previous * vec(e.at(3))) / dt - .5 * dt * gravity;
      vb = va + previous * vec(e.at(2)) + dt * gravity;
      auto* motion =
          new Motion{previous,     q, Quat(mat(e.at(1))), vec(e.at(2)), vec(e.at(3)), mat(e.at(4)),
                     mat(e.at(5)), dt};
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Motion, 9, 9, 9, 10>(motion),
                               new ceres::HuberLoss(5.), a, x, g);
    }
    previous = q;
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.max_num_iterations = 40;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable() || summary.termination_type != ceres::CONVERGENCE ||
      std::abs(g[9] / scale - 1) > .299 || std::abs(gravity.norm() - 9.81) > .1)
    throw std::runtime_error("unstable inertial solution: " + summary.BriefReport());
  Json result = {{"states", states},
                 {"scale", g[9]},
                 {"gravity", {g[0], g[1], g[2]}},
                 {"gyro_delta", {g[3], g[4], g[5]}},
                 {"accel_bias", {g[6], g[7], g[8]}}};
  if (input.contains("model"))
    joint(input, states, g, result);
  return result;
}
} // namespace

int main() {
  try {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
#endif
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::string line;
    std::getline(std::cin, line);
    std::cout << solve(Json::parse(line)) << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
