// Additional factors for the offline visual-inertial solver. Included in isat_imu's
// private namespace so the loose initializer and joint BA share one motion model.
struct Mount {
  Mat rotation;
  Vec center;
  std::array<double, 9> k;
  bool fish;
};

struct Reprojection {
  const Mount* camera;
  const Quat* orientation;
  double u, v;
  template <typename T>
  bool operator()(const T* point, const T* pose, const T* correction, T* out) const {
    const V<T> body = corrected(*orientation, pose).conjugate() * (V<T>(point) - V<T>(pose + 3));
    const V<T> nominal = camera->rotation.cast<T>() * (body - camera->center.cast<T>());
    V<T> p;
    ceres::AngleAxisRotatePoint(correction, nominal.data(), p.data());
    const auto& k = camera->k;
    T x, y;
    if (camera->fish) {
      const T radius = sqrt(p.x() * p.x() + p.y() * p.y() + T(1e-24));
      const T theta = atan2(radius, p.z()), r = theta * theta;
      const T gain = theta / radius * (1. + r * (k[4] + r * (k[5] + r * (k[6] + r * k[7]))));
      x = p.x() * gain;
      y = p.y() * gain;
    } else {
      if (p.z() <= T(1e-6))
        return false;
      const T a = p.x() / p.z(), b = p.y() / p.z(), r = a * a + b * b;
      const T gain = 1. + r * (k[4] + r * (k[5] + r * k[8]));
      x = a * gain + 2. * k[6] * a * b + k[7] * (r + 2. * a * a);
      y = b * gain + 2. * k[7] * a * b + k[6] * (r + 2. * b * b);
    }
    out[0] = (k[0] * x + k[2] - u) / T(.6);
    out[1] = (k[1] * y + k[3] - v) / T(.6);
    return true;
  }
};

// A single small rotation in the secondary camera frame. Never change the baseline.
struct MountPrior {
  template <typename T> bool operator()(const T* delta, T* out) const {
    for (int i = 0; i < 3; ++i)
      out[i] = delta[i] / T(.001);
    return true;
  }
};

// Non-keyframes can span several seconds in a stationary video. Only use the
// visual localization at frames that have no reprojection factors of their own.
struct Localized {
  Visual visual;
  template <typename T> bool operator()(const T* x, const T* scale, T* out) const {
    T g[10];
    g[9] = scale[0];
    return visual(x, g, out);
  }
};

struct BiasWalk {
  double root, gyro, accel;
  template <typename T> bool operator()(const T* a, const T* b, T* out) const {
    for (int j = 0; j < 6; ++j)
      out[j] = (b[j] - a[j]) / T(root * (j < 3 ? gyro : accel));
    return true;
  }
};

struct GainPrior {
  template <typename T> bool operator()(const T* gain, T* out) const {
    out[0] = gain[0] / T(.01);
    return true;
  }
};

struct Inertial {
  Motion motion;
  template <typename T>
  bool operator()(const T* a, const T* b, const T* gravity, const T* bias, const T* clock,
                  const T* gain, T* out) const {
    T local[11];
    local[10] = gain[0];
    local[9] = clock[0];
    std::copy_n(gravity, 3, local);
    std::copy_n(bias, 6, local + 3);
    return motion(a, b, local, out);
  }
};

struct InitialPrior {
  template <typename T> bool operator()(const T* gravity, const T* bias, T* out) const {
    T local[9];
    std::copy_n(gravity, 3, local);
    std::copy_n(bias, 6, local + 3);
    return Prior{}(local, out);
  }
};

template <size_t N> std::array<double, N> read_record() {
  std::array<double, N> a;
  if (!std::cin.read(reinterpret_cast<char*>(a.data()), sizeof(double) * N) ||
      !std::all_of(a.begin(), a.end(), [](double x) { return std::isfinite(x); }))
    throw std::runtime_error("invalid binary observation stream");
  return a;
}

void joint(const Json& input, std::vector<std::array<double, 9>>& states, double* g, Json& result) {
  const size_t n = states.size();
  const auto noise = input.at("noise").get<std::array<double, 4>>();
  const auto& model = input.at("model");
  std::vector<Mount> cameras;
  for (const auto& c : model.at("cameras")) {
    cameras.push_back({mat(c.at("rotation")), vec(c.at("center")),
                       c.at("k").get<std::array<double, 9>>(), c.at("fish").get<bool>()});
  }
  std::vector<Quat> rotations;
  std::vector<std::array<double, 6>> biases(n);
  std::vector<std::array<double, 3>> points;
  const size_t count = model.at("points").get<size_t>(),
               pixels = model.at("observations").get<size_t>();
  if (count < 6 || pixels < 2 * count)
    throw std::runtime_error("too few observations");
  for (size_t i = 0; i < count; ++i) {
    auto p = read_record<3>();
    for (double& x : p)
      x *= g[9];
    points.push_back(p);
  }
  for (size_t i = 0; i < n; ++i) {
    rotations.emplace_back(mat(input.at("rotations").at(i)));
    std::copy_n(g + 3, 6, biases[i].data());
  }
  ceres::Problem problem;
  auto order = std::make_shared<ceres::ParameterBlockOrdering>();
  for (auto& point : points)
    order->AddElementToGroup(point.data(), 0);
  order->AddElementToGroup(g, 2);
  double gain = 0.;
  const bool fit_gain = input.value("estimate_accel_gain", false);
  problem.AddParameterBlock(&gain, 1);
  order->AddElementToGroup(&gain, 2);
  if (fit_gain) {
    problem.SetParameterLowerBound(&gain, 0, -.03);
    problem.SetParameterUpperBound(&gain, 0, .03);
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<GainPrior, 1, 1>(new GainPrior),
                             nullptr, &gain);
  } else {
    problem.SetParameterBlockConstant(&gain);
  }
  double clock = 0.;
  const bool fit_clock = input.contains("clock");
  problem.AddParameterBlock(&clock, 1);
  order->AddElementToGroup(&clock, 2);
  if (fit_clock) {
    const auto bounds = input.at("clock").at("bounds").get<std::array<double, 2>>();
    problem.SetParameterLowerBound(&clock, 0, bounds[0] * 1e-9);
    problem.SetParameterUpperBound(&clock, 0, bounds[1] * 1e-9);
  } else
    problem.SetParameterBlockConstant(&clock);
  for (size_t i = 0; i < n; ++i) {
    double* x = states[i].data();
    double* bias = biases[i].data();
    order->AddElementToGroup(x, 1);
    order->AddElementToGroup(bias, 1);
    if (!i) {
      problem.AddParameterBlock(x, 9, new ceres::SubsetManifold(9, {0, 1, 2, 3, 4, 5}));
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<InitialPrior, 7, 3, 6>(new InitialPrior), nullptr, g,
          bias);
      continue;
    }
    const auto& e = input.at("edges").at(i - 1);
    const double dt = e.at(0).get<double>();
    Motion motion{rotations[i - 1], rotations[i], Quat(mat(e.at(1))), vec(e.at(2)),
                  vec(e.at(3)),     mat(e.at(4)), mat(e.at(5)),       dt};
    if (fit_clock) {
      const auto& terms = input.at("clock").at("edges").at(i - 1);
      motion.dr_dt = vec(terms.at(0));
      motion.dv_dt = vec(terms.at(1));
      motion.dp_dt = vec(terms.at(2));
    }
    motion.gv = mat(e.at(6));
    motion.gp = mat(e.at(7));
    motion.joint_bias = true;
    motion.gyro_noise = noise[0];
    motion.accel_noise = noise[1];
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<Inertial, 9, 9, 9, 3, 6, 1, 1>(new Inertial{motion}),
        new ceres::HuberLoss(5.), states[i - 1].data(), x, g, biases[i - 1].data(), &clock, &gain);
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<BiasWalk, 6, 6, 6>(
                                 new BiasWalk{std::sqrt(dt), noise[2], noise[3]}),
                             nullptr, biases[i - 1].data(), bias);
  }
  std::vector<std::array<double, 3>> corrections(cameras.size());
  const bool refine = input.value("refine_stereo", false);
  for (size_t i = 0; i < cameras.size(); ++i) {
    double* delta = corrections[i].data();
    problem.AddParameterBlock(delta, 3);
    order->AddElementToGroup(delta, 2);
    if (i == 0 || !refine)
      problem.SetParameterBlockConstant(delta);
    else
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<MountPrior, 3, 3>(new MountPrior),
                               nullptr, delta);
  }
  std::vector<bool> observed(n, false);
  const bool weighted = model.value("weighted", false);
  auto* loss = new ceres::CauchyLoss(1.5);
  for (size_t i = 0; i < pixels; ++i) {
    const auto row = read_record<5>();
    auto index = [&](size_t j, size_t limit) {
      if (row[j] < 0 || row[j] >= limit || std::floor(row[j]) != row[j])
        throw std::runtime_error("invalid observation index");
      return static_cast<size_t>(row[j]);
    };
    const size_t frame = index(0, n), slot = index(1, cameras.size()), point = index(2, count);
    ceres::LossFunction* pixel_loss = loss;
    if (weighted && slot == 1) {
      const double weight = read_record<1>()[0];
      if (!(weight > 0 && weight <= 1))
        throw std::runtime_error("invalid stereo information");
      pixel_loss = new ceres::ScaledLoss(new ceres::CauchyLoss(1.5), weight, ceres::TAKE_OWNERSHIP);
    }
    observed[frame] = true;
    auto* pixel = new Reprojection{&cameras[slot], &rotations[frame], row[3], row[4]};
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Reprojection, 2, 3, 9, 3>(pixel),
                             pixel_loss, points[point].data(), states[frame].data(),
                             corrections[slot].data());
  }
  // The PnP measurements share the monocular map's unknown scale.
  double scale = g[9];
  if (std::find(observed.begin(), observed.end(), false) != observed.end()) {
    problem.AddParameterBlock(&scale, 1);
    order->AddElementToGroup(&scale, 2);
    if (cameras.size() > 1)
      problem.SetParameterBlockConstant(&scale);
    else
      problem.SetParameterLowerBound(&scale, 0, 0.);
  }
  for (size_t i = 0; i < n; ++i) {
    if (observed[i])
      continue;
    auto* prior =
        new Localized{{rotations[i], vec(input.at("centers").at(i)), vec(input.at("lever"))}};
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Localized, 6, 9, 1>(prior),
                             new ceres::HuberLoss(3.), states[i].data(), &scale);
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.linear_solver_ordering = order;
  options.num_threads = 6;
  options.max_num_iterations = 60;
  options.function_tolerance = cameras.size() == 1 ? 1e-4 : 1e-5;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  std::cerr << summary.BriefReport() << '\n';
  if (!summary.IsSolutionUsable() || summary.termination_type != ceres::CONVERGENCE ||
      std::abs(Vec(g).norm() - 9.81) > .15)
    throw std::runtime_error("unstable visual-inertial adjustment");
  if (refine && (corrections.size() != 2 || Vec(corrections[1].data()).norm() > .005))
    throw std::runtime_error("excessive stereo mount rotation");
  result["states"] = states;
  result["biases"] = biases;
  result["xyz"] = points;
  result["gravity"] = {g[0], g[1], g[2]};
  result["adjustment"] = {
      {"pixels", pixels},
      {"points", count},
      {"initial_cost", summary.initial_cost},
      {"final_cost", summary.final_cost},
      {"iterations", summary.iterations.size()},
      {"localized_priors", std::count(observed.begin(), observed.end(), false)}};
  auto& stats = result["adjustment"];
  if (fit_gain) {
    stats["accel_gain"] = 1. + gain;
    stats["gain_at_boundary"] = std::abs(gain) >= .029999;
  }
  if (fit_clock) {
    stats["ba_clock_ns"] = std::llround(clock * 1e9);
    const auto bounds = input.at("clock").at("bounds").get<std::array<double, 2>>();
    stats["clock_at_boundary"] = std::min(clock * 1e9 - bounds[0], bounds[1] - clock * 1e9) < 1.;
  }
  if (refine)
    result["adjustment"]["secondary_rotation_rad"] = corrections[1];
}
