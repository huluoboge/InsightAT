#include "colmap_sparse_io.h"

#include <Eigen/Geometry>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace {

Eigen::Matrix3d quat_to_R(double qw, double qx, double qy, double qz) {
  Eigen::Quaterniond q(qw, qx, qy, qz);
  q.normalize();
  return q.toRotationMatrix();
}

void fill_pose(ColmapImage* image, double qw, double qx, double qy, double qz, double tx, double ty,
               double tz) {
  image->R = quat_to_R(qw, qx, qy, qz);
  image->t = Eigen::Vector3d(tx, ty, tz);
  image->C = -image->R.transpose() * image->t;
}

bool read_exact(std::ifstream& in, void* dst, std::streamsize n) {
  in.read(reinterpret_cast<char*>(dst), n);
  return static_cast<bool>(in);
}

} // namespace

insight::camera::Intrinsics colmap_camera_to_intrinsics(const ColmapCamera& camera) {
  insight::camera::Intrinsics K;
  K.width = camera.width;
  K.height = camera.height;
  const auto& p = camera.params;
  auto at = [&](size_t i, double fallback) { return i < p.size() ? p[i] : fallback; };
  if (camera.model == "EQUIRECTANGULAR") {
    K.model = insight::camera::CameraModelType::kEquirectangular;
    K.fx = K.fy = 1.0;
    K.cx = 0.5 * camera.width;
    K.cy = 0.5 * camera.height;
    return K;
  }
  if (camera.model == "OPENCV_FISHEYE") {
    K.model = insight::camera::CameraModelType::kOpenCVFisheye;
    K.fx = at(0, 0.0);
    K.fy = at(1, K.fx);
    K.cx = at(2, 0.5 * camera.width);
    K.cy = at(3, 0.5 * camera.height);
    K.k1 = at(4, 0.0);
    K.k2 = at(5, 0.0);
    K.k3 = at(6, 0.0);
    K.k4 = at(7, 0.0);
    return K;
  }
  K.model = insight::camera::CameraModelType::kBrownConrady;
  if (camera.model == "SIMPLE_PINHOLE" || camera.model == "SIMPLE_RADIAL" ||
      camera.model == "RADIAL" || camera.model == "SIMPLE_RADIAL_FISHEYE") {
    K.fx = K.fy = at(0, 0.0);
    K.cx = at(1, 0.5 * camera.width);
    K.cy = at(2, 0.5 * camera.height);
    K.k1 = at(3, 0.0);
    K.k2 = at(4, 0.0);
  } else {
    K.fx = at(0, 0.0);
    K.fy = at(1, K.fx);
    K.cx = at(2, 0.5 * camera.width);
    K.cy = at(3, 0.5 * camera.height);
    K.k1 = at(4, 0.0);
    K.k2 = at(5, 0.0);
    // COLMAP OpenCV tangential order is p1, p2; InsightAT stores Bentley order (swapped).
    const double opencv_p1 = at(6, 0.0);
    const double opencv_p2 = at(7, 0.0);
    K.p1 = opencv_p2;
    K.p2 = opencv_p1;
    K.k3 = at(8, 0.0);
  }
  return K;
}

bool detect_colmap_sparse(const std::string& dir, bool* binary) {
  const fs::path root(dir);
  const bool has_bin = fs::exists(root / "cameras.bin") && fs::exists(root / "images.bin") &&
                       fs::exists(root / "points3D.bin");
  const bool has_txt = fs::exists(root / "cameras.txt") && fs::exists(root / "images.txt") &&
                       fs::exists(root / "points3D.txt");
  if (has_bin) {
    if (binary)
      *binary = true;
    return true;
  }
  if (has_txt) {
    if (binary)
      *binary = false;
    return true;
  }
  return false;
}

static bool load_cameras_txt(const fs::path& path, ColmapSparseModel* model, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error)
      *error = "cannot open cameras.txt";
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    std::istringstream ss(line);
    ColmapCamera cam;
    ss >> cam.id >> cam.model >> cam.width >> cam.height;
    double v = 0.0;
    while (ss >> v)
      cam.params.push_back(v);
    cam.K = colmap_camera_to_intrinsics(cam);
    model->cameras[cam.id] = cam;
  }
  return !model->cameras.empty();
}

static bool load_images_txt(const fs::path& path, ColmapSparseModel* model, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error)
      *error = "cannot open images.txt";
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    std::istringstream ss(line);
    ColmapImage image;
    double qw, qx, qy, qz, tx, ty, tz;
    ss >> image.id >> qw >> qx >> qy >> qz >> tx >> ty >> tz >> image.camera_id;
    std::getline(ss, image.name);
    if (!image.name.empty() && image.name[0] == ' ')
      image.name.erase(0, 1);
    fill_pose(&image, qw, qx, qy, qz, tx, ty, tz);
    std::string pts;
    if (!std::getline(in, pts))
      break;
    std::istringstream ps(pts);
    ColmapObservation obs;
    while (ps >> obs.u >> obs.v >> obs.point3d_id)
      image.points2d.push_back(obs);
    model->images.push_back(std::move(image));
  }
  return !model->images.empty();
}

static bool load_points_txt(const fs::path& path, ColmapSparseModel* model, std::string* error) {
  std::ifstream in(path);
  if (!in) {
    if (error)
      *error = "cannot open points3D.txt";
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    std::istringstream ss(line);
    ColmapPoint3D pt;
    int r, g, b;
    ss >> pt.id >> pt.xyz.x() >> pt.xyz.y() >> pt.xyz.z() >> r >> g >> b >> pt.error;
    pt.r = static_cast<uint8_t>(r);
    pt.g = static_cast<uint8_t>(g);
    pt.b = static_cast<uint8_t>(b);
    ColmapTrackElement el;
    while (ss >> el.image_id >> el.point2d_idx)
      pt.track.push_back(el);
    model->points.push_back(std::move(pt));
  }
  return true;
}

static bool load_cameras_bin(const fs::path& path, ColmapSparseModel* model, std::string* error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    if (error)
      *error = "cannot open cameras.bin";
    return false;
  }
  uint64_t n = 0;
  if (!read_exact(in, &n, 8))
    return false;
  static const char* kNames[] = {"SIMPLE_PINHOLE",
                                 "PINHOLE",
                                 "SIMPLE_RADIAL",
                                 "RADIAL",
                                 "OPENCV",
                                 "OPENCV_FISHEYE",
                                 "FULL_OPENCV",
                                 "FOV",
                                 "SIMPLE_RADIAL_FISHEYE",
                                 "RADIAL_FISHEYE",
                                 "THIN_PRISM_FISHEYE"};
  static const int kParamCount[] = {3, 4, 4, 5, 8, 8, 12, 5, 4, 5, 12};
  auto model_name = [&](int model_id) -> const char* {
    if (model_id == 17)
      return "EQUIRECTANGULAR";
    if (model_id >= 0 && model_id < 11)
      return kNames[model_id];
    return "PINHOLE";
  };
  auto param_count = [&](int model_id) -> int {
    if (model_id == 17)
      return 2;
    if (model_id >= 0 && model_id < 11)
      return kParamCount[model_id];
    return 4;
  };
  for (uint64_t i = 0; i < n; ++i) {
    ColmapCamera cam;
    int model_id = 0;
    uint64_t w = 0, h = 0;
    if (!read_exact(in, &cam.id, 4) || !read_exact(in, &model_id, 4) || !read_exact(in, &w, 8) ||
        !read_exact(in, &h, 8))
      return false;
    cam.width = static_cast<int>(w);
    cam.height = static_cast<int>(h);
    cam.model = model_name(model_id);
    const int np = param_count(model_id);
    cam.params.resize(static_cast<size_t>(np));
    for (int p = 0; p < np; ++p) {
      if (!read_exact(in, &cam.params[static_cast<size_t>(p)], 8))
        return false;
    }
    cam.K = colmap_camera_to_intrinsics(cam);
    model->cameras[cam.id] = cam;
  }
  return !model->cameras.empty();
}

static bool load_images_bin(const fs::path& path, ColmapSparseModel* model, std::string* error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    if (error)
      *error = "cannot open images.bin";
    return false;
  }
  uint64_t n = 0;
  if (!read_exact(in, &n, 8))
    return false;
  for (uint64_t i = 0; i < n; ++i) {
    ColmapImage image;
    double qw, qx, qy, qz, tx, ty, tz;
    if (!read_exact(in, &image.id, 4) || !read_exact(in, &qw, 8) || !read_exact(in, &qx, 8) ||
        !read_exact(in, &qy, 8) || !read_exact(in, &qz, 8) || !read_exact(in, &tx, 8) ||
        !read_exact(in, &ty, 8) || !read_exact(in, &tz, 8) || !read_exact(in, &image.camera_id, 4))
      return false;
    fill_pose(&image, qw, qx, qy, qz, tx, ty, tz);
    char ch = 0;
    while (in.get(ch)) {
      if (ch == '\0')
        break;
      image.name.push_back(ch);
    }
    uint64_t npts = 0;
    if (!read_exact(in, &npts, 8))
      return false;
    image.points2d.resize(static_cast<size_t>(npts));
    for (uint64_t k = 0; k < npts; ++k) {
      if (!read_exact(in, &image.points2d[static_cast<size_t>(k)].u, 8) ||
          !read_exact(in, &image.points2d[static_cast<size_t>(k)].v, 8) ||
          !read_exact(in, &image.points2d[static_cast<size_t>(k)].point3d_id, 8))
        return false;
    }
    model->images.push_back(std::move(image));
  }
  return !model->images.empty();
}

static bool load_points_bin(const fs::path& path, ColmapSparseModel* model, std::string* error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    if (error)
      *error = "cannot open points3D.bin";
    return false;
  }
  uint64_t n = 0;
  if (!read_exact(in, &n, 8))
    return false;
  model->points.reserve(static_cast<size_t>(n));
  for (uint64_t i = 0; i < n; ++i) {
    ColmapPoint3D pt;
    uint64_t id = 0;
    if (!read_exact(in, &id, 8) || !read_exact(in, &pt.xyz.x(), 8) ||
        !read_exact(in, &pt.xyz.y(), 8) || !read_exact(in, &pt.xyz.z(), 8) ||
        !read_exact(in, &pt.r, 1) || !read_exact(in, &pt.g, 1) || !read_exact(in, &pt.b, 1) ||
        !read_exact(in, &pt.error, 8))
      return false;
    pt.id = static_cast<int64_t>(id);
    uint64_t track_len = 0;
    if (!read_exact(in, &track_len, 8))
      return false;
    pt.track.resize(static_cast<size_t>(track_len));
    for (uint64_t k = 0; k < track_len; ++k) {
      if (!read_exact(in, &pt.track[static_cast<size_t>(k)].image_id, 4) ||
          !read_exact(in, &pt.track[static_cast<size_t>(k)].point2d_idx, 4))
        return false;
    }
    model->points.push_back(std::move(pt));
  }
  return true;
}

bool load_colmap_sparse(const std::string& dir, ColmapSparseModel* model, std::string* error) {
  if (!model)
    return false;
  *model = ColmapSparseModel{};
  model->root = dir;
  bool binary = false;
  if (!detect_colmap_sparse(dir, &binary)) {
    if (error)
      *error = "not a COLMAP sparse model: " + dir;
    return false;
  }
  const fs::path root(dir);
  const bool ok = binary ? (load_cameras_bin(root / "cameras.bin", model, error) &&
                            load_images_bin(root / "images.bin", model, error) &&
                            load_points_bin(root / "points3D.bin", model, error))
                         : (load_cameras_txt(root / "cameras.txt", model, error) &&
                            load_images_txt(root / "images.txt", model, error) &&
                            load_points_txt(root / "points3D.txt", model, error));
  if (!ok && error && error->empty())
    *error = "failed to parse COLMAP sparse model";
  return ok;
}

bool write_colmap_sparse_text(const std::string& dir, const ColmapSparseModel& model,
                              std::string* error) {
  std::error_code ec;
  fs::create_directories(dir, ec);
  {
    std::ofstream out(fs::path(dir) / "cameras.txt");
    if (!out) {
      if (error)
        *error = "cannot write cameras.txt";
      return false;
    }
    out << "# cameras\n";
    for (const auto& kv : model.cameras) {
      const auto& cam = kv.second;
      out << cam.id << " " << cam.model << " " << cam.width << " " << cam.height;
      for (double p : cam.params)
        out << " " << p;
      out << "\n";
    }
  }
  {
    std::ofstream out(fs::path(dir) / "images.txt");
    if (!out) {
      if (error)
        *error = "cannot write images.txt";
      return false;
    }
    out << "# images\n";
    for (const auto& image : model.images) {
      const Eigen::Quaterniond q(image.R);
      out << image.id << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << " "
          << image.t.x() << " " << image.t.y() << " " << image.t.z() << " " << image.camera_id
          << " " << image.name << "\n";
      for (size_t i = 0; i < image.points2d.size(); ++i) {
        if (i)
          out << " ";
        const auto& obs = image.points2d[i];
        out << obs.u << " " << obs.v << " " << obs.point3d_id;
      }
      out << "\n";
    }
  }
  {
    std::ofstream out(fs::path(dir) / "points3D.txt");
    if (!out) {
      if (error)
        *error = "cannot write points3D.txt";
      return false;
    }
    out << "# points\n";
    for (const auto& pt : model.points) {
      out << pt.id << " " << pt.xyz.x() << " " << pt.xyz.y() << " " << pt.xyz.z() << " "
          << static_cast<int>(pt.r) << " " << static_cast<int>(pt.g) << " "
          << static_cast<int>(pt.b) << " " << pt.error;
      for (const auto& el : pt.track)
        out << " " << el.image_id << " " << el.point2d_idx;
      out << "\n";
    }
  }
  return true;
}
