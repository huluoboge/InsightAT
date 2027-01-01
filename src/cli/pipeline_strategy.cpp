#include "pipeline_strategy.h"

#include "algorithm/modules/camera/camera_utils.h"
#include "sha256.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <sstream>
#include <stdexcept>

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace insight {
namespace tools {
namespace {

namespace fs = std::filesystem;
using json = nlohmann::json;

[[noreturn]] void invalid(const std::string& message) { throw std::invalid_argument(message); }

void require_object(const json& j, const std::string& field) {
  if (!j.is_object())
    invalid(field + ": expected an object");
}

void check_keys(const json& j, const std::set<std::string>& allowed, const std::string& field) {
  require_object(j, field);
  for (auto it = j.begin(); it != j.end(); ++it)
    if (!allowed.count(it.key()))
      invalid((field.empty() ? "" : field + ".") + it.key() + ": unknown field");
}

std::string join(const std::string& prefix, const std::string& key) {
  return prefix.empty() ? key : prefix + "." + key;
}

double number(const json& j, const std::string& key, const std::string& prefix) {
  const std::string field = join(prefix, key);
  if (!j.contains(key))
    invalid(field + ": required field is missing");
  if (!j[key].is_number())
    invalid(field + ": expected a number");
  const double v = j[key].get<double>();
  if (!std::isfinite(v))
    invalid(field + ": expected a finite number");
  return v;
}

int dimension(const json& j, const std::string& key, const std::string& prefix) {
  const double v = number(j, key, prefix);
  if (v < 1 || v > std::numeric_limits<int>::max() || std::floor(v) != v)
    invalid(join(prefix, key) + ": expected a positive integer");
  return static_cast<int>(v);
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

fs::path strip_root(const fs::path& p) {
  fs::path out = fs::absolute(p).lexically_normal();
  while (out != out.root_path() && out.filename().empty())
    out = out.parent_path();
  return out;
}

std::set<std::string> extension_set(const std::string& extensions) {
  std::set<std::string> out;
  std::istringstream in(extensions);
  std::string token;
  while (std::getline(in, token, ',')) {
    if (token.empty())
      continue;
    if (token.front() != '.')
      token = "." + token;
    out.insert(lower(token));
  }
  return out;
}

uint32_t be(const unsigned char* p, int n) {
  uint32_t v = 0;
  for (int i = 0; i < n; ++i)
    v = (v << 8) | p[i];
  return v;
}

uint32_t le(const unsigned char* p, int n) {
  uint32_t v = 0;
  for (int i = n - 1; i >= 0; --i)
    v = (v << 8) | p[i];
  return v;
}

std::string number_string(double v) {
  std::ostringstream out;
  out << std::setprecision(17) << v;
  return out.str();
}

struct Capability {
  const char* model;
  bool calibrated;
  bool postprocess;
};
constexpr Capability kCapabilities[] = {
    {"brown", true, true},
    {"opencv_fisheye", true, true},
    {"equirectangular", false, false},
};

json array_or_empty(const json& j, const std::string& key) {
  if (j.is_object() && j.contains(key) && j[key].is_array())
    return j[key];
  return json::array();
}

json object_or_empty(const json& j, const std::string& key) {
  if (j.is_object() && j.contains(key) && j[key].is_object())
    return j[key];
  return json::object();
}

} // namespace

json read_json_strict(const fs::path& path) {
  std::ifstream in(path);
  if (!in)
    invalid("cannot open JSON file: " + path.string());
  std::vector<std::set<std::string>> keys;
  try {
    return json::parse(in, [&](int, json::parse_event_t event, json& parsed) {
      if (event == json::parse_event_t::object_start)
        keys.emplace_back();
      else if (event == json::parse_event_t::object_end)
        keys.pop_back();
      else if (event == json::parse_event_t::key && !keys.empty()) {
        const std::string key = parsed.get<std::string>();
        if (!keys.back().insert(key).second)
          invalid(path.string() + ": duplicate JSON field '" + key + "'");
      }
      return true;
    });
  } catch (const json::exception& e) {
    invalid(path.string() + ": invalid JSON: " + e.what());
  }
}

json read_json_optional(const fs::path& path) {
  std::ifstream in(path);
  if (!in)
    return nullptr;
  try {
    json j;
    in >> j;
    return j;
  } catch (...) {
    return nullptr;
  }
}

void write_json_atomic(const fs::path& path, const json& value) {
  fs::path temp = path;
  temp += ".tmp";
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    if (!out)
      throw std::runtime_error("cannot write " + temp.string());
    out << value.dump(2) << "\n";
    out.close();
    if (!out)
      throw std::runtime_error("cannot write " + temp.string());
  }
  std::error_code ec;
#ifdef _WIN32
  fs::remove(path, ec);
  ec.clear();
#endif
  fs::rename(temp, path, ec);
  if (ec) {
    std::error_code ignored;
    fs::remove(temp, ignored);
    throw std::runtime_error("cannot replace " + path.string() + ": " + ec.message());
  }
}

std::string json_sha256(const json& value) { return sha256_string(value.dump()); }

std::string normalize_relative_directory(const std::string& value, const std::string& field) {
  if (value.empty())
    invalid(field + ": directory must not be empty; use \".\" for the input root");
  std::string s = value;
  std::replace(s.begin(), s.end(), '\\', '/');
  fs::path p(s);
  if (p.is_absolute() || p.has_root_name() || (s.size() > 1 && s[1] == ':'))
    invalid(field + ": expected a directory relative to the input directory");
  std::vector<std::string> parts;
  for (const auto& part : p) {
    const std::string t = part.generic_string();
    if (t.empty() || t == ".")
      continue;
    if (t == "..")
      invalid(field + ": directory must stay inside the input directory");
    parts.push_back(t);
  }
  if (parts.empty())
    return ".";
  std::string out;
  for (const auto& t : parts)
    out += (out.empty() ? "" : "/") + t;
  return out;
}

bool image_dimensions(const fs::path& path, int* width, int* height) {
  std::ifstream in(path, std::ios::binary);
  if (!in)
    return false;
  unsigned char h[32] = {};
  in.read(reinterpret_cast<char*>(h), sizeof(h));
  const auto got = in.gcount();
  uint32_t w = 0, ht = 0;
  if (got >= 24 && be(h, 4) == 0x89504e47 && be(h + 4, 4) == 0x0d0a1a0a) {
    w = be(h + 16, 4);
    ht = be(h + 20, 4);
  } else if (got >= 26 && h[0] == 'B' && h[1] == 'M') {
    w = le(h + 18, 4);
    const int32_t signed_h = static_cast<int32_t>(le(h + 22, 4));
    ht = signed_h < 0 ? static_cast<uint32_t>(-static_cast<int64_t>(signed_h))
                      : static_cast<uint32_t>(signed_h);
  } else if (got >= 2 && h[0] == 0xff && h[1] == 0xd8) {
    in.clear();
    in.seekg(2);
    while (in) {
      int c = in.get();
      if (c != 0xff)
        break;
      while (c == 0xff)
        c = in.get();
      if (c < 0 || c == 0xd9 || c == 0xda)
        break;
      if (c == 0x01 || (c >= 0xd0 && c <= 0xd8))
        continue;
      unsigned char len[2];
      if (!in.read(reinterpret_cast<char*>(len), 2))
        break;
      const uint32_t n = be(len, 2);
      if (n < 2)
        break;
      const bool sof = c >= 0xc0 && c <= 0xcf && c != 0xc4 && c != 0xc8 && c != 0xcc;
      if (sof) {
        unsigned char f[5];
        if (n >= 7 && in.read(reinterpret_cast<char*>(f), 5)) {
          ht = be(f + 1, 2);
          w = be(f + 3, 2);
        }
        break;
      }
      in.seekg(static_cast<std::streamoff>(n - 2), std::ios::cur);
    }
  } else if (got >= 8 && ((h[0] == 'I' && h[1] == 'I') || (h[0] == 'M' && h[1] == 'M'))) {
    const bool little = h[0] == 'I';
    auto rd = [&](const unsigned char* p, int n) { return little ? le(p, n) : be(p, n); };
    if (rd(h + 2, 2) == 42) {
      in.clear();
      in.seekg(rd(h + 4, 4));
      unsigned char count[2];
      if (in.read(reinterpret_cast<char*>(count), 2)) {
        const uint32_t n = rd(count, 2);
        for (uint32_t i = 0; i < n; ++i) {
          unsigned char e[12];
          if (!in.read(reinterpret_cast<char*>(e), 12))
            break;
          const uint32_t tag = rd(e, 2), type = rd(e + 2, 2);
          uint32_t value = 0;
          if (type == 3)
            value = rd(e + 8, 2);
          else if (type == 4)
            value = rd(e + 8, 4);
          if (tag == 256)
            w = value;
          else if (tag == 257)
            ht = value;
        }
      }
    }
  }
  if (w == 0 || ht == 0) {
    try {
      const cv::Mat image = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
      if (!image.empty()) {
        w = static_cast<uint32_t>(image.cols);
        ht = static_cast<uint32_t>(image.rows);
      }
    } catch (const cv::Exception&) {
      return false;
    }
  }
  if (w == 0 || ht == 0 || w > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
      ht > static_cast<uint32_t>(std::numeric_limits<int>::max()))
    return false;
  *width = static_cast<int>(w);
  *height = static_cast<int>(ht);
  return true;
}

std::vector<PipelineImageGroup> scan_pipeline_images(const fs::path& root_in,
                                                     const std::string& extensions) {
  const fs::path root = strip_root(root_in);
  if (!fs::is_directory(root))
    invalid("input directory does not exist: " + root.string());
  const auto exts = extension_set(extensions);
  std::map<std::string, PipelineImageGroup> groups;
  for (const auto& entry : fs::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file() || !exts.count(lower(entry.path().extension().string())))
      continue;
    const fs::path parent = entry.path().parent_path();
    std::string rel = parent.lexically_relative(root).generic_string();
    if (rel.empty())
      rel = ".";
    auto& g = groups[rel];
    g.relative = rel;
    g.path = parent;
    g.images.push_back(entry.path());
  }
  std::vector<PipelineImageGroup> out;
  for (auto& kv : groups) {
    std::sort(kv.second.images.begin(), kv.second.images.end());
    out.push_back(std::move(kv.second));
  }
  return out;
}

json validate_camera_document(const json& document) {
  check_keys(document, {"schema_version", "cameras"}, "");
  if (!document.contains("schema_version") || !document["schema_version"].is_number_integer() ||
      document["schema_version"] != 1)
    invalid("schema_version: expected 1");
  if (!document.contains("cameras") || !document["cameras"].is_array() ||
      document["cameras"].empty())
    invalid("cameras: expected a non-empty array");

  json out = {{"schema_version", 1}, {"cameras", json::array()}};
  std::set<std::string> directories;
  for (size_t i = 0; i < document["cameras"].size(); ++i) {
    const json& c = document["cameras"][i];
    const std::string p = "cameras[" + std::to_string(i) + "]";
    require_object(c, p);
    if (!c.contains("camera_model") || !c["camera_model"].is_string())
      invalid(p + ".camera_model: required string is missing");
    std::string model = c["camera_model"].get<std::string>();
    if (model == "pinhole")
      model = "brown";
    if (model != "brown" && model != "opencv_fisheye" && model != "equirectangular")
      invalid(p + ".camera_model: unsupported model '" + model +
              "'; expected brown, opencv_fisheye, or equirectangular");

    std::set<std::string> allowed = {"images", "camera_model", "width", "height"};
    if (model != "equirectangular")
      allowed.insert({"fx", "fy", "cx", "cy", "distortion", "intrinsics_mode"});
    if (model == "opencv_fisheye")
      allowed.insert({"theta_max", "fov_deg", "image_circle"});
    check_keys(c, allowed, p);

    json n = {{"camera_model", model},
              {"width", dimension(c, "width", p)},
              {"height", dimension(c, "height", p)}};
    if (c.contains("images")) {
      if (!c["images"].is_string())
        invalid(p + ".images: expected a relative directory string");
      const std::string dir =
          normalize_relative_directory(c["images"].get<std::string>(), p + ".images");
      if (!directories.insert(dir).second)
        invalid(p + ".images: duplicate directory '" + dir + "'");
      n["images"] = dir;
    } else if (document["cameras"].size() != 1) {
      invalid(p + ".images: required when more than one camera is specified");
    }

    if (model == "equirectangular") {
      if (std::abs(n["width"].get<int>() - 2 * n["height"].get<int>()) > 1)
        invalid(p + ": equirectangular panorama must have a 2:1 image ratio");
      out["cameras"].push_back(n);
      continue;
    }

    for (const char* key : {"fx", "fy", "cx", "cy"})
      n[key] = number(c, key, p);
    for (const char* key : {"fx", "fy"})
      if (n[key].get<double>() <= 0)
        invalid(p + "." + key + ": must be greater than 0");

    if (!c.contains("distortion"))
      invalid(p + ".distortion: required field is missing; use zeros for an undistorted camera");
    const std::vector<std::string> coefficients =
        model == "brown" ? std::vector<std::string>{"k1", "k2", "k3", "p1", "p2"}
                         : std::vector<std::string>{"k1", "k2", "k3", "k4"};
    check_keys(c["distortion"], std::set<std::string>(coefficients.begin(), coefficients.end()),
               p + ".distortion");
    n["distortion"] = json::object();
    for (const auto& key : coefficients)
      n["distortion"][key] = number(c["distortion"], key, p + ".distortion");

    std::string mode = "fixed";
    if (c.contains("intrinsics_mode")) {
      if (!c["intrinsics_mode"].is_string())
        invalid(p + ".intrinsics_mode: expected fixed or refine");
      mode = c["intrinsics_mode"].get<std::string>();
    }
    if (mode == "auto")
      invalid(p + ".intrinsics_mode: auto is not supported yet; provide fixed or refine "
                  "intrinsics, or use the default pinhole pipeline");
    if (mode != "fixed" && mode != "refine")
      invalid(p + ".intrinsics_mode: expected fixed or refine");
    n["intrinsics_mode"] = mode;

    if (c.contains("fov_deg")) {
      const double fov = number(c, "fov_deg", p);
      if (!(fov > 0 && fov <= 360))
        invalid(p + ".fov_deg: must be in (0, 360]");
      n["fov_deg"] = fov;
    }
    if (c.contains("theta_max")) {
      const double theta = number(c, "theta_max", p);
      if (!(theta > 0 && theta <= 3.14159265358979323846))
        invalid(p + ".theta_max: must be in (0, pi] radians");
      n["theta_max"] = theta;
    }
    if (c.contains("image_circle")) {
      const json& circle = c["image_circle"];
      check_keys(circle, {"cx", "cy", "radius"}, p + ".image_circle");
      n["image_circle"] = {{"cx", number(circle, "cx", p + ".image_circle")},
                           {"cy", number(circle, "cy", p + ".image_circle")},
                           {"radius", number(circle, "radius", p + ".image_circle")}};
      if (n["image_circle"]["radius"].get<double>() <= 0)
        invalid(p + ".image_circle.radius: must be greater than 0");
    }
    const auto K = camera_from_public_json(n);
    if (!K.is_valid())
      invalid(p + ": invalid camera intrinsics");
    if (K.is_fisheye()) {
      if (!camera::is_valid_fisheye_domain(K))
        invalid(p + ".distortion: fisheye distortion is not invertible over the incidence range");
      if (!camera::is_pixel_in_valid_domain(K, Eigen::Vector2d(K.cx, K.cy)))
        invalid(p + ": principal point cannot be unprojected");
    }
    out["cameras"].push_back(std::move(n));
  }
  return out;
}

camera::Intrinsics camera_from_public_json(const json& c) {
  camera::Intrinsics K;
  if (!camera::camera_model_from_string(c.at("camera_model").get<std::string>(), &K.model))
    invalid("unsupported camera model");
  K.source = camera::IntrinsicsSource::kUser;
  K.width = c.at("width").get<int>();
  K.height = c.at("height").get<int>();
  if (K.is_equirectangular()) {
    constexpr double pi = 3.14159265358979323846;
    K.fx = K.width / (2 * pi);
    K.fy = K.height / pi;
    K.cx = K.width / 2.0;
    K.cy = K.height / 2.0;
    return K;
  }
  K.fx = c.at("fx");
  K.fy = c.at("fy");
  K.cx = c.at("cx");
  K.cy = c.at("cy");
  const auto& d = c.at("distortion");
  K.k1 = d.value("k1", 0.0);
  K.k2 = d.value("k2", 0.0);
  K.k3 = d.value("k3", 0.0);
  K.k4 = d.value("k4", 0.0);
  // OpenCV and ContextCapture store Brown tangential coefficients in opposite order.
  K.p1 = d.value("p2", 0.0);
  K.p2 = d.value("p1", 0.0);
  K.allow_refinement = c.value("intrinsics_mode", "fixed") == "refine";
  K.fov_deg = c.value("fov_deg", 0.0);
  K.theta_max = c.value("theta_max", K.fov_deg * 3.14159265358979323846 / 360.0);
  if (c.contains("image_circle")) {
    K.image_circle_cx = c["image_circle"].at("cx");
    K.image_circle_cy = c["image_circle"].at("cy");
    K.image_circle_radius = c["image_circle"].at("radius");
  }
  return K;
}

json camera_to_public_json(const camera::Intrinsics& K) {
  json c = {{"camera_model", camera::camera_model_name(K.model)},
            {"width", K.width},
            {"height", K.height}};
  if (K.is_equirectangular())
    return c;
  c["fx"] = K.fx;
  c["fy"] = K.fy;
  c["cx"] = K.cx;
  c["cy"] = K.cy;
  if (K.is_fisheye()) {
    c["distortion"] = {{"k1", K.k1}, {"k2", K.k2}, {"k3", K.k3}, {"k4", K.k4}};
    if (K.theta_max > 0)
      c["theta_max"] = K.theta_max;
    if (K.fov_deg > 0)
      c["fov_deg"] = K.fov_deg;
    if (K.has_image_circle())
      c["image_circle"] = {
          {"cx", K.image_circle_cx}, {"cy", K.image_circle_cy}, {"radius", K.image_circle_radius}};
  } else {
    c["distortion"] = {{"k1", K.k1}, {"k2", K.k2}, {"k3", K.k3}, {"p1", K.p2}, {"p2", K.p1}};
  }
  c["intrinsics_mode"] = K.allow_refinement ? "refine" : "fixed";
  return c;
}

camera::Intrinsics camera_from_project_json(const json& c) {
  camera::Intrinsics K;
  if (!camera::camera_model_from_string(c.value("camera_model", "brown"), &K.model))
    invalid("unsupported camera model in project");
  camera::intrinsics_source_from_string(c.value("parameter_source", "default"), &K.source);
  K.allow_refinement = c.value("allow_refinement", false);
  K.width = c.value("width", 0);
  K.height = c.value("height", 0);
  K.fx = c.value("fx", 0.0);
  K.fy = c.value("fy", 0.0);
  K.cx = c.value("cx", 0.0);
  K.cy = c.value("cy", 0.0);
  K.k1 = c.value("k1", 0.0);
  K.k2 = c.value("k2", 0.0);
  K.k3 = c.value("k3", 0.0);
  K.k4 = c.value("k4", 0.0);
  K.p1 = c.value("p1", 0.0);
  K.p2 = c.value("p2", 0.0);
  K.theta_max = c.value("theta_max", 0.0);
  K.fov_deg = c.value("fov_deg", 0.0);
  K.image_circle_cx = c.value("image_circle_cx", 0.0);
  K.image_circle_cy = c.value("image_circle_cy", 0.0);
  K.image_circle_radius = c.value("image_circle_radius", 0.0);
  return K;
}

json camera_to_project_json(const camera::Intrinsics& K) {
  return {{"camera_model", camera::camera_model_name(K.model)},
          {"parameter_source", camera::intrinsics_source_name(K.source)},
          {"allow_refinement", K.allow_refinement},
          {"width", K.width},
          {"height", K.height},
          {"fx", K.fx},
          {"fy", K.fy},
          {"cx", K.cx},
          {"cy", K.cy},
          {"k1", K.k1},
          {"k2", K.k2},
          {"k3", K.k3},
          {"k4", K.k4},
          {"p1", K.p1},
          {"p2", K.p2},
          {"theta_max", K.theta_max},
          {"fov_deg", K.fov_deg},
          {"image_circle_cx", K.image_circle_cx},
          {"image_circle_cy", K.image_circle_cy},
          {"image_circle_radius", K.image_circle_radius}};
}

std::map<std::string, int> map_camera_groups(const json& document,
                                             const std::vector<PipelineImageGroup>& groups) {
  if (groups.empty())
    invalid("no images found in the input directory");
  std::map<std::string, int> mapping;
  const json& cameras = document.at("cameras");
  const bool broadcast = cameras.size() == 1 && !cameras[0].contains("images");
  std::set<int> used;
  for (const auto& g : groups) {
    int found = broadcast ? 0 : -1;
    if (!broadcast)
      for (size_t i = 0; i < cameras.size(); ++i)
        if (cameras[i].value("images", "") == g.relative)
          found = static_cast<int>(i);
    if (found < 0)
      invalid("cameras: no camera specified for image directory '" + g.relative + "'");
    mapping[g.relative] = found;
    used.insert(found);
  }
  for (size_t i = 0; i < cameras.size(); ++i)
    if (!used.count(static_cast<int>(i)))
      invalid("cameras[" + std::to_string(i) + "].images: no images in directory '" +
              cameras[i].value("images", ".") + "'");
  return mapping;
}

namespace {
void check_image_size(const fs::path& path, const json& c, int index) {
  int w = 0, h = 0;
  const std::string p = "cameras[" + std::to_string(index) + "]";
  if (!image_dimensions(path, &w, &h))
    invalid(p + ": cannot read image dimensions: " + path.string());
  if (w != c.at("width").get<int>() || h != c.at("height").get<int>())
    invalid(p + ": resolution " + std::to_string(c.at("width").get<int>()) + "x" +
            std::to_string(c.at("height").get<int>()) + " does not match " + path.string() + " (" +
            std::to_string(w) + "x" + std::to_string(h) + "); images are not rescaled");
}
} // namespace

json validate_camera_for_input(const json& document, const fs::path& input,
                               const std::string& extensions) {
  const auto groups = scan_pipeline_images(input, extensions);
  const auto mapping = map_camera_groups(document, groups);
  json out = json::array();
  for (const auto& g : groups) {
    const int index = mapping.at(g.relative);
    for (const auto& image : g.images)
      check_image_size(image, document["cameras"][index], index);
    out.push_back({{"images", g.relative},
                   {"camera_index", index},
                   {"image_count", g.images.size()},
                   {"camera_model", document["cameras"][index]["camera_model"]}});
  }
  return out;
}

json apply_camera_to_project(const json& project, const json& document, const fs::path& input,
                             const std::string& extensions) {
  (void)extensions;
  if (!project.is_object() || !project.contains("images") || !project["images"].is_array() ||
      project["images"].empty())
    invalid("existing project contains no images");
  const json& cameras = document.at("cameras");
  const bool broadcast = cameras.size() == 1 && !cameras[0].contains("images");

  auto assign = [&](const fs::path& root, std::vector<int>* assignment) -> bool {
    assignment->assign(project["images"].size(), -1);
    std::set<int> used;
    for (size_t i = 0; i < project["images"].size(); ++i) {
      int found = broadcast ? 0 : -1;
      if (!broadcast) {
        const fs::path image(project["images"][i].value("path", ""));
        const fs::path rel =
            fs::absolute(image).lexically_normal().parent_path().lexically_relative(
                strip_root(root));
        std::string dir = rel.generic_string();
        if (dir.empty())
          dir = ".";
        for (size_t c = 0; c < cameras.size(); ++c)
          if (cameras[c].value("images", "") == dir)
            found = static_cast<int>(c);
      }
      if (found < 0)
        return false;
      (*assignment)[i] = found;
      used.insert(found);
    }
    return used.size() == cameras.size();
  };

  std::vector<int> assignment;
  bool ok = false;
  if (broadcast || !input.empty()) {
    ok = assign(input, &assignment);
  } else {
    // Infer the input root from the relative directories named by the camera file.
    std::vector<fs::path> candidates;
    const fs::path first = fs::absolute(fs::path(project["images"][0].value("path", "")))
                               .lexically_normal()
                               .parent_path();
    for (fs::path p = first;; p = p.parent_path()) {
      candidates.push_back(p);
      if (p == p.root_path() || p.empty())
        break;
    }
    int matches = 0;
    for (const auto& root : candidates) {
      std::vector<int> trial;
      if (assign(root, &trial)) {
        if (matches == 0)
          assignment = trial;
        else if (trial != assignment)
          invalid("camera directories match the existing task ambiguously; specify the input "
                  "directory when creating the task");
        ++matches;
      }
    }
    ok = matches > 0;
  }
  if (!ok)
    invalid("camera directories do not match the images in the existing task");

  json out = project;
  out["cameras"] = json::array();
  for (size_t c = 0; c < cameras.size(); ++c)
    out["cameras"].push_back(camera_to_project_json(camera_from_public_json(cameras[c])));
  for (size_t i = 0; i < out["images"].size(); ++i) {
    auto& image = out["images"][i];
    const int c = assignment[i];
    check_image_size(fs::path(image.value("path", "")), cameras[c], c);
    image["camera_index"] = c;
  }
  return out;
}

std::vector<std::string> camera_project_arguments(const json& c) {
  const auto K = camera_from_public_json(c);
  std::vector<std::string> args = {"--camera-model", camera::camera_model_name(K.model)};
  if (K.is_equirectangular())
    return args;
  auto add = [&](const std::string& name, double value) {
    args.push_back("--" + name);
    args.push_back(number_string(value));
  };
  add("fx", K.fx);
  add("fy", K.fy);
  add("cx", K.cx);
  add("cy", K.cy);
  add("k1", K.k1);
  add("k2", K.k2);
  add("k3", K.k3);
  if (K.is_fisheye()) {
    add("k4", K.k4);
    if (c.contains("fov_deg"))
      add("fov-deg", K.fov_deg);
    if (K.theta_max > 0)
      add("theta-max", K.theta_max);
    if (K.has_image_circle()) {
      add("image-circle-cx", K.image_circle_cx);
      add("image-circle-cy", K.image_circle_cy);
      add("image-circle-radius", K.image_circle_radius);
    }
  } else {
    args.insert(args.end(), {"--brown-convention", "opencv"});
    add("p1", K.p2);
    add("p2", K.p1);
  }
  if (K.allow_refinement)
    args.push_back("--allow-refinement");
  return args;
}

bool camera_model_supports(const std::string& model, const std::string& capability) {
  for (const auto& c : kCapabilities) {
    if (model != c.model)
      continue;
    if (capability == "calibrated")
      return c.calibrated;
    if (capability == "postprocess")
      return c.postprocess;
  }
  return false;
}

void check_strategy_cameras(const std::string& strategy,
                            const std::vector<camera::Intrinsics>& cameras, bool postprocess) {
  if (cameras.empty())
    invalid("project contains no cameras");
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& K = cameras[i];
    const std::string model = camera::camera_model_name(K.model);
    if (strategy == "calibrated") {
      if (!camera_model_supports(model, "calibrated"))
        invalid("cameras[" + std::to_string(i) + "]: --strategy calibrated does not support " +
                model + "; use the default pipeline for this camera");
      if (!K.is_valid())
        invalid("cameras[" + std::to_string(i) + "]: invalid camera intrinsics");
      if (K.source != camera::IntrinsicsSource::kUser &&
          K.source != camera::IntrinsicsSource::kImported)
        invalid("cameras[" + std::to_string(i) +
                "]: --strategy calibrated requires user or imported intrinsics; provide "
                "--camera cameras.json (see `isat camera-schema`)");
      if (K.is_fisheye() && !camera::is_valid_fisheye_domain(K))
        invalid("cameras[" + std::to_string(i) + "]: fisheye distortion is not invertible");
    }
    if (postprocess && !camera_model_supports(model, "postprocess"))
      invalid("cameras[" + std::to_string(i) + "]: final refinement does not support " + model +
              "; use --refine off");
  }
}

bool cuda_runtime_available(std::string* reason) {
  auto fail = [&](const std::string& s) {
    if (reason)
      *reason = s;
    return false;
  };
#ifdef _WIN32
  HMODULE lib = LoadLibraryA("nvcuda.dll");
  if (!lib)
    return fail("CUDA driver library is not available");
  auto init = reinterpret_cast<int(__stdcall*)(unsigned int)>(GetProcAddress(lib, "cuInit"));
  auto count = reinterpret_cast<int(__stdcall*)(int*)>(GetProcAddress(lib, "cuDeviceGetCount"));
#else
  void* lib = dlopen("libcuda.so.1", RTLD_LAZY | RTLD_LOCAL);
  if (!lib)
    lib = dlopen("libcuda.so", RTLD_LAZY | RTLD_LOCAL);
  if (!lib)
    return fail("CUDA driver library is not available");
  auto init = reinterpret_cast<int (*)(unsigned int)>(dlsym(lib, "cuInit"));
  auto count = reinterpret_cast<int (*)(int*)>(dlsym(lib, "cuDeviceGetCount"));
#endif
  int devices = 0;
  const bool ok = init && count && init(0) == 0 && count(&devices) == 0 && devices > 0;
#ifdef _WIN32
  FreeLibrary(lib);
#else
  dlclose(lib);
#endif
  if (!ok)
    return fail("no usable CUDA device");
  if (reason)
    reason->clear();
  return true;
}

void apply_refine_mode(const std::string& mode, std::string* reregistration,
                       std::string* high_precision) {
  if (mode == "off") {
    *reregistration = "off";
    *high_precision = "off";
  } else if (mode == "on") {
    *reregistration = "on";
    *high_precision = "on";
  } else if (mode == "record") {
    *reregistration = "record";
    *high_precision = "off";
  } else {
    invalid("--refine must be off, on, or record");
  }
}

json PipelineStrategy::describe() const {
  return {{"strategy", strategy},
          {"geometry_backend", geometry_backend},
          {"requested_geometry_backend", requested_geometry_backend},
          {"geometry_backend_reason", backend_reason},
          {"tracks", "hierarchical-uf"},
          {"track_mode", "prebuilt"},
          {"logical_tracks", true},
          {"final_reregistration", reregistration},
          {"high_precision_refinement", high_precision},
          {"fix_intrinsics", fix_intrinsics},
          {"camera_source", camera_source},
          {"configuration_sources", sources}};
}

std::vector<std::string> PipelineStrategy::track_arguments() const {
  if (calibrated())
    return {"--calibrated-tracks"};
  return {"--hierarchical-uf"};
}

std::vector<std::string> PipelineStrategy::reconstruction_arguments(bool seed_evaluation) const {
  std::vector<std::string> args;
  if (calibrated())
    args = {"--calibrated-tracks", "--logical-tracks"};
  else
    args = {"--logical-tracks"};
  if (!seed_evaluation) {
    const auto refinement = refinement_arguments();
    args.insert(args.end(), refinement.begin(), refinement.end());
  }
  return args;
}

std::vector<std::string> PipelineStrategy::refinement_arguments() const {
  if (!managed)
    return {};
  return {"--final-reregistration", reregistration, "--high-precision-refinement", high_precision};
}

json camera_schema() {
  const json num = {{"type", "number"}};
  const json positive = {{"type", "number"}, {"exclusiveMinimum", 0}};
  auto distortion = [&](const std::vector<std::string>& names) {
    json props = json::object();
    for (const auto& n : names)
      props[n] = num;
    return json{{"type", "object"},
                {"properties", props},
                {"required", names},
                {"additionalProperties", false}};
  };
  json variants = json::array();
  for (const std::string model : {"brown", "opencv_fisheye", "equirectangular"}) {
    json props = {
        {"images",
         {{"type", "string"},
          {"description",
           "Directory relative to the input directory. Use '.' for the root. May be omitted "
           "only for a single camera, which then applies to all images."}}},
        {"camera_model", {{"const", model}}},
        {"width", {{"type", "integer"}, {"minimum", 1}}},
        {"height", {{"type", "integer"}, {"minimum", 1}}}};
    json required = json::array({"camera_model", "width", "height"});
    if (model != "equirectangular") {
      props["fx"] = positive;
      props["fy"] = positive;
      props["cx"] = num;
      props["cy"] = num;
      props["distortion"] =
          distortion(model == "brown" ? std::vector<std::string>{"k1", "k2", "k3", "p1", "p2"}
                                      : std::vector<std::string>{"k1", "k2", "k3", "k4"});
      props["intrinsics_mode"] = {
          {"type", "string"},
          {"enum", {"fixed", "refine"}},
          {"default", "fixed"},
          {"description", "fixed keeps the supplied calibration; refine allows a small adjustment. "
                          "Automatic estimation (auto) is reserved for a future version."}};
      for (const char* k : {"fx", "fy", "cx", "cy", "distortion"})
        required.push_back(k);
    }
    if (model == "opencv_fisheye") {
      props["theta_max"] = {
          {"type", "number"}, {"exclusiveMinimum", 0}, {"maximum", 3.14159265358979323846}};
      props["fov_deg"] = {{"type", "number"}, {"exclusiveMinimum", 0}, {"maximum", 360}};
      props["image_circle"] = {{"type", "object"},
                               {"properties", {{"cx", num}, {"cy", num}, {"radius", positive}}},
                               {"required", {"cx", "cy", "radius"}},
                               {"additionalProperties", false}};
    }
    variants.push_back({{"type", "object"},
                        {"properties", props},
                        {"required", required},
                        {"additionalProperties", false}});
  }
  json examples = {
      {"brown",
       {{"schema_version", 1},
        {"cameras",
         {{{"camera_model", "brown"},
           {"width", 752},
           {"height", 480},
           {"fx", 458.65},
           {"fy", 457.30},
           {"cx", 367.22},
           {"cy", 248.38},
           {"distortion", {{"k1", 0.0}, {"k2", 0.0}, {"k3", 0.0}, {"p1", 0.0}, {"p2", 0.0}}},
           {"intrinsics_mode", "fixed"}}}}}},
      {"opencv_fisheye",
       {{"schema_version", 1},
        {"cameras",
         {{{"camera_model", "opencv_fisheye"},
           {"width", 512},
           {"height", 512},
           {"fx", 190.98},
           {"fy", 190.97},
           {"cx", 254.93},
           {"cy", 256.90},
           {"distortion", {{"k1", 0.0}, {"k2", 0.0}, {"k3", 0.0}, {"k4", 0.0}}},
           {"theta_max", 1.91986},
           {"intrinsics_mode", "fixed"}}}}}},
      {"equirectangular",
       {{"schema_version", 1},
        {"cameras", {{{"camera_model", "equirectangular"}, {"width", 2048}, {"height", 1024}}}}}}};
  return {{"schema",
           {{"$schema", "https://json-schema.org/draft/2020-12/schema"},
            {"title", "InsightAT camera calibration"},
            {"type", "object"},
            {"properties",
             {{"schema_version", {{"const", 1}}},
              {"cameras", {{"type", "array"}, {"minItems", 1}, {"items", {{"oneOf", variants}}}}}}},
            {"required", {"schema_version", "cameras"}},
            {"additionalProperties", false}}},
          {"examples", examples},
          {"conventions",
           {{"pixels", "Original image pixels; origin at the top-left corner."},
            {"distortion", "OpenCV"},
            {"resolution", "Every image must match the camera resolution; no automatic scaling."},
            {"equirectangular",
             "Supported by the default pipeline only. Ordered --video frames may supply one "
             "2:1 equirectangular camera file; that combination stays on the default spherical "
             "pipeline and keeps --refine off."}}}};
}

json pipeline_capabilities() {
  json models = json::object();
  for (const auto& c : kCapabilities) {
    models[c.model] = {{"default", true},
                       {"calibrated", c.calibrated},
                       {"final_reregistration", c.postprocess},
                       {"high_precision_refinement", c.postprocess},
                       {"automatic_intrinsics", std::string(c.model) == "brown"}};
  }
  return {
      {"default_strategy", "default"},
      {"strategies",
       {{"default",
         {{"summary",
           "Original pipeline; pinhole intrinsics are estimated from EXIF or geometry. "
           "Equirectangular still images use --camera-model; ordered equirectangular --video "
           "frames keep this strategy even when a camera file is supplied."},
          {"default_refine", "off"}}},
        {"calibrated",
         {{"summary", "Use known intrinsics and distortion for Brown, fisheye, or mixed cameras."},
          {"default_refine", "on"}}}}},
      {"camera_models", models},
      {"mixed_cameras", {{"brown+opencv_fisheye", true}}},
      {"refine",
       {{"values", {"off", "on", "record"}},
        {"default_strategy", "off"},
        {"calibrated_strategy", "on"}}},
      {"geometry_backends", {"auto", "bearing-cuda", "cpu", "legacy-cuda"}},
      {"camera_schema_command", "isat camera-schema"},
      {"result", "result.json"}};
}

json project_camera_fingerprints(const json& project) {
  json cameras = json::array();
  json optimization = json::array();
  for (const auto& c : array_or_empty(project, "cameras")) {
    json camera = camera_to_project_json(camera_from_project_json(c));
    optimization.push_back(camera["allow_refinement"]);
    camera.erase("allow_refinement");
    cameras.push_back(std::move(camera));
  }
  json mapping = json::array();
  const size_t count = cameras.size();
  for (const auto& image : array_or_empty(project, "images")) {
    int index = image.value("camera_index", 0);
    if (index < 0 || static_cast<size_t>(index) >= count)
      index = 0;
    mapping.push_back(index);
  }
  return {{"project_cameras_sha256",
           json_sha256({{"cameras", cameras}, {"image_to_camera_index", mapping}})},
          {"project_camera_optimization_sha256", json_sha256(optimization)}};
}

json project_camera_fingerprints(const fs::path& project_path, const json& pending_project) {
  if (!pending_project.is_null())
    return project_camera_fingerprints(pending_project);
  if (!fs::exists(project_path))
    return json::object();
  return project_camera_fingerprints(read_json_strict(project_path));
}

std::set<std::string> stale_pipeline_steps(const fs::path& work) {
  std::set<std::string> stale;
  const fs::path path = work / "pipeline_stages.json";
  if (!fs::exists(path))
    return stale;
  const json state = read_json_strict(path);
  if (!state.is_object() || !state.contains("stale_steps") || !state["stale_steps"].is_array())
    invalid("invalid pipeline stage state: " + path.string());
  for (const auto& step : state["stale_steps"]) {
    if (!step.is_string())
      invalid("invalid pipeline stage state: " + path.string());
    stale.insert(step.get<std::string>());
  }
  return stale;
}

void write_stale_pipeline_steps(const fs::path& work, const std::set<std::string>& stale) {
  const fs::path path = work / "pipeline_stages.json";
  if (stale.empty()) {
    std::error_code ec;
    fs::remove(path, ec);
    if (ec)
      throw std::runtime_error("cannot remove " + path.string() + ": " + ec.message());
    return;
  }
  write_json_atomic(path, {{"schema_version", 1}, {"stale_steps", stale}});
}

bool reconstruction_is_stale(const std::set<std::string>& stale) {
  for (const char* step :
       {"create", "extract", "match", "tracks", "incremental_sfm", "final_refinement"})
    if (stale.count(step))
      return true;
  return false;
}

std::optional<int> read_colmap_point_count(const fs::path& sfm_out) {
  const fs::path colmap = sfm_out / "colmap" / "sparse" / "0";
  {
    std::ifstream binary(colmap / "points3D.bin", std::ios::binary);
    unsigned char header[8] = {};
    if (binary.read(reinterpret_cast<char*>(header), sizeof(header))) {
      uint64_t count = 0;
      for (int i = 0; i < 8; ++i)
        count |= static_cast<uint64_t>(header[i]) << (8 * i);
      if (count <= static_cast<uint64_t>(std::numeric_limits<int>::max()))
        return static_cast<int>(count);
    }
  }
  std::ifstream text(colmap / "points3D.txt");
  if (text) {
    int points = 0;
    std::string line;
    while (std::getline(text, line)) {
      if (!line.empty() && line[0] != '#')
        ++points;
    }
    return points;
  }
  return std::nullopt;
}

fs::path reconstruction_directory(const fs::path& work) {
  const json config = read_json_optional(work / "pipeline_config.json");
  if (config.is_object() && config.value("track_mode", "prebuilt") == "incremental")
    return work / "incremental_tracks" / "incremental_sfm";
  const fs::path standard = work / "incremental_sfm";
  const fs::path incremental = work / "incremental_tracks" / "incremental_sfm";
  if (!fs::exists(standard / "poses.json") && fs::exists(incremental / "poses.json"))
    return incremental;
  if (!fs::exists(standard) && fs::exists(work / "incremental_tracks"))
    return incremental;
  return standard;
}

json postprocessing_summary(const json& report) {
  json out = {{"reregistration", {{"status", "off"}}}, {"refinement", {{"status", "off"}}}};
  if (!report.is_object())
    return out;
  const json options = object_or_empty(report, "options");
  const std::string rr = options.value("final_reregistration", "off");
  const std::string hp = options.value("high_precision_refinement", "off");
  const json detection = object_or_empty(report, "detection_initial");
  if (rr != "off") {
    int changed = 0, failed = 0;
    for (const auto& e : array_or_empty(report, "reregistration")) {
      const std::string stage = e.value("stage", "");
      if (stage == "final_reregistration" || stage == "final_reregistration_second") {
        changed += e.value("accepted", 0);
        failed += e.value("failed", 0);
      }
    }
    const json acceptance = object_or_empty(report, "reregistration_acceptance");
    std::string status = rr == "record" ? "recorded" : "accepted";
    std::string reason;
    if (rr == "on" && !acceptance.value("accepted", true)) {
      status = "rolled_back";
      reason = acceptance.value("reason", "");
      changed = 0;
    }
    out["reregistration"] = {{"status", status},
                             {"flagged", detection.value("marked", 0)},
                             {"reregistered", changed},
                             {"failed", failed}};
    if (!reason.empty())
      out["reregistration"]["reason"] = reason;
    if (report.contains("second_reregistration_rollback"))
      out["reregistration"]["second_pass_rollback"] = report["second_reregistration_rollback"];
  }
  if (hp != "off") {
    int accepted = 0;
    std::string reason;
    const json rounds = array_or_empty(report, "high_precision_rounds");
    for (const auto& r : rounds) {
      if (r.value("accepted", false))
        ++accepted;
      else if (reason.empty())
        reason = r.value("reason", "");
    }
    std::string status = "accepted";
    if (!reason.empty() || (rounds.size() > static_cast<size_t>(accepted)))
      status = accepted > 0 ? "partially_accepted" : "rolled_back";
    out["refinement"] = {
        {"status", status}, {"accepted_rounds", accepted}, {"attempted_rounds", rounds.size()}};
    if (!reason.empty())
      out["refinement"]["reason"] = reason;
  }
  return out;
}

json build_pipeline_result(const fs::path& work, const fs::path& sfm_out, const json& config,
                           const std::string& run_id, const std::string& status,
                           const std::string& code, const std::string& error,
                           const json& warnings) {
  const json project = read_json_optional(work / "images_all.json");
  const auto stale = stale_pipeline_steps(work);
  const bool stale_reconstruction = reconstruction_is_stale(stale);
  const json poses =
      stale_reconstruction ? json(nullptr) : read_json_optional(sfm_out / "poses.json");
  const json images = array_or_empty(project, "images");
  const json registered = array_or_empty(poses, "poses");
  std::set<int> registered_ids;
  for (const auto& p : registered)
    registered_ids.insert(p.value("image_index", -1));

  json artifacts = json::object();
  auto artifact = [&](const std::string& name, const fs::path& path) {
    if (fs::exists(path)) {
      const fs::path rel = path.lexically_relative(work);
      artifacts[name] = rel.empty() ? path.generic_string() : rel.generic_string();
    }
  };
  if (!stale_reconstruction) {
    artifact("poses", sfm_out / "poses.json");
    artifact("colmap", sfm_out / "colmap" / "sparse" / "0");
    artifact("tracks", sfm_out / "tracks.isat_tracks");
    artifact("bundler", sfm_out / "bundler" / "bundle.out");
    artifact("final_refinement_report", sfm_out / "final_refinement" / "report.json");
    artifact("checkpoint", sfm_out / "final_refinement" / "checkpoint");
    if (!stale.count("undistort"))
      artifact("pinhole_tiles", sfm_out / "pinhole_tiles");
  }
  artifact("timing", work / "sfm_timing.json");
  artifact("pipeline_config", work / "pipeline_config.json");
  if (config.contains("video")) {
    artifact("video_frames", work / "video/frames.json");
    if (!stale.count("match"))
      artifact("video_pairs", work / "match/pairs_retrieve.json");
  }

  const json input_cameras = array_or_empty(project, "cameras");
  const json final_cameras = array_or_empty(poses, "cameras");
  json cameras = json::array();
  for (size_t i = 0; i < std::max(input_cameras.size(), final_cameras.size()); ++i) {
    json entry = {{"camera_index", i}};
    if (i < input_cameras.size()) {
      const auto K = camera_from_project_json(input_cameras[i]);
      entry["input"] = camera_to_public_json(K);
      entry["source"] = camera::intrinsics_source_name(K.source);
      const bool trusted = K.source == camera::IntrinsicsSource::kUser ||
                           K.source == camera::IntrinsicsSource::kImported;
      entry["fixed"] = config.value("fix_intrinsics", false) || K.is_equirectangular() ||
                       (trusted && !K.allow_refinement);
    }
    if (i < final_cameras.size()) {
      camera::Intrinsics K = camera_from_project_json(final_cameras[i]);
      // Pose output omits the fisheye field-of-view limits, which optimization does not change.
      if (K.is_fisheye() && i < input_cameras.size()) {
        const auto input = camera_from_project_json(input_cameras[i]);
        if (input.model == K.model) {
          const json& f = final_cameras[i];
          if (!f.contains("theta_max"))
            K.theta_max = input.theta_max;
          if (!f.contains("fov_deg"))
            K.fov_deg = input.fov_deg;
          if (!f.contains("image_circle_radius")) {
            K.image_circle_cx = input.image_circle_cx;
            K.image_circle_cy = input.image_circle_cy;
            K.image_circle_radius = input.image_circle_radius;
          }
        }
      }
      entry["final"] = camera_to_public_json(K);
    }
    cameras.push_back(std::move(entry));
  }

  json unregistered = json::array();
  if (poses.is_object())
    for (size_t i = 0; i < images.size(); ++i)
      if (!registered_ids.count(static_cast<int>(i)))
        unregistered.push_back(i);

  int points = 0;
  const json report = stale_reconstruction
                          ? json(nullptr)
                          : read_json_optional(sfm_out / "final_refinement" / "report.json");
  // Fisheye reconstructions are exported to COLMAP without a Bundler file.
  if (!stale_reconstruction) {
    const auto colmap_points = read_colmap_point_count(sfm_out);
    bool counted = colmap_points.has_value();
    points = colmap_points.value_or(0);
    if (!counted && report.is_object() && report.contains("final") && report["final"].is_object())
      points = report["final"].value("points", 0);
    if (!counted && points == 0) {
      std::ifstream bundle(sfm_out / "bundler" / "bundle.out");
      std::string header;
      int cams = 0;
      if (bundle && std::getline(bundle, header))
        bundle >> cams >> points;
    }
  }

  json all_warnings = warnings.is_array() ? warnings : json::array();
  const json post = postprocessing_summary(report);
  for (const char* key : {"reregistration", "refinement"}) {
    const std::string s = post[key].value("status", "off");
    if (s == "rolled_back" || s == "partially_accepted")
      all_warnings.push_back(std::string(key) + " " + s + ": " +
                             post[key].value("reason", std::string("candidate rejected")));
  }
  if (!stale.empty()) {
    std::string names;
    for (const auto& step : stale)
      names += (names.empty() ? "" : ", ") + step;
    all_warnings.push_back("Stale pipeline stages must be rerun: " + names);
  }
  json result = {{"schema_version", 1},
                 {"run_id", run_id},
                 {"status", status == "completed" && stale_reconstruction ? "partial" : status},
                 {"strategy", config.value("strategy", "default")},
                 {"geometry_backend", config.value("geometry_backend", "")},
                 {"input_images", images.size()},
                 {"registered_images", registered_ids.size()},
                 {"unregistered_images", unregistered},
                 {"sparse_points", points},
                 {"distortion_convention", "opencv"},
                 {"pose_convention", "x_cam = R * (X_world - C); R is row-major"},
                 {"scale", "arbitrary"},
                 {"cameras", cameras},
                 {"postprocessing", post},
                 {"artifacts", artifacts},
                 {"warnings", all_warnings}};
  if (!stale.empty())
    result["stale_steps"] = stale;
  if (status == "failed") {
    result["code"] = code.empty() ? "run_failed" : code;
    result["error"] = error;
  }
  return result;
}

} // namespace tools
} // namespace insight
