#include "cli_events.h"
#include "colmap_sparse_stats.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>

namespace fs = std::filesystem;

static int g_fails = 0;

static void expect(bool cond, const std::string& msg) {
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    ++g_fails;
  }
}

static void write_le_u64(std::ostream& out, uint64_t v) {
  out.write(reinterpret_cast<const char*>(&v), sizeof(v));
}
static void write_le_u32(std::ostream& out, uint32_t v) {
  out.write(reinterpret_cast<const char*>(&v), sizeof(v));
}
static void write_le_i32(std::ostream& out, int32_t v) {
  out.write(reinterpret_cast<const char*>(&v), sizeof(v));
}
static void write_le_f64(std::ostream& out, double v) {
  out.write(reinterpret_cast<const char*>(&v), sizeof(v));
}

int main() {
  using insight::tools::make_event;
  nlohmann::json ok = make_event("catalog", true, {{"n", 1}});
  expect(ok["type"] == "catalog" && ok["ok"] == true && ok["data"]["n"] == 1, "ok event shape");
  nlohmann::json bad =
      make_event("describe", false, {{"name", "x"}}, "unknown tool", "unknown_tool");
  expect(bad["ok"] == false && bad["error"] == "unknown tool" && bad["code"] == "unknown_tool",
         "error event shape");

  const fs::path dir = fs::temp_directory_path() / "isat_cli_agent_colmap";
  fs::remove_all(dir);
  fs::create_directories(dir);

  {
    std::ofstream cams(dir / "cameras.bin", std::ios::binary);
    write_le_u64(cams, 1);
    write_le_u32(cams, 1);
    write_le_i32(cams, 1); // PINHOLE
    write_le_u64(cams, 100);
    write_le_u64(cams, 80);
    write_le_f64(cams, 50);
    write_le_f64(cams, 50);
    write_le_f64(cams, 50);
    write_le_f64(cams, 40);
  }
  {
    std::ofstream imgs(dir / "images.bin", std::ios::binary);
    write_le_u64(imgs, 1);
    write_le_u32(imgs, 1);
    for (int i = 0; i < 7; ++i)
      write_le_f64(imgs, i == 0 ? 1.0 : 0.0);
    write_le_u32(imgs, 1);
    const char* name = "a.jpg";
    imgs.write(name, 6);
    write_le_u64(imgs, 0);
  }
  {
    std::ofstream pts(dir / "points3D.bin", std::ios::binary);
    write_le_u64(pts, 2);
    for (int p = 0; p < 2; ++p) {
      write_le_u64(pts, static_cast<uint64_t>(p + 1));
      write_le_f64(pts, 0);
      write_le_f64(pts, 0);
      write_le_f64(pts, 1);
      unsigned char rgb[3] = {1, 2, 3};
      pts.write(reinterpret_cast<char*>(rgb), 3);
      write_le_f64(pts, 0.1);
      write_le_u64(pts, 0);
    }
  }

  auto stats = insight::tools::read_colmap_sparse_stats(dir.string());
  expect(stats.ok, "binary COLMAP stats ok");
  expect(stats.cameras == 1, "camera count");
  expect(stats.registered_images == 1, "registered image count");
  expect(stats.points3d == 2, "point count");
  expect(!stats.image_names.empty() && stats.image_names[0] == "a.jpg", "image name");
  expect(!stats.image_ids.empty() && stats.image_ids[0] == 1, "image id");

  fs::remove_all(dir);
  if (g_fails) {
    std::cerr << g_fails << " checks failed\n";
    return 1;
  }
  std::cout << "test_cli_agent ok\n";
  return 0;
}
