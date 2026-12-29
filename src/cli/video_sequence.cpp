#include "video_sequence.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <stdexcept>

namespace insight::tools {
namespace fs = std::filesystem;
using json = StrategyJson;

json video_sequence(const PipelineImageGroup& group, int stride, const fs::path& source) {
  if (stride < 1 || group.relative != ".")
    throw std::invalid_argument("video requires a flat frame directory and positive stride");
  const auto manifest = source.empty() ? group.path / "frames.json" : source;
  json frames = json::array();
  if (!source.empty() || fs::exists(manifest)) {
    const auto doc = read_json_strict(manifest);
    frames = doc.at("frames");
    if (!frames.is_array() || doc.at("schema_version") != 1)
      throw std::invalid_argument("expected frames.json schema_version 1 and frames array");
  } else {
    for (const auto& image : group.images)
      frames.push_back({{"path", image.filename().string()}});
  }
  const bool selected = !source.empty() && !frames.empty() && frames.front().contains("keyframe");
  if (selected && stride != 1)
    throw std::invalid_argument("explicit keyframes cannot be combined with --video-stride");
  std::set<std::string> available;
  for (const auto& image : group.images)
    available.insert(image.filename().string());
  json result = json::array();
  int index = 0, previous_segment = -1;
  int64_t previous_number = -1, first_number = 0;
  for (const auto& f : frames) {
    const auto name = f.at("path").get<std::string>();
    const auto segment = f.value("segment", json(0));
    const auto number = f.value("frame", json(result.size()));
    const auto time = f.value("timestamp", json(nullptr));
    if (!segment.is_number_integer() || segment < 0 || segment > INT_MAX ||
        !number.is_number_integer() || number < 0 ||
        (number.is_number_unsigned() && number.get<uint64_t>() > INT64_MAX) ||
        (!time.is_null() && (!time.is_number() || !std::isfinite(time.get<double>()))) ||
        name.empty() || fs::path(name).filename() != name)
      throw std::invalid_argument("invalid video frame metadata: " + name);
    const int s = segment.get<int>();
    const int64_t n = number.get<int64_t>();
    if (s < previous_segment ||
        (s == previous_segment &&
         (n <= previous_number || time.is_null() != result.back()["timestamp"].is_null() ||
          (!time.is_null() && time <= result.back()["timestamp"]))))
      throw std::invalid_argument("video frames must increase in frame and timestamp order");
    if (s != previous_segment)
      first_number = n;
    previous_segment = s;
    previous_number = n;
    const bool present = available.erase(name);
    if (!present && fs::exists(group.path / name))
      throw std::invalid_argument("duplicate or unsupported frame: " + name);
    if (!source.empty() && f.contains("keyframe") != selected)
      throw std::invalid_argument("specify keyframe on every frame or none");
    const bool keep =
        present && (selected ? f.at("keyframe").get<bool>() : (n - first_number) % stride == 0);
    result.push_back({{"segment", s},
                      {"frame", n},
                      {"timestamp", time},
                      {"path", name},
                      {"keyframe", keep},
                      {"image_index", keep ? json(index++) : json(nullptr)},
                      {"status", !present ? "missing"
                                 : keep   ? "keyframe"
                                          : "skipped"}});
  }
  if (index < 2)
    throw std::invalid_argument("video requires at least two selected frames");
  return {{"schema_version", 1}, {"stride", stride}, {"keyframes", index}, {"frames", result}};
}

void check_video_project(const json& sequence, const json& project) {
  const auto& images = project.at("images");
  if (images.size() != sequence.at("keyframes").get<size_t>())
    throw std::invalid_argument("video keyframe count differs from project");
  for (const auto& f : sequence.at("frames")) {
    if (!f.at("keyframe").get<bool>())
      continue;
    const auto& image = images.at(f.at("image_index").get<size_t>());
    if (image.at("image_index") != f.at("image_index") ||
        fs::path(image.at("path").get<std::string>()).filename().string() != f.at("path"))
      throw std::invalid_argument("video keyframe order differs from project");
  }
}

json video_pairs(const json& sequence, const json& retrieved) {
  std::vector<int> segments;
  for (const auto& f : sequence.at("frames"))
    if (f.at("keyframe").get<bool>())
      segments.push_back(f.at("segment").get<int>());
  const int count = static_cast<int>(segments.size());
  std::map<std::pair<int, int>, int> sources;
  for (int i = 0; i < count; ++i)
    for (int gap : {1, 2, 3, 4, 5, 8, 16, 32})
      if (gap < count - i && segments[i] == segments[i + gap])
        sources[{i, i + gap}] = 1;
  if (!retrieved.is_array())
    throw std::invalid_argument("invalid retrieval pairs");
  for (const auto& p : retrieved) {
    int i = p.at("image1_index").get<int>(), j = p.at("image2_index").get<int>();
    if (i > j)
      std::swap(i, j);
    if (i < 0 || i == j || j >= count)
      throw std::invalid_argument("invalid video retrieval index");
    if (segments[i] == segments[j])
      sources[{i, j}] |= 2;
  }
  json pairs = json::array();
  for (const auto& [edge, flags] : sources)
    pairs.push_back({{"image1_index", edge.first},
                     {"image2_index", edge.second},
                     {"temporal", bool(flags & 1)},
                     {"retrieval", bool(flags & 2)}});
  return {{"pairs", std::move(pairs)}};
}
} // namespace insight::tools
