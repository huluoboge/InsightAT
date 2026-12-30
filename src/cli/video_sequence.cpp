#include "video_sequence.h"

#include <algorithm>
#include <charconv>
#include <climits>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>

namespace insight::tools {
namespace fs = std::filesystem;
using json = StrategyJson;

namespace {
std::vector<std::string> csv_fields(const std::string& line) {
  std::vector<std::string> fields;
  size_t pos = 0;
  while (true) {
    std::string field;
    const bool quoted = pos < line.size() && line[pos] == '"';
    if (quoted) {
      ++pos;
      if (pos == line.size())
        throw std::invalid_argument("unterminated field");
    }
    while (pos < line.size()) {
      if (!quoted && line[pos] == ',')
        break;
      if (line[pos] == '"') {
        if (!quoted)
          throw std::invalid_argument("unexpected quote");
        ++pos;
        if (pos == line.size() || line[pos] == ',')
          break;
        if (line[pos] != '"')
          throw std::invalid_argument("invalid closing quote");
      }
      field.push_back(line[pos++]);
      if (quoted && pos == line.size())
        throw std::invalid_argument("unterminated field");
    }
    fields.push_back(std::move(field));
    if (pos == line.size())
      return fields;
    ++pos;
  }
}

int64_t integer_field(const std::string& text) {
  int64_t result;
  const char* end = text.data() + text.size();
  auto parsed = std::from_chars(text.data(), end, result);
  if (parsed.ec != std::errc() || parsed.ptr != end)
    throw std::invalid_argument("invalid integer " + text);
  return result;
}

json read_video_csv(const fs::path& path) {
  std::ifstream file(path);
  if (!file)
    throw std::invalid_argument("cannot read " + path.string());
  json frames = json::array();
  std::string line;
  std::vector<std::string> columns;
  int number = 0;
  try {
    while (std::getline(file, line)) {
      ++number;
      if (!line.empty() && line.back() == '\r')
        line.pop_back();
      if (number == 1) {
        if (line.compare(0, 3, "\xef\xbb\xbf") == 0)
          line.erase(0, 3);
        columns = csv_fields(line);
        std::set<std::string> names(columns.begin(), columns.end());
        if (names.size() != columns.size() || !names.count("path"))
          throw std::invalid_argument("expected unique columns including path");
        continue;
      }
      const auto values = csv_fields(line);
      if (values.size() != columns.size())
        throw std::invalid_argument("wrong field count");
      json frame = json::object();
      for (size_t i = 0; i < columns.size(); ++i) {
        const auto& key = columns[i];
        const auto& value = values[i];
        if (key == "path")
          frame[key] = value;
        else if (key == "timestamp_ns") {
          if (!value.empty())
            frame["timestamp"] = integer_field(value) * 1e-9;
        } else if (key == "frame" || key == "segment") {
          if (!value.empty())
            frame[key] = integer_field(value);
        } else if (key == "keyframe") {
          if (value == "1" || value == "true")
            frame[key] = true;
          else if (value == "0" || value == "false")
            frame[key] = false;
          else
            throw std::invalid_argument("invalid keyframe");
        } else {
          throw std::invalid_argument("unknown column " + key);
        }
      }
      frames.push_back(std::move(frame));
    }
  } catch (const std::invalid_argument& e) {
    throw std::invalid_argument(path.string() + ":" + std::to_string(number) + ": " + e.what());
  }
  if (file.bad())
    throw std::runtime_error("error reading " + path.string());
  return frames;
}
} // namespace

json video_sequence(const PipelineImageGroup& group, int stride, const fs::path& source) {
  if (stride < 1 || group.relative != ".")
    throw std::invalid_argument("video requires a flat frame directory and positive stride");
  auto manifest = source.empty() ? group.path / "frames.json" : source;
  if (source.empty() && fs::exists(group.path / "frames.csv")) {
    if (fs::exists(manifest))
      throw std::invalid_argument("choose frames.csv or frames.json with --video-manifest");
    manifest = group.path / "frames.csv";
  }
  json frames = json::array();
  if (manifest.extension() == ".csv") {
    frames = read_video_csv(manifest);
  } else if (!source.empty() || fs::exists(manifest)) {
    const auto doc = read_json_strict(manifest);
    frames = doc.at("frames");
    if (!frames.is_array() || doc.at("schema_version") != 1)
      throw std::invalid_argument("expected frames.json schema_version 1 and frames array");
  } else {
    for (const auto& image : group.images)
      frames.push_back({{"path", image.filename().string()}});
  }
  const bool selected = (!source.empty() || manifest.extension() == ".csv") && !frames.empty() &&
                        frames.front().contains("keyframe");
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
    if ((!source.empty() || manifest.extension() == ".csv") && f.contains("keyframe") != selected)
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
