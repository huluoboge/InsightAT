#include "verified_matches.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <glog/logging.h>
#include <limits>
#include <sys/stat.h>
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <io.h>
#include <process.h>
#include <share.h>
#include <windows.h>
#else
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace insight {
namespace sfm {
namespace {

int file_process_id() {
#if defined(_WIN32)
  return _getpid();
#else
  return static_cast<int>(::getpid());
#endif
}

int open_read_only(const std::string& path) {
#if defined(_WIN32)
  int fd = -1;
  if (_sopen_s(&fd, path.c_str(), _O_RDONLY | _O_BINARY, _SH_DENYNO, 0) != 0)
    return -1;
  return fd;
#else
  return ::open(path.c_str(), O_RDONLY);
#endif
}

void close_file(int fd) {
#if defined(_WIN32)
  _close(fd);
#else
  ::close(fd);
#endif
}

constexpr char kMagic[8] = {'I', 'S', 'A', 'T', 'C', 'G', '0', '1'};
constexpr uint32_t kVersion = 1;
constexpr size_t kCacheImages = 32;
constexpr uint64_t kFlushEdges = 1u << 20;
constexpr size_t kMappedChunk = 1u << 20;

uint32_t mapped_u32(const char* p) {
  uint32_t v;
  std::memcpy(&v, p, sizeof(v));
  return v;
}

#pragma pack(push, 1)
struct FileHeader {
  char magic[8];
  uint32_t version;
  uint32_t n_images;
  uint64_t directed_edges;
};

struct ImageRecord {
  uint64_t offset;
  uint32_t nbytes;
  uint32_t max_feature;
  uint32_t n_edges;
};

struct SpillEdge {
  uint32_t feature;
  uint32_t other_image;
  uint32_t other_feature;
};

struct DiskEdge {
  uint32_t other_image;
  uint32_t other_feature;
};
#pragma pack(pop)

} // namespace

std::string verified_matches_path_from_tracks(const std::string& tracks_path) {
  const std::filesystem::path p(tracks_path);
  return (p.parent_path() / (p.stem().string() + ".isat_cg")).string();
}

VerifiedMatchWriter::VerifiedMatchWriter(int n_images) : n_images_(n_images) {
  if (n_images_ <= 0)
    return;
  spill_dir_ = (std::filesystem::temp_directory_path() /
                ("isat-cg-" + std::to_string(file_process_id()) + "-" +
                 std::to_string(reinterpret_cast<uintptr_t>(this))))
                   .string();
  std::error_code ec;
  std::filesystem::create_directories(spill_dir_, ec);
  if (ec) {
    LOG(ERROR) << "VerifiedMatchWriter: cannot create spill dir " << spill_dir_;
    return;
  }
  spill_paths_.resize(static_cast<size_t>(n_images_));
  buffers_.resize(static_cast<size_t>(n_images_));
  for (int i = 0; i < n_images_; ++i)
    spill_paths_[static_cast<size_t>(i)] =
        (std::filesystem::path(spill_dir_) / (std::to_string(i) + ".edges")).string();
  ok_ = true;
}

VerifiedMatchWriter::~VerifiedMatchWriter() {
  if (spill_dir_.empty())
    return;
  std::error_code ec;
  std::filesystem::remove_all(spill_dir_, ec);
}

bool VerifiedMatchWriter::flush_buffers() {
  if (!ok_)
    return false;
  for (int im = 0; im < n_images_; ++im) {
    auto& buf = buffers_[static_cast<size_t>(im)];
    if (buf.empty())
      continue;
    FILE* f = std::fopen(spill_paths_[static_cast<size_t>(im)].c_str(), "ab");
    if (!f) {
      ok_ = false;
      LOG(ERROR) << "VerifiedMatchWriter: spill append failed";
      return false;
    }
    const size_t n = buf.size() / 3;
    std::vector<SpillEdge> edges(n);
    for (size_t i = 0; i < n; ++i)
      edges[i] = SpillEdge{buf[i * 3], buf[i * 3 + 1], buf[i * 3 + 2]};
    const bool wrote = std::fwrite(edges.data(), sizeof(SpillEdge), n, f) == n;
    std::fclose(f);
    buf.clear();
    if (!wrote) {
      ok_ = false;
      LOG(ERROR) << "VerifiedMatchWriter: spill write failed";
      return false;
    }
  }
  buffered_edges_ = 0;
  return true;
}

void VerifiedMatchWriter::add_match(uint32_t image1, uint32_t feature1, uint32_t image2,
                                    uint32_t feature2) {
  if (!ok_ || image1 == image2)
    return;
  if (image1 >= static_cast<uint32_t>(n_images_) || image2 >= static_cast<uint32_t>(n_images_))
    return;
  auto& a = buffers_[image1];
  auto& b = buffers_[image2];
  a.push_back(feature1);
  a.push_back(image2);
  a.push_back(feature2);
  b.push_back(feature2);
  b.push_back(image1);
  b.push_back(feature1);
  ++undirected_edges_;
  buffered_edges_ += 2;
  if (buffered_edges_ >= kFlushEdges)
    flush_buffers();
}

bool VerifiedMatchWriter::finish(const std::string& path) {
  if (!ok_ || !flush_buffers())
    return false;
  std::filesystem::path out_path(path);
  if (out_path.has_parent_path()) {
    std::error_code ec;
    std::filesystem::create_directories(out_path.parent_path(), ec);
  }
  FILE* out = std::fopen(path.c_str(), "wb");
  if (!out) {
    LOG(ERROR) << "VerifiedMatchWriter: cannot write " << path;
    return false;
  }

  FileHeader header{};
  std::memcpy(header.magic, kMagic, 8);
  header.version = kVersion;
  header.n_images = static_cast<uint32_t>(n_images_);
  header.directed_edges = 0;
  if (std::fwrite(&header, sizeof(header), 1, out) != 1) {
    std::fclose(out);
    return false;
  }
  std::vector<ImageRecord> table(static_cast<size_t>(n_images_));
  if (std::fwrite(table.data(), sizeof(ImageRecord), table.size(), out) != table.size()) {
    std::fclose(out);
    return false;
  }

  uint64_t directed = 0;
  for (int im = 0; im < n_images_; ++im) {
    std::vector<SpillEdge> edges;
    FILE* in = std::fopen(spill_paths_[static_cast<size_t>(im)].c_str(), "rb");
    if (in) {
      std::fseek(in, 0, SEEK_END);
      const long bytes = std::ftell(in);
      std::fseek(in, 0, SEEK_SET);
      if (bytes > 0 && (bytes % static_cast<long>(sizeof(SpillEdge))) == 0) {
        edges.resize(static_cast<size_t>(bytes) / sizeof(SpillEdge));
        if (std::fread(edges.data(), sizeof(SpillEdge), edges.size(), in) != edges.size())
          edges.clear();
      }
      std::fclose(in);
    }
    std::sort(edges.begin(), edges.end(), [](const SpillEdge& a, const SpillEdge& b) {
      if (a.feature != b.feature)
        return a.feature < b.feature;
      if (a.other_image != b.other_image)
        return a.other_image < b.other_image;
      return a.other_feature < b.other_feature;
    });
    edges.erase(std::unique(edges.begin(), edges.end(),
                            [](const SpillEdge& a, const SpillEdge& b) {
                              return a.feature == b.feature && a.other_image == b.other_image &&
                                     a.other_feature == b.other_feature;
                            }),
                edges.end());

    uint32_t max_feature = 0;
    for (const auto& e : edges)
      max_feature = std::max(max_feature, e.feature);
    const uint32_t n_slots = edges.empty() ? 0 : (max_feature + 1);
    std::vector<uint32_t> offsets(n_slots == 0 ? 0 : n_slots + 1, 0);
    for (const auto& e : edges)
      ++offsets[e.feature + 1];
    for (uint32_t f = 0; f < n_slots; ++f)
      offsets[f + 1] += offsets[f];

    ImageRecord rec;
    rec.offset = static_cast<uint64_t>(std::ftell(out));
    rec.max_feature = n_slots == 0 ? 0 : max_feature;
    rec.n_edges = static_cast<uint32_t>(edges.size());
    rec.nbytes =
        static_cast<uint32_t>(offsets.size() * sizeof(uint32_t) + edges.size() * sizeof(DiskEdge));
    if (!offsets.empty() &&
        std::fwrite(offsets.data(), sizeof(uint32_t), offsets.size(), out) != offsets.size()) {
      std::fclose(out);
      return false;
    }
    for (const auto& e : edges) {
      DiskEdge d{e.other_image, e.other_feature};
      if (std::fwrite(&d, sizeof(d), 1, out) != 1) {
        std::fclose(out);
        return false;
      }
    }
    table[static_cast<size_t>(im)] = rec;
    directed += edges.size();
  }

  header.directed_edges = directed;
  if (std::fseek(out, 0, SEEK_SET) != 0 || std::fwrite(&header, sizeof(header), 1, out) != 1 ||
      std::fwrite(table.data(), sizeof(ImageRecord), table.size(), out) != table.size()) {
    std::fclose(out);
    return false;
  }
  std::fclose(out);
  LOG(INFO) << "Verified matches written: " << path << " images=" << n_images_
            << " directed_edges=" << directed << " undirected=" << undirected_edges_;
  return true;
}

void VerifiedMatchIndex::unmap_locked() const {
  if (mapped_) {
#if defined(_WIN32)
    UnmapViewOfFile(mapped_);
#else
    ::munmap(const_cast<char*>(mapped_), mapped_size_);
#endif
  }
  mapped_ = nullptr;
  mapped_size_ = 0;
  mapped_state_.clear();
  mapped_resident_ = 0;
  mapped_hand_ = 0;
}

VerifiedMatchIndex::~VerifiedMatchIndex() {
  unmap_locked();
  if (fd_ >= 0)
    close_file(fd_);
}

bool VerifiedMatchIndex::enable_mapped_reads() {
  std::lock_guard<std::mutex> lock(mu_);
  if (mapped_)
    return true;
  if (fd_ < 0)
    return false;
#if defined(_WIN32)
  struct _stat64 st {};
  if (_fstat64(fd_, &st) != 0 || st.st_size <= 0)
    return false;
#else
  struct stat st {};
  if (::fstat(fd_, &st) != 0 || st.st_size <= 0)
    return false;
#endif
  const uint64_t size = static_cast<uint64_t>(st.st_size);
  if (size > std::numeric_limits<size_t>::max())
    return false;
  for (const auto& m : images_) {
    if (m.offset > size || m.nbytes > size - m.offset)
      return false;
  }
#if defined(_WIN32)
  const intptr_t os_handle = _get_osfhandle(fd_);
  if (os_handle == -1 || os_handle == -2)
    return false;
  HANDLE mapping = CreateFileMappingW(reinterpret_cast<HANDLE>(os_handle), nullptr, PAGE_READONLY,
                                      0, 0, nullptr);
  if (!mapping)
    return false;
  void* p = MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, static_cast<size_t>(size));
  CloseHandle(mapping);
  if (!p)
    return false;
#else
  void* p = ::mmap(nullptr, static_cast<size_t>(size), PROT_READ, MAP_PRIVATE, fd_, 0);
  if (p == MAP_FAILED)
    return false;
#endif
  mapped_ = static_cast<const char*>(p);
  mapped_size_ = static_cast<size_t>(size);
  mapped_state_.assign((mapped_size_ + kMappedChunk - 1) / kMappedChunk, 0);
#if !defined(_WIN32)
  ::madvise(p, mapped_size_, MADV_RANDOM);
#endif
  return true;
}

bool VerifiedMatchIndex::mapped_image_valid(uint32_t image) const {
  const ImageMeta& m = images_[image];
  if (m.n_edges == 0 || m.nbytes == 0)
    return true;
  const uint64_t expect = (static_cast<uint64_t>(m.max_feature) + 2) * sizeof(uint32_t) +
                          static_cast<uint64_t>(m.n_edges) * sizeof(DiskEdge);
  return expect == m.nbytes;
}

void VerifiedMatchIndex::touch_mapped_locked(uint64_t begin, uint64_t end) const {
  if (end <= begin)
    return;
  const size_t first = static_cast<size_t>(begin / kMappedChunk);
  const size_t last = static_cast<size_t>((end - 1) / kMappedChunk);
  const size_t limit =
      cache_bytes_limit_ > 0
          ? std::max<size_t>(1, static_cast<size_t>(cache_bytes_limit_ / kMappedChunk))
          : kCacheImages;
  bool all_resident = true;
  for (size_t c = first; c <= last; ++c) {
    if (mapped_state_[c] == 0) {
      all_resident = false;
      mapped_state_[c] = 3;
      ++mapped_resident_;
      ++stats_.reads;
      stats_.bytes_read += std::min<uint64_t>(kMappedChunk, mapped_size_ - c * kMappedChunk);
    } else {
      mapped_state_[c] |= 2;
    }
  }
  if (all_resident) {
    ++stats_.hits;
    return;
  }
  while (mapped_resident_ > std::max(limit, last - first + 1)) {
    const size_t c = mapped_hand_;
    mapped_hand_ = (mapped_hand_ + 1) % mapped_state_.size();
    if (mapped_state_[c] == 0)
      continue;
    if ((mapped_state_[c] & 2) || (c >= first && c <= last)) {
      mapped_state_[c] &= static_cast<uint8_t>(~2u);
      continue;
    }
    const size_t off = c * kMappedChunk;
#if defined(_WIN32)
    // These pages are not locked. VirtualUnlock removes unlocked pages from the working set.
    VirtualUnlock(const_cast<char*>(mapped_ + off), std::min(kMappedChunk, mapped_size_ - off));
#else
    ::madvise(const_cast<char*>(mapped_ + off), std::min(kMappedChunk, mapped_size_ - off),
              MADV_DONTNEED);
#endif
    mapped_state_[c] = 0;
    --mapped_resident_;
  }
}

bool VerifiedMatchIndex::read_exact(uint64_t offset, void* dst, size_t n) const {
  auto* p = static_cast<char*>(dst);
  size_t got = 0;
#if defined(_WIN32)
  std::lock_guard<std::mutex> lock(read_mu_);
#endif
  while (got < n) {
#if defined(_WIN32)
    if (_lseeki64(fd_, static_cast<__int64>(offset + got), SEEK_SET) < 0)
      return false;
    const unsigned int chunk = static_cast<unsigned int>(
        std::min<size_t>(n - got, static_cast<size_t>(std::numeric_limits<int>::max())));
    const int r = _read(fd_, p + got, chunk);
#else
    const ssize_t r = ::pread(fd_, p + got, n - got, static_cast<off_t>(offset + got));
#endif
    if (r <= 0)
      return false;
    got += static_cast<size_t>(r);
  }
  return true;
}

bool VerifiedMatchIndex::open(const std::string& path) {
  unmap_locked();
  if (fd_ >= 0) {
    close_file(fd_);
    fd_ = -1;
  }
  path_ = path;
  fd_ = open_read_only(path);
  if (fd_ < 0) {
    LOG(ERROR) << "VerifiedMatchIndex: cannot open " << path;
    return false;
  }
  FileHeader header{};
  if (!read_exact(0, &header, sizeof(header)) || std::memcmp(header.magic, kMagic, 8) != 0 ||
      header.version != kVersion) {
    LOG(ERROR) << "VerifiedMatchIndex: bad header in " << path;
    close_file(fd_);
    fd_ = -1;
    return false;
  }
  n_images_ = static_cast<int>(header.n_images);
  directed_edges_ = header.directed_edges;
  std::vector<ImageRecord> table(static_cast<size_t>(n_images_));
  if (n_images_ > 0 &&
      !read_exact(sizeof(header), table.data(), table.size() * sizeof(ImageRecord))) {
    LOG(ERROR) << "VerifiedMatchIndex: truncated image table in " << path;
    close_file(fd_);
    fd_ = -1;
    return false;
  }
  images_.resize(table.size());
  for (size_t i = 0; i < table.size(); ++i) {
    images_[i].offset = table[i].offset;
    images_[i].nbytes = table[i].nbytes;
    images_[i].max_feature = table[i].max_feature;
    images_[i].n_edges = table[i].n_edges;
  }
  cache_.assign(cache_bytes_limit_ == 0 ? kCacheImages : 0, ImageBlock{});
  cache_index_.clear();
  cache_bytes_ = 0;
  LOG(INFO) << "Verified matches opened: " << path << " images=" << n_images_
            << " directed_edges=" << directed_edges_;
  return true;
}

namespace {
uint64_t block_bytes(const std::vector<uint32_t>& offsets,
                     const std::vector<VerifiedMatchEdge>& edges) {
  return offsets.size() * sizeof(uint32_t) + edges.size() * sizeof(VerifiedMatchEdge);
}
} // namespace

void VerifiedMatchIndex::set_cache_bytes(uint64_t bytes) {
  std::lock_guard<std::mutex> lock(mu_);
  cache_bytes_limit_ = bytes;
  cache_index_.clear();
  cache_bytes_ = 0;
  cache_.assign(bytes == 0 ? kCacheImages : 0, ImageBlock{});
}

VerifiedMatchStats VerifiedMatchIndex::stats() const {
  std::lock_guard<std::mutex> lock(mu_);
  return stats_;
}

const VerifiedMatchIndex::ImageBlock*
VerifiedMatchIndex::cached_image_block_locked(uint32_t image) const {
  if (fd_ < 0 || image >= static_cast<uint32_t>(n_images_))
    return nullptr;
  ImageBlock* slot = nullptr;
  ImageBlock* empty = nullptr;
  if (cache_bytes_limit_ > 0) {
    const auto found = cache_index_.find(image);
    if (found != cache_index_.end()) {
      ImageBlock& b = cache_[found->second];
      b.last_use = ++clock_;
      ++stats_.hits;
      return &b;
    }
    const ImageMeta& meta = images_[image];
    // Evict least recently used blocks. A single oversized block is still retained.
    while (!cache_.empty() && cache_bytes_ + meta.nbytes > cache_bytes_limit_) {
      size_t victim = cache_.size();
      for (size_t i = 0; i < cache_.size(); ++i) {
        if (!cache_[i].loaded)
          continue;
        if (victim == cache_.size() || cache_[i].last_use < cache_[victim].last_use)
          victim = i;
      }
      if (victim == cache_.size())
        break;
      ImageBlock& b = cache_[victim];
      cache_bytes_ -= block_bytes(b.offsets, b.edges);
      cache_index_.erase(b.image);
      b.loaded = false;
      b.offsets.clear();
      b.edges.clear();
    }
    for (auto& block : cache_) {
      if (!block.loaded) {
        slot = &block;
        break;
      }
    }
    if (!slot) {
      cache_.emplace_back();
      slot = &cache_.back();
    }
  } else {
    for (auto& block : cache_) {
      if (block.loaded && block.image == image) {
        ++stats_.hits;
        return &block;
      }
      if (!block.loaded && !empty)
        empty = &block;
    }
    slot = empty ? empty : &cache_.front();
    if (!empty) {
      // Evict the first loaded block. Callers copy neighbor lists before the next lookup.
      for (auto& block : cache_) {
        if (block.loaded) {
          slot = &block;
          break;
        }
      }
    }
  }

  const ImageMeta& meta = images_[image];
  slot->loaded = false;
  slot->image = image;
  slot->offsets.clear();
  slot->edges.clear();
  const size_t slot_index = static_cast<size_t>(slot - cache_.data());
  if (meta.n_edges == 0 || meta.nbytes == 0) {
    slot->loaded = true;
    slot->last_use = ++clock_;
    if (cache_bytes_limit_ > 0)
      cache_index_[image] = slot_index;
    return slot;
  }
  const uint32_t n_off = meta.max_feature + 2;
  const size_t expect =
      static_cast<size_t>(n_off) * sizeof(uint32_t) + meta.n_edges * sizeof(DiskEdge);
  if (expect != meta.nbytes) {
    LOG(ERROR) << "VerifiedMatchIndex: size mismatch for image " << image;
    return nullptr;
  }
  slot->offsets.resize(n_off);
  if (!read_exact(meta.offset, slot->offsets.data(), n_off * sizeof(uint32_t)))
    return nullptr;
  std::vector<DiskEdge> disk(meta.n_edges);
  if (meta.n_edges > 0 && !read_exact(meta.offset + n_off * sizeof(uint32_t), disk.data(),
                                      meta.n_edges * sizeof(DiskEdge)))
    return nullptr;
  slot->edges.resize(meta.n_edges);
  for (uint32_t i = 0; i < meta.n_edges; ++i) {
    slot->edges[i].other_image = disk[i].other_image;
    slot->edges[i].other_feature = disk[i].other_feature;
  }
  slot->loaded = true;
  slot->last_use = ++clock_;
  ++stats_.reads;
  stats_.bytes_read += meta.nbytes;
  if (cache_bytes_limit_ > 0) {
    cache_index_[image] = slot_index;
    cache_bytes_ += block_bytes(slot->offsets, slot->edges);
  }
  return slot;
}

const VerifiedMatchIndex::ImageBlock* VerifiedMatchIndex::image_block(uint32_t image) const {
  std::lock_guard<std::mutex> lock(mu_);
  return cached_image_block_locked(image);
}

bool VerifiedMatchIndex::feature_neighbors(uint32_t image, uint32_t feature,
                                           std::vector<VerifiedMatchEdge>* out) const {
  if (!out)
    return false;
  out->clear();
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (!mapped_) {
      const ImageBlock* b = cached_image_block_locked(image);
      if (!b)
        return false;
      if (b->offsets.empty() || static_cast<size_t>(feature) + 1 >= b->offsets.size())
        return true;
      const uint32_t begin = b->offsets[static_cast<size_t>(feature)];
      const uint32_t end = b->offsets[static_cast<size_t>(feature) + 1];
      if (begin > end || end > b->edges.size())
        return false;
      out->assign(b->edges.begin() + begin, b->edges.begin() + end);
      return true;
    }
  }
  return for_each_feature_edge(image, feature,
                               [&](const VerifiedMatchEdge& e) { out->push_back(e); });
}

bool VerifiedMatchIndex::for_each_feature_edge(
    uint32_t image, uint32_t feature,
    const std::function<void(const VerifiedMatchEdge&)>& callback) const {
  std::lock_guard<std::mutex> lock(mu_);
  if (mapped_) {
    if (image >= images_.size() || !mapped_image_valid(image))
      return false;
    const ImageMeta& m = images_[image];
    if (m.n_edges == 0 || m.nbytes == 0 || feature > m.max_feature)
      return true;
    const uint64_t off = m.offset + static_cast<uint64_t>(feature) * sizeof(uint32_t);
    touch_mapped_locked(off, off + 2 * sizeof(uint32_t));
    const uint32_t begin = mapped_u32(mapped_ + off);
    const uint32_t end = mapped_u32(mapped_ + off + sizeof(uint32_t));
    if (begin > end || end > m.n_edges)
      return false;
    if (begin == end)
      return true;
    const uint64_t edges = m.offset + (static_cast<uint64_t>(m.max_feature) + 2) * sizeof(uint32_t);
    const uint64_t first = edges + static_cast<uint64_t>(begin) * sizeof(DiskEdge);
    const uint64_t last = edges + static_cast<uint64_t>(end) * sizeof(DiskEdge);
    touch_mapped_locked(first, last);
    for (uint64_t p = first; p < last; p += sizeof(DiskEdge)) {
      VerifiedMatchEdge e;
      e.other_image = mapped_u32(mapped_ + p);
      e.other_feature = mapped_u32(mapped_ + p + sizeof(uint32_t));
      callback(e);
    }
    return true;
  }
  const ImageBlock* b = cached_image_block_locked(image);
  if (!b)
    return false;
  if (b->offsets.empty() || static_cast<size_t>(feature) + 1 >= b->offsets.size())
    return true;
  const uint32_t begin = b->offsets[feature];
  const uint32_t end = b->offsets[static_cast<size_t>(feature) + 1];
  if (begin > end || end > b->edges.size())
    return false;
  for (uint32_t e = begin; e < end; ++e)
    callback(b->edges[e]);
  return true;
}

bool VerifiedMatchIndex::for_each_image_edge(
    uint32_t image, const std::function<void(uint32_t, const VerifiedMatchEdge&)>& callback) const {
  std::lock_guard<std::mutex> lock(mu_);
  if (mapped_) {
    if (image >= images_.size() || !mapped_image_valid(image))
      return false;
    const ImageMeta& m = images_[image];
    if (m.n_edges == 0 || m.nbytes == 0)
      return true;
    touch_mapped_locked(m.offset, m.offset + m.nbytes);
    const uint64_t edges = m.offset + (static_cast<uint64_t>(m.max_feature) + 2) * sizeof(uint32_t);
    for (uint64_t f = 0; f <= m.max_feature; ++f) {
      const uint32_t begin = mapped_u32(mapped_ + m.offset + f * sizeof(uint32_t));
      const uint32_t end = mapped_u32(mapped_ + m.offset + (f + 1) * sizeof(uint32_t));
      if (begin > end || end > m.n_edges)
        return false;
      for (uint32_t e = begin; e < end; ++e) {
        const char* p = mapped_ + edges + static_cast<uint64_t>(e) * sizeof(DiskEdge);
        VerifiedMatchEdge edge;
        edge.other_image = mapped_u32(p);
        edge.other_feature = mapped_u32(p + sizeof(uint32_t));
        callback(static_cast<uint32_t>(f), edge);
      }
    }
    return true;
  }
  const ImageBlock* b = cached_image_block_locked(image);
  if (!b)
    return false;
  for (size_t f = 0; f + 1 < b->offsets.size(); ++f) {
    const uint32_t begin = b->offsets[f];
    const uint32_t end = b->offsets[f + 1];
    if (begin > end || end > b->edges.size())
      return false;
    for (uint32_t e = begin; e < end; ++e)
      callback(static_cast<uint32_t>(f), b->edges[e]);
  }
  return true;
}

void VerifiedMatchIndex::neighbors(uint32_t image, uint32_t feature,
                                   std::vector<VerifiedMatchEdge>* out) const {
  if (!out)
    return;
  out->clear();
  std::vector<std::vector<VerifiedMatchEdge>> features;
  if (!load_image(image, &features) || feature >= features.size())
    return;
  *out = std::move(features[feature]);
}

bool VerifiedMatchIndex::image_view(uint32_t image, VerifiedMatchImageView* out) const {
  if (!out || !mapped_ || image >= images_.size() || !mapped_image_valid(image))
    return false;
  *out = VerifiedMatchImageView{};
  const ImageMeta& m = images_[image];
  if (m.n_edges == 0 || m.nbytes == 0)
    return true;
  out->offsets = mapped_ + m.offset;
  out->feature_slots = m.max_feature + 1;
  out->edges = mapped_ + m.offset + (static_cast<uint64_t>(m.max_feature) + 2) * sizeof(uint32_t);
  out->edge_count = m.n_edges;
  return true;
}

bool write_filtered_verified_matches(
    const VerifiedMatchIndex& source, const std::string& path,
    const std::function<bool(uint32_t, uint32_t, const VerifiedMatchEdge&)>& keep) {
  if (!source.is_open() || source.num_images() <= 0)
    return false;
  std::error_code ec;
  if (std::filesystem::exists(path, ec) && std::filesystem::equivalent(path, source.path(), ec)) {
    LOG(ERROR) << "Filtered matches must be written to a separate file: " << path;
    return false;
  }
  const std::string tmp = path + ".tmp";
  FILE* out = std::fopen(tmp.c_str(), "wb");
  if (!out)
    return false;
  bool ok = true;
  FileHeader header{};
  std::memcpy(header.magic, kMagic, 8);
  header.version = kVersion;
  header.n_images = static_cast<uint32_t>(source.num_images());
  std::vector<ImageRecord> table(static_cast<size_t>(source.num_images()));
  ok = std::fwrite(&header, sizeof(header), 1, out) == 1 &&
       std::fwrite(table.data(), sizeof(ImageRecord), table.size(), out) == table.size();
  std::vector<uint32_t> offsets;
  std::vector<DiskEdge> kept;
  for (int im = 0; ok && im < source.num_images(); ++im) {
    VerifiedMatchImageView view;
    if (!source.image_view(static_cast<uint32_t>(im), &view)) {
      ok = false;
      break;
    }
    offsets.assign(static_cast<size_t>(view.feature_slots) + 1, 0);
    kept.clear();
    uint32_t last_feature = 0;
    for (uint32_t f = 0; f < view.feature_slots && ok; ++f) {
      const uint32_t b = view.begin(f), e = view.end(f);
      if (b > e || e > view.edge_count) {
        ok = false;
        break;
      }
      for (uint32_t k = b; k < e; ++k) {
        const auto edge = view.edge(k);
        if (keep(static_cast<uint32_t>(im), f, edge)) {
          kept.push_back({edge.other_image, edge.other_feature});
          last_feature = f;
        }
      }
      offsets[static_cast<size_t>(f) + 1] = static_cast<uint32_t>(kept.size());
    }
    ImageRecord rec{};
#if defined(_WIN32)
    rec.offset = static_cast<uint64_t>(_ftelli64(out));
#else
    rec.offset = static_cast<uint64_t>(::ftello(out));
#endif
    if (ok && !kept.empty()) {
      offsets.resize(static_cast<size_t>(last_feature) + 2);
      rec.max_feature = last_feature;
      rec.n_edges = static_cast<uint32_t>(kept.size());
      rec.nbytes =
          static_cast<uint32_t>(offsets.size() * sizeof(uint32_t) + kept.size() * sizeof(DiskEdge));
      ok = std::fwrite(offsets.data(), sizeof(uint32_t), offsets.size(), out) == offsets.size() &&
           std::fwrite(kept.data(), sizeof(DiskEdge), kept.size(), out) == kept.size();
      header.directed_edges += kept.size();
    }
    table[static_cast<size_t>(im)] = rec;
  }
  if (ok)
    ok = std::fseek(out, 0, SEEK_SET) == 0 && std::fwrite(&header, sizeof(header), 1, out) == 1 &&
         std::fwrite(table.data(), sizeof(ImageRecord), table.size(), out) == table.size();
  if (std::fclose(out) != 0)
    ok = false;
  if (ok) {
    std::filesystem::rename(tmp, path, ec);
    ok = !ec;
  }
  if (!ok)
    std::filesystem::remove(tmp, ec);
  return ok;
}

bool VerifiedMatchIndex::load_image(
    uint32_t image, std::vector<std::vector<VerifiedMatchEdge>>* features_out) const {
  if (!features_out)
    return false;
  features_out->clear();
  for (int attempt = 0; attempt < 4; ++attempt) {
    if (!image_block(image))
      return false;
    std::lock_guard<std::mutex> lock(mu_);
    const ImageBlock* live = nullptr;
    for (const auto& b : cache_) {
      if (b.loaded && b.image == image) {
        live = &b;
        break;
      }
    }
    if (!live)
      continue;
    if (live->offsets.size() < 2)
      return true;
    features_out->resize(live->offsets.size() - 1);
    for (size_t f = 0; f + 1 < live->offsets.size(); ++f) {
      const uint32_t begin = live->offsets[f];
      const uint32_t end = live->offsets[f + 1];
      if (end > live->edges.size() || begin > end) {
        features_out->clear();
        return false;
      }
      (*features_out)[f].assign(live->edges.begin() + begin, live->edges.begin() + end);
    }
    return true;
  }
  return false;
}

} // namespace sfm
} // namespace insight
