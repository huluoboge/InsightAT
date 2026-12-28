/**
 * @file  verified_matches.h
 * @brief Compact on-disk graph of two-view verified feature matches.
 *
 * Edges are stored per image so incremental SfM can read one image at a time
 * without keeping the full match table in memory.
 */

#pragma once

#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace insight {
namespace sfm {

struct VerifiedMatchEdge {
  uint32_t other_image = 0;
  uint32_t other_feature = 0;
};

/// Streaming writer. Buffers verified inlier pairs, then builds a per-image CSR file.
class VerifiedMatchWriter {
public:
  explicit VerifiedMatchWriter(int n_images);
  ~VerifiedMatchWriter();

  VerifiedMatchWriter(const VerifiedMatchWriter&) = delete;
  VerifiedMatchWriter& operator=(const VerifiedMatchWriter&) = delete;

  bool ok() const { return ok_; }
  uint64_t num_undirected_edges() const { return undirected_edges_; }

  void add_match(uint32_t image1, uint32_t feature1, uint32_t image2, uint32_t feature2);
  bool finish(const std::string& path);

private:
  bool flush_buffers();

  int n_images_ = 0;
  bool ok_ = false;
  uint64_t undirected_edges_ = 0;
  uint64_t buffered_edges_ = 0;
  std::string spill_dir_;
  std::vector<std::string> spill_paths_;
  std::vector<std::vector<uint32_t>> buffers_; // packed feature, other_image, other_feature
};

/// Read-only view of one image in a memory-mapped graph. Valid while the index stays open.
struct VerifiedMatchImageView {
  const char* offsets = nullptr;
  const char* edges = nullptr;
  uint32_t feature_slots = 0;
  uint32_t edge_count = 0;

  uint32_t offset(uint32_t f) const {
    uint32_t v;
    std::memcpy(&v, offsets + static_cast<size_t>(f) * 4u, 4);
    return v;
  }
  uint32_t begin(uint32_t f) const { return f < feature_slots ? offset(f) : 0; }
  uint32_t end(uint32_t f) const { return f < feature_slots ? offset(f + 1) : 0; }
  VerifiedMatchEdge edge(uint32_t i) const {
    VerifiedMatchEdge e;
    std::memcpy(&e.other_image, edges + static_cast<size_t>(i) * 8u, 4);
    std::memcpy(&e.other_feature, edges + static_cast<size_t>(i) * 8u + 4u, 4);
    return e;
  }
};

/// Random-access reader. Keeps only a small LRU of per-image blocks in memory.
struct VerifiedMatchStats {
  uint64_t reads = 0;
  uint64_t hits = 0;
  uint64_t bytes_read = 0;
};

class VerifiedMatchIndex {
public:
  VerifiedMatchIndex() = default;
  ~VerifiedMatchIndex();

  VerifiedMatchIndex(const VerifiedMatchIndex&) = delete;
  VerifiedMatchIndex& operator=(const VerifiedMatchIndex&) = delete;

  bool open(const std::string& path);
  bool is_open() const { return fd_ >= 0; }
  int num_images() const { return n_images_; }
  uint64_t num_directed_edges() const { return directed_edges_; }
  const std::string& path() const { return path_; }

  void neighbors(uint32_t image, uint32_t feature, std::vector<VerifiedMatchEdge>* out) const;
  /// Copy only the edges of one feature.
  bool feature_neighbors(uint32_t image, uint32_t feature,
                         std::vector<VerifiedMatchEdge>* out) const;
  /// Visit the edges of one feature without copying them. The callback must not access this index.
  bool for_each_feature_edge(uint32_t image, uint32_t feature,
                             const std::function<void(const VerifiedMatchEdge&)>& callback) const;
  /// Visit all edges of an image without copying them. The callback must not access this index.
  bool for_each_image_edge(
      uint32_t image,
      const std::function<void(uint32_t, const VerifiedMatchEdge&)>& callback) const;
  /// Use a least-recently-used cache bounded by bytes. Zero restores the default cache.
  void set_cache_bytes(uint64_t bytes);
  /// Read individual features directly from a read-only mapping of the open file.
  /// Resident mapped pages are limited by the configured cache size.
  bool enable_mapped_reads();
  VerifiedMatchStats stats() const;
  /// Direct access for parallel scans. Requires enable_mapped_reads().
  bool image_view(uint32_t image, VerifiedMatchImageView* out) const;
  bool load_image(uint32_t image, std::vector<std::vector<VerifiedMatchEdge>>* features_out) const;

private:
  struct ImageMeta {
    uint64_t offset = 0;
    uint32_t nbytes = 0;
    uint32_t max_feature = 0;
    uint32_t n_edges = 0;
  };
  struct ImageBlock {
    uint32_t image = 0;
    std::vector<uint32_t> offsets;
    std::vector<VerifiedMatchEdge> edges;
    bool loaded = false;
    uint64_t last_use = 0;
  };

  bool read_exact(uint64_t offset, void* dst, size_t n) const;
  const ImageBlock* image_block(uint32_t image) const;
  const ImageBlock* cached_image_block_locked(uint32_t image) const;
  void unmap_locked() const;
  void touch_mapped_locked(uint64_t begin, uint64_t end) const;
  bool mapped_image_valid(uint32_t image) const;

  std::string path_;
  mutable const char* mapped_ = nullptr;
  mutable size_t mapped_size_ = 0;
  mutable std::vector<uint8_t> mapped_state_;
  mutable size_t mapped_resident_ = 0;
  mutable size_t mapped_hand_ = 0;
  int fd_ = -1;
  int n_images_ = 0;
  uint64_t directed_edges_ = 0;
  std::vector<ImageMeta> images_;
  mutable std::mutex mu_;
#if defined(_WIN32)
  mutable std::mutex read_mu_;
#endif
  mutable std::vector<ImageBlock> cache_;
  uint64_t cache_bytes_limit_ = 0;
  mutable uint64_t cache_bytes_ = 0;
  mutable uint64_t clock_ = 0;
  mutable std::unordered_map<uint32_t, size_t> cache_index_;
  mutable VerifiedMatchStats stats_;
};

/// Write a filtered copy of a mapped graph, one directed image block at a time.
/// The predicate must be symmetric so that both directions retain the same edges.
bool write_filtered_verified_matches(
    const VerifiedMatchIndex& source, const std::string& path,
    const std::function<bool(uint32_t, uint32_t, const VerifiedMatchEdge&)>& keep);

std::string verified_matches_path_from_tracks(const std::string& tracks_path);

} // namespace sfm
} // namespace insight
