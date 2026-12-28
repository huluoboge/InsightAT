/**
 * @file  cuda_reproj.cu
 * @brief GPU reprojection error computation and outlier classification kernels.
 *
 * Kernels
 * ─────────────────────────────────────────────────────────────────────────────
 *  kernel_reproj_errors
 *      Grid: ceil(n_obs / BLOCK) × 1
 *      One thread per observation.
 *      Looks up the triangulated XYZ for its track, projects through the
 *      Brown-Conrady model, returns squared pixel error.
 *
 *  kernel_reproj_filter
 *      Grid: ceil(n_obs / BLOCK) × 1
 *      One thread per observation.
 *      Compares d_errors_sq[i] against threshold²; writes d_inlier_flags[i].
 *
 *  kernel_reproj_single_image
 *      Grid: ceil(n_pts / BLOCK) × 1
 *      One thread per 3D–2D correspondence.
 *      Broadcasts the same R, C, K (in constant/shared memory) across all points.
 *      Projects each point against single camera, writes error and flag in one pass.
 */

#include "cuda_reproj.cuh"
#include "ba_outlier_filter.h"
#include "../track_store.h"

#include <cub/device/device_radix_sort.cuh>
#include <cub/device/device_select.cuh>
#include <cub/iterator/counting_input_iterator.cuh>
#include <cub/iterator/transform_input_iterator.cuh>
#include <limits>
#include "cuda_sfm_common.cuh"

#include <cuda_runtime.h>
#include <device_launch_parameters.h>
#include <glog/logging.h>

#include <algorithm>
#include <cstring>
#include <vector>

namespace insight {
namespace cuda {

static constexpr int kReprojBlock = 256;

// ─────────────────────────────────────────────────────────────────────────────
// kernel_reproj_errors
// ─────────────────────────────────────────────────────────────────────────────

__global__
void kernel_reproj_errors(
    int          n_obs,
    const float* __restrict__ d_track_xyz,     // [n_tracks*3]
    const int*   __restrict__ d_obs_track_id,  // [n_obs]
    const float* __restrict__ d_obs_u,         // [n_obs]
    const float* __restrict__ d_obs_v,         // [n_obs]
    const float* __restrict__ d_obs_R,         // [n_obs*9]
    const float* __restrict__ d_obs_C,         // [n_obs*3]
    const float* __restrict__ d_obs_K,         // [n_obs*9]
    float*       d_errors_sq                   // [n_obs] output
)
{
    const int i = blockIdx.x * kReprojBlock + threadIdx.x;
    if (i >= n_obs) return;

    const int   tid = d_obs_track_id[i];
    const float Xw  = d_track_xyz[tid*3+0];
    const float Yw  = d_track_xyz[tid*3+1];
    const float Zw  = d_track_xyz[tid*3+2];

    const GpuIntrinsics K = GpuIntrinsics::from_array(d_obs_K + i*9);
    d_errors_sq[i] = dev_reproj_sq_f(d_obs_R + i*9, d_obs_C + i*3, K,
                                      Xw, Yw, Zw,
                                      d_obs_u[i], d_obs_v[i]);
}

__global__
void kernel_reproj_errors_model(
    int n_obs,
    const float* __restrict__ d_track_xyz,
    const int* __restrict__ d_obs_track_id,
    const float* __restrict__ d_obs_u,
    const float* __restrict__ d_obs_v,
    const float* __restrict__ d_obs_R,
    const float* __restrict__ d_obs_C,
    const float* __restrict__ d_obs_K10,
    const uint8_t* __restrict__ d_obs_model,
    float* d_errors_sq) {
    const int i = blockIdx.x * kReprojBlock + threadIdx.x;
    if (i >= n_obs) return;
    const int tid = d_obs_track_id[i];
    const GpuIntrinsics K =
        GpuIntrinsics::from_array10(d_obs_K10 + i * 10, d_obs_model[i]);
    d_errors_sq[i] = dev_reproj_sq_f(
        d_obs_R + i * 9, d_obs_C + i * 3, K,
        d_track_xyz[tid * 3 + 0], d_track_xyz[tid * 3 + 1],
        d_track_xyz[tid * 3 + 2], d_obs_u[i], d_obs_v[i]);
}

// ─────────────────────────────────────────────────────────────────────────────
// kernel_reproj_filter
// ─────────────────────────────────────────────────────────────────────────────

__global__
void kernel_reproj_filter(
    int          n_obs,
    const float* __restrict__ d_errors_sq,
    float        threshold_sq,
    uint8_t*     d_inlier_flags
)
{
    const int i = blockIdx.x * kReprojBlock + threadIdx.x;
    if (i >= n_obs) return;
    d_inlier_flags[i] = (d_errors_sq[i] <= threshold_sq) ? 1u : 0u;
}

// ─────────────────────────────────────────────────────────────────────────────
// kernel_reproj_single  — broadcast a single pose to all points
// ─────────────────────────────────────────────────────────────────────────────

__global__
void kernel_reproj_single(
    int          n_pts,
    const float* __restrict__ d_pts3d,    // [n_pts*3]
    const float* __restrict__ d_pts2d_u,  // [n_pts]
    const float* __restrict__ d_pts2d_v,  // [n_pts]
    const float* __restrict__ d_R,        // [9]  broadcast rotation
    const float* __restrict__ d_C,        // [3]  broadcast centre
    const float* __restrict__ d_K,        // [9]  broadcast intrinsics
    float        threshold_sq,
    float*       d_errors_sq,             // [n_pts] output
    uint8_t*     d_inlier_flags           // [n_pts] output
)
{
    // Load shared R, C, K — small broadcast: store in registers for this block
    // (compiler will cache in L1 due to __restrict__ aliasing hint)
    const int i = blockIdx.x * kReprojBlock + threadIdx.x;
    if (i >= n_pts) return;

    const GpuIntrinsics K = GpuIntrinsics::from_array(d_K);
    const float Xw = d_pts3d[i*3+0], Yw = d_pts3d[i*3+1], Zw = d_pts3d[i*3+2];
    const float e_sq = dev_reproj_sq_f(d_R, d_C, K,
                                        Xw, Yw, Zw,
                                        d_pts2d_u[i], d_pts2d_v[i]);
    d_errors_sq[i]    = e_sq;
    d_inlier_flags[i] = (e_sq <= threshold_sq) ? 1u : 0u;
}

// ─────────────────────────────────────────────────────────────────────────────
// GpuReprojContext lifecycle
// ─────────────────────────────────────────────────────────────────────────────

GpuReprojContext* gpu_reproj_ctx_create(int max_obs, int max_tracks) {
    auto* ctx = new GpuReprojContext();
    ctx->max_obs    = max_obs;
    ctx->max_tracks = max_tracks;

    cudaMalloc(&ctx->d_track_xyz,    static_cast<size_t>(max_tracks) * 3 * sizeof(float));
    cudaMalloc(&ctx->d_obs_track_id, static_cast<size_t>(max_obs)       * sizeof(int));
    cudaMalloc(&ctx->d_obs_u,        static_cast<size_t>(max_obs)       * sizeof(float));
    cudaMalloc(&ctx->d_obs_v,        static_cast<size_t>(max_obs)       * sizeof(float));
    cudaMalloc(&ctx->d_obs_R,        static_cast<size_t>(max_obs) * 9   * sizeof(float));
    cudaMalloc(&ctx->d_obs_C,        static_cast<size_t>(max_obs) * 3   * sizeof(float));
    cudaMalloc(&ctx->d_obs_K,        static_cast<size_t>(max_obs) * 9   * sizeof(float));
    cudaMalloc(&ctx->d_obs_K10,      static_cast<size_t>(max_obs) * 10  * sizeof(float));
    cudaMalloc(&ctx->d_obs_model,    static_cast<size_t>(max_obs)       * sizeof(uint8_t));
    cudaMalloc(&ctx->d_errors_sq,    static_cast<size_t>(max_obs)       * sizeof(float));
    cudaMalloc(&ctx->d_inlier_flags, static_cast<size_t>(max_obs)       * sizeof(uint8_t));

    return ctx;
}

void gpu_reproj_ctx_free(GpuReprojContext* ctx) {
    if (!ctx) return;
    cudaFree(ctx->d_track_xyz);
    cudaFree(ctx->d_obs_track_id);
    cudaFree(ctx->d_obs_u);
    cudaFree(ctx->d_obs_v);
    cudaFree(ctx->d_obs_R);
    cudaFree(ctx->d_obs_C);
    cudaFree(ctx->d_obs_K);
    cudaFree(ctx->d_obs_K10);
    cudaFree(ctx->d_obs_model);
    cudaFree(ctx->d_errors_sq);
    cudaFree(ctx->d_inlier_flags);
    delete ctx;
}

// ─────────────────────────────────────────────────────────────────────────────
// gpu_reproj_compute
// ─────────────────────────────────────────────────────────────────────────────

void gpu_reproj_compute(GpuReprojContext* ctx,
                        int n_obs, int n_tracks,
                        const float* track_xyz,
                        const int*   obs_track_id,
                        const float* obs_u,   const float* obs_v,
                        const float* obs_R,   const float* obs_C,
                        const float* obs_K)
{
    DCHECK(ctx);
    DCHECK_LE(n_obs,    ctx->max_obs);
    DCHECK_LE(n_tracks, ctx->max_tracks);

    const size_t no = static_cast<size_t>(n_obs);
    cudaMemcpy(ctx->d_track_xyz,    track_xyz,    static_cast<size_t>(n_tracks) * 3 * sizeof(float),
                                                   cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_track_id, obs_track_id, no       * sizeof(int),   cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_u,        obs_u,         no       * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_v,        obs_v,         no       * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_R,        obs_R,         no * 9   * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_C,        obs_C,         no * 3   * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_K,        obs_K,         no * 9   * sizeof(float), cudaMemcpyHostToDevice);

    const int grid = (n_obs + kReprojBlock - 1) / kReprojBlock;
    kernel_reproj_errors<<<grid, kReprojBlock>>>(
        n_obs,
        ctx->d_track_xyz, ctx->d_obs_track_id,
        ctx->d_obs_u, ctx->d_obs_v,
        ctx->d_obs_R, ctx->d_obs_C, ctx->d_obs_K,
        ctx->d_errors_sq
    );
    const cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess)
        LOG(ERROR) << "[gpu_reproj] kernel_reproj_errors: " << cudaGetErrorString(err);
}

void gpu_reproj_compute_model(GpuReprojContext* ctx,
                              int n_obs, int n_tracks,
                              const float* track_xyz,
                              const int* obs_track_id,
                              const float* obs_u, const float* obs_v,
                              const float* obs_R, const float* obs_C,
                              const float* obs_K10,
                              const uint8_t* obs_model) {
    DCHECK(ctx);
    DCHECK_LE(n_obs, ctx->max_obs);
    DCHECK_LE(n_tracks, ctx->max_tracks);
    const size_t no = static_cast<size_t>(n_obs);
    cudaMemcpy(ctx->d_track_xyz, track_xyz,
               static_cast<size_t>(n_tracks) * 3 * sizeof(float),
               cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_track_id, obs_track_id, no * sizeof(int),
               cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_u, obs_u, no * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_v, obs_v, no * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_R, obs_R, no * 9 * sizeof(float),
               cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_C, obs_C, no * 3 * sizeof(float),
               cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_K10, obs_K10, no * 10 * sizeof(float),
               cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_model, obs_model, no * sizeof(uint8_t),
               cudaMemcpyHostToDevice);
    const int grid = (n_obs + kReprojBlock - 1) / kReprojBlock;
    kernel_reproj_errors_model<<<grid, kReprojBlock>>>(
        n_obs, ctx->d_track_xyz, ctx->d_obs_track_id,
        ctx->d_obs_u, ctx->d_obs_v, ctx->d_obs_R, ctx->d_obs_C,
        ctx->d_obs_K10, ctx->d_obs_model, ctx->d_errors_sq);
    const cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess)
        LOG(ERROR) << "[gpu_reproj] kernel_reproj_errors_model: "
                   << cudaGetErrorString(err);
}

// ─────────────────────────────────────────────────────────────────────────────
// gpu_reproj_filter
// ─────────────────────────────────────────────────────────────────────────────

int gpu_reproj_filter(GpuReprojContext* ctx,
                      float threshold_px,
                      int n_obs,
                      uint8_t* out_flags_host)
{
    DCHECK(ctx);
    const float thr_sq = threshold_px * threshold_px;
    const int   grid   = (n_obs + kReprojBlock - 1) / kReprojBlock;

    kernel_reproj_filter<<<grid, kReprojBlock>>>(
        n_obs, ctx->d_errors_sq, thr_sq, ctx->d_inlier_flags);

    if (out_flags_host) {
        cudaDeviceSynchronize();
        cudaMemcpy(out_flags_host, ctx->d_inlier_flags,
                   static_cast<size_t>(n_obs) * sizeof(uint8_t), cudaMemcpyDeviceToHost);
        int n_inliers = 0;
        for (int i = 0; i < n_obs; ++i) n_inliers += out_flags_host[i];
        return n_inliers;
    }
    return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// gpu_reproj_single_image
// ─────────────────────────────────────────────────────────────────────────────

void gpu_reproj_single_image(GpuReprojContext* ctx,
                             const float* R, const float* C, const float* K,
                             const float* pts3d,
                             const float* pts2d_u, const float* pts2d_v,
                             int n_pts,
                             float threshold_px,
                             uint8_t* out_flags_host)
{
    DCHECK(ctx);
    DCHECK_LE(n_pts, ctx->max_obs);

    const size_t np = static_cast<size_t>(n_pts);

    // Reuse obs_R/C/K slots for pts3d and the single pose
    cudaMemcpy(ctx->d_obs_u,       pts2d_u, np       * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_obs_v,       pts2d_v, np       * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(ctx->d_track_xyz,   pts3d,   np * 3   * sizeof(float), cudaMemcpyHostToDevice);

    // Upload single pose into the first slots of R/C/K (broadcast pattern)
    float* d_R = nullptr; float* d_C = nullptr; float* d_K_ptr = nullptr;
    cudaMalloc(&d_R,     9 * sizeof(float));
    cudaMalloc(&d_C,     3 * sizeof(float));
    cudaMalloc(&d_K_ptr, 9 * sizeof(float));
    cudaMemcpy(d_R,     R, 9 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_C,     C, 3 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_K_ptr, K, 9 * sizeof(float), cudaMemcpyHostToDevice);

    const float thr_sq = threshold_px * threshold_px;
    const int   grid   = (n_pts + kReprojBlock - 1) / kReprojBlock;

    kernel_reproj_single<<<grid, kReprojBlock>>>(
        n_pts,
        ctx->d_track_xyz,
        ctx->d_obs_u, ctx->d_obs_v,
        d_R, d_C, d_K_ptr,
        thr_sq,
        ctx->d_errors_sq,
        ctx->d_inlier_flags
    );
    cudaDeviceSynchronize();
    cudaMemcpy(out_flags_host, ctx->d_inlier_flags, np * sizeof(uint8_t), cudaMemcpyDeviceToHost);

    cudaFree(d_R);
    cudaFree(d_C);
    cudaFree(d_K_ptr);
}

void gpu_reproj_single_image_model(GpuReprojContext* ctx,
                                   const float* R, const float* C,
                                   const float* K10, int camera_model,
                                   const float* pts3d,
                                   const float* pts2d_u, const float* pts2d_v,
                                   int n_pts, float threshold_px,
                                   uint8_t* out_flags_host) {
    DCHECK(ctx);
    DCHECK_LE(n_pts, ctx->max_obs);
    const size_t np = static_cast<size_t>(n_pts);
    std::vector<float> rotations(np * 9u);
    std::vector<float> centers(np * 3u);
    std::vector<float> intrinsics(np * 10u);
    std::vector<int> track_ids(np);
    std::vector<uint8_t> models(np, static_cast<uint8_t>(camera_model));
    for (int i = 0; i < n_pts; ++i) {
        std::copy(R, R + 9, rotations.begin() + static_cast<size_t>(i) * 9u);
        std::copy(C, C + 3, centers.begin() + static_cast<size_t>(i) * 3u);
        std::copy(K10, K10 + 10,
                  intrinsics.begin() + static_cast<size_t>(i) * 10u);
        track_ids[static_cast<size_t>(i)] = i;
    }
    gpu_reproj_compute_model(ctx, n_pts, n_pts, pts3d, track_ids.data(),
                             pts2d_u, pts2d_v, rotations.data(), centers.data(),
                             intrinsics.data(), models.data());
    gpu_reproj_filter(ctx, threshold_px, n_pts, out_flags_host);
}

}  // namespace cuda
}  // namespace insight

namespace insight {
namespace cuda {
namespace {

template <class T>
class FilterBuffer {
 public:
  ~FilterBuffer() { if (data) cudaFree(data); }

  bool reserve(size_t size) {
    if (size <= capacity) return true;
    if (data && cudaFree(data) != cudaSuccess) return false;
    data = nullptr;
    capacity = 0;
    if (cudaMalloc(&data, size * sizeof(T)) != cudaSuccess) return false;
    capacity = size;
    return true;
  }

  bool upload(const T* source, size_t size) {
    return reserve(size) && (size == 0 ||
        cudaMemcpy(data, source, size * sizeof(T), cudaMemcpyHostToDevice) == cudaSuccess);
  }

  bool upload(const std::vector<T>& source) {
    return upload(source.data(), source.size());
  }

  T* data = nullptr;

 private:
  size_t capacity = 0;
};

constexpr int kFilterBlockSize = 256;
constexpr uint8_t kValidTrack = sfm::track_flags::kAlive | sfm::track_flags::kHasTriangulated;

int filter_blocks(int count) {
  return (count - 1) / kFilterBlockSize + 1;
}

struct FilterView {
  const int* track;
  const uint32_t* image;
  const BAFilterImage* images;
  const uint8_t* obs_flags;
  const uint8_t* track_flags;
  const float* xyz;

  __device__ bool active(int oid) const {
    return (obs_flags[oid] & sfm::obs_flags::kAlive) && images[image[oid]].registered &&
        (track_flags[track[oid]] & kValidTrack) == kValidTrack;
  }
};

__device__ double dot3(double ax, double ay, double az, double bx, double by, double bz) {
  return __dadd_rn(ax * bx, __dadd_rn(ay * by, az * bz));
}

__device__ double projection_error_squared(const BAFilterImage& im, const float* xyz,
                                            float measured_u, float measured_v,
                                            double* depth_out) {
  const double x = xyz[0] - im.center[0];
  const double y = xyz[1] - im.center[1];
  const double z = xyz[2] - im.center[2];
  const double depth = dot3(im.rotation[6], im.rotation[7], im.rotation[8], x, y, z);
  if (depth_out)
    *depth_out = depth;
  if (depth <= 1e-12)
    return -1.0;
  const double u = dot3(im.rotation[0], im.rotation[1], im.rotation[2], x, y, z) / depth;
  const double v = dot3(im.rotation[3], im.rotation[4], im.rotation[5], x, y, z) / depth;
  double ud = u;
  double vd = v;
  if (im.distorted) {
    const double r2 = __dadd_rn(u * u, v * v);
    const double r4 = r2 * r2;
    const double r6 = r4 * r2;
    const double radial = __dadd_rn(__dadd_rn(__dadd_rn(1.0, im.k1 * r2), im.k2 * r4), im.k3 * r6);
    ud = __dadd_rn(__dadd_rn(radial * u, 2.0 * im.p2 * u * v),
                   im.p1 * __dadd_rn(r2, 2.0 * u * u));
    vd = __dadd_rn(__dadd_rn(radial * v, 2.0 * im.p1 * u * v),
                   im.p2 * __dadd_rn(r2, 2.0 * v * v));
  }
  const double du = measured_u - __dadd_rn(im.fx * ud, im.cx);
  const double dv = measured_v - __dadd_rn(im.fy * vd, im.cy);
  return __dadd_rn(du * du, dv * dv);
}

__global__ void project_filter_observations(FilterView view, int n, const float* obs_u,
                                           const float* obs_v, double* errors_sq,
                                           double* depths) {
  const int oid = blockIdx.x * blockDim.x + threadIdx.x;
  if (oid >= n) return;
  errors_sq[oid] = -2.0;
  if (!view.active(oid)) return;
  errors_sq[oid] = projection_error_squared(view.images[view.image[oid]],
      view.xyz + size_t(view.track[oid]) * 3, obs_u[oid], obs_v[oid], depths + oid);
}

__global__ void project_local_observations(const BAProjectionSample* samples,
                                           const BAFilterImage* images, int count,
                                           double* errors) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) return;
  const auto& sample = samples[i];
  const double squared = projection_error_squared(images[sample.image], sample.xyz,
                                                   sample.u, sample.v, nullptr);
  errors[i] = squared == -1.0 ? 1e9 : sqrt(squared);
}

struct ReprojectionValues {
  const double* squared;
  __device__ double operator()(int i) const {
    return squared[i] >= 0.0 ? sqrt(squared[i]) : -1.0;
  }
};

struct DepthValues {
  FilterView view;
  const double* depths;
  __device__ double operator()(int i) const {
    return view.active(i) && depths[i] > 0.0 ? depths[i] : -1.0;
  }
};

struct ValidFilterValue {
  __host__ __device__ bool operator()(double value) const { return value >= 0.0; }
};

__global__ void absolute_deviations(double* values, int count, double median) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < count) values[i] = fabs(values[i] - median);
}

__global__ void mark_filter_reprojection(const double* squared, int count, double threshold_sq,
                                         uint8_t* flags) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < count) flags[i] = squared[i] == -1.0 ? 1 : (squared[i] > threshold_sq ? 2 : 0);
}

__global__ void mark_filter_depth(FilterView view, const double* depths, int count,
                                  double max_depth, uint8_t* flags) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < count) {
    flags[i] = 0;
    if (view.active(i)) flags[i] = depths[i] <= 0.0 ? 1 : (depths[i] > max_depth ? 2 : 0);
  }
}

__device__ double3 filter_ray(const FilterView& view, const float* xyz, int oid) {
  const auto& image = view.images[view.image[oid]];
  double3 ray = make_double3(xyz[0] - image.center[0], xyz[1] - image.center[1],
                             xyz[2] - image.center[2]);
  const double norm_sq = dot3(ray.x, ray.y, ray.z, ray.x, ray.y, ray.z);
  if (norm_sq > 0.0) {
    const double norm = sqrt(norm_sq);
    ray.x /= norm;
    ray.y /= norm;
    ray.z /= norm;
  }
  return ray;
}

__global__ void mark_filter_angles(FilterView view, int n_tracks, const int* offsets,
                                   const int* track_obs, double cos_min, double cos_max,
                                   uint8_t* flags) {
  const int tid = blockIdx.x * blockDim.x + threadIdx.x;
  if (tid >= n_tracks || (view.track_flags[tid] & kValidTrack) != kValidTrack) return;
  const int begin = offsets[tid], end = offsets[tid + 1];
  int support = 0;
  for (int o = begin; o < end && support < 2; ++o) support += view.active(track_obs[o]);
  if (support < 2) return;

  const float* xyz = view.xyz + size_t(tid) * 3;
  for (int o = begin; o < end; ++o) {
    const int oid = track_obs[o];
    if (!view.active(oid)) continue;
    const double3 first = filter_ray(view, xyz, oid);
    bool good = false;
    for (int j = begin; j < end && !good; ++j) {
      const int other = track_obs[j];
      if (j == o || !view.active(other)) continue;
      const double3 second = filter_ray(view, xyz, other);
      const double cosine = dot3(first.x, first.y, first.z, second.x, second.y, second.z);
      good = cosine >= cos_max && cosine <= cos_min;
    }
    if (!good) flags[oid] = 2;
  }
}

struct EncodeFilterDeletion {
  const uint8_t* flags;
  __device__ int operator()(int oid) const { return flags[oid] == 1 ? -1 - oid : oid; }
};

} // namespace

struct BAOutlierFilter::Device {
  FilterBuffer<int> track, track_offsets, track_obs, selected_count, selected_ids;
  FilterBuffer<uint32_t> image;
  FilterBuffer<float> u, v, xyz;
  FilterBuffer<BAFilterImage> images;
  FilterBuffer<uint8_t> obs_flags, track_flags, marks, temporary;
  FilterBuffer<double> squared, depths, values, sorted_values;
  std::vector<int> encoded_deletions;
  int n_obs = 0;
  int n_tracks = 0;

  FilterView view() const {
    return {track.data, image.data, images.data, obs_flags.data, track_flags.data, xyz.data};
  }

  bool sync_flags(const sfm::TrackStore& store) {
    return obs_flags.upload(store.obs_flags_view()) && track_flags.upload(store.track_flags_view());
  }

  bool init_topology(const sfm::TrackStore& store) {
    if (store.num_observations() == size_t(n_obs) && store.num_tracks() == size_t(n_tracks))
      return n_obs > 0;
    n_obs = n_tracks = 0;
    if (!store.num_observations() || store.num_observations() >= size_t(std::numeric_limits<int>::max()) ||
        store.num_tracks() >= size_t(std::numeric_limits<int>::max()))
      return false;
    std::vector<int> offsets(store.num_tracks() + 1);
    std::vector<int> ids;
    ids.reserve(store.num_observations());
    for (size_t tid = 0; tid < store.num_tracks(); ++tid) {
      const auto& track_ids = store.track_all_obs_ids_view(static_cast<int>(tid));
      ids.insert(ids.end(), track_ids.begin(), track_ids.end());
      offsets[tid + 1] = static_cast<int>(ids.size());
    }
    if (!track.upload(store.obs_track_id_view()) || !image.upload(store.obs_image_id_view()) ||
        !u.upload(store.obs_u_view()) || !v.upload(store.obs_v_view()) ||
        !track_offsets.upload(offsets) || !track_obs.upload(ids) || !selected_count.reserve(1) ||
        !marks.reserve(store.num_observations()) || !selected_ids.reserve(store.num_observations()) ||
        !squared.reserve(store.num_observations()) || !depths.reserve(store.num_observations()) ||
        !values.reserve(store.num_observations()) || !sorted_values.reserve(store.num_observations()))
      return false;
    n_obs = static_cast<int>(store.num_observations());
    n_tracks = static_cast<int>(store.num_tracks());
    return true;
  }

  template <class Input>
  bool collect_values(Input operation, int* count) {
    const cub::TransformInputIterator<double, Input, cub::CountingInputIterator<int>>
        input(cub::CountingInputIterator<int>(0), operation);
    size_t bytes = 0;
    if (cub::DeviceSelect::If(nullptr, bytes, input, values.data, selected_count.data, n_obs,
                              ValidFilterValue{}) != cudaSuccess || !temporary.reserve(bytes))
      return false;
    return cub::DeviceSelect::If(temporary.data, bytes, input, values.data, selected_count.data,
                                 n_obs, ValidFilterValue{}) == cudaSuccess &&
        cudaMemcpy(count, selected_count.data, sizeof(*count), cudaMemcpyDeviceToHost) == cudaSuccess;
  }

  bool median(int count, double* result) {
    size_t bytes = 0;
    if (cub::DeviceRadixSort::SortKeys(nullptr, bytes, values.data, sorted_values.data, count) !=
            cudaSuccess || !temporary.reserve(bytes))
      return false;
    return cub::DeviceRadixSort::SortKeys(temporary.data, bytes, values.data, sorted_values.data,
                                        count) == cudaSuccess &&
        cudaMemcpy(result, sorted_values.data + count / 2, sizeof(*result),
                   cudaMemcpyDeviceToHost) == cudaSuccess;
  }

  bool read_deletions(std::vector<BAFilterDeletion>* result) {
    if (cudaGetLastError() != cudaSuccess) return false;
    const cub::TransformInputIterator<int, EncodeFilterDeletion, cub::CountingInputIterator<int>>
        input(cub::CountingInputIterator<int>(0), {marks.data});
    size_t bytes = 0;
    if (cub::DeviceSelect::Flagged(nullptr, bytes, input, marks.data, selected_ids.data,
                                  selected_count.data, n_obs) != cudaSuccess ||
        !temporary.reserve(bytes))
      return false;
    int count = 0;
    if (cub::DeviceSelect::Flagged(temporary.data, bytes, input, marks.data, selected_ids.data,
                                  selected_count.data, n_obs) != cudaSuccess ||
        cudaMemcpy(&count, selected_count.data, sizeof(count), cudaMemcpyDeviceToHost) != cudaSuccess)
      return false;
    encoded_deletions.resize(count);
    if (count && cudaMemcpy(encoded_deletions.data(), selected_ids.data, count * sizeof(int),
                            cudaMemcpyDeviceToHost) != cudaSuccess)
      return false;
    result->clear();
    result->reserve(count);
    for (int id : encoded_deletions)
      result->push_back({id < 0 ? -1 - id : id, id >= 0});
    return true;
  }
};

bool project_ba_samples(const std::vector<BAProjectionSample>& samples,
                        const std::vector<BAFilterImage>& images, std::vector<double>* errors) {
  if (samples.empty()) {
    errors->clear();
    return true;
  }
  thread_local FilterBuffer<BAProjectionSample> device_samples;
  thread_local FilterBuffer<BAFilterImage> device_images;
  thread_local FilterBuffer<double> device_errors;
  if (samples.size() >= size_t(std::numeric_limits<int>::max()) ||
      !device_samples.upload(samples) || !device_images.upload(images) ||
      !device_errors.reserve(samples.size()))
    return false;
  const int count = static_cast<int>(samples.size());
  project_local_observations<<<filter_blocks(count), kFilterBlockSize>>>(
      device_samples.data, device_images.data, count, device_errors.data);
  if (cudaGetLastError() != cudaSuccess)
    return false;
  errors->resize(count);
  return cudaMemcpy(errors->data(), device_errors.data, count * sizeof(double),
                     cudaMemcpyDeviceToHost) == cudaSuccess;
}

BAOutlierFilter::BAOutlierFilter() : device_(new Device) {}
BAOutlierFilter::~BAOutlierFilter() { delete device_; }

bool BAOutlierFilter::project(const sfm::TrackStore& store,
                             const std::vector<BAFilterImage>& images, BAFilterStatistics* stats) {
  auto& d = *device_;
  if (!d.init_topology(store) || !d.images.upload(images) || !d.sync_flags(store) ||
      !d.xyz.upload(store.track_xyz_data(), size_t(d.n_tracks) * 3))
    return false;
  project_filter_observations<<<filter_blocks(d.n_obs), kFilterBlockSize>>>(
      d.view(), d.n_obs, d.u.data, d.v.data, d.squared.data, d.depths.data);
  if (cudaGetLastError() != cudaSuccess)
    return false;
  if (!stats)
    return true;
  int count = 0;
  if (!d.collect_values(ReprojectionValues{d.squared.data}, &count))
    return false;
  *stats = {};
  stats->count = count;
  if (count == 0) return true;
  if (!d.median(count, &stats->median)) return false;
  absolute_deviations<<<filter_blocks(count), kFilterBlockSize>>>(d.values.data, count, stats->median);
  return cudaGetLastError() == cudaSuccess && d.median(count, &stats->mad) &&
      std::isfinite(stats->median) && std::isfinite(stats->mad);
}

bool BAOutlierFilter::reprojection(double threshold_px, std::vector<BAFilterDeletion>* deletions) {
  auto& d = *device_;
  mark_filter_reprojection<<<filter_blocks(d.n_obs), kFilterBlockSize>>>(
      d.squared.data, d.n_obs, threshold_px * threshold_px, d.marks.data);
  return d.read_deletions(deletions);
}

bool BAOutlierFilter::angle(const sfm::TrackStore& store, double cos_min, double cos_max,
                            std::vector<BAFilterDeletion>* deletions) {
  auto& d = *device_;
  if (!d.sync_flags(store) || cudaMemset(d.marks.data, 0, d.n_obs) != cudaSuccess) return false;
  mark_filter_angles<<<filter_blocks(d.n_tracks), kFilterBlockSize>>>(
      d.view(), d.n_tracks, d.track_offsets.data, d.track_obs.data, cos_min, cos_max, d.marks.data);
  return d.read_deletions(deletions);
}

bool BAOutlierFilter::depth(const sfm::TrackStore& store, double max_depth_factor,
                            std::vector<BAFilterDeletion>* deletions) {
  auto& d = *device_;
  if (!d.sync_flags(store)) return false;
  double max_depth = std::numeric_limits<double>::max();
  if (max_depth_factor > 0.0) {
    int count = 0;
    double median = 0.0;
    if (!d.collect_values(DepthValues{d.view(), d.depths.data}, &count) ||
        (count > 0 && !d.median(count, &median)))
      return false;
    if (count > 0) max_depth = median * max_depth_factor;
  }
  mark_filter_depth<<<filter_blocks(d.n_obs), kFilterBlockSize>>>(
      d.view(), d.depths.data, d.n_obs, max_depth, d.marks.data);
  return d.read_deletions(deletions);
}

} // namespace cuda
} // namespace insight
