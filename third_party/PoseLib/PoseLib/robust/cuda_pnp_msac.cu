#include "cuda_pnp_msac.h"

#include <cuda_runtime.h>

#include <new>

namespace poselib {

struct CudaPnpMsacContext {
    cudaStream_t stream = nullptr;
    double *points = nullptr; // [n][X,Y,Z,x,y]
    double *poses = nullptr;  // [models][R(9),t(3)]
    double *sums = nullptr;
    unsigned int *counts = nullptr;
    size_t point_capacity = 0;
    size_t model_capacity = 0;
    size_t point_count = 0;
};

namespace {

constexpr int kThreads = 256;

__global__ void score_kernel(const double *points, size_t n, const double *poses,
                             double threshold_sq, double *sums, unsigned int *counts) {
    const size_t model = blockIdx.x;
    const double *p = poses + model * 12;
    double local_sum = 0.0;
    unsigned int local_count = 0;

    for (size_t i = threadIdx.x; i < n; i += blockDim.x) {
        const double *q = points + i * 5;
        const double z0 = p[0] * q[0] + p[1] * q[1] + p[2] * q[2] + p[9];
        const double z1 = p[3] * q[0] + p[4] * q[1] + p[5] * q[2] + p[10];
        const double z2 = p[6] * q[0] + p[7] * q[1] + p[8] * q[2] + p[11];
        if (z2 <= 0.0)
            continue;
        const double inv_z2 = 1.0 / z2;
        const double r0 = z0 * inv_z2 - q[3];
        const double r1 = z1 * inv_z2 - q[4];
        const double r_sq = r0 * r0 + r1 * r1;
        if (r_sq < threshold_sq) {
            ++local_count;
            local_sum += r_sq;
        }
    }

    __shared__ double block_sums[kThreads];
    __shared__ unsigned int block_counts[kThreads];
    block_sums[threadIdx.x] = local_sum;
    block_counts[threadIdx.x] = local_count;
    __syncthreads();
    for (int stride = kThreads / 2; stride > 0; stride >>= 1) {
        if (threadIdx.x < stride) {
            block_sums[threadIdx.x] += block_sums[threadIdx.x + stride];
            block_counts[threadIdx.x] += block_counts[threadIdx.x + stride];
        }
        __syncthreads();
    }
    if (threadIdx.x == 0) {
        sums[model] = block_sums[0];
        counts[model] = block_counts[0];
    }
}

template <typename T>
bool grow_device(T **ptr, size_t old_capacity, size_t new_capacity) {
    if (new_capacity <= old_capacity)
        return true;
    T *replacement = nullptr;
    if (cudaMalloc(&replacement, new_capacity * sizeof(T)) != cudaSuccess)
        return false;
    cudaFree(*ptr);
    *ptr = replacement;
    return true;
}

} // namespace

CudaPnpMsacContext *cuda_pnp_msac_create() {
    auto *ctx = new (std::nothrow) CudaPnpMsacContext;
    if (!ctx)
        return nullptr;
    if (cudaStreamCreateWithFlags(&ctx->stream, cudaStreamNonBlocking) != cudaSuccess) {
        delete ctx;
        return nullptr;
    }
    return ctx;
}

void cuda_pnp_msac_destroy(CudaPnpMsacContext *ctx) {
    if (!ctx)
        return;
    if (ctx->stream)
        cudaStreamSynchronize(ctx->stream);
    cudaFree(ctx->points);
    cudaFree(ctx->poses);
    cudaFree(ctx->sums);
    cudaFree(ctx->counts);
    if (ctx->stream)
        cudaStreamDestroy(ctx->stream);
    delete ctx;
}

bool cuda_pnp_msac_upload(CudaPnpMsacContext *ctx, const double *points, size_t count) {
    if (!ctx || !points || count == 0)
        return false;
    if (!grow_device(&ctx->points, ctx->point_capacity, count * 5))
        return false;
    ctx->point_capacity = count * 5;
    if (cudaMemcpyAsync(ctx->points, points, count * 5 * sizeof(double), cudaMemcpyHostToDevice,
                        ctx->stream) != cudaSuccess)
        return false;
    ctx->point_count = count;
    return true;
}

bool cuda_pnp_msac_score(CudaPnpMsacContext *ctx, const double *poses, size_t model_count,
                         double threshold_sq, double *scores, size_t *inlier_counts) {
    if (!ctx || !poses || !scores || !inlier_counts || ctx->point_count == 0 || model_count == 0 ||
        model_count > 256 || !(threshold_sq > 0.0))
        return false;
    if (!grow_device(&ctx->poses, ctx->model_capacity * 12, model_count * 12) ||
        !grow_device(&ctx->sums, ctx->model_capacity, model_count) ||
        !grow_device(&ctx->counts, ctx->model_capacity, model_count))
        return false;
    ctx->model_capacity = model_count;
    if (cudaMemcpyAsync(ctx->poses, poses, model_count * 12 * sizeof(double),
                        cudaMemcpyHostToDevice, ctx->stream) != cudaSuccess)
        return false;
    score_kernel<<<static_cast<unsigned int>(model_count), kThreads, 0, ctx->stream>>>(
        ctx->points, ctx->point_count, ctx->poses, threshold_sq, ctx->sums, ctx->counts);
    if (cudaGetLastError() != cudaSuccess)
        return false;
    // Small readbacks, one score and count per model. Keeping the point set on
    // device avoids the large per-hypothesis host/device transfer.
    double host_sums[256];
    unsigned int host_counts[256];
    if (cudaMemcpyAsync(host_sums, ctx->sums, model_count * sizeof(double),
                        cudaMemcpyDeviceToHost, ctx->stream) != cudaSuccess ||
        cudaMemcpyAsync(host_counts, ctx->counts, model_count * sizeof(unsigned int),
                        cudaMemcpyDeviceToHost, ctx->stream) != cudaSuccess ||
        cudaStreamSynchronize(ctx->stream) != cudaSuccess)
        return false;
    for (size_t i = 0; i < model_count; ++i) {
        inlier_counts[i] = host_counts[i];
        scores[i] = host_sums[i] + (ctx->point_count - host_counts[i]) * threshold_sq;
    }
    return true;
}

} // namespace poselib
