#include "cuda_bearing_ransac.h"

#include <cuda_runtime.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace {

constexpr int kBlock = 128;
constexpr int kChunks = 4;

template <class T> __device__ T dot3(const T* a, const T* b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

template <class T> __device__ void mul3(const T* A, const T* B, T* C) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      C[3 * r + c] = A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c];
}

template <class T> __device__ T det3(const T* A) {
  return A[0] * (A[4] * A[8] - A[5] * A[7]) - A[1] * (A[3] * A[8] - A[5] * A[6]) +
         A[2] * (A[3] * A[7] - A[4] * A[6]);
}

template <class T> __device__ void cross3(const T* a, const T* b, T* c) {
  c[0] = a[1] * b[2] - a[2] * b[1];
  c[1] = a[2] * b[0] - a[0] * b[2];
  c[2] = a[0] * b[1] - a[1] * b[0];
}

template <class T> __device__ bool normalize3(T* a) {
  const T n = sqrt(dot3(a, a));
  if (!(n > T(0)) || !isfinite(n))
    return false;
  for (int i = 0; i < 3; ++i)
    a[i] /= n;
  return true;
}

// Cyclic Jacobi eigendecomposition of a symmetric matrix. Eigenvectors are columns of V.
template <class T, int N> __device__ void symmetric_eigen(T* A, T* V, int sweeps) {
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j)
      V[i * N + j] = i == j ? T(1) : T(0);
  for (int sweep = 0; sweep < sweeps; ++sweep) {
    T off = 0, diag = 0;
    for (int i = 0; i < N; ++i) {
      diag += A[i * N + i] * A[i * N + i];
      for (int j = i + 1; j < N; ++j)
        off += A[i * N + j] * A[i * N + j];
    }
    if (off <= (sizeof(T) == sizeof(float) ? T(1e-14) : T(1e-28)) * diag)
      break;
    for (int p = 0; p < N - 1; ++p) {
      for (int q = p + 1; q < N; ++q) {
        const T apq = A[p * N + q];
        if (apq == T(0))
          continue;
        const T theta = (A[q * N + q] - A[p * N + p]) / (T(2) * apq);
        const T t = (theta >= T(0) ? T(1) : T(-1)) / (fabs(theta) + sqrt(theta * theta + T(1)));
        const T c = T(1) / sqrt(T(1) + t * t);
        const T s = t * c;
        for (int k = 0; k < N; ++k) {
          if (k == p || k == q)
            continue;
          const T akp = A[k * N + p], akq = A[k * N + q];
          A[k * N + p] = A[p * N + k] = c * akp - s * akq;
          A[k * N + q] = A[q * N + k] = s * akp + c * akq;
        }
        const T app = A[p * N + p], aqq = A[q * N + q];
        A[p * N + p] = app - t * apq;
        A[q * N + q] = aqq + t * apq;
        A[p * N + q] = A[q * N + p] = T(0);
        for (int k = 0; k < N; ++k) {
          const T vkp = V[k * N + p], vkq = V[k * N + q];
          V[k * N + p] = c * vkp - s * vkq;
          V[k * N + q] = s * vkp + c * vkq;
        }
      }
    }
  }
}

// SVD with proper rotations U and V (determinant +1). The last singular value carries the sign.
template <class T> __device__ bool svd_proper(const T* M, T* U, T* S, T* V) {
  T A[9];
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      T sum = 0;
      for (int k = 0; k < 3; ++k)
        sum += M[3 * k + i] * M[3 * k + j];
      A[3 * i + j] = sum;
    }
  symmetric_eigen<T, 3>(A, V, 12);
  int order[3] = {0, 1, 2};
  for (int i = 0; i < 2; ++i)
    for (int j = i + 1; j < 3; ++j)
      if (A[4 * order[j]] > A[4 * order[i]]) {
        const int tmp = order[i];
        order[i] = order[j];
        order[j] = tmp;
      }
  T sorted[9];
  for (int c = 0; c < 3; ++c) {
    S[c] = sqrt(fmax(T(0), A[4 * order[c]]));
    for (int r = 0; r < 3; ++r)
      sorted[3 * r + c] = V[3 * r + order[c]];
  }
  if (det3(sorted) < T(0))
    for (int r = 0; r < 3; ++r)
      sorted[3 * r + 2] = -sorted[3 * r + 2];
  for (int i = 0; i < 9; ++i)
    V[i] = sorted[i];
  if (!(S[0] > T(0)) || !isfinite(S[0]))
    return false;

  T u0[3], u1[3], u2[3];
  for (int r = 0; r < 3; ++r) {
    u0[r] = 0;
    u1[r] = 0;
    for (int c = 0; c < 3; ++c) {
      u0[r] += M[3 * r + c] * V[3 * c];
      u1[r] += M[3 * r + c] * V[3 * c + 1];
    }
  }
  if (!normalize3(u0))
    return false;
  const T projection = dot3(u0, u1);
  for (int r = 0; r < 3; ++r)
    u1[r] -= projection * u0[r];
  if (S[1] <= T(1e-10) * S[0] || !normalize3(u1)) {
    int axis = 0;
    for (int r = 1; r < 3; ++r)
      if (fabs(u0[r]) < fabs(u0[axis]))
        axis = r;
    T e[3] = {0, 0, 0};
    e[axis] = 1;
    cross3(u0, e, u1);
    if (!normalize3(u1))
      return false;
  }
  cross3(u0, u1, u2);
  for (int r = 0; r < 3; ++r) {
    U[3 * r] = u0[r];
    U[3 * r + 1] = u1[r];
    U[3 * r + 2] = u2[r];
  }
  return true;
}

template <class T> __device__ bool project_essential(T* E) {
  T norm = 0;
  for (int i = 0; i < 9; ++i) {
    if (!isfinite(E[i]))
      return false;
    norm += E[i] * E[i];
  }
  norm = sqrt(norm);
  if (!(norm > T(0)))
    return false;
  for (int i = 0; i < 9; ++i)
    E[i] /= norm;
  T U[9], S[3], V[9];
  if (!svd_proper(E, U, S, V))
    return false;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      E[3 * r + c] = T(0.7071067811865475) * (U[3 * r] * V[3 * c] + U[3 * r + 1] * V[3 * c + 1]);
  return true;
}

// Null vector of eight epipolar constraints, using Gaussian elimination with full pivoting.
__device__ bool solve_minimal(float A[8][9], float* E) {
  int permutation[9];
  for (int c = 0; c < 9; ++c)
    permutation[c] = c;
  for (int k = 0; k < 8; ++k) {
    int pr = k, pc = k;
    float best = 0;
    for (int r = k; r < 8; ++r)
      for (int c = k; c < 9; ++c)
        if (fabsf(A[r][c]) > best) {
          best = fabsf(A[r][c]);
          pr = r;
          pc = c;
        }
    if (!(best > 1e-8f))
      return false;
    if (pr != k)
      for (int c = 0; c < 9; ++c) {
        const float tmp = A[k][c];
        A[k][c] = A[pr][c];
        A[pr][c] = tmp;
      }
    if (pc != k) {
      for (int r = 0; r < 8; ++r) {
        const float tmp = A[r][k];
        A[r][k] = A[r][pc];
        A[r][pc] = tmp;
      }
      const int tmp = permutation[k];
      permutation[k] = permutation[pc];
      permutation[pc] = tmp;
    }
    const float inverse = 1.0f / A[k][k];
    for (int r = k + 1; r < 8; ++r) {
      const float f = A[r][k] * inverse;
      for (int c = k + 1; c < 9; ++c)
        A[r][c] -= f * A[k][c];
    }
  }
  float x[9];
  x[8] = 1;
  for (int k = 7; k >= 0; --k) {
    float sum = 0;
    for (int c = k + 1; c < 9; ++c)
      sum += A[k][c] * x[c];
    x[k] = -sum / A[k][k];
  }
  for (int c = 0; c < 9; ++c)
    E[permutation[c]] = x[c];
  return project_essential(E);
}

// First-order reprojection error in original pixels. Returns the squared error.
__device__ float bearing_error(const float* E, const CudaBearingMatch& m, float* denominator) {
  if (!m.valid) {
    if (denominator)
      *denominator = 0;
    return 1e30f;
  }
  float eb1[3], etb2[3];
  for (int i = 0; i < 3; ++i) {
    eb1[i] = E[3 * i] * m.b1[0] + E[3 * i + 1] * m.b1[1] + E[3 * i + 2] * m.b1[2];
    etb2[i] = E[i] * m.b2[0] + E[3 + i] * m.b2[1] + E[6 + i] * m.b2[2];
  }
  const float r = dot3(m.b2, eb1);
  const float a = dot3(m.j1, etb2), b = dot3(m.j1 + 3, etb2);
  const float c = dot3(m.j2, eb1), d = dot3(m.j2 + 3, eb1);
  const float den = a * a + b * b + c * c + d * d;
  if (denominator)
    *denominator = den;
  if (!(den > 1e-20f))
    return 1e30f;
  const float error = r * r / den;
  return isfinite(error) ? error : 1e30f;
}

struct DevicePair {
  int offset;
  int n;
  float threshold2;
  int min_inliers;
};

struct Model {
  float E[9];
  float score;
  int count;
  int iteration;
};

struct State {
  Model best;
  int recovered;
};

__device__ bool better(const Model& a, const Model& b) {
  if (a.count != b.count)
    return a.count > b.count;
  if (a.score != b.score)
    return a.score > b.score;
  return a.iteration < b.iteration;
}

__device__ Model empty_model() {
  Model m;
  for (int i = 0; i < 9; ++i)
    m.E[i] = 0;
  m.score = -1;
  m.count = 0;
  m.iteration = 0x7fffffff;
  return m;
}

__device__ unsigned int hash32(unsigned int x) {
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

__device__ unsigned int next_random(unsigned int& s) {
  s += 0x9e3779b9U;
  return hash32(s);
}

// Reduce models across a block. All threads must call this function.
__device__ void reduce_model(Model& local, Model* shared) {
  const int tid = threadIdx.x;
  shared[tid] = local;
  __syncthreads();
  for (int stride = kBlock / 2; stride > 0; stride >>= 1) {
    if (tid < stride && better(shared[tid + stride], shared[tid]))
      shared[tid] = shared[tid + stride];
    __syncthreads();
  }
  local = shared[0];
  __syncthreads();
}

__global__ void ransac_kernel(const CudaBearingMatch* matches, const DevicePair* pairs,
                              int iterations, bool recovery, const State* states, Model* partial) {
  const int p = blockIdx.x;
  const DevicePair pair = pairs[p];
  const int tid = threadIdx.x;
  const int slot = p * kChunks + blockIdx.y;
  if (recovery && states[p].best.count >= pair.min_inliers) {
    if (tid == 0)
      partial[slot] = empty_model();
    return;
  }
  Model best = empty_model();
  const CudaBearingMatch* m = matches + pair.offset;
  if (pair.n >= 8) {
    const float threshold2 = pair.threshold2 * (recovery ? 9.0f : 1.0f);
    for (int it = blockIdx.y * kBlock + tid; it < iterations; it += kChunks * kBlock) {
      unsigned int seed = hash32(static_cast<unsigned int>(it) + (recovery ? 0x85ebca6bU : 42U));
      int sample[8];
      float A[8][9];
      for (int i = 0; i < 8; ++i) {
        int index;
        bool duplicate;
        do {
          index = static_cast<int>(next_random(seed) % static_cast<unsigned int>(pair.n));
          duplicate = false;
          for (int j = 0; j < i; ++j)
            duplicate |= sample[j] == index;
        } while (duplicate);
        sample[i] = index;
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c)
            A[i][3 * r + c] = m[index].b2[r] * m[index].b1[c];
      }
      Model candidate = empty_model();
      candidate.iteration = it;
      if (!solve_minimal(A, candidate.E))
        continue;
      candidate.count = 0;
      candidate.score = 0;
      bool abandoned = false;
      for (int k = 0; k < pair.n; ++k) {
        if (candidate.count + (pair.n - k) < best.count) {
          abandoned = true;
          break;
        }
        const float e = bearing_error(candidate.E, m[k], nullptr);
        if (e <= threshold2) {
          ++candidate.count;
          candidate.score += 1.0f - e / threshold2;
        }
      }
      if (!abandoned && candidate.count > 0 && better(candidate, best))
        best = candidate;
    }
  }
  __shared__ Model shared[kBlock];
  reduce_model(best, shared);
  if (tid == 0)
    partial[slot] = best;
}

__global__ void select_models_kernel(const DevicePair* pairs, int count, const Model* partial,
                                     bool recovery, State* states) {
  const int p = blockIdx.x * blockDim.x + threadIdx.x;
  if (p >= count)
    return;
  if (recovery && states[p].best.count >= pairs[p].min_inliers)
    return;
  Model best = empty_model();
  for (int c = 0; c < kChunks; ++c) {
    const Model& candidate = partial[p * kChunks + c];
    if (candidate.count > 0 && better(candidate, best))
      best = candidate;
  }
  states[p].best = best;
  states[p].recovered = recovery ? 1 : 0;
}

// Deterministic block sum of a double value.
__device__ double block_sum(double value, double* scratch) {
  const int tid = threadIdx.x;
  __syncthreads();
  scratch[tid] = value;
  __syncthreads();
  for (int stride = kBlock / 2; stride > 0; stride >>= 1) {
    if (tid < stride)
      scratch[tid] += scratch[tid + stride];
    __syncthreads();
  }
  const double result = scratch[0];
  __syncthreads();
  return result;
}

struct Score {
  int count;
  float score;
};

__device__ Score parallel_score(const float* E, const CudaBearingMatch* m, int n, float threshold2,
                                double* scratch) {
  int count = 0;
  double score = 0;
  for (int k = threadIdx.x; k < n; k += kBlock) {
    const float e = bearing_error(E, m[k], nullptr);
    if (e <= threshold2) {
      ++count;
      score += 1.0 - e / threshold2;
    }
  }
  Score out;
  out.count = static_cast<int>(block_sum(count, scratch));
  out.score = static_cast<float>(block_sum(score, scratch));
  return out;
}

// Refit E to the inliers. The second pass weights each constraint by its pixel-space derivative.
__global__ void refine_kernel(const CudaBearingMatch* matches, const DevicePair* pairs,
                              bool recovery, State* states) {
  const int p = blockIdx.x;
  const DevicePair pair = pairs[p];
  State& state = states[p];
  if (recovery && !state.recovered)
    return;
  const CudaBearingMatch* m = matches + pair.offset;
  const int tid = threadIdx.x;
  __shared__ float current[9];
  __shared__ float candidate[9];
  __shared__ double normal[81];
  __shared__ double scratch[kBlock];
  __shared__ int candidate_valid;

  if (tid < 9)
    current[tid] = state.best.E[tid];
  __syncthreads();
  if (state.best.count < 8)
    return;

  Score best = parallel_score(current, m, pair.n, pair.threshold2, scratch);
  for (int round = 0; round < 3; ++round) {
    const float fit_threshold = pair.threshold2 * (recovery && round == 0 ? 9.0f : 1.0f);
    // Accumulate nine entries at a time to limit register usage.
    for (int row = 0; row < 9; ++row) {
      double local[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      for (int k = tid; k < pair.n; k += kBlock) {
        float den;
        const float e = bearing_error(current, m[k], &den);
        if (e > fit_threshold)
          continue;
        double weight = 1.0;
        if (round > 0)
          weight = 1.0 / fmax(static_cast<double>(den), 1e-20);
        const double a = m[k].b2[row / 3] * m[k].b1[row % 3] * weight;
        for (int col = 0; col < 9; ++col)
          local[col] += a * m[k].b2[col / 3] * m[k].b1[col % 3];
      }
      for (int col = 0; col < 9; ++col) {
        const double sum = block_sum(local[col], scratch);
        if (tid == 0)
          normal[row * 9 + col] = sum;
      }
    }
    __syncthreads();
    if (tid == 0) {
      double trace = 0;
      for (int i = 0; i < 9; ++i)
        trace += normal[i * 9 + i];
      candidate_valid = 0;
      if (trace > 0 && isfinite(trace)) {
        for (int i = 0; i < 81; ++i)
          normal[i] /= trace;
        double V[81];
        symmetric_eigen<double, 9>(normal, V, 20);
        int smallest = 0;
        for (int i = 1; i < 9; ++i)
          if (normal[i * 9 + i] < normal[smallest * 9 + smallest])
            smallest = i;
        double E[9];
        for (int i = 0; i < 9; ++i)
          E[i] = V[i * 9 + smallest];
        if (project_essential(E)) {
          for (int i = 0; i < 9; ++i)
            candidate[i] = static_cast<float>(E[i]);
          candidate_valid = 1;
        }
      }
    }
    __syncthreads();
    if (!candidate_valid)
      break;
    const Score next = parallel_score(candidate, m, pair.n, pair.threshold2, scratch);
    const bool accept =
        next.count > best.count || (next.count == best.count && next.score >= best.score);
    if (accept) {
      if (tid < 9)
        current[tid] = candidate[tid];
      best = next;
    }
    __syncthreads();
    if (!accept && !(recovery && round == 0))
      break;
  }
  if (tid == 0) {
    for (int i = 0; i < 9; ++i)
      state.best.E[i] = current[i];
    state.best.count = best.count;
    state.best.score = best.score;
  }
}

struct Pose {
  float R[9];
  float t[3];
  int cheirality;
};

__device__ bool triangulate(const float* R, const float* t, const CudaBearingMatch& m, float* X) {
  float v[3], center[3];
  for (int i = 0; i < 3; ++i) {
    v[i] = R[i] * m.b2[0] + R[3 + i] * m.b2[1] + R[6 + i] * m.b2[2];
    center[i] = -(R[i] * t[0] + R[3 + i] * t[1] + R[6 + i] * t[2]);
  }
  const float d = dot3(m.b1, v);
  const float a = dot3(m.b1, center), b = dot3(v, center);
  const float det = 1.0f - d * d;
  if (!(det > 1e-10f))
    return false;
  const float depth1 = (a - d * b) / det;
  const float depth2 = (d * a - b) / det;
  if (!(depth1 > 0) || !(depth2 > 0) || !isfinite(depth1) || !isfinite(depth2))
    return false;
  for (int i = 0; i < 3; ++i)
    X[i] = 0.5f * (depth1 * m.b1[i] + center[i] + depth2 * v[i]);
  return isfinite(X[0]) && isfinite(X[1]) && isfinite(X[2]);
}

__global__ void pose_kernel(const CudaBearingMatch* matches, const DevicePair* pairs,
                            const State* states, Pose* poses, uint8_t* mask, float* points) {
  const int p = blockIdx.x;
  const DevicePair pair = pairs[p];
  const CudaBearingMatch* m = matches + pair.offset;
  const Model& model = states[p].best;
  const int tid = threadIdx.x;
  __shared__ Pose candidates[4];
  __shared__ int selected;
  __shared__ double scratch[kBlock];

  if (tid == 0) {
    selected = -1;
    for (int c = 0; c < 4; ++c) {
      candidates[c].cheirality = 0;
      for (int i = 0; i < 9; ++i)
        candidates[c].R[i] = (i % 4 == 0) ? 1.0f : 0.0f;
      for (int i = 0; i < 3; ++i)
        candidates[c].t[i] = 0;
    }
    float U[9], S[3], V[9];
    if (model.count >= 8 && svd_proper(model.E, U, S, V)) {
      for (int c = 0; c < 4; ++c) {
        float UW[9], Vt[9];
        const float sign = c < 2 ? 1.0f : -1.0f;
        // W = [0 -1 0; 1 0 0; 0 0 1].
        for (int r = 0; r < 3; ++r) {
          UW[3 * r] = sign * U[3 * r + 1];
          UW[3 * r + 1] = -sign * U[3 * r];
          UW[3 * r + 2] = U[3 * r + 2];
        }
        for (int r = 0; r < 3; ++r)
          for (int k = 0; k < 3; ++k)
            Vt[3 * r + k] = V[3 * k + r];
        mul3(UW, Vt, candidates[c].R);
        for (int r = 0; r < 3; ++r)
          candidates[c].t[r] = (c % 2 == 0 ? 1.0f : -1.0f) * U[3 * r + 2];
      }
    }
  }
  __syncthreads();

  int best_count = -1;
  for (int c = 0; c < 4; ++c) {
    int count = 0;
    if (model.count >= 8) {
      for (int k = tid; k < pair.n; k += kBlock) {
        float X[3];
        if (bearing_error(model.E, m[k], nullptr) <= pair.threshold2 &&
            triangulate(candidates[c].R, candidates[c].t, m[k], X))
          ++count;
      }
    }
    const int total = static_cast<int>(block_sum(count, scratch));
    if (tid == 0) {
      candidates[c].cheirality = total;
      if (total > best_count) {
        best_count = total;
        selected = c;
      }
    }
  }
  __syncthreads();
  // Failed pairs retain an initialized pose; their output points remain invalid.
  const Pose& pose = candidates[selected >= 0 ? selected : 0];
  if (tid == 0)
    poses[p] = pose;
  for (int k = tid; k < pair.n; k += kBlock) {
    const bool inlier =
        model.count >= 8 && bearing_error(model.E, m[k], nullptr) <= pair.threshold2;
    mask[pair.offset + k] = inlier ? 1 : 0;
    float X[3];
    const bool valid = inlier && triangulate(pose.R, pose.t, m[k], X);
    for (int i = 0; i < 3; ++i)
      points[3 * (pair.offset + k) + i] = valid ? X[i] : __int_as_float(0x7fffffff);
  }
}

struct DeviceMemory {
  std::vector<void*> allocations;
  ~DeviceMemory() {
    for (void* p : allocations)
      cudaFree(p);
  }
  template <class T> bool allocate(T** out, size_t count) {
    *out = nullptr;
    if (cudaMalloc(reinterpret_cast<void**>(out), std::max<size_t>(count, 1) * sizeof(T)) !=
        cudaSuccess)
      return false;
    allocations.push_back(*out);
    return true;
  }
};

int run_chunk(CudaBearingPair* pairs, int count, int iterations) {
  std::vector<CudaBearingMatch> matches;
  std::vector<DevicePair> device_pairs(count);
  std::vector<std::vector<int>> indices(count);
  for (int p = 0; p < count; ++p) {
    CudaBearingPair& pair = pairs[p];
    DevicePair& d = device_pairs[p];
    d.offset = static_cast<int>(matches.size());
    d.threshold2 = pair.threshold_px * pair.threshold_px;
    d.min_inliers = std::max(8, pair.min_inliers);
    for (int k = 0; k < pair.n; ++k) {
      if (pair.mask)
        pair.mask[k] = 0;
      if (pair.points)
        for (int i = 0; i < 3; ++i)
          pair.points[3 * k + i] = std::numeric_limits<float>::quiet_NaN();
      if (!pair.matches[k].valid)
        continue;
      bool finite = true;
      for (int i = 0; i < 3; ++i)
        finite &= std::isfinite(pair.matches[k].b1[i]) && std::isfinite(pair.matches[k].b2[i]);
      for (int i = 0; i < 6; ++i)
        finite &= std::isfinite(pair.matches[k].j1[i]) && std::isfinite(pair.matches[k].j2[i]);
      if (!finite)
        continue;
      matches.push_back(pair.matches[k]);
      indices[p].push_back(k);
    }
    d.n = static_cast<int>(indices[p].size());
    std::fill(pair.E, pair.E + 9, 0.0f);
    std::fill(pair.R, pair.R + 9, 0.0f);
    std::fill(pair.t, pair.t + 3, 0.0f);
    pair.inliers = pair.cheirality = pair.recovered = 0;
  }
  if (matches.empty())
    return 0;

  DeviceMemory memory;
  CudaBearingMatch* dm = nullptr;
  DevicePair* dp = nullptr;
  Model* dpartial = nullptr;
  State* ds = nullptr;
  Pose* dpose = nullptr;
  uint8_t* dmask = nullptr;
  float* dpoints = nullptr;
  if (!memory.allocate(&dm, matches.size()) || !memory.allocate(&dp, count) ||
      !memory.allocate(&dpartial, static_cast<size_t>(count) * kChunks) ||
      !memory.allocate(&ds, count) || !memory.allocate(&dpose, count) ||
      !memory.allocate(&dmask, matches.size()) || !memory.allocate(&dpoints, 3 * matches.size()))
    return -1;
  if (cudaMemcpy(dm, matches.data(), matches.size() * sizeof(CudaBearingMatch),
                 cudaMemcpyHostToDevice) != cudaSuccess ||
      cudaMemcpy(dp, device_pairs.data(), count * sizeof(DevicePair), cudaMemcpyHostToDevice) !=
          cudaSuccess)
    return -1;

  const dim3 grid(count, kChunks);
  auto run = [&](bool recovery) {
    ransac_kernel<<<grid, kBlock>>>(dm, dp, iterations, recovery, ds, dpartial);
    select_models_kernel<<<(count + 127) / 128, 128>>>(dp, count, dpartial, recovery, ds);
    refine_kernel<<<count, kBlock>>>(dm, dp, recovery, ds);
  };
  run(false);
  std::vector<State> states(count);
  if (cudaGetLastError() != cudaSuccess ||
      cudaMemcpy(states.data(), ds, count * sizeof(State), cudaMemcpyDeviceToHost) != cudaSuccess)
    return -1;
  bool needs_recovery = false;
  for (int p = 0; p < count; ++p)
    if (device_pairs[p].n >= 8 && states[p].best.count < device_pairs[p].min_inliers)
      needs_recovery = true;
  if (needs_recovery) {
    run(true);
    if (cudaGetLastError() != cudaSuccess ||
        cudaMemcpy(states.data(), ds, count * sizeof(State), cudaMemcpyDeviceToHost) != cudaSuccess)
      return -1;
  }
  pose_kernel<<<count, kBlock>>>(dm, dp, ds, dpose, dmask, dpoints);
  std::vector<Pose> poses(count);
  std::vector<uint8_t> mask(matches.size());
  std::vector<float> points(3 * matches.size());
  if (cudaGetLastError() != cudaSuccess ||
      cudaMemcpy(poses.data(), dpose, count * sizeof(Pose), cudaMemcpyDeviceToHost) !=
          cudaSuccess ||
      cudaMemcpy(mask.data(), dmask, mask.size(), cudaMemcpyDeviceToHost) != cudaSuccess ||
      cudaMemcpy(points.data(), dpoints, points.size() * sizeof(float), cudaMemcpyDeviceToHost) !=
          cudaSuccess)
    return -1;

  for (int p = 0; p < count; ++p) {
    CudaBearingPair& pair = pairs[p];
    std::copy(states[p].best.E, states[p].best.E + 9, pair.E);
    std::copy(poses[p].R, poses[p].R + 9, pair.R);
    std::copy(poses[p].t, poses[p].t + 3, pair.t);
    pair.inliers = states[p].best.count;
    pair.cheirality = poses[p].cheirality;
    pair.recovered = states[p].recovered;
    for (int k = 0; k < device_pairs[p].n; ++k) {
      const int src = device_pairs[p].offset + k;
      const int dst = indices[p][k];
      if (pair.mask)
        pair.mask[dst] = mask[src];
      if (pair.points)
        std::copy(points.data() + 3 * src, points.data() + 3 * src + 3, pair.points + 3 * dst);
    }
  }
  return 0;
}

} // namespace

int cuda_bearing_ransac_batch(CudaBearingPair* pairs, int count, int iterations) {
  if (count < 0 || iterations <= 0 || (count > 0 && !pairs))
    return -1;
  for (int p = 0; p < count; ++p) {
    if (pairs[p].n < 0 || (pairs[p].n > 0 && !pairs[p].matches) || !(pairs[p].threshold_px > 0) ||
        !std::isfinite(pairs[p].threshold_px))
      return -1;
  }
  int begin = 0;
  while (begin < count) {
    int end = begin;
    size_t total = 0;
    while (end < count && end - begin < 512) {
      const size_t n = static_cast<size_t>(pairs[end].n);
      if (end > begin && total + n > 1000000)
        break;
      total += n;
      ++end;
    }
    const int status = run_chunk(pairs + begin, end - begin, iterations);
    if (status != 0)
      return status;
    begin = end;
  }
  return 0;
}
