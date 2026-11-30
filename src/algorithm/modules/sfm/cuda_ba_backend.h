#pragma once

#include "ba_snapshot.h"
#include "BrownBundle.h"

#include <string>

namespace insight {
namespace sfm {

/// Translate the solver-independent BA factor graph into cuda-ba's in-memory
/// problem. Retains output buffer capacity; output is valid only on success.
/// Exposed so the adapter's field/constraint mapping can be unit tested.
bool make_cuda_ba_problem(const BAFactorGraph& graph, cba::Problem* problem,
                          std::string* error = nullptr);

/// Solve a factor graph using cuda-ba's preferred Schur PCG + FP32 + CUDA
/// Graph configuration. Returns false with a diagnostic when the backend
/// cannot solve the problem; callers may then retry with Ceres.
bool solve_cuda_ba(const BAFactorGraph& graph, BAResult* result, int max_iterations,
                   std::string* error = nullptr);

} // namespace sfm
} // namespace insight
