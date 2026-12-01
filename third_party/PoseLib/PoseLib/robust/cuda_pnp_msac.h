#pragma once

#include <cstddef>

namespace poselib {

// Experimental batch scorer for calibrated absolute-pose RANSAC. The caller
// retains ownership of sampling, P3P, local refinement, and model selection.
struct CudaPnpMsacContext;

CudaPnpMsacContext *cuda_pnp_msac_create();
void cuda_pnp_msac_destroy(CudaPnpMsacContext *ctx);

// points are [X,Y,Z,x,y] in PoseLib's calibrated coordinates.
bool cuda_pnp_msac_upload(CudaPnpMsacContext *ctx, const double *points, size_t count);

// poses are [R(3x3 row major),t(3)] per model. Results are in the input order.
bool cuda_pnp_msac_score(CudaPnpMsacContext *ctx, const double *poses, size_t model_count,
                         double threshold_sq, double *scores, size_t *inlier_counts);

} // namespace poselib
