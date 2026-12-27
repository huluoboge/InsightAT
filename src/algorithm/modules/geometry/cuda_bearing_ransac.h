#pragma once

#include <cstdint>

/** A match between two unit bearing vectors. Derivatives map original pixels to bearings:
 *  j[0..2] = d(bearing)/du, j[3..5] = d(bearing)/dv. */
struct CudaBearingMatch {
  float b1[3];
  float b2[3];
  float j1[6];
  float j2[6];
  int valid;
};

struct CudaBearingPair {
  const CudaBearingMatch* matches;
  int n;
  float threshold_px;
  int min_inliers;

  // Outputs. mask and points (3 floats per match) must hold n entries.
  uint8_t* mask;
  float* points;
  float E[9];
  float R[9];
  float t[3];
  int inliers;
  int cheirality;
  int recovered;
};

/** Estimate E directly from bearing vectors, then decompose E and triangulate on the GPU.
 *  Points are expressed in the first camera frame; invalid points are NaN.
 *  Returns 0 on success. Uses the current CUDA device. */
int cuda_bearing_ransac_batch(CudaBearingPair* pairs, int count, int iterations);
