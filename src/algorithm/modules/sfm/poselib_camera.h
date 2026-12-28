#pragma once

#include "../camera/camera_types.h"
#include <PoseLib/misc/camera_models.h>

namespace insight {
namespace sfm {

/// Convert algorithm intrinsics to PoseLib without dropping distortion coefficients.
/// PoseLib uses OpenCV tangential order, which swaps InsightAT's p1 and p2.
inline poselib::Camera to_poselib_camera(const camera::Intrinsics& K) {
  if (K.is_equirectangular()) {
    return poselib::Camera(poselib::CameraModelId::SPHERICAL,
                           {static_cast<double>(K.width), static_cast<double>(K.height)}, K.width,
                           K.height);
  }
  if (K.is_fisheye()) {
    return poselib::Camera(poselib::CameraModelId::OPENCV_FISHEYE,
                           {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.k3, K.k4}, K.width, K.height);
  }
  if (K.k3 != 0.0) {
    return poselib::Camera(poselib::CameraModelId::FULL_OPENCV,
                           {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p2, K.p1, K.k3, 0.0, 0.0, 0.0},
                           K.width, K.height);
  }
  if (K.has_distortion()) {
    return poselib::Camera(poselib::CameraModelId::OPENCV,
                           {K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p2, K.p1}, K.width, K.height);
  }
  return poselib::Camera(poselib::CameraModelId::PINHOLE, {K.fx, K.fy, K.cx, K.cy}, K.width,
                         K.height);
}

} // namespace sfm
} // namespace insight
