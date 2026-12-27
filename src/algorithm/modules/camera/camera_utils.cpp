/**
 * @file  camera_utils.cpp
 * @brief Camera distortion utilities – Bentley-compatible 5-parameter Brown-Conrady model.
 *
 * Implements apply_distortion, undistort_point, undistort_points.
 * Undistortion uses pixel-space fixed-point iteration; see camera_utils.h for details.
 */

#include "camera_utils.h"
#include "equirectangular_camera.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace insight {
namespace camera {

// ─────────────────────────────────────────────────────────────────────────────
// Internal helper: evaluate distortion residual at normalised point (u, v).
// Returns (u_dist, v_dist) per the Bentley model.
// ─────────────────────────────────────────────────────────────────────────────

namespace {

constexpr double kProjectionEpsilon = 1e-12;
constexpr double kPi = 3.14159265358979323846;

inline bool finite2(double x, double y) {
  return std::isfinite(x) && std::isfinite(y);
}

inline bool finite3(const Eigen::Vector3d& x) {
  return x.allFinite();
}

void distort_normalised(double u, double v,
                        double k1, double k2, double k3,
                        double p1, double p2,
                        double* u_d, double* v_d) {
  const double r2 = u * u + v * v;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
  *u_d = radial * u + 2.0 * p2 * u * v + p1 * (r2 + 2.0 * u * u);
  *v_d = radial * v + 2.0 * p1 * u * v + p2 * (r2 + 2.0 * v * v);
}

double brown_distortion_determinant(double x, double y, const Intrinsics& K,
                                    double* a, double* b, double* c, double* d) {
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double radial = 1.0 + K.k1 * r2 + K.k2 * r4 + K.k3 * r4 * r2;
  const double dr = K.k1 + 2.0 * K.k2 * r2 + 3.0 * K.k3 * r4;
  *a = radial + 2.0 * x * x * dr + 2.0 * K.p2 * y + 6.0 * K.p1 * x;
  *b = 2.0 * x * y * dr + 2.0 * K.p2 * x + 2.0 * K.p1 * y;
  *c = 2.0 * x * y * dr + 2.0 * K.p1 * x + 2.0 * K.p2 * y;
  *d = radial + 2.0 * y * y * dr + 2.0 * K.p1 * x + 6.0 * K.p2 * y;
  return (*a) * (*d) - (*b) * (*c);
}

bool newton_brown_inverse(const Intrinsics& K, double xd, double yd, double tolerance,
                          double* x_out, double* y_out) {
  double x = *x_out, y = *y_out;
  if (!finite2(x, y))
    return false;
  const double pixel_limit = std::max(1e-6, tolerance * std::max(K.fx, K.fy));
  for (int i = 0; i <= 50; ++i) {
    double u = 0.0, v = 0.0;
    distort_normalised(x, y, K.k1, K.k2, K.k3, K.p1, K.p2, &u, &v);
    const double ex = u - xd, ey = v - yd;
    const double error = std::hypot(ex, ey);
    if (!std::isfinite(error))
      return false;
    double a, b, c, d;
    const double det = brown_distortion_determinant(x, y, K, &a, &b, &c, &d);
    const double pixel_error = std::hypot(K.fx * ex, K.fy * ey);
    const bool converged = error <= tolerance;
    if (converged || (i == 50 && pixel_error <= pixel_limit)) {
      // The central branch of the Brown model preserves orientation.
      if (!std::isfinite(det) || det <= 0.0)
        return false;
      *x_out = x;
      *y_out = y;
      return true;
    }
    if (i == 50)
      break;

    double sx = 0.0, sy = 0.0;
    if (std::isfinite(det) && std::abs(det) > 1e-15) {
      sx = (d * ex - b * ey) / det;
      sy = (a * ey - c * ex) / det;
    } else {
      const double gx = a * ex + c * ey;
      const double gy = b * ex + d * ey;
      const double hx = a * gx + b * gy;
      const double hy = c * gx + d * gy;
      const double hh = hx * hx + hy * hy;
      if (!(hh > 0.0) || !std::isfinite(hh))
        return false;
      const double rate = (gx * gx + gy * gy) / hh;
      sx = rate * gx;
      sy = rate * gy;
    }
    bool accepted = false;
    double scale = 1.0;
    for (int line = 0; line < 16; ++line) {
      const double nx = x - scale * sx;
      const double ny = y - scale * sy;
      if (finite2(nx, ny)) {
        double nu = 0.0, nv = 0.0;
        distort_normalised(nx, ny, K.k1, K.k2, K.k3, K.p1, K.p2, &nu, &nv);
        const double next_error = std::hypot(nu - xd, nv - yd);
        if (std::isfinite(next_error) && next_error < error) {
          x = nx;
          y = ny;
          accepted = true;
          break;
        }
      }
      scale *= 0.5;
    }
    if (!accepted) {
      if (pixel_error <= pixel_limit && std::isfinite(det) && det > 0.0) {
        *x_out = x;
        *y_out = y;
        return true;
      }
      return false;
    }
  }
  return false;
}

inline double fisheye_theta_distorted(double theta, const Intrinsics& K) {
  const double theta2 = theta * theta;
  return theta * (1.0 + K.k1 * theta2 + K.k2 * theta2 * theta2 +
                  K.k3 * theta2 * theta2 * theta2 +
                  K.k4 * theta2 * theta2 * theta2 * theta2);
}

inline double fisheye_theta_derivative(double theta, const Intrinsics& K) {
  const double theta2 = theta * theta;
  const double theta4 = theta2 * theta2;
  const double theta6 = theta4 * theta2;
  const double theta8 = theta6 * theta2;
  return 1.0 + 3.0 * K.k1 * theta2 + 5.0 * K.k2 * theta4 +
         7.0 * K.k3 * theta6 + 9.0 * K.k4 * theta8;
}

bool fisheye_distort_normalized_with_jacobian(
    double x, double y, const Intrinsics& K, double* xd, double* yd,
    double* dxd_dx, double* dxd_dy, double* dyd_dx, double* dyd_dy) {
  if (!finite2(x, y) || !K.is_valid() || !K.is_fisheye() || !xd || !yd)
    return false;

  const double r2 = x * x + y * y;
  const double r = std::sqrt(r2);
  if (r < kProjectionEpsilon) {
    *xd = 0.0;
    *yd = 0.0;
    if (dxd_dx)
      *dxd_dx = 1.0;
    if (dxd_dy)
      *dxd_dy = 0.0;
    if (dyd_dx)
      *dyd_dx = 0.0;
    if (dyd_dy)
      *dyd_dy = 1.0;
    return true;
  }

  const double theta = std::atan(r);
  const double theta_d = fisheye_theta_distorted(theta, K);
  if (!std::isfinite(theta_d) || theta_d < 0.0)
    return false;

  const double scale = theta_d / r;
  *xd = x * scale;
  *yd = y * scale;
  if (!dxd_dx && !dxd_dy && !dyd_dx && !dyd_dy)
    return true;

  const double dtheta_dr = 1.0 / (1.0 + r2);
  const double dtheta_d_dr = fisheye_theta_derivative(theta, K) * dtheta_dr;
  const double dscale_dr = (dtheta_d_dr * r - theta_d) / (r * r);
  const double inv_r = 1.0 / r;
  const double ds_dx = dscale_dr * x * inv_r;
  const double ds_dy = dscale_dr * y * inv_r;
  if (dxd_dx)
    *dxd_dx = scale + x * ds_dx;
  if (dxd_dy)
    *dxd_dy = x * ds_dy;
  if (dyd_dx)
    *dyd_dx = y * ds_dx;
  if (dyd_dy)
    *dyd_dy = scale + y * ds_dy;
  return true;
}

bool fisheye_theta_from_distorted(double theta_d, const Intrinsics& K,
                                  double theta_max, int max_iterations,
                                  double tolerance, double* theta_out) {
  if (!theta_out || !std::isfinite(theta_d) || theta_d < 0.0 ||
      max_iterations <= 0 || tolerance <= 0.0)
    return false;
  if (theta_d < kProjectionEpsilon) {
    *theta_out = 0.0;
    return true;
  }

  const double theta_d_max = fisheye_theta_distorted(theta_max, K);
  if (!std::isfinite(theta_d_max) || theta_d > theta_d_max + 1e-10)
    return false;

  double theta = std::min(theta_d, theta_max);
  bool converged = false;
  for (int i = 0; i < max_iterations; ++i) {
    const double f = fisheye_theta_distorted(theta, K) - theta_d;
    const double df = fisheye_theta_derivative(theta, K);
    if (!std::isfinite(f) || !std::isfinite(df) || std::abs(df) < 1e-12)
      break;
    if (std::abs(f) <= tolerance) {
      converged = true;
      break;
    }
    const double next = theta - f / df;
    if (!std::isfinite(next))
      break;
    theta = std::min(theta_max, std::max(0.0, next));
  }
  if (!converged &&
      std::abs(fisheye_theta_distorted(theta, K) - theta_d) > tolerance) {
    double lo = 0.0;
    double hi = theta_max;
    for (int i = 0; i < 80; ++i) {
      theta = 0.5 * (lo + hi);
      const double value = fisheye_theta_distorted(theta, K);
      if (!std::isfinite(value))
        return false;
      if (value < theta_d)
        lo = theta;
      else
        hi = theta;
    }
    theta = 0.5 * (lo + hi);
  }
  if (std::abs(fisheye_theta_distorted(theta, K) - theta_d) >
      std::max(tolerance, 1e-10))
    return false;
  *theta_out = theta;
  return true;
}

bool fisheye_pixel_to_bearing(const Intrinsics& K, const Eigen::Vector2d& pixel,
                              Eigen::Vector3d* bearing, int max_iterations,
                              double tolerance) {
  if (!bearing)
    return false;
  const double xd = (pixel.x() - K.cx) / K.fx;
  const double yd = (pixel.y() - K.cy) / K.fy;
  const double theta_d = std::hypot(xd, yd);
  double theta = 0.0;
  if (!fisheye_theta_from_distorted(theta_d, K, fisheye_effective_theta_max(K),
                                    max_iterations, tolerance, &theta))
    return false;
  if (theta_d < kProjectionEpsilon) {
    *bearing = Eigen::Vector3d(0.0, 0.0, 1.0);
    return true;
  }
  const double scale = std::sin(theta) / theta_d;
  *bearing = Eigen::Vector3d(xd * scale, yd * scale, std::cos(theta));
  return bearing->allFinite();
}

bool fisheye_project_theta(
    const Intrinsics& K, const Eigen::Vector3d& point_camera,
    Eigen::Vector2d* pixel, Eigen::Matrix<double, 2, 3>* jac_point,
    Eigen::Matrix<double, 2, kCameraParameterCount>* jac_intrinsics) {
  if (!pixel)
    return false;
  const double theta_max = fisheye_effective_theta_max(K);
  if (theta_max > kPi + 1e-12)
    return false;

  const double x = point_camera.x();
  const double y = point_camera.y();
  const double z = point_camera.z();
  const double rho = std::hypot(x, y);
  if (rho < kProjectionEpsilon) {
    if (z <= kProjectionEpsilon)
      return false;
    (*pixel).x() = K.cx;
    (*pixel).y() = K.cy;
    if (jac_point) {
      jac_point->setZero();
      (*jac_point)(0, 0) = K.fx / z;
      (*jac_point)(1, 1) = K.fy / z;
      (*jac_point)(0, 2) = 0.0;
      (*jac_point)(1, 2) = 0.0;
    }
    if (jac_intrinsics) {
      jac_intrinsics->setZero();
      (*jac_intrinsics)(0, kCx) = 1.0;
      (*jac_intrinsics)(1, kCy) = 1.0;
    }
    return pixel->allFinite();
  }

  const double theta = std::atan2(rho, z);
  if (!std::isfinite(theta) || theta < 0.0 || theta > theta_max + 1e-12)
    return false;
  const double theta_d = fisheye_theta_distorted(theta, K);
  const double dtheta_d = fisheye_theta_derivative(theta, K);
  if (!std::isfinite(theta_d) || theta_d < 0.0 || !std::isfinite(dtheta_d) ||
      dtheta_d <= 0.0)
    return false;

  const double inv_rho = 1.0 / rho;
  const double xd = x * inv_rho * theta_d;
  const double yd = y * inv_rho * theta_d;
  const double fy = K.fy;
  (*pixel).x() = K.fx * xd + K.cx;
  (*pixel).y() = fy * yd + K.cy;
  if (!pixel->allFinite())
    return false;

  if (jac_intrinsics) {
    jac_intrinsics->setZero();
    (*jac_intrinsics)(0, kFx) = xd;
    (*jac_intrinsics)(0, kCx) = 1.0;
    (*jac_intrinsics)(1, kFx) = (K.fx != 0.0 ? fy / K.fx : 1.0) * yd;
    (*jac_intrinsics)(1, kSigma) = K.fx * yd;
    (*jac_intrinsics)(1, kCy) = 1.0;
    const double theta2 = theta * theta;
    const double theta4 = theta2 * theta2;
    const double theta6 = theta4 * theta2;
    const double theta8 = theta6 * theta2;
    (*jac_intrinsics)(0, kK1) = K.fx * x * inv_rho * theta * theta2;
    (*jac_intrinsics)(0, kK2) = K.fx * x * inv_rho * theta * theta4;
    (*jac_intrinsics)(0, kK3) = K.fx * x * inv_rho * theta * theta6;
    (*jac_intrinsics)(0, kK4) = K.fx * x * inv_rho * theta * theta8;
    (*jac_intrinsics)(1, kK1) = fy * y * inv_rho * theta * theta2;
    (*jac_intrinsics)(1, kK2) = fy * y * inv_rho * theta * theta4;
    (*jac_intrinsics)(1, kK3) = fy * y * inv_rho * theta * theta6;
    (*jac_intrinsics)(1, kK4) = fy * y * inv_rho * theta * theta8;
  }

  if (jac_point) {
    const double rho2_z2 = rho * rho + z * z;
    const double dtheta_dx = (z * x) / (rho * rho2_z2);
    const double dtheta_dy = (z * y) / (rho * rho2_z2);
    const double dtheta_dz = -rho / rho2_z2;
    const double dtheta_d_dx = dtheta_d * dtheta_dx;
    const double dtheta_d_dy = dtheta_d * dtheta_dy;
    const double dtheta_d_dz = dtheta_d * dtheta_dz;
    const double rho3 = rho * rho * rho;
    const double dxd_dx =
        (y * y) / rho3 * theta_d + (x * inv_rho) * dtheta_d_dx;
    const double dxd_dy =
        (-x * y) / rho3 * theta_d + (x * inv_rho) * dtheta_d_dy;
    const double dxd_dz = (x * inv_rho) * dtheta_d_dz;
    const double dyd_dx =
        (-x * y) / rho3 * theta_d + (y * inv_rho) * dtheta_d_dx;
    const double dyd_dy =
        (x * x) / rho3 * theta_d + (y * inv_rho) * dtheta_d_dy;
    const double dyd_dz = (y * inv_rho) * dtheta_d_dz;
    (*jac_point)(0, 0) = K.fx * dxd_dx;
    (*jac_point)(0, 1) = K.fx * dxd_dy;
    (*jac_point)(0, 2) = K.fx * dxd_dz;
    (*jac_point)(1, 0) = fy * dyd_dx;
    (*jac_point)(1, 1) = fy * dyd_dy;
    (*jac_point)(1, 2) = fy * dyd_dz;
  }
  return true;
}

} // namespace

double fisheye_effective_theta_max(const Intrinsics& K) {
  if (std::isfinite(K.theta_max) && K.theta_max > 0.0)
    return K.theta_max;
  return kDefaultFisheyeThetaMax;
}

bool is_valid_fisheye_domain(const Intrinsics& K, double theta_max, int samples) {
  if (theta_max <= 0.0)
    theta_max = fisheye_effective_theta_max(K);
  if (!K.is_valid() || !K.is_fisheye() || !std::isfinite(theta_max) ||
      theta_max <= 0.0 || theta_max > kPi + 1e-12 || samples < 2)
    return false;

  double previous = fisheye_theta_distorted(0.0, K);
  if (!std::isfinite(previous) || previous < 0.0)
    return false;
  for (int i = 1; i <= samples; ++i) {
    const double theta = theta_max * static_cast<double>(i) /
                         static_cast<double>(samples);
    const double theta_d = fisheye_theta_distorted(theta, K);
    const double derivative = fisheye_theta_derivative(theta, K);
    if (!std::isfinite(theta_d) || !std::isfinite(derivative) ||
        theta_d <= previous || derivative <= 0.0)
      return false;
    previous = theta_d;
  }
  return true;
}

bool apply_fisheye_distortion(double x, double y, const Intrinsics& K,
                              double* x_distorted, double* y_distorted) {
  return fisheye_distort_normalized_with_jacobian(
      x, y, K, x_distorted, y_distorted, nullptr, nullptr, nullptr, nullptr);
}

bool project_normalized_point(const Intrinsics& K, const Eigen::Vector2d& normalized,
                              Eigen::Vector2d* distorted_normalized) {
  if (!distorted_normalized)
    return false;
  if (K.is_equirectangular())
    return false;
  if (K.is_fisheye()) {
    return apply_fisheye_distortion(normalized.x(), normalized.y(), K,
                                    &(*distorted_normalized).x(),
                                    &(*distorted_normalized).y());
  }
  if (!K.is_valid() || !normalized.allFinite())
    return false;
  apply_distortion(normalized.x(), normalized.y(), K,
                   &(*distorted_normalized).x(),
                   &(*distorted_normalized).y());
  return distorted_normalized->allFinite();
}

bool project_camera_point(const Intrinsics& K, const Eigen::Vector3d& point_camera,
                          Eigen::Vector2d* pixel) {
  return project_camera_point_with_jacobian(K, point_camera, pixel, nullptr, nullptr);
}

bool project_camera_point_with_jacobian(
    const Intrinsics& K, const Eigen::Vector3d& point_camera, Eigen::Vector2d* pixel,
    Eigen::Matrix<double, 2, 3>* jac_point,
    Eigen::Matrix<double, 2, kCameraParameterCount>* jac_intrinsics) {
  if (!pixel || !K.is_valid() || !finite3(point_camera))
    return false;
  if (K.is_equirectangular()) {
    if (jac_intrinsics)
      jac_intrinsics->setZero();
    return equirectangular_project_point_with_jacobian(
        K.width, K.height, point_camera, pixel, jac_point);
  }
  if (K.is_fisheye()) {
    if (jac_point)
      jac_point->setZero();
    if (jac_intrinsics)
      jac_intrinsics->setZero();
    return fisheye_project_theta(K, point_camera, pixel, jac_point,
                                 jac_intrinsics);
  }
  if (point_camera.z() <= kProjectionEpsilon)
    return false;
  if (jac_point)
    jac_point->setZero();
  if (jac_intrinsics)
    jac_intrinsics->setZero();

  const double inv_z = 1.0 / point_camera.z();
  const double x = point_camera.x() * inv_z;
  const double y = point_camera.y() * inv_z;
  double xd = 0.0, yd = 0.0;
  double dxd_dx = 0.0, dxd_dy = 0.0, dyd_dx = 0.0, dyd_dy = 0.0;

  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + K.k1 * r2 + K.k2 * r4 + K.k3 * r6;
  const double drad_dx = 2.0 * x * (K.k1 + 2.0 * K.k2 * r2 +
                                     3.0 * K.k3 * r4);
  const double drad_dy = 2.0 * y * (K.k1 + 2.0 * K.k2 * r2 +
                                     3.0 * K.k3 * r4);
  const double tx = 2.0 * K.p2 * x * y + K.p1 * (r2 + 2.0 * x * x);
  const double ty = 2.0 * K.p1 * x * y + K.p2 * (r2 + 2.0 * y * y);
  xd = radial * x + tx;
  yd = radial * y + ty;
  dxd_dx = radial + x * drad_dx + 2.0 * K.p2 * y + 6.0 * K.p1 * x;
  dxd_dy = x * drad_dy + 2.0 * K.p2 * x + 2.0 * K.p1 * y;
  dyd_dx = y * drad_dx + 2.0 * K.p1 * y + 2.0 * K.p2 * x;
  dyd_dy = radial + y * drad_dy + 2.0 * K.p1 * x + 6.0 * K.p2 * y;

  const double fy = K.fy;
  (*pixel).x() = K.fx * xd + K.cx;
  (*pixel).y() = fy * yd + K.cy;
  if (!pixel->allFinite())
    return false;

  if (jac_intrinsics) {
    // The 10-parameter block uses fy = sigma * fx.
    (*jac_intrinsics)(0, kFx) = xd;
    (*jac_intrinsics)(0, kCx) = 1.0;
    (*jac_intrinsics)(1, kFx) = (K.fx != 0.0 ? fy / K.fx : 1.0) * yd;
    (*jac_intrinsics)(1, kSigma) = K.fx * yd;
    (*jac_intrinsics)(1, kCy) = 1.0;

    (*jac_intrinsics)(0, kK1) = K.fx * x * r2;
    (*jac_intrinsics)(0, kK2) = K.fx * x * r4;
    (*jac_intrinsics)(0, kK3) = K.fx * x * r6;
    (*jac_intrinsics)(0, kP1) = K.fx * (r2 + 2.0 * x * x);
    (*jac_intrinsics)(0, kP2) = K.fx * 2.0 * x * y;
    (*jac_intrinsics)(1, kK1) = fy * y * r2;
    (*jac_intrinsics)(1, kK2) = fy * y * r4;
    (*jac_intrinsics)(1, kK3) = fy * y * r6;
    (*jac_intrinsics)(1, kP1) = fy * 2.0 * x * y;
    (*jac_intrinsics)(1, kP2) = fy * (r2 + 2.0 * y * y);
  }

  if (jac_point) {
    Eigen::Matrix2d d_distorted;
    d_distorted << K.fx * dxd_dx, K.fx * dxd_dy,
                   fy * dyd_dx, fy * dyd_dy;
    (*jac_point).col(0) = d_distorted.col(0) * inv_z;
    (*jac_point).col(1) = d_distorted.col(1) * inv_z;
    (*jac_point).col(2) =
        -(d_distorted.col(0) * x + d_distorted.col(1) * y) * inv_z;
  }
  return true;
}

bool pixel_to_bearing(const Intrinsics& K, const Eigen::Vector2d& pixel,
                      Eigen::Vector3d* bearing, int max_iterations,
                      double tolerance) {
  if (K.is_equirectangular())
    return K.is_valid() && equirectangular_pixel_to_bearing(
                               K.width, K.height, pixel, bearing);
  if (!bearing || !K.is_valid() || !pixel.allFinite() ||
      K.fx <= 0.0 || K.fy <= 0.0)
    return false;
  if (K.is_fisheye()) {
    if (max_iterations <= 0 || tolerance <= 0.0)
      return false;
    return fisheye_pixel_to_bearing(K, pixel, bearing, max_iterations,
                                    tolerance);
  }
  const double xd = (pixel.x() - K.cx) / K.fx;
  const double yd = (pixel.y() - K.cy) / K.fy;
  double xu = xd, yu = yd;
  if (max_iterations <= 0 || tolerance <= 0.0)
    return false;
  bool converged = false;
  for (int i = 0; i < max_iterations; ++i) {
    double x_distorted = 0.0, y_distorted = 0.0;
    distort_normalised(xu, yu, K.k1, K.k2, K.k3, K.p1, K.p2,
                       &x_distorted, &y_distorted);
    const double dx = x_distorted - xd;
    const double dy = y_distorted - yd;
    xu -= dx;
    yu -= dy;
    if (std::hypot(dx, dy) <= tolerance) {
      converged = true;
      break;
    }
    if (!finite2(xu, yu))
      break;
  }
  if (!converged) {
    double final_x = 0.0, final_y = 0.0;
    distort_normalised(xu, yu, K.k1, K.k2, K.k3, K.p1, K.p2, &final_x, &final_y);
    if (!(std::hypot(final_x - xd, final_y - yd) <= tolerance)) {
      double nx = xu, ny = yu;
      if (newton_brown_inverse(K, xd, yd, tolerance, &nx, &ny)) {
        xu = nx;
        yu = ny;
      } else {
        nx = xd;
        ny = yd;
        if (!newton_brown_inverse(K, xd, yd, tolerance, &nx, &ny))
          return false;
        xu = nx;
        yu = ny;
      }
    }
  }
  Eigen::Vector3d ray(xu, yu, 1.0);
  const double norm = ray.norm();
  if (!std::isfinite(norm) || norm <= kProjectionEpsilon)
    return false;
  *bearing = ray / norm;
  return bearing->allFinite() && bearing->z() > 0.0;
}

bool pixel_to_virtual_pinhole(const Intrinsics& K, const Eigen::Vector2d& pixel,
                              Eigen::Vector2d* normalized, int max_iterations,
                              double tolerance) {
  if (!normalized || !K.is_valid() || !pixel.allFinite())
    return false;
  if (K.is_equirectangular())
    return false;

  if (K.is_fisheye()) {
    Eigen::Vector3d bearing;
    if (!pixel_to_bearing(K, pixel, &bearing, max_iterations, tolerance) ||
        bearing.z() <= kProjectionEpsilon)
      return false;
    (*normalized)(0) = bearing.x() / bearing.z();
    (*normalized)(1) = bearing.y() / bearing.z();
    return normalized->allFinite();
  }

  double u_undistorted = 0.0;
  double v_undistorted = 0.0;
  undistort_point(K, pixel.x(), pixel.y(), &u_undistorted, &v_undistorted);
  if (!finite2(u_undistorted, v_undistorted) ||
      !(K.fx > 0.0) || !(K.fy > 0.0))
    return false;
  (*normalized)(0) = (u_undistorted - K.cx) / K.fx;
  (*normalized)(1) = (v_undistorted - K.cy) / K.fy;
  return normalized->allFinite();
}

bool bearing_to_pixel(const Intrinsics& K, const Eigen::Vector3d& bearing,
                      Eigen::Vector2d* pixel) {
  if (K.is_equirectangular())
    return K.is_valid() && equirectangular_bearing_to_pixel(
                               K.width, K.height, bearing, pixel);
  if (!bearing.allFinite())
    return false;
  if (!K.is_fisheye() && bearing.z() <= kProjectionEpsilon)
    return false;
  return project_camera_point(K, bearing, pixel);
}

bool is_pixel_in_valid_domain(const Intrinsics& K, const Eigen::Vector2d& pixel) {
  Eigen::Vector3d bearing;
  return pixel_to_bearing(K, pixel, &bearing);
}

// ─────────────────────────────────────────────────────────────────────────────
// apply_distortion
// ─────────────────────────────────────────────────────────────────────────────

void apply_distortion(double u_n, double v_n, const Intrinsics& K,
                     double* u_d, double* v_d) {
  if (!u_d || !v_d)
    return;
  if (K.is_equirectangular()) {
    *u_d = std::numeric_limits<double>::quiet_NaN();
    *v_d = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  if (K.is_fisheye()) {
    if (!apply_fisheye_distortion(u_n, v_n, K, u_d, v_d)) {
      *u_d = std::numeric_limits<double>::quiet_NaN();
      *v_d = std::numeric_limits<double>::quiet_NaN();
    }
    return;
  }
  if (!K.has_distortion() && !K.is_fisheye()) {
    *u_d = u_n;
    *v_d = v_n;
    return;
  }
  distort_normalised(u_n, v_n, K.k1, K.k2, K.k3, K.p1, K.p2, u_d, v_d);
}

// ─────────────────────────────────────────────────────────────────────────────
// undistort_point  (distorted pixel → undistorted normalised coords, returned as pixel)
//
// Normalised-space fixed-point iteration:
//   xn_{n+1} = xn_n − ( distort_n(xn_n) − xn_observed )
// Converges in ~5 iterations for typical lens distortion.
// ─────────────────────────────────────────────────────────────────────────────

void undistort_point(const Intrinsics& K, double u_px_in, double v_px_in,
                    double* u_px_out, double* v_px_out) {
  if (!u_px_out || !v_px_out)
    return;
  if (K.is_equirectangular()) {
    *u_px_out = std::numeric_limits<double>::quiet_NaN();
    *v_px_out = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  if (K.is_fisheye()) {
    Eigen::Vector3d bearing;
    if (!pixel_to_bearing(K, Eigen::Vector2d(u_px_in, v_px_in), &bearing) ||
        bearing.z() <= kProjectionEpsilon) {
      *u_px_out = std::numeric_limits<double>::quiet_NaN();
      *v_px_out = std::numeric_limits<double>::quiet_NaN();
      return;
    }
    *u_px_out = K.fx * bearing.x() / bearing.z() + K.cx;
    *v_px_out = K.fy * bearing.y() / bearing.z() + K.cy;
    return;
  }
  if (!K.has_distortion()) {
    *u_px_out = u_px_in;
    *v_px_out = v_px_in;
    return;
  }

  // Observed normalised coords (distorted).
  const double xn_obs = (u_px_in - K.cx) / K.fx;
  const double yn_obs = (v_px_in - K.cy) / K.fy;

  // Iterate in normalised space: xn_{n+1} = xn_n - (distort(xn_n) - xn_obs)
  constexpr double kTol = 1e-6;   // normalised units (~1e-6 ≈ 0.004 px for f≈4000)
  constexpr int    kMaxIt = 20;
  double xn = xn_obs, yn = yn_obs;
  for (int i = 0; i < kMaxIt; ++i) {
    double xd, yd;
    distort_normalised(xn, yn, K.k1, K.k2, K.k3, K.p1, K.p2, &xd, &yd);
    const double dxn = xd - xn_obs;
    const double dyn = yd - yn_obs;
    xn -= dxn;
    yn -= dyn;
    if (std::abs(dxn) < kTol && std::abs(dyn) < kTol)
      break;
  }
  *u_px_out = K.fx * xn + K.cx;
  *v_px_out = K.fy * yn + K.cy;
}

// ─────────────────────────────────────────────────────────────────────────────
// undistort_points  (batch)
// ─────────────────────────────────────────────────────────────────────────────

void undistort_points(const Intrinsics& K,
                     const float* u_in, const float* v_in,
                     float* u_out, float* v_out, int n) {
  if (n <= 0 || !u_in || !v_in || !u_out || !v_out)
    return;

  if (!K.has_distortion() && !K.is_fisheye()) {
    if (u_out != u_in)
      std::memcpy(u_out, u_in, static_cast<size_t>(n) * sizeof(float));
    if (v_out != v_in)
      std::memcpy(v_out, v_in, static_cast<size_t>(n) * sizeof(float));
    return;
  }

  if (K.is_fisheye()) {
    for (int i = 0; i < n; ++i) {
      double u = 0.0, v = 0.0;
      undistort_point(K, static_cast<double>(u_in[i]),
                      static_cast<double>(v_in[i]), &u, &v);
      u_out[i] = static_cast<float>(u);
      v_out[i] = static_cast<float>(v);
    }
    return;
  }

  const double fx = K.fx, fy = K.fy, cx = K.cx, cy = K.cy;

  constexpr double kTol = 1e-6;   // normalised units
  constexpr int max_iter = 20;

  for (int i = 0; i < n; ++i) {
    const double xn_obs = (static_cast<double>(u_in[i]) - cx) / fx;
    const double yn_obs = (static_cast<double>(v_in[i]) - cy) / fy;

    double xn = xn_obs, yn = yn_obs;
    for (int it = 0; it < max_iter; ++it) {
      double xd, yd;
      distort_normalised(xn, yn, K.k1, K.k2, K.k3, K.p1, K.p2, &xd, &yd);
      const double dxn = xd - xn_obs;
      const double dyn = yd - yn_obs;
      xn -= dxn;
      yn -= dyn;
      if (std::abs(dxn) < kTol && std::abs(dyn) < kTol)
        break;
    }

    u_out[i] = static_cast<float>(fx * xn + cx);
    v_out[i] = static_cast<float>(fy * yn + cy);
  }
}

}  // namespace camera
}  // namespace insight
