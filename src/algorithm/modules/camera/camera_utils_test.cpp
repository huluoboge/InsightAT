#include "camera_utils.h"

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

namespace insight::camera {
namespace {

Intrinsics fisheye_fixture() {
  Intrinsics K;
  K.model = CameraModelType::kOpenCVFisheye;
  K.fx = 640.0;
  K.fy = 638.0;
  K.cx = 640.0;
  K.cy = 480.0;
  K.width = 1280;
  K.height = 960;
  K.k1 = -0.015;
  K.k2 = 0.0012;
  K.k3 = -0.00008;
  K.k4 = 0.000003;
  return K;
}

double finite_difference(double plus, double minus, double step) {
  return (plus - minus) / (2.0 * step);
}

}  // namespace

TEST(CameraProjection, FisheyeMatchesThetaDomainReference) {
  const Intrinsics K = fisheye_fixture();
  const Eigen::Vector3d point(0.8, -0.35, 1.4);
  Eigen::Vector2d pixel;
  ASSERT_TRUE(project_camera_point(K, point, &pixel));

  const double x = point.x() / point.z();
  const double y = point.y() / point.z();
  const double r = std::hypot(x, y);
  const double theta = std::atan(r);
  const double t2 = theta * theta;
  const double theta_d =
      theta * (1.0 + K.k1 * t2 + K.k2 * t2 * t2 + K.k3 * t2 * t2 * t2 +
               K.k4 * t2 * t2 * t2 * t2);
  const double scale = theta_d / r;
  const Eigen::Vector2d expected(K.fx * x * scale + K.cx,
                                 K.fy * y * scale + K.cy);
  EXPECT_NEAR(pixel.x(), expected.x(), 1e-12);
  EXPECT_NEAR(pixel.y(), expected.y(), 1e-12);
}

TEST(CameraProjection, FisheyeMatchesOpenCVReferenceImplementation) {
  const Intrinsics K = fisheye_fixture();
  const std::vector<cv::Vec3d> object_points = {
      cv::Vec3d(0.8, -0.35, 1.4), cv::Vec3d(-1.2, 0.4, 1.0),
      cv::Vec3d(0.02, 0.01, 1.0)};
  const cv::Mat camera_matrix =
      (cv::Mat_<double>(3, 3) << K.fx, 0.0, K.cx, 0.0, K.fy, K.cy,
       0.0, 0.0, 1.0);
  const cv::Mat distortion =
      (cv::Mat_<double>(4, 1) << K.k1, K.k2, K.k3, K.k4);
  std::vector<cv::Point2d> reference;
  cv::fisheye::projectPoints(object_points, reference, cv::Vec3d::all(0.0),
                              cv::Vec3d::all(0.0), camera_matrix, distortion);
  ASSERT_EQ(reference.size(), object_points.size());
  for (size_t i = 0; i < object_points.size(); ++i) {
    Eigen::Vector2d pixel;
    ASSERT_TRUE(project_camera_point(
        K, Eigen::Vector3d(object_points[i][0], object_points[i][1],
                           object_points[i][2]),
        &pixel));
    EXPECT_NEAR(pixel.x(), reference[i].x, 1e-9);
    EXPECT_NEAR(pixel.y(), reference[i].y, 1e-9);
  }
}

TEST(CameraProjection, FisheyeUndistortionMatchesOpenCVReference) {
  const Intrinsics K = fisheye_fixture();
  const std::vector<cv::Point2d> distorted = {
      {K.cx + 0.15 * K.fx, K.cy - 0.10 * K.fy},
      {K.cx - 0.70 * K.fx, K.cy + 0.45 * K.fy},
      {K.cx + 1.20 * K.fx, K.cy + 0.15 * K.fy}};
  const cv::Mat camera_matrix =
      (cv::Mat_<double>(3, 3) << K.fx, 0.0, K.cx, 0.0, K.fy, K.cy,
       0.0, 0.0, 1.0);
  const cv::Mat distortion =
      (cv::Mat_<double>(4, 1) << K.k1, K.k2, K.k3, K.k4);
  std::vector<cv::Point2d> reference;
  cv::fisheye::undistortPoints(distorted, reference, camera_matrix, distortion,
                               cv::noArray(), camera_matrix);
  ASSERT_EQ(reference.size(), distorted.size());
  for (size_t i = 0; i < distorted.size(); ++i) {
    double u = 0.0, v = 0.0;
    undistort_point(K, distorted[i].x, distorted[i].y, &u, &v);
    ASSERT_TRUE(std::isfinite(u) && std::isfinite(v));
    EXPECT_NEAR(u, reference[i].x, 1e-7);
    EXPECT_NEAR(v, reference[i].y, 1e-7);
  }
}

TEST(CameraProjection, FisheyeCenterLimitAndRoundTrip) {
  const Intrinsics K = fisheye_fixture();
  Eigen::Vector2d center;
  ASSERT_TRUE(project_camera_point(K, Eigen::Vector3d(0.0, 0.0, 2.0), &center));
  EXPECT_DOUBLE_EQ(center.x(), K.cx);
  EXPECT_DOUBLE_EQ(center.y(), K.cy);

  for (const Eigen::Vector3d& point :
       {Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(0.3, -0.2, 1.0),
        Eigen::Vector3d(1.4, 0.8, 1.0)}) {
    Eigen::Vector2d pixel;
    Eigen::Vector3d bearing;
    Eigen::Vector2d recovered;
    ASSERT_TRUE(project_camera_point(K, point, &pixel));
    ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing));
    ASSERT_TRUE(bearing_to_pixel(K, bearing, &recovered));
    EXPECT_NEAR(recovered.x(), pixel.x(), 1e-8);
    EXPECT_NEAR(recovered.y(), pixel.y(), 1e-8);
  }
}

TEST(CameraProjection, CalibratedPixelMapsToVirtualPinholePlane) {
  const Intrinsics K = fisheye_fixture();
  const Eigen::Vector3d point(0.75, -0.28, 1.6);
  Eigen::Vector2d pixel;
  Eigen::Vector2d virtual_xy;
  ASSERT_TRUE(project_camera_point(K, point, &pixel));
  ASSERT_TRUE(pixel_to_virtual_pinhole(K, pixel, &virtual_xy));
  EXPECT_NEAR(virtual_xy.x(), point.x() / point.z(), 1e-10);
  EXPECT_NEAR(virtual_xy.y(), point.y() / point.z(), 1e-10);

  Intrinsics brown = K;
  brown.model = CameraModelType::kBrownConrady;
  brown.k1 = 0.01;
  brown.k2 = -0.002;
  ASSERT_TRUE(project_camera_point(brown, point, &pixel));
  ASSERT_TRUE(pixel_to_virtual_pinhole(brown, pixel, &virtual_xy));
  EXPECT_NEAR(virtual_xy.x(), point.x() / point.z(), 1e-8);
  EXPECT_NEAR(virtual_xy.y(), point.y() / point.z(), 1e-8);
}

TEST(CameraProjection, FisheyeLargeFieldAndInvalidPixelDomain) {
  const Intrinsics K = fisheye_fixture();
  const double theta = 1.45;
  const Eigen::Vector3d point(std::tan(theta), 0.25 * std::tan(theta), 1.0);
  Eigen::Vector2d pixel;
  Eigen::Vector3d bearing;
  ASSERT_TRUE(project_camera_point(K, point, &pixel));
  ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing));
  EXPECT_NEAR(bearing.x() / bearing.z(), point.x() / point.z(), 1e-9);
  EXPECT_NEAR(bearing.y() / bearing.z(), point.y() / point.z(), 1e-9);
  EXPECT_TRUE(is_pixel_in_valid_domain(K, pixel));

  const auto theta_distorted = [&K](double t) {
    const double t2 = t * t;
    return t * (1.0 + K.k1 * t2 + K.k2 * t2 * t2 +
                K.k3 * t2 * t2 * t2 + K.k4 * t2 * t2 * t2 * t2);
  };
  const double theta_d_max = theta_distorted(1.5707963267948966 - 1e-10);
  const Eigen::Vector2d outside(
      K.cx + K.fx * (theta_d_max + 0.01), K.cy);
  EXPECT_FALSE(is_pixel_in_valid_domain(K, outside));
  double undistorted_u = 0.0;
  double undistorted_v = 0.0;
  undistort_point(K, outside.x(), outside.y(),
                  &undistorted_u, &undistorted_v);
  EXPECT_FALSE(std::isfinite(undistorted_u));
  EXPECT_FALSE(std::isfinite(undistorted_v));
}

TEST(CameraProjection, FisheyeCenterJacobiansAreFinite) {
  const Intrinsics K = fisheye_fixture();
  Eigen::Vector2d pixel;
  Eigen::Matrix<double, 2, 3> jac_point;
  Eigen::Matrix<double, 2, kCameraParameterCount> jac_intrinsics;
  ASSERT_TRUE(project_camera_point_with_jacobian(
      K, Eigen::Vector3d::UnitZ(), &pixel, &jac_point, &jac_intrinsics));
  EXPECT_TRUE(jac_point.allFinite());
  EXPECT_TRUE(jac_intrinsics.allFinite());
  EXPECT_NEAR(jac_point(0, 0), K.fx, 1e-12);
  EXPECT_NEAR(jac_point(1, 1), K.fy, 1e-12);
  EXPECT_DOUBLE_EQ(jac_intrinsics(0, kFx), 0.0);
  EXPECT_DOUBLE_EQ(jac_intrinsics(1, kFx), 0.0);
}

TEST(CameraProjection, FisheyeDomainRejectsNonMonotonicModel) {
  Intrinsics K = fisheye_fixture();
  EXPECT_TRUE(is_valid_fisheye_domain(K));
  K.k4 = -0.5;
  EXPECT_FALSE(is_valid_fisheye_domain(K));
  K.theta_max = 1.8;
  EXPECT_FALSE(is_valid_fisheye_domain(K));
}

TEST(CameraProjection, FisheyePointJacobianMatchesFiniteDifference) {
  const Intrinsics K = fisheye_fixture();
  const Eigen::Vector3d point(0.6, -0.4, 1.7);
  Eigen::Vector2d pixel;
  Eigen::Matrix<double, 2, 3> jac_point;
  Eigen::Matrix<double, 2, kCameraParameterCount> jac_intrinsics;
  ASSERT_TRUE(project_camera_point_with_jacobian(
      K, point, &pixel, &jac_point, &jac_intrinsics));

  constexpr double h = 1e-7;
  for (int j = 0; j < 3; ++j) {
    Eigen::Vector3d plus_point = point;
    Eigen::Vector3d minus_point = point;
    plus_point[j] += h;
    minus_point[j] -= h;
    Eigen::Vector2d plus_pixel;
    Eigen::Vector2d minus_pixel;
    ASSERT_TRUE(project_camera_point(K, plus_point, &plus_pixel));
    ASSERT_TRUE(project_camera_point(K, minus_point, &minus_pixel));
    EXPECT_NEAR(jac_point(0, j),
                finite_difference(plus_pixel.x(), minus_pixel.x(), h), 1e-5);
    EXPECT_NEAR(jac_point(1, j),
                finite_difference(plus_pixel.y(), minus_pixel.y(), h), 1e-5);
  }

  const auto block = K.ba_parameters();
  for (int j : {kFx, kSigma, kCx, kCy, kK1, kK2, kK3, kK4}) {
    auto plus_block = block;
    auto minus_block = block;
    plus_block[j] += h;
    minus_block[j] -= h;
    Intrinsics plus_K = K;
    Intrinsics minus_K = K;
    plus_K.set_from_ba_parameters(plus_block);
    minus_K.set_from_ba_parameters(minus_block);
    Eigen::Vector2d plus_pixel;
    Eigen::Vector2d minus_pixel;
    ASSERT_TRUE(project_camera_point(plus_K, point, &plus_pixel));
    ASSERT_TRUE(project_camera_point(minus_K, point, &minus_pixel));
    EXPECT_NEAR(jac_intrinsics(0, j),
                finite_difference(plus_pixel.x(), minus_pixel.x(), h), 1e-5);
    EXPECT_NEAR(jac_intrinsics(1, j),
                finite_difference(plus_pixel.y(), minus_pixel.y(), h), 1e-5);
  }
}

TEST(CameraProjection, FisheyeBeyondHemisphereIsInvertible) {
  Intrinsics K = fisheye_fixture();
  const double theta = 1.7;
  const double phi = 0.35;
  const Eigen::Vector3d point(std::sin(theta) * std::cos(phi),
                              std::sin(theta) * std::sin(phi), std::cos(theta));
  Eigen::Vector2d pixel;
  EXPECT_FALSE(project_camera_point(K, point, &pixel));

  K.theta_max = 1.8;
  EXPECT_TRUE(is_valid_fisheye_domain(K));
  Eigen::Vector3d bearing;
  Eigen::Vector2d recovered;
  ASSERT_TRUE(project_camera_point(K, point, &pixel));
  ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing));
  EXPECT_LT(bearing.z(), 0.0);
  EXPECT_NEAR(bearing.normalized().dot(point.normalized()), 1.0, 1e-10);
  ASSERT_TRUE(bearing_to_pixel(K, bearing, &recovered));
  EXPECT_NEAR(recovered.x(), pixel.x(), 1e-8);
  EXPECT_NEAR(recovered.y(), pixel.y(), 1e-8);
  EXPECT_TRUE(is_pixel_in_valid_domain(K, pixel));

  Eigen::Vector2d virtual_xy;
  EXPECT_FALSE(pixel_to_virtual_pinhole(K, pixel, &virtual_xy));

  const auto theta_distorted = [&K](double t) {
    const double t2 = t * t;
    return t * (1.0 + K.k1 * t2 + K.k2 * t2 * t2 +
                K.k3 * t2 * t2 * t2 + K.k4 * t2 * t2 * t2 * t2);
  };
  const Eigen::Vector2d outside(
      K.cx + K.fx * (theta_distorted(K.theta_max) + 0.01), K.cy);
  EXPECT_FALSE(pixel_to_bearing(K, outside, &bearing));
  EXPECT_FALSE(is_pixel_in_valid_domain(K, outside));
}

TEST(CameraProjection, FisheyeBeyondHemisphereJacobianMatchesFiniteDifference) {
  Intrinsics K = fisheye_fixture();
  K.theta_max = 1.8;
  const double theta = 1.7;
  const Eigen::Vector3d point(std::sin(theta), 0.15 * std::sin(theta),
                              std::cos(theta));
  Eigen::Vector2d pixel;
  Eigen::Matrix<double, 2, 3> jac_point;
  Eigen::Matrix<double, 2, kCameraParameterCount> jac_intrinsics;
  ASSERT_TRUE(project_camera_point_with_jacobian(
      K, point, &pixel, &jac_point, &jac_intrinsics));
  EXPECT_TRUE(jac_point.allFinite());
  EXPECT_TRUE(jac_intrinsics.allFinite());

  constexpr double h = 1e-7;
  for (int j = 0; j < 3; ++j) {
    Eigen::Vector3d plus_point = point;
    Eigen::Vector3d minus_point = point;
    plus_point[j] += h;
    minus_point[j] -= h;
    Eigen::Vector2d plus_pixel;
    Eigen::Vector2d minus_pixel;
    ASSERT_TRUE(project_camera_point(K, plus_point, &plus_pixel));
    ASSERT_TRUE(project_camera_point(K, minus_point, &minus_pixel));
    EXPECT_NEAR(jac_point(0, j),
                finite_difference(plus_pixel.x(), minus_pixel.x(), h), 1e-5);
    EXPECT_NEAR(jac_point(1, j),
                finite_difference(plus_pixel.y(), minus_pixel.y(), h), 1e-5);
  }
}

TEST(CameraProjection, BrownZeroDistortionRoundTrip) {
  Intrinsics K;
  K.fx = K.fy = 500.0;
  K.cx = K.cy = 250.0;
  const Eigen::Vector3d point(0.2, -0.1, 1.5);
  Eigen::Vector2d pixel;
  Eigen::Vector3d bearing;
  Eigen::Vector2d recovered;
  ASSERT_TRUE(project_camera_point(K, point, &pixel));
  EXPECT_NEAR(pixel.x(), K.fx * point.x() / point.z() + K.cx, 1e-12);
  EXPECT_NEAR(pixel.y(), K.fy * point.y() / point.z() + K.cy, 1e-12);
  ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing));
  ASSERT_TRUE(bearing_to_pixel(K, bearing, &recovered));
  EXPECT_NEAR(recovered.x(), pixel.x(), 1e-8);
  EXPECT_NEAR(recovered.y(), pixel.y(), 1e-8);
  EXPECT_FALSE(project_camera_point(K, Eigen::Vector3d(0.1, 0.0, -1.0), &pixel));
}

TEST(CameraProjection, BrownRemainsTheDefaultModel) {
  Intrinsics K;
  K.fx = K.fy = 500.0;
  K.cx = K.cy = 250.0;
  K.k1 = 0.01;
  K.k2 = -0.002;
  Eigen::Vector2d normalized(0.2, -0.1);
  Eigen::Vector2d distorted;
  ASSERT_TRUE(project_normalized_point(K, normalized, &distorted));
  EXPECT_NEAR(distorted.x(), 0.200099, 1e-9);
  EXPECT_NEAR(distorted.y(), -0.1000495, 1e-9);
}

TEST(CameraProjection, EquirectangularUsesFullSphere) {
  Intrinsics K;
  K.model = CameraModelType::kEquirectangular;
  K.width = 4000;
  K.height = 2000;
  ASSERT_TRUE(K.is_valid());
  const Eigen::Vector3d rear(0.1, -0.2, -2.0);
  Eigen::Vector2d pixel;
  ASSERT_TRUE(project_camera_point(K, rear, &pixel));
  Eigen::Vector3d bearing;
  ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing));
  EXPECT_NEAR(bearing.dot(rear.normalized()), 1.0, 1e-12);
  EXPECT_FALSE(pixel_to_virtual_pinhole(K, pixel, &pixel));
  Eigen::Matrix<double, 2, 3> jac_point;
  Eigen::Matrix<double, 2, kCameraParameterCount> jac_intrinsics;
  ASSERT_TRUE(project_camera_point_with_jacobian(
      K, rear, &pixel, &jac_point, &jac_intrinsics));
  EXPECT_GT(jac_point.norm(), 0.0);
  EXPECT_DOUBLE_EQ(jac_intrinsics.norm(), 0.0);
}

TEST(CameraProjection, EurocBrownDistortionRoundTrip) {
  Intrinsics K;
  K.model = CameraModelType::kBrownConrady;
  K.width = 752;
  K.height = 480;
  K.fx = 458.654;
  K.fy = 457.296;
  K.cx = 367.215;
  K.cy = 248.375;
  K.k1 = -0.28340811;
  K.k2 = 0.07395907;
  // Internal tangential order is reversed relative to OpenCV.
  K.p1 = 1.76187114e-05;
  K.p2 = 0.00019359;
  int checked = 0;
  for (int iy = 0; iy <= 20; ++iy) {
    for (int ix = 0; ix <= 30; ++ix) {
      const Eigen::Vector2d pixel(K.width * ix / 30.0, K.height * iy / 20.0);
      Eigen::Vector3d bearing;
      ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing)) << pixel.transpose();
      Eigen::Vector2d recovered;
      ASSERT_TRUE(bearing_to_pixel(K, bearing, &recovered));
      EXPECT_LT((recovered - pixel).norm(), 1e-6) << pixel.transpose();
      ++checked;
    }
  }
  EXPECT_EQ(checked, 651);

  for (double x : {-1.0, -0.7, 0.0, 0.7, 1.0}) {
    for (double y : {-0.6, 0.0, 0.6}) {
      const Eigen::Vector3d point(x, y, 1.0);
      Eigen::Vector2d pixel;
      Eigen::Vector3d bearing;
      ASSERT_TRUE(project_camera_point(K, point, &pixel));
      ASSERT_TRUE(pixel_to_bearing(K, pixel, &bearing));
      EXPECT_LT((bearing - point.normalized()).norm(), 1e-8);
    }
  }

  Eigen::Vector3d bearing;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(pixel_to_bearing(K, Eigen::Vector2d(nan, 0.0), &bearing));
  EXPECT_FALSE(pixel_to_bearing(K, Eigen::Vector2d(K.cx, K.cy), &bearing, 0));
  Intrinsics barrel = K;
  barrel.k1 = -0.5;
  barrel.k2 = 0.0;
  barrel.p1 = barrel.p2 = 0.0;
  // Pure radial mapping r - 0.5*r^3 has a maximum near r = 0.816.
  EXPECT_FALSE(pixel_to_bearing(K, Eigen::Vector2d(K.cx, inf), &bearing));
  EXPECT_FALSE(
      pixel_to_bearing(barrel, Eigen::Vector2d(barrel.cx + 0.8 * barrel.fx, barrel.cy), &bearing));
}

}  // namespace insight::camera
