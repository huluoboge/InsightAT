#include "equirectangular_camera.h"

#include <gtest/gtest.h>

namespace insight::camera {
namespace {

TEST(EquirectangularCamera, FullSphereRoundTrip) {
  constexpr int width = 4000;
  constexpr int height = 2000;
  const Eigen::Vector2d pixels[] = {
      {1999.5, 999.5}, {0.0, 999.5}, {3999.0, 999.5},
      {730.0, 100.0}, {3100.0, 1890.0}, {1000.0, 1800.0}};
  for (const auto& original : pixels) {
    Eigen::Vector3d bearing;
    ASSERT_TRUE(equirectangular_pixel_to_bearing(width, height, original,
                                                  &bearing));
    EXPECT_NEAR(bearing.norm(), 1.0, 1e-12);
    Eigen::Vector2d recovered;
    ASSERT_TRUE(equirectangular_bearing_to_pixel(width, height, bearing,
                                                  &recovered));
    EXPECT_NEAR(equirectangular_horizontal_delta(recovered.x(), original.x(),
                                                 width), 0.0, 1e-9);
    EXPECT_NEAR(recovered.y(), original.y(), 1e-9);
  }
}

TEST(EquirectangularCamera, RearHemisphereAndSeam) {
  Eigen::Vector3d rear;
  ASSERT_TRUE(equirectangular_pixel_to_bearing(
      4000, 2000, Eigen::Vector2d(0.0, 999.5), &rear));
  EXPECT_LT(rear.z(), -0.999);
  EXPECT_NEAR(equirectangular_horizontal_delta(3999.0, 1.0, 4000),
              -2.0, 1e-12);
  EXPECT_NEAR(equirectangular_horizontal_delta(1.0, 3999.0, 4000),
              2.0, 1e-12);
}

TEST(EquirectangularCamera, RejectsInvalidAndPoleProjection) {
  Eigen::Vector3d ray;
  EXPECT_FALSE(equirectangular_pixel_to_bearing(
      4000, 2000, Eigen::Vector2d(-1.0, 10.0), &ray));
  EXPECT_FALSE(equirectangular_pixel_to_bearing(
      4000, 2000, Eigen::Vector2d(10.0, 2000.0), &ray));
  Eigen::Vector2d pixel;
  EXPECT_FALSE(equirectangular_bearing_to_pixel(
      4000, 2000, Eigen::Vector3d::Zero(), &pixel));
  EXPECT_FALSE(equirectangular_bearing_to_pixel(
      4000, 2000, Eigen::Vector3d(0.0, 1.0, 0.0), &pixel));
}

TEST(EquirectangularCamera, ProjectionJacobianMatchesFiniteDifference) {
  constexpr int width = 4000;
  constexpr int height = 2000;
  const Eigen::Vector3d points[] = {{0.5, -0.2, 2.0},
                                    {1.5, 0.4, -2.0}};
  for (const auto& point : points) {
    Eigen::Vector2d pixel;
    Eigen::Matrix<double, 2, 3> analytic;
    ASSERT_TRUE(equirectangular_project_point_with_jacobian(
        width, height, point, &pixel, &analytic));
    for (int axis = 0; axis < 3; ++axis) {
      Eigen::Vector3d plus = point;
      Eigen::Vector3d minus = point;
      plus[axis] += 1e-6;
      minus[axis] -= 1e-6;
      Eigen::Vector2d pixel_plus, pixel_minus;
      ASSERT_TRUE(equirectangular_bearing_to_pixel(
          width, height, plus, &pixel_plus));
      ASSERT_TRUE(equirectangular_bearing_to_pixel(
          width, height, minus, &pixel_minus));
      const double dx = equirectangular_horizontal_delta(
          pixel_plus.x(), pixel_minus.x(), width) / (2e-6);
      const double dy = (pixel_plus.y() - pixel_minus.y()) / (2e-6);
      EXPECT_NEAR(analytic(0, axis), dx, 1e-6);
      EXPECT_NEAR(analytic(1, axis), dy, 1e-6);
    }
  }
}

}  // namespace
}  // namespace insight::camera
