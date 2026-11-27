#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "av_core/footprint.hpp"

using av_core::Circle;
using av_core::OrientedBox;
using av_core::VehicleParams;

namespace
{
OrientedBox box(double cx, double cy, double yaw, double hl, double hw)
{
  OrientedBox b;
  b.center = {cx, cy};
  b.yaw = yaw;
  b.half_length = hl;
  b.half_width = hw;
  return b;
}

// Dense sample of the box, boundary included.
bool covered(const OrientedBox & b, const std::vector<Circle> & circles)
{
  const int N = 60;
  for (int i = 0; i <= N; ++i) {
    for (int j = 0; j <= N; ++j) {
      const double u = -b.half_length + 2.0 * b.half_length * i / N;
      const double v = -b.half_width + 2.0 * b.half_width * j / N;
      const Eigen::Vector2d p = b.center + u * b.axisX() + v * b.axisY();
      bool in_any = false;
      for (const auto & c : circles) {
        in_any = in_any || c.contains(p, 1e-12);
      }
      if (!in_any) {
        return false;
      }
    }
  }
  return true;
}
}  // namespace

TEST(Footprint, VehicleBoxPlacedFromRearAxle)
{
  VehicleParams p;
  const auto b = av_core::vehicleBox(p, 0.0, 0.0, 0.0);
  EXPECT_NEAR(b.center.x(), 0.5 * p.length - p.rear_overhang, 1e-12);
  const auto c = b.corners();
  EXPECT_NEAR(c[0].x(), -p.rear_overhang, 1e-12);                // rear bumper
  EXPECT_NEAR(c[1].x(), p.length - p.rear_overhang, 1e-12);      // front bumper
  EXPECT_NEAR(c[2].y(), 0.5 * p.width, 1e-12);
}

TEST(Footprint, CircleDecompositionCoversBox)
{
  VehicleParams p;
  for (double yaw : {0.0, 0.7, -2.4}) {
    const auto b = av_core::vehicleBox(p, 3.0, -1.0, yaw);
    for (int n = 1; n <= 6; ++n) {
      const auto circles = av_core::circleDecomposition(b, n);
      ASSERT_EQ(static_cast<int>(circles.size()), n);
      EXPECT_NEAR(circles[0].radius, std::hypot(b.half_length / n, b.half_width), 1e-12);
      EXPECT_TRUE(covered(b, circles)) << "n=" << n << " yaw=" << yaw;
    }
  }
}

TEST(Footprint, CircleConservatismShrinksWithN)
{
  const auto b = box(0, 0, 0, 2.25, 0.9);
  double prev = 1e9;
  for (int n = 1; n <= 8; ++n) {
    const double excess = av_core::circleDecomposition(b, n)[0].radius - b.half_width;
    EXPECT_LT(excess, prev);
    EXPECT_GT(excess, 0.0);
    prev = excess;
  }
}

TEST(Footprint, CircleDecompositionRejectsBadInput)
{
  EXPECT_THROW(av_core::circleDecomposition(box(0, 0, 0, 1, 1), 0), std::invalid_argument);
  EXPECT_THROW(av_core::circleDecomposition(box(0, 0, 0, 0, 1), 2), std::invalid_argument);
}

TEST(SAT, SeparatedAxisAligned)
{
  const auto a = box(0, 0, 0, 1, 1), b = box(3, 0, 0, 1, 1);
  EXPECT_FALSE(av_core::intersects(a, b));
  EXPECT_NEAR(av_core::satSeparation(a, b), 1.0, 1e-12);
}

TEST(SAT, TouchingCountsAsIntersecting)
{
  const auto a = box(0, 0, 0, 1, 1), b = box(2, 0, 0, 1, 1);
  EXPECT_TRUE(av_core::intersects(a, b));
  EXPECT_NEAR(av_core::satSeparation(a, b), 0.0, 1e-12);
}

TEST(SAT, OverlapGivesPenetration)
{
  const auto a = box(0, 0, 0, 1, 1), b = box(1.7, 0.2, 0, 1, 1);
  EXPECT_TRUE(av_core::intersects(a, b));
  EXPECT_NEAR(av_core::satSeparation(a, b), -0.3, 1e-12);
}

TEST(SAT, RotatedOverlapAndSeparation)
{
  const auto a = box(0, 0, 0, 1, 1);
  // 45-deg square: vertex reaches x = c - sqrt(2).
  EXPECT_FALSE(av_core::intersects(a, box(2.5, 0, M_PI / 4, 1, 1)));  // vertex at 1.086
  EXPECT_TRUE(av_core::intersects(a, box(2.3, 0, M_PI / 4, 1, 1)));   // vertex at 0.886
}

// The case a naive AABB test gets wrong: bounding boxes overlap, shapes do not.
TEST(SAT, AABBOverlapButDisjoint)
{
  const auto a = box(0, 0, 0, 1, 1);
  const auto b = box(2.2, 2.2, M_PI / 4, 1, 1);
  EXPECT_FALSE(av_core::intersects(a, b));
  // Exact distance here is 1.2*sqrt(2) - 1, and SAT recovers it along the diagonal axis.
  EXPECT_NEAR(av_core::satSeparation(a, b), 1.2 * std::sqrt(2.0) - 1.0, 1e-9);
}

TEST(SAT, Symmetric)
{
  const auto a = box(0.3, -0.2, 0.4, 2.0, 0.8), b = box(3.1, 1.5, -1.1, 1.5, 0.9);
  EXPECT_NEAR(av_core::satSeparation(a, b), av_core::satSeparation(b, a), 1e-12);
}
