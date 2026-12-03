#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "av_core/ackermann_geometry.hpp"

namespace
{
constexpr double L = 2.7;
constexpr double W = 1.6;
constexpr double R_WHEEL = 0.33;
}  // namespace

TEST(Ackermann, StraightAhead)
{
  const auto a = av_core::ackermannSteerAngles(0.0, L, W);
  EXPECT_DOUBLE_EQ(a.left, 0.0);
  EXPECT_DOUBLE_EQ(a.right, 0.0);
  const auto w = av_core::rearWheelSpeeds(5.0, 0.0, L, W, R_WHEEL);
  EXPECT_NEAR(w.left, 5.0 / R_WHEEL, 1e-12);
  EXPECT_NEAR(w.right, 5.0 / R_WHEEL, 1e-12);
}

TEST(Ackermann, InnerWheelSteersMore)
{
  const double d = 0.3;
  const auto a = av_core::ackermannSteerAngles(d, L, W);  // left turn: left is inner
  EXPECT_GT(a.left, d);
  EXPECT_LT(a.right, d);
  EXPECT_GT(a.right, 0.0);
}

// Both front-wheel axes must intersect the rear-axle line at the same ICR (0, R).
TEST(Ackermann, CommonInstantaneousCentre)
{
  for (double d : {0.05, 0.2, 0.45, -0.3}) {
    const auto a = av_core::ackermannSteerAngles(d, L, W);
    const double R = L / std::tan(d);
    EXPECT_NEAR(std::tan(a.left), L / (R - 0.5 * W), 1e-12) << "d=" << d;
    EXPECT_NEAR(std::tan(a.right), L / (R + 0.5 * W), 1e-12) << "d=" << d;
  }
}

TEST(Ackermann, MirrorSymmetry)
{
  const auto p = av_core::ackermannSteerAngles(0.35, L, W);
  const auto n = av_core::ackermannSteerAngles(-0.35, L, W);
  EXPECT_NEAR(n.left, -p.right, 1e-12);
  EXPECT_NEAR(n.right, -p.left, 1e-12);
}

TEST(Ackermann, OpenDifferentialSpeeds)
{
  const double d = 0.3, v = 4.0;
  const auto w = av_core::rearWheelSpeeds(v, d, L, W, R_WHEEL);
  const double R = L / std::tan(d);
  EXPECT_NEAR(w.left / w.right, (R - 0.5 * W) / (R + 0.5 * W), 1e-12);
  EXPECT_NEAR(0.5 * (w.left + w.right), v / R_WHEEL, 1e-12);

  const auto rev = av_core::rearWheelSpeeds(-v, d, L, W, R_WHEEL);
  EXPECT_NEAR(rev.left, -w.left, 1e-12);
  EXPECT_NEAR(rev.right, -w.right, 1e-12);
}

// Front wheels: distance to the ICR / rear-axle radius; straight = v / r; each front wheel is faster
// than the rear wheel on its side; the pair's mean is close to the front-axle-centre speed v / cos(d).
TEST(Ackermann, FrontWheelSpeedsFollowTheIcr)
{
  const double v = 4.0;
  const auto s0 = av_core::frontWheelSpeeds(v, 0.0, L, W, R_WHEEL);
  EXPECT_NEAR(s0.left, v / R_WHEEL, 1e-12);
  EXPECT_NEAR(s0.right, v / R_WHEEL, 1e-12);
  for (double d : {0.05, 0.3, -0.3}) {
    const auto f = av_core::frontWheelSpeeds(v, d, L, W, R_WHEEL);
    const auto r = av_core::rearWheelSpeeds(v, d, L, W, R_WHEEL);
    const double R = L / std::tan(d);
    EXPECT_NEAR(f.left, v * std::hypot(L, R - 0.5 * W) / std::abs(R) / R_WHEEL, 1e-9) << "d=" << d;
    EXPECT_NEAR(f.right, v * std::hypot(L, R + 0.5 * W) / std::abs(R) / R_WHEEL, 1e-9) << "d=" << d;
    EXPECT_GT(f.left, r.left);
    EXPECT_GT(f.right, r.right);
    EXPECT_NEAR(0.5 * (f.left + f.right), v / std::cos(d) / R_WHEEL, 0.01 * v / R_WHEEL) << "d=" << d;
  }
}

TEST(Ackermann, RejectsInvalid)
{
  EXPECT_THROW(av_core::ackermannSteerAngles(0.1, 0.0, W), std::invalid_argument);
  EXPECT_THROW(av_core::ackermannSteerAngles(M_PI_2, L, W), std::invalid_argument);
  // L = 1, W = 2: inner wheel passes 90 deg once tan(d) >= 1.
  EXPECT_THROW(av_core::ackermannSteerAngles(1.0, 1.0, 2.0), std::invalid_argument);
  EXPECT_THROW(av_core::rearWheelSpeeds(1.0, 0.1, L, W, 0.0), std::invalid_argument);
}
