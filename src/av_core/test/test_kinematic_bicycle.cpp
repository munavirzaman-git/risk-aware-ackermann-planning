#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "av_core/kinematic_bicycle.hpp"

using av_core::KinematicBicycle;
using av_core::KinematicInput;
using av_core::KinematicState;
using av_core::VehicleParams;

namespace
{
VehicleParams params()
{
  VehicleParams p;
  p.validate();
  return p;
}
}  // namespace

TEST(KinematicBicycle, StraightLine)
{
  KinematicBicycle m(params());
  KinematicState s{0.0, 0.0, 0.3, 5.0, 0.0};
  s = m.propagate(s, {}, 2.0, 0.01);
  EXPECT_NEAR(s.x, 10.0 * std::cos(0.3), 1e-9);
  EXPECT_NEAR(s.y, 10.0 * std::sin(0.3), 1e-9);
  EXPECT_NEAR(s.yaw, 0.3, 1e-12);
}

// Constant v and steer: rear axle traces a circle of radius R = L / tan(steer).
TEST(KinematicBicycle, ConstantSteerTracesAnalyticArc)
{
  const auto p = params();
  KinematicBicycle m(p);
  const double steer = 0.3, v = 4.0;
  const double R = p.wheelbase / std::tan(steer);
  const double yaw_rate = v / R;

  KinematicState s{0.0, 0.0, 0.0, v, steer};
  const double t = (M_PI / 2.0) / yaw_rate;  // quarter circle
  s = m.propagate(s, {}, t, 0.01);

  EXPECT_NEAR(s.x, R, 1e-6);
  EXPECT_NEAR(s.y, R, 1e-6);
  EXPECT_NEAR(s.yaw, M_PI / 2.0, 1e-9);
}

TEST(KinematicBicycle, FullCircleReturnsToStart)
{
  const auto p = params();
  KinematicBicycle m(p);
  const double steer = -0.4, v = 3.0;
  const double R = p.wheelbase / std::tan(std::abs(steer));
  KinematicState s{1.0, -2.0, 0.7, v, steer};
  s = m.propagate(s, {}, 2.0 * M_PI * R / v, 0.01);
  EXPECT_NEAR(s.x, 1.0, 1e-6);
  EXPECT_NEAR(s.y, -2.0, 1e-6);
  EXPECT_NEAR(av_core::normalizeAngle(s.yaw - 0.7), 0.0, 1e-9);
}

TEST(KinematicBicycle, SteerRateSaturatesThenSteerSaturates)
{
  const auto p = params();  // max_steer_rate 0.6, max_steer 0.55
  KinematicBicycle m(p);
  KinematicState s{};
  const KinematicInput u{0.0, 10.0};

  s = m.propagate(s, u, 0.5, 0.01);
  EXPECT_NEAR(s.steer, 0.5 * p.max_steer_rate, 1e-9);

  s = m.propagate(s, u, 1.5, 0.01);
  EXPECT_DOUBLE_EQ(s.steer, p.max_steer);

  // Commanding back off the limit must work immediately.
  s = m.propagate(s, KinematicInput{0.0, -10.0}, 0.1, 0.01);
  EXPECT_NEAR(s.steer, p.max_steer - 0.1 * p.max_steer_rate, 1e-9);
}

TEST(KinematicBicycle, AccelAndSpeedSaturate)
{
  const auto p = params();
  KinematicBicycle m(p);
  KinematicState s{};
  s = m.propagate(s, KinematicInput{100.0, 0.0}, 1.0, 0.01);
  EXPECT_NEAR(s.v, p.max_accel, 1e-9);

  s = m.propagate(s, KinematicInput{100.0, 0.0}, 20.0, 0.01);
  EXPECT_DOUBLE_EQ(s.v, p.max_speed);

  s = m.propagate(s, KinematicInput{-100.0, 0.0}, 1.0, 0.01);
  EXPECT_NEAR(s.v, p.max_speed - p.max_decel, 1e-9);
}

TEST(KinematicBicycle, YawStaysWrapped)
{
  KinematicBicycle m(params());
  KinematicState s{0.0, 0.0, 3.1, 5.0, 0.5};
  for (int i = 0; i < 500; ++i) {
    s = m.step(s, {}, 0.02);
    ASSERT_GT(s.yaw, -M_PI);
    ASSERT_LE(s.yaw, M_PI);
  }
}

TEST(KinematicBicycle, RejectsBadTimestep)
{
  KinematicBicycle m(params());
  EXPECT_THROW(m.step({}, {}, 0.0), std::invalid_argument);
  EXPECT_THROW(m.step({}, {}, -0.1), std::invalid_argument);
}

TEST(NormalizeAngle, Range)
{
  EXPECT_NEAR(av_core::normalizeAngle(3.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(av_core::normalizeAngle(-M_PI), M_PI, 1e-12);
  EXPECT_NEAR(av_core::normalizeAngle(0.1 - 4.0 * M_PI), 0.1, 1e-12);
}
