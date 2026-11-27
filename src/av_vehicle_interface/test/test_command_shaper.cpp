#include <gtest/gtest.h>

#include "av_vehicle_interface/command_shaper.hpp"

using av_core::VehicleParams;
using av_vehicle_interface::CommandShaper;

namespace
{
void run(CommandShaper & s, double duration, double dt = 0.01)
{
  const int n = static_cast<int>(duration / dt + 0.5);
  for (int i = 0; i < n; ++i) {
    s.update(dt);
  }
}
}  // namespace

TEST(CommandShaper, SteerRampsAtMaxRateThenClamps)
{
  VehicleParams p;  // max_steer_rate 0.6, max_steer 0.55
  CommandShaper s(p);
  s.setTarget(1.0, 0.0);
  EXPECT_DOUBLE_EQ(s.targetSteer(), p.max_steer);
  run(s, 0.5);
  EXPECT_NEAR(s.steer(), 0.3, 1e-9);
  run(s, 1.0);
  EXPECT_NEAR(s.steer(), p.max_steer, 1e-12);
}

TEST(CommandShaper, RequestedSlowerSteerRateRespected)
{
  CommandShaper s(VehicleParams{});
  s.setTarget(0.5, 0.0, 0.2, 0.0);
  run(s, 1.0);
  EXPECT_NEAR(s.steer(), 0.2, 1e-9);
}

TEST(CommandShaper, RequestedFasterSteerRateCapped)
{
  VehicleParams p;
  CommandShaper s(p);
  s.setTarget(0.5, 0.0, 5.0, 0.0);
  run(s, 0.5);
  EXPECT_NEAR(s.steer(), 0.5 * p.max_steer_rate, 1e-9);
}

TEST(CommandShaper, SpeedRampsUpAndBrakes)
{
  VehicleParams p;  // max_accel 2.5, max_decel 6.0
  CommandShaper s(p);
  s.setTarget(0.0, 10.0);
  run(s, 2.0);
  EXPECT_NEAR(s.speed(), 2.0 * p.max_accel, 1e-9);
  run(s, 10.0);
  EXPECT_NEAR(s.speed(), 10.0, 1e-12);
  s.setTarget(0.0, 0.0);
  run(s, 1.0);
  EXPECT_NEAR(s.speed(), 10.0 - p.max_decel, 1e-9);
  run(s, 5.0);
  EXPECT_NEAR(s.speed(), 0.0, 1e-12);
}

TEST(CommandShaper, SpeedTargetClampedToLimits)
{
  VehicleParams p;
  CommandShaper s(p);
  s.setTarget(0.0, 100.0);
  EXPECT_DOUBLE_EQ(s.targetSpeed(), p.max_speed);
  s.setTarget(0.0, -100.0);
  EXPECT_DOUBLE_EQ(s.targetSpeed(), -p.max_reverse_speed);
}

TEST(CommandShaper, NonPositiveDtIgnored)
{
  CommandShaper s(VehicleParams{});
  s.setTarget(0.3, 5.0);
  s.update(0.0);
  s.update(-0.1);
  EXPECT_DOUBLE_EQ(s.steer(), 0.0);
  EXPECT_DOUBLE_EQ(s.speed(), 0.0);
}
