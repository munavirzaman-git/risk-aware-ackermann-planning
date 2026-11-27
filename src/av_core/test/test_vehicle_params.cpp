#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "av_core/vehicle_params.hpp"

using av_core::VehicleParams;

TEST(VehicleParams, DefaultsAreValid)
{
  VehicleParams p;
  EXPECT_NO_THROW(p.validate());
}

TEST(VehicleParams, FrontAxleOutsideBodyRejected)
{
  VehicleParams p;
  p.rear_overhang = 2.0;  // 2.0 + 2.7 > 4.5
  EXPECT_THROW(p.validate(), std::invalid_argument);
}

TEST(VehicleParams, NonPositiveLimitRejected)
{
  VehicleParams p;
  p.max_steer_rate = 0.0;
  EXPECT_THROW(p.validate(), std::invalid_argument);
}

TEST(VehicleParams, SteerAtNinetyDegreesRejected)
{
  VehicleParams p;
  p.max_steer = M_PI_2;
  EXPECT_THROW(p.validate(), std::invalid_argument);
}

TEST(VehicleParams, TurningRadiusConsistent)
{
  VehicleParams p;
  EXPECT_NEAR(p.minTurningRadius() * p.maxCurvature(), 1.0, 1e-12);
}
