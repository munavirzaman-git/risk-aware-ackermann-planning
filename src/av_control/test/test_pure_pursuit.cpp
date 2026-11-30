#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "av_control/pure_pursuit.hpp"

using av_control::PathSample;
using av_control::PurePursuitConfig;

namespace
{
std::vector<PathSample> circle(double R, double v)
{
  std::vector<PathSample> p;
  for (int i = 0; i <= 200; ++i) {
    const double a = 0.01 * i;   // left turn, centre (0, R)
    p.push_back(PathSample{R * a / v, R * std::sin(a), R * (1.0 - std::cos(a)), v});
  }
  return p;
}
}  // namespace

// On a circle, standing exactly on the path, Pure Pursuit's arc IS the circle: delta = atan(L/R).
TEST(PurePursuit, ExactOnCircle)
{
  const double R = 25.0, L = 2.865;
  const auto path = circle(R, 5.0);
  const auto cmd = av_control::purePursuit(0.0, 0.0, 0.0, 5.0, 0.0, path, L, 0.55, PurePursuitConfig{});
  ASSERT_TRUE(cmd);
  EXPECT_NEAR(cmd->steer, std::atan(L / R), 1e-3);   // polyline chord error only
  EXPECT_NEAR(cmd->cross_track, 0.0, 1e-9);
  EXPECT_NEAR(cmd->speed, 5.0, 1e-9);
}

TEST(PurePursuit, StraightPathSteersBackAndSignsCrossTrack)
{
  std::vector<PathSample> path;
  for (int i = 0; i <= 100; ++i) {
    path.push_back(PathSample{0.1 * i, 1.0 * i, 0.0, 10.0});
  }
  const auto left = av_control::purePursuit(5.0, 0.5, 0.0, 10.0, 0.0, path, 2.865, 0.55, PurePursuitConfig{});
  ASSERT_TRUE(left);
  EXPECT_GT(left->cross_track, 0.0);   // vehicle is left of the path
  EXPECT_LT(left->steer, 0.0);         // steers right, back towards it
  const auto right = av_control::purePursuit(5.0, -0.5, 0.0, 10.0, 0.0, path, 2.865, 0.55, PurePursuitConfig{});
  EXPECT_LT(right->cross_track, 0.0);
  EXPECT_GT(right->steer, 0.0);
}

TEST(PurePursuit, SpeedFollowsTimeProfileAndSteerIsClamped)
{
  std::vector<PathSample> path;
  for (int i = 0; i <= 50; ++i) {
    path.push_back(PathSample{0.1 * i, 0.5 * i, 0.0, 10.0 - 0.2 * i});   // decelerating
  }
  PurePursuitConfig cfg;
  cfg.speed_preview = 0.0;
  const auto c = av_control::purePursuit(0.0, 0.0, 0.0, 10.0, 2.0, path, 2.865, 0.55, cfg);
  EXPECT_NEAR(c->speed, 10.0 - 0.2 * 20, 1e-9);
  // vehicle facing backwards relative to the path: steering saturates at the limit
  const auto sat = av_control::purePursuit(0.0, 0.0, 2.5, 1.0, 0.0, path, 2.865, 0.55, cfg);
  EXPECT_NEAR(std::abs(sat->steer), 0.55, 1e-12);
}
