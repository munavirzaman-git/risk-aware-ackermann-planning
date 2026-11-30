#include <gtest/gtest.h>

#include "av_local_planning/closed_loop.hpp"

using namespace av_local_planning;

namespace
{
av_core::VehicleParams vehicle()
{
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  return vp;
}
}  // namespace

// Noise-free closed loop: every scenario completes safely with the expected manoeuvre, and the
// EXECUTED motion (stitched from successive plans) respects the vehicle limits.
TEST(ClosedLoop, CompletesWithExpectedBehaviourAndLimits)
{
  const auto vp = vehicle();
  const FrenetPlannerConfig pcfg;
  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= 4; ++seed) {
      const auto sc = makeRoadScenario(name, seed, vp, 300.0);
      const auto r = runClosedLoop(sc, vp, pcfg, ClosedLoopConfig{});
      ASSERT_TRUE(r.completed) << name << " seed " << seed << ": " << r.message;
      EXPECT_EQ(r.collisions, 0) << name << " seed " << seed;
      EXPECT_LE(r.max_lat_accel, pcfg.max_lat_accel + 1e-6) << name << " seed " << seed;
      EXPECT_LE(r.max_steer_rate, vp.max_steer_rate * pcfg.steer_rate_tolerance + 1e-6)
        << name << " seed " << seed;
      if (sc.expected == Expected::LaneChange) {
        EXPECT_EQ(r.lane_changes, 2) << "overtake and return, seed " << seed;
      } else {
        EXPECT_EQ(r.lane_changes, 0) << name << " seed " << seed;
      }
      if (sc.expected == Expected::Stop) {
        EXPECT_LT(r.final_speed, 0.05) << "seed " << seed;
        EXPECT_LT(r.final_s + vp.length - vp.rear_overhang, sc.obstacle_s) << "seed " << seed;
      }
    }
  }
}

// Plan-start replanning makes the decisions insensitive to localisation noise.
TEST(ClosedLoop, PlanStartIsRobustToLocalisationNoise)
{
  const auto vp = vehicle();
  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= 4; ++seed) {
      const auto sc = makeRoadScenario(name, seed, vp, 300.0);
      ClosedLoopConfig cl;
      cl.noise_lateral = 0.05;
      cl.noise_heading = 0.005;
      cl.seed = static_cast<unsigned>(seed);
      const auto r = runClosedLoop(sc, vp, FrenetPlannerConfig{}, cl);
      EXPECT_TRUE(r.completed) << name << " seed " << seed << ": " << r.message;
      EXPECT_EQ(r.collisions, 0) << name << " seed " << seed;
    }
  }
}
