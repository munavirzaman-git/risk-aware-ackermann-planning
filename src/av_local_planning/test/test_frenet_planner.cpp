#include <gtest/gtest.h>

#include <cmath>

#include "av_local_planning/frenet_planner.hpp"
#include "av_local_planning/road_scenarios.hpp"
#include "../src/trajectory_check.hpp"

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

FrenetPlanResult run(const RoadScenario & sc, const FrenetPlannerConfig & cfg = FrenetPlannerConfig{})
{
  const auto grid = buildRoadGrid(sc.road, sc.obstacles);
  const av_core::DistanceMap dm(grid);
  FrenetPlanner planner(vehicle(), sc.road, cfg);
  return planner.plan(sc.ego, dm, sc.obstacles, sc.target_speed, sc.preferred_lane);
}
}  // namespace

// The chosen trajectory starts exactly at the ego state (Frenet round trip of the start state).
TEST(FrenetPlanner, StartsAtEgoState)
{
  for (const auto & name : roadScenarioNames()) {
    const auto sc = makeRoadScenario(name, 3, vehicle());
    const auto r = run(sc);
    ASSERT_TRUE(r.success) << name;
    const auto & p = r.best.points.front();
    EXPECT_NEAR(p.x, sc.ego.x, 1e-6) << name;
    EXPECT_NEAR(p.y, sc.ego.y, 1e-6) << name;
    EXPECT_NEAR(p.v, sc.ego.v, 1e-6) << name;
    EXPECT_NEAR(p.yaw, sc.ego.theta, 1e-6) << name;
  }
}

TEST(FrenetPlanner, ExpectedBehaviourAndIndependentCheck)
{
  const auto vp = vehicle();
  const FrenetPlannerConfig cfg;
  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= 5; ++seed) {
      const auto sc = makeRoadScenario(name, seed, vp);
      const auto r = run(sc, cfg);
      ASSERT_TRUE(r.success) << name << " seed " << seed << ": " << r.message;
      const auto chk = checkTrajectory(r.best, sc, vp, cfg.max_lat_accel);
      EXPECT_EQ(chk.violation, "") << name << " seed " << seed;
      const auto & e = r.best.points.back();
      const int end_lane = sc.road.laneOf(e.d);
      if (sc.expected == Expected::KeepLane) {
        EXPECT_EQ(end_lane, sc.ego_lane) << name << " seed " << seed;
      } else if (sc.expected == Expected::LaneChange) {
        EXPECT_NE(end_lane, sc.ego_lane) << name << " seed " << seed;
        EXPECT_NEAR(e.d, sc.road.laneCenter(end_lane), 0.5 + 1e-9);
      } else {
        // never passes the blockage, and can still brake to a stop before it from the end state
        const double front = vp.length - vp.rear_overhang;
        EXPECT_LT(e.s + front, sc.obstacle_s) << name << " seed " << seed;
        EXPECT_LT(e.s + e.v * e.v / (2.0 * cfg.terminal_brake_decel) + front, sc.obstacle_s);
      }
    }
  }
}

// Entering a curve too fast: the planner slows down so v^2 kappa never exceeds the limit.
TEST(FrenetPlanner, CurveRespectsLateralAccelerationLimit)
{
  const auto vp = vehicle();
  for (int seed = 1; seed <= 10; ++seed) {
    const auto sc = makeRoadScenario("curve_speed", seed, vp);
    const auto r = run(sc);
    ASSERT_TRUE(r.success);
    double worst = 0.0;
    for (const auto & p : r.best.points) {
      worst = std::max(worst, p.v * p.v * std::abs(p.kappa));
    }
    EXPECT_LE(worst, FrenetPlannerConfig{}.max_lat_accel + 1e-9) << "seed " << seed;
    EXPECT_LT(r.best.points.back().v, sc.ego.v) << "seed " << seed;   // it had to slow down
  }
}

// A blockage too close to stop for must be reported as a failure, never "solved" unsafely.
TEST(FrenetPlanner, UnavoidableCollisionIsReportedAsFailure)
{
  auto sc = makeRoadScenario("both_blocked", 1, vehicle());
  sc.ego.v = 14.0;   // stopping distance ~ 14^2 / (2 * 6) = 16 m
  // move both obstacles to ~6 m ahead of the front bumper
  const double s_new = 10.0 + 3.72 + 6.0 + 2.3;
  for (std::size_t i = 0; i < sc.obstacles.size(); ++i) {
    const auto r = sc.road.ref.at(s_new);
    const double d = sc.road.laneCenter(static_cast<int>(i));
    sc.obstacles[i].center = {r.x - std::sin(r.theta) * d, r.y + std::cos(r.theta) * d};
  }
  const auto r = run(sc);
  EXPECT_FALSE(r.success);
}

// validate() applies exactly the candidate checks: the planner's own chosen trajectory passes, and
// the same trajectory shifted sideways into the road edge fails.
TEST(FrenetPlanner, ValidateAcceptsChosenAndRejectsShifted)
{
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  const auto sc = makeRoadScenario("blocked_lane", 1, vp);
  const auto grid = buildRoadGrid(sc.road, sc.obstacles);
  const av_core::DistanceMap dm(grid);
  const FrenetPlanner planner(vp, sc.road, FrenetPlannerConfig{});
  const auto r = planner.plan(sc.ego, dm, sc.obstacles, sc.target_speed, sc.preferred_lane);
  ASSERT_TRUE(r.success);
  EXPECT_EQ(planner.validate(r.best.points, dm, sc.ego), "");
  auto shifted = r.best.points;
  for (auto & p : shifted) {
    p.y -= 3.0;   // towards and past the right road edge
  }
  planner.fillFrenet(shifted);
  EXPECT_NE(planner.validate(shifted, dm, sc.ego), "");
}
