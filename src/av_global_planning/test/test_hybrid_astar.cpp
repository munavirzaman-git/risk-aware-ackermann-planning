#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "av_core/kinematic_bicycle.hpp"
#include "av_global_planning/hybrid_astar.hpp"
#include "av_global_planning/scenarios.hpp"
#include "av_global_planning/smoother.hpp"
#include "../src/path_check.hpp"

using av_core::Pose2;
using namespace av_global_planning;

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

// In free space the first analytic expansion succeeds, so the result IS the Reeds-Shepp path.
TEST(HybridAStar, FreeSpaceReturnsReedsSheppPath)
{
  const auto vp = vehicle();
  HybridAStarConfig cfg;
  cfg.smooth = false;   // compare the unsmoothed search output with Reeds-Shepp
  HybridAStar planner(vp, cfg);
  av_core::OccupancyGrid g(600, 600, 0.1, 0.0, 0.0);
  const av_core::DistanceMap dm(g);
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> pos(15.0, 45.0), ang(-M_PI, M_PI);
  for (int i = 0; i < 20; ++i) {
    const Pose2 a{pos(rng), pos(rng), ang(rng)}, b{pos(rng), pos(rng), ang(rng)};
    const auto r = planner.plan(dm, a, b);
    ASSERT_TRUE(r.success) << r.message;
    EXPECT_TRUE(r.analytic);
    EXPECT_NEAR(r.length, planner.reedsShepp().distance(a, b), 1e-6);
  }
}

// Cross-check of Reeds-Shepp OPTIMALITY: a discrete search (analytic expansion disabled) can
// never find a path shorter than the Reeds-Shepp distance between the same two poses.
TEST(HybridAStar, SearchNeverBeatsReedsShepp)
{
  const auto vp = vehicle();
  HybridAStarConfig cfg;
  cfg.accept_goal_cell = true;
  cfg.smooth = false;
  cfg.reverse_penalty = 1.0;      // pure length cost so search optimises the same metric
  cfg.steer_penalty = 0.0;
  cfg.steer_change_penalty = 0.0;
  cfg.gear_switch_penalty = 0.0;
  cfg.heuristic = Heuristic::Grid;
  HybridAStar planner(vp, cfg);
  av_core::OccupancyGrid g(400, 400, 0.1, 0.0, 0.0);
  const av_core::DistanceMap dm(g);
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> pos(15.0, 25.0), ang(-M_PI, M_PI);
  int compared = 0;
  for (int i = 0; i < 15; ++i) {
    const Pose2 a{pos(rng), pos(rng), ang(rng)}, b{pos(rng), pos(rng), ang(rng)};
    const auto r = planner.plan(dm, a, b);
    if (!r.success) {
      continue;
    }
    const Pose2 end = r.path.back().pose;  // search ends in the goal's cell, not exactly on it
    EXPECT_GE(r.length + 1e-6, planner.reedsShepp().distance(a, end));
    ++compared;
  }
  EXPECT_GE(compared, 10);
}

// Every scenario type: success, and the path passes the independent exact check.
TEST(HybridAStar, ScenarioPathsAreValid)
{
  const auto vp = vehicle();
  HybridAStar planner(vp, HybridAStarConfig{});
  for (const auto & name : {"parking", "narrow_passage", "u_turn"}) {
    for (int seed = 1; seed <= 3; ++seed) {
      const auto s = makeScenario(name, seed, vp);
      const av_core::DistanceMap dm(s.grid);
      const auto r = planner.plan(dm, s.start, s.goal);
      ASSERT_TRUE(r.success) << name << " seed " << seed << ": " << r.message;
      EXPECT_EQ(checkPath(r, s, vp, planner.kappaMax()), "") << name << " seed " << seed;
      // the raw search path consists of exact arcs of the stated curvature and direction
      for (std::size_t i = 1; i < r.raw_path.size(); ++i) {
        const auto & p = r.raw_path[i];
        const Pose2 q = av_core::integrateArc(r.raw_path[i - 1].pose, p.direction,
          p.direction * p.curvature, p.s - r.raw_path[i - 1].s);
        ASSERT_NEAR(q.x, p.pose.x, 1e-6);
        ASSERT_NEAR(q.y, p.pose.y, 1e-6);
      }
    }
  }
}

// Smoothing keeps start, goal and the gear-change structure, passes the exact check, and
// substantially lowers the curvature rate (steering effort) across the scenario set.
TEST(Smoother, PreservesStructureAndReducesCurvatureRate)
{
  const auto vp = vehicle();
  HybridAStar planner(vp, HybridAStarConfig{});
  double sum_raw = 0.0, sum_sm = 0.0;
  for (const auto & name : {"parking", "narrow_passage", "u_turn", "random_obstacles"}) {
    for (int seed = 1; seed <= 3; ++seed) {
      const auto s = makeScenario(name, seed, vp);
      const av_core::DistanceMap dm(s.grid);
      const auto r = planner.plan(dm, s.start, s.goal);
      ASSERT_TRUE(r.success) << name << " seed " << seed;
      EXPECT_EQ(checkPath(r, s, vp, planner.kappaMax()), "") << name << " seed " << seed;
      EXPECT_NEAR(r.path.front().pose.x, s.start.x, 1e-9);
      EXPECT_NEAR(r.path.front().pose.y, s.start.y, 1e-9);
      int raw_switches = 0;
      for (std::size_t i = 1; i < r.raw_path.size(); ++i) {
        raw_switches += r.raw_path[i].direction != r.raw_path[i - 1].direction;
      }
      int sm_switches = 0;
      for (std::size_t i = 1; i < r.path.size(); ++i) {
        sm_switches += r.path[i].direction != r.path[i - 1].direction;
      }
      EXPECT_EQ(sm_switches, raw_switches) << name << " seed " << seed;
      sum_raw += pathQuality(r.raw_path, vp.wheelbase, 0.6).max_abs_dkappa_ds;
      sum_sm += pathQuality(r.path, vp.wheelbase, 0.6).max_abs_dkappa_ds;
    }
  }
  std::printf("[ info ] mean max |dkappa/ds|: raw %.2f, smoothed %.2f 1/m^2\n", sum_raw / 12, sum_sm / 12);
  EXPECT_LT(sum_sm, 0.5 * sum_raw);
}

TEST(HybridAStar, UTurnNeedsReverse)
{
  const auto vp = vehicle();
  const auto s = makeScenario("u_turn", 1, vp);
  const av_core::DistanceMap dm(s.grid);
  HybridAStarConfig fwd;
  fwd.allow_reverse = false;
  fwd.max_expansions = 30000;
  EXPECT_FALSE(HybridAStar(vp, fwd).plan(dm, s.start, s.goal).success);
  const auto r = HybridAStar(vp, HybridAStarConfig{}).plan(dm, s.start, s.goal);
  ASSERT_TRUE(r.success);
  EXPECT_GE(r.gear_switches, 1);
}

TEST(HybridAStar, RejectsCollidingStartAndGoal)
{
  const auto vp = vehicle();
  HybridAStar planner(vp, HybridAStarConfig{});
  av_core::OccupancyGrid g(300, 300, 0.1, 0.0, 0.0);
  av_core::OrientedBox b;
  b.center = {15.0, 15.0};
  b.half_length = 2.0;
  b.half_width = 2.0;
  g.addBox(b);
  const av_core::DistanceMap dm(g);
  EXPECT_EQ(planner.plan(dm, Pose2{14.0, 15.0, 0.0}, Pose2{5.0, 5.0, 0.0}).message,
    "start pose in collision");
  EXPECT_EQ(planner.plan(dm, Pose2{5.0, 5.0, 0.0}, Pose2{14.0, 15.0, 0.0}).message,
    "goal pose in collision");
}

TEST(HybridAStar, RejectsInvalidConfig)
{
  HybridAStarConfig c;
  c.steer_samples = 4;
  EXPECT_THROW(HybridAStar(vehicle(), c), std::invalid_argument);
  c = HybridAStarConfig{};
  c.step = 0.5;  // < xy_resolution * sqrt(2)
  EXPECT_THROW(HybridAStar(vehicle(), c), std::invalid_argument);
}
