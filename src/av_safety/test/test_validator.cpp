#include <gtest/gtest.h>

#include <cmath>

#include "av_safety/safe_stop.hpp"
#include "av_safety/validator.hpp"

using namespace av_safety;

namespace
{

// A nominal plan: straight along +x (or a constant-curvature arc), constant speed, sampled every 0.1 s
// for 5 s, stamped at t = 0.
std::vector<PlanPoint> makePlan(double v, double kappa = 0.0, double T = 5.0, double dt = 0.1)
{
  std::vector<PlanPoint> p;
  double x = 0.0, y = 0.0, yaw = 0.0;
  for (double t = 0.0; t <= T + 1e-9; t += dt) {
    PlanPoint q;
    q.t = t;
    q.x = x;
    q.y = y;
    q.yaw = yaw;
    q.v = v;
    q.kappa = kappa;
    p.push_back(q);
    const double ds = v * dt;
    if (std::abs(kappa) < 1e-9) {
      x += ds * std::cos(yaw);
      y += ds * std::sin(yaw);
    } else {
      const double yaw2 = yaw + kappa * ds;
      x += (std::sin(yaw2) - std::sin(yaw)) / kappa;
      y -= (std::cos(yaw2) - std::cos(yaw)) / kappa;
      yaw = yaw2;
    }
  }
  return p;
}

Input nominal(double v = 10.0)
{
  Input in;
  in.now = 0.1;
  in.plan = makePlan(v);
  in.plan_stamp = 0.0;
  in.plan_valid_for = 0.5;
  in.ego_x = v * 0.1;
  in.ego_v = v;
  in.loc_stamp = 0.09;
  in.objects_stamp = 0.05;
  in.road.centre = {{-50.0, 0.0}, {200.0, 0.0}};
  in.road.left = 5.25;   // vehicle in the right lane of a two-lane road (lane width 3.5)
  in.road.right = -1.75;
  return in;
}

}  // namespace

// ---- geometry ----------------------------------------------------------------------------------

TEST(Geometry, OverlapAlignedAndRotated)
{
  Box a{{0.0, 0.0}, 0.0, 2.0, 1.0};
  Box b{{3.9, 0.0}, 0.0, 2.0, 1.0};
  EXPECT_TRUE(overlap(a, b));
  b.c.x = 4.1;
  EXPECT_FALSE(overlap(a, b));
  // a 45-degree box whose corner reaches to 2 + sqrt(2) * 1 ... separated only on its own axis
  Box r{{3.3, 0.0}, M_PI / 4.0, 1.0, 1.0};   // corner at x = 3.3 - sqrt(2) = 1.886 < 2: overlap
  EXPECT_TRUE(overlap(a, r));
  r.c.x = 3.5;   // corner at 2.086 > 2: separated
  EXPECT_FALSE(overlap(a, r));
  // corner-near-corner case that only the rotated box's axes separate
  Box c{{2.0 + 1.0 + 0.75, 1.0 + 0.75}, M_PI / 4.0, 0.5, 0.5};
  EXPECT_FALSE(overlap(a, c));
}

TEST(Geometry, FootprintCentreAhead)
{
  Vehicle v;
  const Box b = footprint(v, 0.0, 0.0, M_PI / 2.0);
  EXPECT_NEAR(b.c.x, 0.0, 1e-12);
  EXPECT_NEAR(b.c.y, 0.5 * v.length - v.rear_overhang, 1e-12);
  EXPECT_NEAR(b.hl, 2.31, 1e-12);
}

TEST(Geometry, RoadProjection)
{
  Road r;
  r.centre = {{0.0, 0.0}, {10.0, 0.0}, {20.0, 10.0}};
  EXPECT_NEAR(projectOnRoad(r, 5.0, 2.0).offset, 2.0, 1e-12);
  EXPECT_NEAR(projectOnRoad(r, 5.0, -1.0).offset, -1.0, 1e-12);
  EXPECT_TRUE(projectOnRoad(r, 5.0, 2.0).inside);
  EXPECT_FALSE(projectOnRoad(r, -3.0, 0.0).inside);
  EXPECT_FALSE(projectOnRoad(r, 30.0, 20.0).inside);
}

// ---- checks: the nominal case passes, each fault is caught by its own check ---------------------

TEST(Validator, NominalPasses)
{
  Config cfg;
  const Verdict v = validate(nominal(), cfg);
  EXPECT_TRUE(v.ok) << v.reason;
  // and on a curve within the limits (v^2 k = 100 * 0.03 = 3 m/s^2)
  Input in = nominal();
  in.plan = makePlan(10.0, 0.03);
  in.road.centre.clear();
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
}

TEST(Validator, StalePlan)
{
  Config cfg;
  Input in = nominal();
  in.now = 0.85;   // age 0.85 > 0.5 + 0.3
  in.loc_stamp = 0.84;
  in.objects_stamp = 0.8;
  in.ego_x = 8.5;
  const Verdict v = validate(in, cfg);
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.check, Check::Freshness);
  in.now = 0.75;   // age 0.75 within
  in.ego_x = 7.5;
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
}

TEST(Validator, StaleLocalizationAndPerception)
{
  Config cfg;
  Input in = nominal();
  in.loc_stamp = -0.2;
  EXPECT_EQ(validate(in, cfg).check, Check::Freshness);
  in = nominal();
  in.objects_stamp = -0.5;
  EXPECT_EQ(validate(in, cfg).check, Check::Freshness);
  in.have_perception = false;   // road-only configuration: perception age not checked
  EXPECT_TRUE(validate(in, cfg).ok);
  in = nominal();
  in.plan.clear();
  EXPECT_EQ(validate(in, cfg).check, Check::Freshness);
}

TEST(Validator, PoseJumpAndHeading)
{
  Config cfg;
  Input in = nominal();
  in.ego_y = 1.2;   // localization jumps 1.2 m sideways
  EXPECT_EQ(validate(in, cfg).check, Check::Consistency);
  in = nominal();
  in.ego_y = 0.6;   // above the planner's own 0.5 m reset, below the validator's 1 m: passes
  EXPECT_TRUE(validate(in, cfg).ok);
  in = nominal();
  in.ego_yaw = 0.3;
  EXPECT_EQ(validate(in, cfg).check, Check::Consistency);
}

TEST(Validator, DynamicLimits)
{
  Config cfg;
  {
    Input in = nominal(16.0);   // over max speed 15 + 0.5
    in.ego_x = 1.6;
    EXPECT_EQ(validate(in, cfg).check, Check::Limits);
  }
  {
    Input in = nominal();
    in.plan = makePlan(10.0, 0.06);   // v^2 k = 6 > 4.5
    in.road.centre.clear();
    EXPECT_EQ(validate(in, cfg).check, Check::Limits);
  }
  {
    Input in = nominal(2.0);
    in.ego_x = 0.2;
    in.plan = makePlan(2.0, 0.25);   // k 0.25 > tan(0.55)/2.865 + 0.02 = 0.236
    in.road.centre.clear();
    EXPECT_EQ(validate(in, cfg).check, Check::Limits);
  }
  {
    Input in = nominal();
    in.plan[20].a = -4.0;   // a step from 0 to -4 in 0.1 s: jerk 40 > 35
    EXPECT_EQ(validate(in, cfg).check, Check::Limits);
    in.plan[20].a = -3.0;   // jerk 30: allowed (the planner's emergency stop)
    EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
  }
  {
    Input in = nominal();
    in.plan[30].y += 2.0;   // a corrupted point: the plan teleports
    EXPECT_EQ(validate(in, cfg).check, Check::Limits);
  }
  {
    Input in = nominal();
    in.plan[10].v = std::nan("");
    EXPECT_EQ(validate(in, cfg).check, Check::Limits);
  }
}

TEST(Validator, StandstillStepIsNotJerk)
{
  // braking at -6 to a stop, then a = 0: the last step is not a jerk violation
  Config cfg;
  Input in = nominal(3.0);
  in.ego_x = 0.3;
  in.plan.clear();
  double x = 0.0, v = 3.0;
  for (int i = 0; i <= 20; ++i) {
    PlanPoint p;
    p.t = 0.1 * i;
    p.x = x;
    p.v = v;
    p.a = v > 0.0 ? -6.0 : 0.0;
    if (i == 0) {p.a = -3.0;}
    in.plan.push_back(p);
    const double vn = std::max(0.0, v - 6.0 * 0.1);
    x += 0.5 * (v + vn) * 0.1;
    v = vn;
  }
  in.plan[1].a = -6.0;
  in.plan[0].a = -3.0;
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
}

TEST(Validator, LeavesTheRoad)
{
  Config cfg;
  Input in = nominal();
  // the plan drifts right off the road (right bound -1.75): a heading of -0.05 rad
  for (auto & p : in.plan) {
    p.y = -0.05 * p.x;
    p.yaw = -0.05;
  }
  in.ego_y = -0.05 * in.ego_x;
  in.ego_yaw = -0.05;
  const Verdict v = validate(in, cfg);
  EXPECT_EQ(v.check, Check::Road) << v.reason;
  // the same drifting plan past the end of the mapped road is not judged there
  in.road.centre = {{-50.0, 0.0}, {10.0, 0.0}};   // drift reaches the bound only near x = 35 - 2.5
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
}

TEST(Validator, CollisionStaticAndMoving)
{
  Config cfg;
  Input in = nominal();
  Object o;
  o.x = 25.0;   // stopped car 25 m ahead in the lane: the plan at 10 m/s reaches it within 3 s
  in.objects = {o};
  Verdict v = validate(in, cfg);
  EXPECT_EQ(v.check, Check::Collision) << v.reason;
  EXPECT_NEAR(v.t, 1.9, 0.25);
  // beyond the 3 s horizon: not judged (the planner's job)
  in.objects[0].x = 45.0;
  EXPECT_TRUE(validate(in, cfg).ok);
  // a lead car driving at the same speed: no conflict
  in.objects[0].x = 15.0;
  in.objects[0].vx = 10.0;
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
  // a parked car in the next lane: no conflict (lateral gap 3.5 - 1.82/2 - 1.8/2 = 1.69 m > 0.1 m margin)
  in.objects[0].x = 20.0;
  in.objects[0].vx = 0.0;
  in.objects[0].y = 3.5;
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
  // a car cutting in from the next lane
  in.objects[0].vy = -2.0;
  EXPECT_EQ(validate(in, cfg).check, Check::Collision);
}

TEST(Validator, StaticObjectsGetNoGrowingMargin)
{
  // passing a parked car with 0.2 m lateral clearance (the planner's design clearance is 0.3 m): a static
  // object keeps margin0 = 0.1 m at every time, so this passes; the same gap to a slowly MOVING object
  // closes once the margin has grown past 0.2 m (t > 1 s)
  Config cfg;
  Input in = nominal();
  Object o;
  o.x = 20.0;
  o.y = 0.5 * 1.82 + 0.2 + 0.9;   // ego half-width + 0.2 m + object half-width
  in.objects = {o};
  EXPECT_TRUE(validate(in, cfg).ok) << validate(in, cfg).reason;
  in.objects[0].vx = 0.5;
  EXPECT_EQ(validate(in, cfg).check, Check::Collision);
}

// ---- safe stop ---------------------------------------------------------------------------------

TEST(SafeStop, StraightStopsWithinAnalyticDistance)
{
  SafeStopConfig cfg;
  StopStart s;
  s.v = 10.0;
  const auto p = safeStop(s, {}, cfg);
  ASSERT_GE(p.size(), 3u);
  EXPECT_DOUBLE_EQ(p.back().v, 0.0);
  const double d = p.back().x;
  // ramp 0 -> -6 at 30 m/s^3 takes 0.2 s: distance = v^2/(2 a) + ~v * 0.1
  const double ref = stopDistance(10.0, 0.0, 6.0, 30.0);
  EXPECT_NEAR(d, ref, 0.02);
  EXPECT_GT(ref, 100.0 / 12.0);
  EXPECT_LT(ref, 100.0 / 12.0 + 10.0 * 0.2);
  // monotone speed, bounded deceleration and jerk
  for (std::size_t i = 1; i < p.size(); ++i) {
    EXPECT_LE(p[i].v, p[i - 1].v + 1e-12);
    EXPECT_GE(p[i].a, -6.0 - 1e-9);
    EXPECT_NEAR(p[i].y, 0.0, 1e-12);
  }
  // stopping time ~ 0.1 + 10/6
  EXPECT_NEAR(p[p.size() - 2].t, 0.1 + 10.0 / 6.0, 0.02);
}

TEST(SafeStop, FollowsACurvedPath)
{
  SafeStopConfig cfg;
  const auto path = makePlan(10.0, 0.05);   // 50 m of a 20 m radius arc
  StopStart s;
  s.v = 10.0;
  const auto p = safeStop(s, path, cfg);
  const double R = 20.0;
  for (const auto & q : p) {
    // the stop stays on the circle centred at (0, R)
    EXPECT_NEAR(std::hypot(q.x, q.y - R), R, 0.05) << "t " << q.t;
  }
  // arc length travelled = stopping distance
  const double arc = R * p.back().yaw;
  EXPECT_NEAR(arc, stopDistance(10.0, 0.0, 6.0, 30.0), 0.1);
  EXPECT_NEAR(p[p.size() / 2].kappa, 0.05, 0.005);
}

TEST(SafeStop, ExtendsStraightBeyondPath)
{
  SafeStopConfig cfg;
  auto path = makePlan(2.0, 0.0, 1.0);   // only 2 m of path, but 8.5 m needed
  StopStart s;
  s.v = 10.0;
  const auto p = safeStop(s, path, cfg);
  EXPECT_NEAR(p.back().x, stopDistance(10.0, 0.0, 6.0, 30.0), 0.02);
  EXPECT_NEAR(p.back().y, 0.0, 1e-9);
}

TEST(SafeStop, StartsFromCurrentAccelerationAndStandstill)
{
  SafeStopConfig cfg;
  StopStart s;
  s.v = 10.0;
  s.a = 2.0;   // accelerating when the veto comes: the ramp takes (2 + 6)/30 s
  const auto p = safeStop(s, {}, cfg);
  EXPECT_NEAR(p.back().x, stopDistance(10.0, 2.0, 6.0, 30.0), 0.02);
  EXPECT_GT(stopDistance(10.0, 2.0, 6.0, 30.0), stopDistance(10.0, 0.0, 6.0, 30.0));
  s.v = 0.0;
  s.a = 0.0;
  const auto q = safeStop(s, {}, cfg);
  ASSERT_EQ(q.size(), 2u);
  EXPECT_EQ(q.back().v, 0.0);
}

TEST(SafeStop, FarPathIgnored)
{
  SafeStopConfig cfg;
  auto path = makePlan(10.0);
  for (auto & p : path) {p.y += 5.0;}   // a path 5 m away is not this vehicle's path
  StopStart s;
  s.v = 5.0;
  const auto p = safeStop(s, path, cfg);
  EXPECT_NEAR(p.back().y, 0.0, 1e-9);
}

TEST(SafeStop, PassesTheValidatorLimits)
{
  // the safe stop itself satisfies the dynamic limits it would be checked against
  SafeStopConfig scfg;
  StopStart s;
  s.v = 14.0;
  s.a = 2.5;
  const auto stop = safeStop(s, makePlan(14.0, 0.02), scfg);
  Input in;
  in.plan = stop;
  Config cfg;
  EXPECT_TRUE(checkLimits(in, cfg).ok) << checkLimits(in, cfg).reason;
}
