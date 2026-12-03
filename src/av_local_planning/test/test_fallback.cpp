#include <gtest/gtest.h>

#include <cmath>

#include "av_local_planning/fallback.hpp"

using av_local_planning::TrajPoint;
using av_local_planning::fallbackBrakeTrajectory;

namespace
{
// a previous plan: arc (or straight) through the origin heading +x, samples every 0.1 s at v
std::vector<TrajPoint> prevPlan(double x0, double v, double kappa, int n = 60)
{
  std::vector<TrajPoint> p;
  for (int i = 0; i < n; ++i) {
    const double s = x0 + v * 0.1 * i;
    TrajPoint q;
    q.t = 0.1 * i;
    q.v = v;
    q.kappa = kappa;
    if (std::abs(kappa) < 1e-9) {
      q.x = s;
    } else {
      q.x = std::sin(kappa * s) / kappa;
      q.y = (1.0 - std::cos(kappa * s)) / kappa;
    }
    q.yaw = kappa * s;
    p.push_back(q);
  }
  return p;
}

// every step's length matches the speeds (what the Phase 9 validator checks; the old fallback failed it)
void expectConsistent(const std::vector<TrajPoint> & f, double tol)
{
  for (std::size_t i = 1; i < f.size(); ++i) {
    const double step = std::hypot(f[i].x - f[i - 1].x, f[i].y - f[i - 1].y);
    const double expect = 0.5 * (f[i].v + f[i - 1].v) * (f[i].t - f[i - 1].t);
    EXPECT_NEAR(step, expect, tol) << "step " << i;
    EXPECT_GT(f[i].t, f[i - 1].t);
  }
}
}  // namespace

TEST(Fallback, IgnoresPathAlreadyPassed)
{
  // the previous plan started 3 m behind the vehicle (the M3 case: its first samples are behind)
  av_core::CartesianState meas;
  meas.v = 9.0;
  const auto f = fallbackBrakeTrajectory(meas, prevPlan(-3.0, 9.0, 0.0), 4.0);
  ASSERT_GE(f.size(), 3u);
  EXPECT_DOUBLE_EQ(f.front().x, 0.0);
  EXPECT_NEAR(f[1].x, 9.0 * 0.1 - 0.5 * 4.0 * 0.01, 1e-9);   // moves forward as its speed implies
  expectConsistent(f, 1e-9);
  EXPECT_NEAR(f.back().x, 81.0 / 8.0, 1e-9);
  EXPECT_DOUBLE_EQ(f.back().v, 0.0);
  for (std::size_t i = 1; i < f.size(); ++i) {EXPECT_GE(f[i].x, f[i - 1].x);}
}

TEST(Fallback, FollowsCurvedPath)
{
  av_core::CartesianState meas;
  meas.v = 10.0;
  const double k = 0.05;   // R = 20 m, centre (0, 20)
  const auto f = fallbackBrakeTrajectory(meas, prevPlan(-2.0, 10.0, k), 4.0);
  for (const auto & q : f) {
    // chords: the first (vehicle -> first 1 m-spaced path point beyond 2 m, i.e. <= 3 m) has a sagitta
    // of <= 3^2 / (8 R) = 5.6 cm, the others ~6 mm
    EXPECT_NEAR(std::hypot(q.x, q.y - 20.0), 20.0, 0.06);
  }
  expectConsistent(f, 0.002);
}

TEST(Fallback, StraightWithoutPathOrBeyondIt)
{
  av_core::CartesianState meas;
  meas.x = 5.0;
  meas.theta = M_PI / 2.0;
  meas.v = 6.0;
  const auto f = fallbackBrakeTrajectory(meas, {}, 4.0);
  EXPECT_NEAR(f.back().x, 5.0, 1e-9);
  EXPECT_NEAR(f.back().y, 36.0 / 8.0, 1e-9);
  expectConsistent(f, 1e-9);
  // a previous path entirely behind the vehicle is ignored too
  meas.x = 50.0;
  meas.theta = 0.0;
  const auto g = fallbackBrakeTrajectory(meas, prevPlan(0.0, 5.0, 0.0, 20), 4.0);
  EXPECT_NEAR(g.back().x, 50.0 + 36.0 / 8.0, 1e-9);
  // a short path ahead: continues straight beyond its end
  meas.x = 0.0;
  const auto h = fallbackBrakeTrajectory(meas, prevPlan(0.0, 1.0, 0.0, 20), 4.0);   // 1.9 m of path
  EXPECT_NEAR(h.back().x, 36.0 / 8.0, 1e-9);
}

TEST(Fallback, AtStandstillTwoPoints)
{
  av_core::CartesianState meas;
  const auto f = fallbackBrakeTrajectory(meas, {}, 4.0);
  ASSERT_EQ(f.size(), 2u);
  EXPECT_DOUBLE_EQ(f[1].v, 0.0);
  EXPECT_DOUBLE_EQ(f[1].x, 0.0);
}

TEST(Fallback, LateralOffsetGivesNoHeadingKink)
{
  // the vehicle 0.3 m to the left of the previous path: the plan starts with the measured heading and
  // joins the path at >= 2 m, so its heading never differs from the path's by more than atan(0.3 / 2)
  av_core::CartesianState meas;
  meas.y = 0.3;
  meas.v = 9.0;
  const auto f = fallbackBrakeTrajectory(meas, prevPlan(-3.0, 9.0, 0.0), 4.0);
  EXPECT_DOUBLE_EQ(f.front().yaw, 0.0);
  for (const auto & q : f) {
    EXPECT_LE(std::abs(q.yaw), std::atan(0.3 / 2.0) + 1e-9) << "t " << q.t;
  }
  EXPECT_NEAR(f.back().y, 0.0, 1e-9);   // back on the path
  expectConsistent(f, 0.002);   // a sample straddling the join cuts the corner by < 1 mm
}
