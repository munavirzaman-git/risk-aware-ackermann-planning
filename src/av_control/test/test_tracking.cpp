#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include "av_control/geometric_controllers.hpp"
#include "av_control/mpc_controller.hpp"
#include "av_control/tracking_sim.hpp"

using namespace av_control;

namespace
{
constexpr double kL = 2.865;

// Straight line along +x at constant speed, sampled every 0.1 s.
std::vector<RefPoint> straight(double v, double T)
{
  std::vector<RefPoint> r;
  for (int i = 0; i <= static_cast<int>(T / 0.1); ++i) {
    const double t = 0.1 * i;
    r.push_back(RefPoint{t, v * t, 0.0, 0.0, v, 0.0, 0.0});
  }
  return r;
}

// Rear-axle circle, left turn, centre (0, R), starting at the origin heading +x.
std::vector<RefPoint> circle(double R, double v, double T)
{
  std::vector<RefPoint> r;
  for (int i = 0; i <= static_cast<int>(T / 0.1); ++i) {
    const double t = 0.1 * i, a = v * t / R;
    r.push_back(RefPoint{t, R * std::sin(a), R * (1.0 - std::cos(a)), a, v, 0.0, 1.0 / R});
  }
  return r;
}

// Straight line with a speed profile v(t) given by numerical integration of a(t).
std::vector<RefPoint> speedProfile(double v0, double (*acc)(double), double T)
{
  std::vector<RefPoint> r;
  double x = 0.0, v = v0;
  const double h = 0.001;
  for (int i = 0; i <= static_cast<int>(T / 0.1); ++i) {
    const double t = 0.1 * i;
    r.push_back(RefPoint{t, x, 0.0, 0.0, v, acc(t), 0.0});
    for (int j = 0; j < 100; ++j) {
      const double tt = t + j * h;
      x += h * v;
      v += h * acc(tt);
    }
  }
  return r;
}

double accelUpDown(double t)
{
  if (t < 1.0) {return 0.0;}
  if (t < 4.0) {return 2.0;}     // 5 -> 11 m/s
  if (t < 6.0) {return 0.0;}
  if (t < 8.0) {return -3.0;}    // 11 -> 5 m/s
  return 0.0;
}

ControlLimits limits()
{
  ControlLimits l;
  l.wheelbase = kL;
  return l;
}

PlantConfig plantCfg()
{
  PlantConfig p;
  p.wheelbase = kL;
  return p;
}

std::unique_ptr<TrackingController> make(int which)
{
  if (which == 0) {return std::make_unique<PurePursuitController>(limits());}
  if (which == 1) {return std::make_unique<StanleyController>(limits());}
  return std::make_unique<MpcController>(limits());
}

double maxAbsFrom(const std::vector<double> & t, const std::vector<double> & v, double t0)
{
  double m = 0.0;
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (t[i] >= t0) {m = std::max(m, std::abs(v[i]));}
  }
  return m;
}
}  // namespace

// ---- helpers ---------------------------------------------------------------------------------

TEST(Tracking, ProjectionTangentIsSecondOrderOnCircle)
{
  const auto ref = circle(25.0, 5.0, 10.0);   // 0.02 rad per sample
  const double a = 0.51;                      // between samples
  const auto p = projectOnReference(ref, 25.0 * std::sin(a), 25.0 * (1.0 - std::cos(a)));
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->yaw, a, 1e-4);
  EXPECT_NEAR(p->cross_track, 0.0, 2e-3);   // chord sagitta 25 (1 - cos 0.01) = 1.25 mm
}

TEST(Tracking, SampleReferenceInterpolatesAndHolds)
{
  const auto ref = straight(10.0, 2.0);
  EXPECT_NEAR(sampleReference(ref, 0.55).x, 5.5, 1e-12);
  EXPECT_NEAR(sampleReference(ref, 9.0).x, 20.0, 1e-12);   // held at the end
  EXPECT_NEAR(sampleReference(ref, -1.0).x, 0.0, 1e-12);
}

// ---- Stanley -----------------------------------------------------------------------------------

// Rear axle exactly on a rear-axle circle: the front axle is on the front-axle path, e_f = 0,
// psi_e = atan(L / R), so delta = atan(L / R) exactly (up to interpolation).
TEST(Stanley, ExactOnCircle)
{
  const double R = 25.0;
  const auto ref = circle(R, 5.0, 10.0);
  const double a = 0.6;
  StanleyController st(limits());
  TrackState s;
  s.x = R * std::sin(a);
  s.y = R * (1.0 - std::cos(a));
  s.yaw = a;
  s.v = 5.0;
  const auto c = st.compute(s, a * R / 5.0, ref);
  ASSERT_TRUE(c);
  EXPECT_NEAR(c->steer, std::atan(kL / R), 1e-3);
  EXPECT_NEAR(c->cross_track, 0.0, 2e-3);
  EXPECT_NEAR(c->speed, 5.0, 1e-9);
}

TEST(Stanley, SteersBackTowardsThePath)
{
  const auto ref = straight(10.0, 10.0);
  StanleyController st(limits());
  TrackState s;
  s.x = 5.0;
  s.y = 0.5;
  s.v = 10.0;
  const auto left = st.compute(s, 0.5, ref);
  ASSERT_TRUE(left);
  EXPECT_GT(left->cross_track, 0.0);
  EXPECT_LT(left->steer, 0.0);
  s.y = -0.5;
  EXPECT_GT(st.compute(s, 0.5, ref)->steer, 0.0);
  // Rear axle on the path, yawed left by 0.1: psi_e = -0.1 and the FRONT axle is L sin(0.1) left of
  // the front-axle path, so delta = -0.1 - atan(k L sin(0.1) / (k_soft + v)).
  s.y = 0.0;
  s.yaw = 0.1;
  const auto h = st.compute(s, 0.5, ref);
  EXPECT_NEAR(h->steer, -0.1 - std::atan(1.0 * kL * std::sin(0.1) / 11.0), 1e-9);
}

// ---- MPC ---------------------------------------------------------------------------------------

TEST(Mpc, OnStraightPathCommandsZeroSteerAndReferenceSpeed)
{
  const auto ref = straight(10.0, 10.0);
  MpcController mpc(limits());
  TrackState s;
  s.v = 10.0;
  const auto c = mpc.compute(s, 0.0, ref);
  ASSERT_TRUE(c);
  EXPECT_FALSE(c->fallback) << c->status;
  EXPECT_NEAR(c->steer, 0.0, 1e-6);
  EXPECT_NEAR(c->speed, 10.0, 1e-3);
}

// In steady state on a circle (steering already at atan(L/R)) the optimum keeps it there.
TEST(Mpc, SteadyStateOnCircle)
{
  const double R = 30.0;
  const auto ref = circle(R, 8.0, 12.0);
  MpcController mpc(limits());
  const double a = 0.5;
  TrackState s;
  s.x = R * std::sin(a);
  s.y = R * (1.0 - std::cos(a));
  s.yaw = a;
  s.v = 8.0;
  s.steer = std::atan(kL / R);
  const auto c = mpc.compute(s, a * R / 8.0, ref);
  ASSERT_TRUE(c);
  EXPECT_FALSE(c->fallback) << c->status;
  EXPECT_NEAR(c->steer, std::atan(kL / R), 2e-3);
  EXPECT_NEAR(c->speed, 8.0, 1e-2);
}

// The friction limit is respected by the plan: reference demands 12^2/20 = 7.2 m/s^2 lateral, limit
// is 4. The MPC slows below the reference speed and its plan settles within the limit.
TEST(Mpc, LateralAccelerationLimitSlowsTheVehicle)
{
  const double R = 20.0;
  const auto ref = circle(R, 12.0, 10.0);
  MpcController mpc(limits());
  TrackState s;
  s.v = 12.0;
  const auto c = mpc.compute(s, 0.0, ref);
  ASSERT_TRUE(c);
  EXPECT_FALSE(c->fallback) << c->status;
  EXPECT_LT(c->speed, 12.0);
  const auto & plan = mpc.lastPlan();
  for (std::size_t k = 15; k < plan.size(); ++k) {
    const double ay = plan[k][3] * plan[k][3] * std::tan(plan[k][4]) / kL;
    EXPECT_LE(std::abs(ay), limits().max_lat_accel + 0.05) << "k=" << k;
  }
}

TEST(Mpc, FallsBackToPurePursuitWhenTheSolverFails)
{
  const auto ref = circle(25.0, 6.0, 10.0);
  MpcConfig cfg;
  cfg.max_iter = 1;   // cannot converge in one iteration from this state
  MpcController mpc(limits(), cfg);
  PurePursuitController pp(limits());
  TrackState s;
  s.y = 1.0;
  s.yaw = 0.2;
  s.v = 6.0;
  const auto c = mpc.compute(s, 0.0, ref);
  const auto p = pp.compute(s, 0.0, ref);
  ASSERT_TRUE(c && p);
  EXPECT_TRUE(c->fallback);
  EXPECT_EQ(mpc.fallbacks(), 1);
  EXPECT_DOUBLE_EQ(c->steer, p->steer);
  EXPECT_DOUBLE_EQ(c->speed, p->speed);
}

// ---- closed loop, all three controllers --------------------------------------------------------

class ClosedLoop : public ::testing::TestWithParam<int> {};

// 1 m lateral offset on a straight road at 10 m/s: converge, no large overshoot, limits respected.
TEST_P(ClosedLoop, LateralOffsetStep)
{
  auto ctrl = make(GetParam());
  const auto ref = straight(10.0, 15.0);
  PlantState init;
  init.y = 1.0;
  init.v = 10.0;
  TrackingRunConfig cfg;
  cfg.duration = 10.0;
  cfg.plant = plantCfg();
  const auto log = runTracking(*ctrl, ref, init, cfg);
  EXPECT_EQ(log.failures, 0);
  const double final_e = maxAbsFrom(log.t, log.cross_track, 8.0);
  double overshoot = 0.0;
  for (double e : log.cross_track) {overshoot = std::max(overshoot, -e);}
  // COMMANDED steering rate. The plant rate-limits anyway; the MPC must respect the limit in its
  // commands (its plan is rate-limited), the geometric controllers leave it to the actuator.
  double max_cmd_rate = 0.0;
  for (std::size_t i = 1; i < log.cmd_steer.size(); ++i) {
    max_cmd_rate = std::max(max_cmd_rate, std::abs(log.cmd_steer[i] - log.cmd_steer[i - 1]) * cfg.rate_hz);
  }
  std::printf("[ %s ] offset step: |e| after 8 s %.4f m, overshoot %.3f m, max commanded steer rate %.3f rad/s\n",
    ctrl->name().c_str(), final_e, overshoot, max_cmd_rate);
  EXPECT_LT(final_e, 0.05);
  EXPECT_LT(overshoot, 0.3);
  if (GetParam() == 2) {
    EXPECT_LE(max_cmd_rate, 0.6 + 1e-6);
  }
}

// Rear-axle circle R = 30 m at 8 m/s (2.1 m/s^2), starting on it with the right steering angle.
TEST_P(ClosedLoop, SteadyCircle)
{
  auto ctrl = make(GetParam());
  const double R = 30.0;
  const auto ref = circle(R, 8.0, 15.0);
  PlantState init;
  init.v = 8.0;
  init.steer = std::atan(kL / R);
  TrackingRunConfig cfg;
  cfg.duration = 10.0;
  cfg.plant = plantCfg();
  const auto log = runTracking(*ctrl, ref, init, cfg);
  EXPECT_EQ(log.failures, 0);
  const double e = maxAbsFrom(log.t, log.cross_track, 3.0);
  std::printf("[ %s ] steady circle: max |e| after 3 s %.4f m\n", ctrl->name().c_str(), e);
  EXPECT_LT(e, 0.15);
}

INSTANTIATE_TEST_SUITE_P(Controllers, ClosedLoop, ::testing::Values(0, 1, 2),
  [](const ::testing::TestParamInfo<int> & i) {
    return std::string(i.param == 0 ? "PurePursuit" : i.param == 1 ? "Stanley" : "Mpc");
  });

// Speed changes: the MPC's planned acceleration stays within limits and it stays on schedule.
TEST(MpcClosedLoop, SpeedProfileRespectsAccelerationAndJerkLimits)
{
  MpcController mpc(limits());
  const auto ref = speedProfile(5.0, accelUpDown, 15.0);
  PlantState init;
  init.v = 5.0;
  TrackingRunConfig cfg;
  cfg.duration = 10.0;
  cfg.plant = plantCfg();
  const auto log = runTracking(mpc, ref, init, cfg);
  EXPECT_EQ(log.failures, 0);
  int fb = 0;
  for (int f : log.fallback) {fb += f;}
  EXPECT_EQ(fb, 0);
  double max_speed_err = 0.0, max_lag = 0.0;
  for (std::size_t i = 0; i < log.t.size(); ++i) {
    max_speed_err = std::max(max_speed_err, std::abs(log.speed_error[i]));
    max_lag = std::max(max_lag, std::abs(log.lag_error[i]));
  }
  for (std::size_t i = 1; i < mpc.lastPlan().size(); ++i) {
    const double a = mpc.lastPlan()[i][5];
    EXPECT_GE(a, -6.0 - 1e-6);
    EXPECT_LE(a, 2.5 + 1e-6);
  }
  std::vector<double> ms(log.solve_ms);
  std::sort(ms.begin(), ms.end());
  std::printf("[ mpc ] speed profile: max |speed error| %.3f m/s, max |lag| %.3f m; "
    "solve ms median %.2f p95 %.2f max %.2f\n", max_speed_err, max_lag, ms[ms.size() / 2], ms[static_cast<std::size_t>(0.95 * (ms.size() - 1))], ms.back());
  // The reference steps its acceleration (infinite jerk); the jerk-limited plan starts early, so speed
  // error peaks at the steps. Position against time (lag) is what the planner's collision checks assume.
  EXPECT_LT(max_speed_err, 0.8);
  EXPECT_LT(max_lag, 0.4);
}
