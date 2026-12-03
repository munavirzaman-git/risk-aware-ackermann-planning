#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include "av_control/delay_compensation.hpp"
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

// Tests use a plant WITH a 0.3 s speed lag (and tell the MPC), to exercise the actuator model.
PlantConfig plantCfg()
{
  PlantConfig p;
  p.wheelbase = kL;
  p.speed_tau = 0.3;
  return p;
}

MpcConfig mpcCfg()
{
  MpcConfig c;
  c.speed_tau = 0.3;
  return c;
}

std::unique_ptr<TrackingController> make(int which)
{
  if (which == 0) {return std::make_unique<PurePursuitController>(limits());}
  if (which == 1) {return std::make_unique<StanleyController>(limits());}
  return std::make_unique<MpcController>(limits(), mpcCfg());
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
  std::vector<double> xs, ys;   // geometry only (no yaw data)
  for (const auto & r : ref) {xs.push_back(r.x); ys.push_back(r.y);}
  EXPECT_NEAR(projectOnPolyline(xs, ys, 25.0 * std::sin(a), 25.0 * (1.0 - std::cos(a)))->yaw, a, 1e-4);
}

// Stanley exactly at the START of a new plan in a curve (as after every replan): no heading bias.
TEST(Stanley, ExactAtTheStartOfAPlanInACurve)
{
  const double R = 50.0, v = 14.0;
  std::vector<RefPoint> ref;   // plan starting at the vehicle
  for (int i = 0; i <= 60; ++i) {
    const double t = 0.1 * i, a = v * t / R;
    ref.push_back(RefPoint{t, R * std::sin(a), R * (1.0 - std::cos(a)), a, v, 0.0, 1.0 / R});
  }
  StanleyController st(limits());
  TrackState s;
  s.v = v;
  const auto c = st.compute(s, 0.0, ref);
  ASSERT_TRUE(c);
  EXPECT_NEAR(c->steer, std::atan(kL / R), 1e-6);
}

// A stopped trajectory repeats its last point. A vehicle 0.25 m short of the stop point is on the
// path: zero cross-track error, tangent along the path (found in M2: the remaining distance was
// reported as cross-track error, and Stanley steered at standstill).
TEST(Tracking, StoppedReferenceHasNoCrossTrackShortOfTheEnd)
{
  std::vector<RefPoint> ref;
  for (int i = 0; i <= 30; ++i) {
    const double t = 0.1 * i, x = std::min(10.0, 5.0 * t);
    ref.push_back(RefPoint{t, x, 0.0, 0.0, x < 10.0 ? 5.0 : 0.0, 0.0, 0.0});
  }
  const auto p = projectOnReference(ref, 9.75, 0.0);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->cross_track, 0.0, 1e-12);
  EXPECT_NEAR(p->yaw, 0.0, 1e-12);
  const auto q = projectOnReference(ref, 10.3, 0.2);   // past the end, offset to the left
  EXPECT_NEAR(q->cross_track, 0.2, 1e-12);
  StanleyController st(limits());
  TrackState s;
  s.x = 9.75 - kL;   // front axle short of the (front-axle) stop point
  const auto c = st.compute(s, 3.0, ref);
  ASSERT_TRUE(c);
  EXPECT_NEAR(c->steer, 0.0, 1e-12);
  // A plan that is entirely a standstill (every point identical) is still a valid reference.
  const std::vector<RefPoint> stopped(30, RefPoint{0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  const auto z = st.compute(s, 0.0, stopped);
  ASSERT_TRUE(z);
  EXPECT_NEAR(z->steer, 0.0, 1e-12);
  EXPECT_NEAR(z->speed, 0.0, 1e-12);
}

// At the FIRST point of a path (where a replanning vehicle always is) the estimated tangent must be
// second-order accurate too, not the chord direction.
TEST(Tracking, TangentAtPathStartIsSecondOrder)
{
  const double R = 50.0, ds = 1.4;   // 14 m/s at 0.1 s sampling
  std::vector<double> xs, ys;
  for (int i = 0; i < 20; ++i) {
    const double a = i * ds / R;
    xs.push_back(R * std::sin(a));
    ys.push_back(R * (1.0 - std::cos(a)));
  }
  const auto p0 = projectOnPolyline(xs, ys, 0.0, 0.0);
  ASSERT_TRUE(p0);
  EXPECT_NEAR(p0->yaw, 0.0, 2e-4);   // chord direction would be off by ds / (2 R) = 0.014 rad
  const double ae = 19 * ds / R;
  const auto pn = projectOnPolyline(xs, ys, R * std::sin(ae), R * (1.0 - std::cos(ae)));
  EXPECT_NEAR(pn->yaw, ae, 2e-4);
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
  MpcController mpc(limits(), mpcCfg());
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

// ---- Pure Pursuit at the end of a path ---------------------------------------------------------

// A stopping plan ends a few cm ahead. Pure Pursuit must aim along the path's extension, not at its
// last point: with 0.006 m lateral offset and 7 deg heading error at standstill, the old code
// commanded full lock (found in M2, both_blocked). Now: the angle to a point a full lookahead ahead.
TEST(PurePursuitEnd, StoppedPlanDoesNotSaturateTheSteering)
{
  std::vector<RefPoint> ref;
  for (int i = 0; i <= 30; ++i) {   // plan creeping to a stop at x = 10.05 on y = 0, heading 0
    ref.push_back(RefPoint{0.1 * i, 10.0 + 0.05 * std::min(1.0, 0.1 * i), 0.0, 0.0, 0.0, 0.0, 0.0});
  }
  PurePursuitController pp(limits());
  TrackState s;
  s.x = 10.0;
  s.y = 0.006;
  s.yaw = 7.0 * M_PI / 180.0;
  const auto c = pp.compute(s, 0.0, ref);
  ASSERT_TRUE(c);
  EXPECT_LT(std::abs(c->steer), 0.3);
  EXPECT_LT(c->steer, 0.0);   // still steers back towards the path direction
  // Aligned with the path at its end: straight.
  s.y = 0.0;
  s.yaw = 0.0;
  EXPECT_NEAR(pp.compute(s, 0.0, ref)->steer, 0.0, 1e-9);
  // A plan that is a single repeated point: aim straight ahead.
  const std::vector<RefPoint> stopped(10, RefPoint{0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  s.yaw = 0.3;
  EXPECT_NEAR(pp.compute(s, 0.0, stopped)->steer, 0.0, 1e-9);
}

// ---- tracking simulator ------------------------------------------------------------------------

// The speed setpoint is slewed at the vehicle interface's limits (CommandShaper): from 10 m/s, a 0 m/s
// command brakes at max_decel = 6 m/s^2 all the way (no exponential tail without a lag).
TEST(TrackingSim, SpeedSetpointSlewsAtTheDecelerationLimit)
{
  PlantConfig pc;
  PlantState init;
  init.v = 10.0;
  Plant plant(pc, init);
  plant.step(0.0, 0.0, 1.0);
  EXPECT_NEAR(plant.state().v, 4.0, 1e-9);
  EXPECT_NEAR(plant.state().accel, -6.0, 1e-9);   // mean over the step
  plant.step(0.0, 0.0, 1.0);
  EXPECT_NEAR(plant.state().v, 0.0, 1e-12);
  EXPECT_NEAR(plant.state().accel, -4.0, 1e-9);   // stopped after 0.667 s of this step
}

// Replay: the controller always gets the latest plan; a new plan the vehicle is far from is counted
// as a planner reset (the replay is then not exact).
TEST(TrackingSim, PlanSequenceSwitchesPlansAndCountsResets)
{
  PlanSequence seq;
  seq.start_times = {0.0, 1.0, 2.0};
  for (double y0 : {0.0, 0.0, 1.0}) {   // third plan jumps 1 m sideways
    std::vector<RefPoint> p;
    for (int i = 0; i <= 50; ++i) {
      p.push_back(RefPoint{0.1 * i, 0.0, y0, 0.0, 5.0, 0.0, 0.0});
    }
    for (std::size_t i = 0; i < p.size(); ++i) {p[i].x = 5.0 * p[i].t;}
    seq.plans.push_back(p);
  }
  // plans 2 and 3 start where the vehicle is at their start time
  for (std::size_t k = 1; k < 3; ++k) {
    for (auto & r : seq.plans[k]) {r.x += 5.0 * seq.start_times[k];}
  }
  StanleyController st(limits());
  PlantState init;
  init.v = 5.0;
  TrackingRunConfig cfg;
  cfg.duration = 2.5;
  cfg.plant = plantCfg();
  const auto log = runTracking(st, seq, init, cfg);
  EXPECT_EQ(log.would_reset, 1);
  EXPECT_NEAR(log.max_start_deviation, 1.0, 0.02);
  EXPECT_NEAR(log.ref_y[static_cast<std::size_t>(1.5 * cfg.rate_hz)], 0.0, 1e-12);
  EXPECT_NEAR(log.ref_y[static_cast<std::size_t>(2.2 * cfg.rate_hz)], 1.0, 1e-12);
}

// ---- M3b: delay compensation and MPC v2 --------------------------------------------------------

namespace
{
// Commands that exercise steering and speed: a slow steering sine and a speed ramp up and down.
class ScriptedController : public TrackingController
{
public:
  std::optional<TrackingCommand> compute(const TrackState & s, double, const std::vector<RefPoint> &) override
  {
    TrackingCommand c;
    c.steer = 0.2 * std::sin(0.8 * s.stamp);
    c.speed = 8.0 + 3.0 * std::sin(0.5 * s.stamp);
    return c;
  }
  std::string name() const override {return "scripted";}
};

DelayCompensationConfig dcCfg(double delay, double speed_tau)
{
  DelayCompensationConfig c;
  c.delay = delay;
  c.wheelbase = kL;
  c.speed_tau = speed_tau;
  return c;
}
}  // namespace

TEST(DelayCompensation, ZeroDelayForwardsUnchanged)
{
  const auto ref = circle(30.0, 8.0, 12.0);
  DelayCompensated dc(std::make_unique<StanleyController>(limits()), dcCfg(0.0, 0.0));
  StanleyController st(limits());
  TrackState s;
  s.y = 0.3;
  s.yaw = 0.05;
  s.v = 8.0;
  EXPECT_DOUBLE_EQ(dc.compute(s, 0.0, ref)->steer, st.compute(s, 0.0, ref)->steer);
}

// The prediction for t + d must equal what the plant actually does by t + d: the commands in flight
// fully determine it. Checked with and without a speed lag.
TEST(DelayCompensation, PredictsThePlantExactly)
{
  for (double speed_tau : {0.0, 0.3}) {
    PlantConfig pc = plantCfg();
    pc.delay = 0.1;
    pc.speed_tau = speed_tau;
    PlantState init;
    init.v = 8.0;
    Plant plant(pc, init);
    DelayCompensated dc(std::make_unique<ScriptedController>(), dcCfg(0.1, speed_tau));
    const std::vector<RefPoint> ref = straight(8.0, 30.0);
    const double Ts = 0.05;
    std::vector<TrackState> pred;
    std::vector<PlantState> truth;
    double last_steer = 0.0;
    for (int i = 0; i < 200; ++i) {
      const PlantState & p = plant.state();
      truth.push_back(p);
      TrackState s;
      s.stamp = i * Ts;
      s.x = p.x;
      s.y = p.y;
      s.yaw = p.yaw;
      s.v = p.v;
      s.steer = last_steer;
      const auto c = dc.compute(s, s.stamp, ref);
      ASSERT_TRUE(c);
      pred.push_back(dc.lastPrediction());
      last_steer = c->steer;
      plant.step(c->steer, c->speed, Ts);
    }
    double max_pos = 0.0, max_v = 0.0;
    for (std::size_t i = 10; i + 2 < truth.size(); ++i) {   // prediction at i is for i + 2 (0.1 s)
      max_pos = std::max(max_pos, std::hypot(pred[i].x - truth[i + 2].x, pred[i].y - truth[i + 2].y));
      max_v = std::max(max_v, std::abs(pred[i].v - truth[i + 2].v));
    }
    std::printf("[ delay comp ] speed_tau %.1f: max prediction error %.2e m, %.2e m/s\n", speed_tau, max_pos, max_v);
    EXPECT_LT(max_pos, 1e-3);
    EXPECT_LT(max_v, 1e-3);
  }
}

// MPC v2 vs v1 with a speed lag the controller is NOT told (0.3 s), on the speed profile: v1's command
// is relative to the measured speed, so the achieved acceleration is divided by ~tau / Ts; v2 stays on
// schedule within a bound.
TEST(MpcV2, UntoldSpeedLagDoesNotRunAway)
{
  const auto ref = speedProfile(5.0, accelUpDown, 15.0);
  PlantState init;
  init.v = 5.0;
  TrackingRunConfig cfg;
  cfg.duration = 10.0;
  cfg.plant = plantCfg();   // speed_tau 0.3 in the plant
  double lag[2];
  for (int v2 = 0; v2 < 2; ++v2) {
    MpcConfig mc;            // speed_tau 0 in the model: NOT told
    mc.absolute_setpoint = v2 == 1;
    MpcController mpc(limits(), mc);
    const auto log = runTracking(mpc, ref, init, cfg);
    lag[v2] = maxAbsFrom(log.t, log.lag_error, 0.0);
  }
  std::printf("[ mpc ] untold 0.3 s speed lag, max |lag|: v1 %.3f m, v2 %.3f m\n", lag[0], lag[1]);
  EXPECT_LT(lag[1], 0.6);
  EXPECT_LT(lag[1], lag[0]);
}

// 0.1 s delay, offset step: MPC v2 with delay compensation converges without large overshoot.
TEST(MpcV2, DelayCompensatedOffsetStep)
{
  const auto ref = straight(10.0, 15.0);
  PlantState init;
  init.y = 1.0;
  init.v = 10.0;
  TrackingRunConfig cfg;
  cfg.duration = 10.0;
  cfg.plant = plantCfg();
  cfg.plant.speed_tau = 0.0;
  cfg.plant.delay = 0.1;
  DelayCompensated dc(std::make_unique<MpcController>(limits()), dcCfg(0.1, 0.0));
  const auto log = runTracking(dc, ref, init, cfg);
  MpcController raw(limits());
  const auto log_raw = runTracking(raw, ref, init, cfg);
  double over = 0.0, over_raw = 0.0;
  for (double e : log.cross_track) {over = std::max(over, -e);}
  for (double e : log_raw.cross_track) {over_raw = std::max(over_raw, -e);}
  const double final_e = maxAbsFrom(log.t, log.cross_track, 8.0);
  std::printf("[ mpc v2 ] delay 0.1 offset step: overshoot %.3f m compensated, %.3f m not; |e| after 8 s %.4f m\n",
    over, over_raw, final_e);
  EXPECT_LT(final_e, 0.05);
  EXPECT_LT(over, 0.3);
}
