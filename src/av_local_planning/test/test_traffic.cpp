#include <cmath>
#include <random>
#include "av_prediction/kalman_tracker.hpp"
#include "av_prediction/predictor.hpp"
#include <gtest/gtest.h>

#include <memory>

#include "av_local_planning/traffic.hpp"
#include "av_risk/maneuver_calibration.hpp"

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

// Moving traffic: zero collisions and the expected manoeuvre in every scenario type.
TEST(Traffic, ExpectedBehaviourWithoutCollision)
{
  const auto vp = vehicle();
  for (const auto & name : trafficScenarioNames()) {
    for (int seed = 1; seed <= 3; ++seed) {
      const auto sc = makeTrafficScenario(name, seed);
      TrafficLoopConfig cfg;
      cfg.seed = static_cast<unsigned>(seed);
      const auto r = runTrafficLoop(sc, vp, FrenetPlannerConfig{}, cfg);
      EXPECT_EQ(r.collisions, 0) << name << " seed " << seed;
      switch (sc.expected) {
        case TrafficExpected::Overtake:
          EXPECT_TRUE(r.passed_lead) << "seed " << seed;
          EXPECT_EQ(r.failures, 0);
          break;
        case TrafficExpected::Follow:
          EXPECT_EQ(r.lane_changes, 0) << "seed " << seed;
          EXPECT_NEAR(r.mean_time_gap_following, 1.5, 0.2) << "seed " << seed;
          break;
        case TrafficExpected::CutIn:
          EXPECT_EQ(r.lane_changes, 0) << "seed " << seed;
          EXPECT_GT(r.min_gap, 2.0) << "seed " << seed;
          break;
        case TrafficExpected::HardBrake:
          EXPECT_EQ(r.lane_changes, 0) << "no squeezing into the platoon, seed " << seed;
          EXPECT_LT(r.final_speed, 0.1) << "seed " << seed;
          break;
      }
    }
  }
}

// The lateral-velocity significance gate stops noise from creating phantom lane changes: a car
// driving steadily in its lane is not predicted to leave it.
TEST(Traffic, GateSuppressesPhantomLaneChanges)
{
  std::vector<Eigen::Vector2d> wp;
  for (double x = 0; x <= 300.0; x += 5.0) {
    wp.emplace_back(x, 0.0);
  }
  av_core::ReferencePath ref(wp);
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.15);
  int worst_ungated = 0, worst_gated = 0;
  for (int trial = 0; trial < 50; ++trial) {
    av_prediction::KalmanTracker trk(av_prediction::MotionModel::CV, 1.0, 0.15);
    for (int k = 0; k <= 10; ++k) {   // 1 s of tracking a car going straight at 12 m/s
      if (k) {
        trk.predict(0.1);
      }
      trk.update(20.0 + 1.2 * k + noise(rng), 3.5 + noise(rng));
    }
    const auto ungated = av_prediction::predictLaneFollowing(trk, ref, 4.0, 0.1, 0.05, 2.0, 0.0);
    const auto gated = av_prediction::predictLaneFollowing(trk, ref, 4.0, 0.1, 0.05, 2.0, 2.0);
    worst_ungated += std::abs(ungated.back().pos.y() - 3.5) > 0.5;
    worst_gated += std::abs(gated.back().pos.y() - 3.5) > 0.5;
  }
  std::printf("[ info ] predicted lateral drift > 0.5 m: ungated %d/50, gated %d/50\n", worst_ungated, worst_gated);
  EXPECT_LT(worst_gated, worst_ungated);
  EXPECT_LE(worst_gated, 3);
}

// Planned emergency stop: with the hybrid risk-aware policy (shipped calibration), emergency stop enabled
// and braking-aware prediction, a hard-braking lead is handled with zero collisions and zero unplanned
// fallbacks (planner cycles without a trajectory).
//
// Phase 10 M3 correction: until then this test used WORST-CASE margins while its comment said hybrid, and
// asserted zero planner failures. The Phase 7 experiment itself logged worst-case planner failures in
// 149 of 180 hard-brake runs (docs/results/phase7_m3b_experiment.csv): while it passes the stopped lead in
// the adjacent lane, the inflated worst-case margin can leave no collision-free candidate for a cycle (the
// planned emergency stop takes over in the next one). The test failed on every build; it was found by the
// first full clean-checkout test run. Hybrid is now asserted as the comment always said; worst-case keeps
// the assertion that matters for it (no collision) and documents its failures.
namespace
{
std::shared_ptr<const av_risk::ManeuverCalibration> shippedCalibration()
{
  return std::make_shared<const av_risk::ManeuverCalibration>(av_risk::ManeuverCalibration::fromScales(
    {1.0, 2.0, 3.0, 4.0, 5.0, 6.0},
    {0.351349, 0.306271, 0.339481, 0.375745, 0.420196, 0.466378},
    {0.250903, 1.33686, 1.9269, 1.60806, 1.44098, 1.34645},
    {0.385688, 0.174754, 0.0736436, 0.0211795, 0.00781201, 0.00340264},
    {1.67953, 1.71949, 1.70925, 1.67822, 1.6402, 1.60467},
    {0.0967958, 0.0998192, 0.108965, 0.155871, 0.282922, 0.457342}));
}
}  // namespace

TEST(Traffic, PlannedEmergencyStopReplacesFallback)
{
  const auto vp = vehicle();
  FrenetPlannerConfig pc;   // the Phase 7 hybrid configuration (as in the experiment and in Gazebo)
  pc.dynamic_geometry = DynamicGeometry::Boxes;
  pc.margin_policy = MarginPolicy::RiskAware;
  pc.calibration = shippedCalibration();
  pc.risk_eps = 0.01;
  pc.max_lat_accel = 4.0;
  pc.terminal_brake_decel = 4.0;
  pc.rss_brake_min = 4.0;
  pc.rss_brake_max = 8.0;
  pc.emergency_stop = true;
  for (int seed = 1; seed <= 3; ++seed) {
    const auto sc = makeTrafficScenario("hard_brake", seed);
    TrafficLoopConfig cfg;
    cfg.seed = static_cast<unsigned>(seed);
    cfg.ca_when_braking = true;
    const auto r = runTrafficLoop(sc, vp, pc, cfg);
    EXPECT_EQ(r.collisions, 0) << "seed " << seed;
    EXPECT_EQ(r.failures, 0) << "seed " << seed;
  }
}

TEST(Traffic, WorstCaseMarginsAvoidCollisionButMayFailCycles)
{
  const auto vp = vehicle();
  FrenetPlannerConfig pc;
  pc.dynamic_geometry = DynamicGeometry::Boxes;
  pc.margin_policy = MarginPolicy::WorstCase;   // large margins: the most demanding case for the planner
  pc.emergency_stop = true;
  int failures = 0;
  for (int seed = 1; seed <= 2; ++seed) {
    const auto sc = makeTrafficScenario("hard_brake", seed);
    TrafficLoopConfig cfg;
    cfg.seed = static_cast<unsigned>(seed);
    cfg.ca_when_braking = true;
    const auto r = runTrafficLoop(sc, vp, pc, cfg);
    EXPECT_EQ(r.collisions, 0) << "seed " << seed;
    failures += r.failures;
  }
  RecordProperty("worst_case_planner_failures", failures);   // 1 on the reference build (seed 1)
  EXPECT_LE(failures, 5);   // a handful of single cycles, as in the experiment; not a stuck planner
}
