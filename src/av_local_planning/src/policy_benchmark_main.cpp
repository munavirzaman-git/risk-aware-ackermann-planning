// Phase 7: closed-loop comparison of the margin policies on the moving-traffic scenarios.
//   nominal    Phase 5 margins (0.5 m, 1.0 s time-gap floor)
//   worstcase  fixed large margins (1.5 m, 2.0 s)
//   risk_raw   hybrid risk-aware with the raw predicted covariance
//   risk_hyb   hybrid risk-aware: RSS (onset) + chance-constrained margins with the onset-excluded,
//              manoeuvre-conditioned calibration and the lane-keeping lateral cap
// All policies use the exact box geometry, the planned emergency stop and the same perception
// (lane-following CV; lane-following CA for vehicles with braking evidence). The calibration is fitted
// on the Phase 5 prediction generators (seeds 1-25), which are independent of these traffic scenarios.
//
//   ros2 run av_local_planning policy_benchmark [--seeds N] [--eps 0.01] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "av_local_planning/traffic.hpp"
#include "av_risk/calibration_data.hpp"

using namespace av_local_planning;

int main(int argc, char ** argv)
{
  int seeds = 10;
  double eps = 0.01;
  std::string csv_path = "policy_benchmark.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--eps") && i + 1 < argc) {
      eps = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--eps 0.01] [--csv file.csv]\n", argv[0]);
      return 2;
    }
  }
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  std::fprintf(stderr, "fitting calibration (prediction generators, seeds 1-25)...\n");
  auto cal = std::make_shared<const av_risk::ManeuverCalibration>(
    av_risk::fitManeuverCalibration(1, 25, 0.98, true, true, true));
  struct Policy
  {
    std::string name;
    FrenetPlannerConfig cfg;
  };
  std::vector<Policy> pol(4);
  for (auto & p : pol) {   // identical for all policies: geometry, planned emergency stop
    p.cfg.dynamic_geometry = DynamicGeometry::Boxes;
    p.cfg.risk_eps = eps;
    p.cfg.emergency_stop = true;
  }
  pol[0].name = "nominal";
  pol[1].name = "worstcase";
  pol[1].cfg.margin_policy = MarginPolicy::WorstCase;
  pol[2].name = "risk_raw";
  pol[2].cfg.margin_policy = MarginPolicy::RiskAware;
  pol[3].name = "risk_hyb";
  pol[3].cfg.margin_policy = MarginPolicy::RiskAware;
  pol[3].cfg.calibration = cal;
  std::ofstream csv(csv_path);
  csv << "scenario,policy,seed,collisions,failures,emergency,degraded,lane_changes,passed_lead,min_clearance,"
    "min_gap,min_ttc,rss_violation_frac,distance,mean_speed,max_abs_jerk,plan_time_p95_ms\n";
  std::printf("\n%-18s %-10s %5s %5s %5s %5s %6s %7s %8s %7s %8s %7s\n", "scenario", "policy", "coll", "fail",
    "emer", "degr", "passed", "gap_min", "ttc_min", "rss%", "dist", "t95");
  for (const auto & name : trafficScenarioNames()) {
    for (const auto & p : pol) {
      int coll = 0, fail = 0, emer = 0, degr = 0, passed = 0;
      double gap = INFINITY, ttc = INFINITY, rss = 0, dist = 0, t95 = 0;
      for (int seed = 1; seed <= seeds; ++seed) {
        const auto sc = makeTrafficScenario(name, seed);
        TrafficLoopConfig c;
        c.seed = static_cast<unsigned>(seed);
        c.ca_when_braking = true;   // perception: same for every policy
        const auto r = runTrafficLoop(sc, vp, p.cfg, c);
        coll += r.collisions;
        fail += r.failures;
        emer += r.emergency;
        degr += r.degraded;
        passed += r.passed_lead;
        gap = std::min(gap, r.min_gap);
        ttc = std::min(ttc, r.min_ttc);
        rss += 100.0 * r.rss_violation_frac / seeds;
        dist += r.distance / seeds;
        t95 = std::max(t95, r.plan_time_p95_ms);
        csv << name << ',' << p.name << ',' << seed << ',' << r.collisions << ',' << r.failures << ','
            << r.emergency << ','
            << r.degraded << ',' << r.lane_changes << ',' << r.passed_lead << ',' << r.min_clearance << ','
            << r.min_gap << ',' << r.min_ttc << ',' << r.rss_violation_frac << ',' << r.distance << ','
            << r.mean_speed << ',' << r.max_abs_jerk << ',' << r.plan_time_p95_ms << '\n';
      }
      std::printf("%-18s %-10s %5d %5d %5d %5d %3d/%-2d %7.2f %8.2f %7.1f %8.1f %7.1f\n", name.c_str(),
        p.name.c_str(), coll, fail, emer, degr, passed, seeds, gap, ttc, rss, dist, t95);
    }
  }
  std::printf("\ncoll/fail/emer/degr = totals (fail = no plan, fallback braking; emer = planned emergency stop);\ngap_min [m], ttc_min [s] =\n"
    "worst run; rss%% = mean share of lead-vehicle steps violating RSS; dist = mean progress [m];\n"
    "t95 = worst p95 planning time [ms]. CSV written to %s\n", csv_path.c_str());
  return 0;
}
