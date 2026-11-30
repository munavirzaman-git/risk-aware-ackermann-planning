// Traffic benchmark: closed loop (10 Hz, ideal tracking) with scripted moving traffic, Kalman tracking
// and lane-following prediction. One CSV row per run; summary per scenario.
//
//   ros2 run av_local_planning traffic_benchmark [--seeds N] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "av_local_planning/traffic.hpp"

using namespace av_local_planning;

namespace
{
double med(std::vector<double> v)
{
  v.erase(std::remove_if(v.begin(), v.end(), [](double x) {return !std::isfinite(x);}), v.end());
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
double mn(const std::vector<double> & v)
{
  double m = INFINITY;
  for (double x : v) {
    m = std::min(m, x);
  }
  return m;
}
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 50;
  std::string csv_path = "traffic_benchmark.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--export") && i + 3 < argc) {
      const std::string name = argv[i + 1], file = argv[i + 3];
      const int seed = std::atoi(argv[i + 2]);
      writeTrafficScenarioYaml(makeTrafficScenario(name, seed), file);
      std::printf("wrote %s (%s, seed %d)\n", file.c_str(), name.c_str(), seed);
      return 0;
    }
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--csv file.csv]\n       %s --export SCENARIO SEED file.yaml\n",
        argv[0], argv[0]);
      return 2;
    }
  }
  av_core::VehicleParams vp;   // must match av_core/config/vehicle_params.yaml
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  vp.validate();
  const FrenetPlannerConfig pcfg;

  std::ofstream csv(csv_path);
  csv << "scenario,seed,collisions,failures,degraded,lane_changes,passed_lead,min_clearance,min_gap,"
    "min_time_gap,min_ttc,rss_violation_frac,mean_time_gap_following,max_lat_accel,max_abs_accel,"
    "final_speed,plan_time_p95_ms\n";
  std::printf("\n%-18s %6s %5s %5s %5s %6s %6s %7s %7s %6s %6s %7s %6s\n", "scenario", "ok", "coll",
    "fail", "degr", "lanes", "passed", "clr_min", "gap_min", "ttcmin", "rss%", "tg_foll", "t95");
  for (const auto & name : trafficScenarioNames()) {
    int ok = 0, coll = 0, fail = 0, passed = 0;
    std::vector<double> degr, lanes, clr, gap, ttc, rss, tg, t95;
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeTrafficScenario(name, seed);
      TrafficLoopConfig cfg;
      cfg.seed = static_cast<unsigned>(seed);
      const auto r = runTrafficLoop(sc, vp, pcfg, cfg);
      ok += r.collisions == 0;
      coll += r.collisions;
      fail += r.failures;
      passed += r.passed_lead;
      degr.push_back(r.degraded);
      lanes.push_back(r.lane_changes);
      clr.push_back(r.min_clearance);
      gap.push_back(r.min_gap);
      ttc.push_back(r.min_ttc);
      rss.push_back(100.0 * r.rss_violation_frac);
      tg.push_back(r.mean_time_gap_following);
      t95.push_back(r.plan_time_p95_ms);
      csv << name << ',' << seed << ',' << r.collisions << ',' << r.failures << ',' << r.degraded << ','
          << r.lane_changes << ',' << r.passed_lead << ',' << r.min_clearance << ',' << r.min_gap << ','
          << r.min_time_gap << ',' << r.min_ttc << ',' << r.rss_violation_frac << ','
          << r.mean_time_gap_following << ',' << r.max_lat_accel << ',' << r.max_abs_accel << ','
          << r.final_speed << ',' << r.plan_time_p95_ms << '\n';
    }
    std::printf("%-18s %3d/%-2d %5d %5d %5.0f %6.0f %3d/%-2d %7.2f %7.2f %6.2f %6.0f %7.2f %6.1f\n",
      name.c_str(), ok, seeds, coll, fail, med(degr), med(lanes), passed, seeds, mn(clr), mn(gap), mn(ttc),
      med(rss), med(tg), med(t95));
  }
  std::printf("\nok = runs without collision; coll/fail = totals; degr, lanes, rss%%, tg_foll (time gap while\n"
    "steadily following, target 1.5 s), t95 [ms] = medians; clr_min/gap_min [m], ttcmin [s] = worst run.\n"
    "CSV written to %s\n", csv_path.c_str());
  return 0;
}
