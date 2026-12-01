// Phase 6 M3: closed-loop effect of trajectory refinement. Every drive (static road scenarios and
// moving-traffic scenarios, 10 Hz replanning from the previous plan, ideal tracking) is run twice,
// without and with refinement (refine -> planner's own validate -> else the sampled candidate).
// Comfort is measured on the EXECUTED motion, safety with exact geometry.
//
// Modes: sampled (Phase 5 planner), refined (every cycle), triggered (only candidates whose peak jerk
// exceeds --trigger-jerk, default 3 m/s^3).
//
//   ros2 run av_trajectory_optimization refine_closed_loop [--seeds N] [--trigger-jerk J] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "av_local_planning/closed_loop.hpp"
#include "av_local_planning/road_scenarios.hpp"
#include "av_local_planning/traffic.hpp"
#include "av_trajectory_optimization/refinement.hpp"

using namespace av_local_planning;
using namespace av_trajectory_optimization;

namespace
{
struct Run
{
  std::string scenario, mode;
  int seed{0};
  int collisions{0}, failures{0};
  double max_jerk{0}, rms_jerk{0}, max_sr{0}, rms_sr{0}, max_ay{0}, min_clear{INFINITY};
  int attempted{0}, accepted{0};
  std::vector<double> solve_ms;
};
double med(std::vector<double> v)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
double pct(std::vector<double> v, double q)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(q * (v.size() - 1))];
}
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 5;
  double trigger_jerk = 3.0;
  std::string csv_path = "refine_closed_loop.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--trigger-jerk") && i + 1 < argc) {
      trigger_jerk = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--trigger-jerk J] [--csv file.csv]\n", argv[0]);
      return 2;
    }
  }
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  const TrajectoryRefiner refiner;
  std::map<std::string, int> reasons;
  std::vector<Run> runs;
  auto hook = [&](Run & run, double thr) {
      return [&run, &refiner, &reasons, thr](const PlanRecord & rec, std::vector<TrajPoint> & out) {
               const auto o = refineAndValidate(refiner, rec, out, thr);
               if (o.reason == "smooth candidate (not refined)") {
                 return false;
               }
               if (o.attempted) {
                 ++run.attempted;
                 run.solve_ms.push_back(o.solve_ms);
               }
               if (o.accepted) {
                 ++run.accepted;
               } else {
                 ++reasons[o.reason];
               }
               return o.accepted;
             };
    };
  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeRoadScenario(name, seed, vp, 300.0);
      for (const std::string mode : {"sampled", "refined", "triggered"}) {
        Run run;
        run.scenario = name;
        run.mode = mode;
        run.seed = seed;
        ClosedLoopConfig cl;
        if (mode != "sampled") {
          cl.post_process = hook(run, mode == "triggered" ? trigger_jerk : 0.0);
        }
        const auto r = runClosedLoop(sc, vp, FrenetPlannerConfig{}, cl);
        run.collisions = r.collisions;
        run.failures = r.failures;
        run.max_jerk = r.max_abs_jerk;
        run.rms_jerk = r.rms_jerk;
        run.max_sr = r.max_steer_rate;
        run.rms_sr = r.rms_steer_rate;
        run.max_ay = r.max_lat_accel;
        run.min_clear = sc.obstacles.empty() ? NAN : r.min_clearance;
        runs.push_back(run);
      }
    }
  }
  for (const auto & name : trafficScenarioNames()) {
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeTrafficScenario(name, seed);
      for (const std::string mode : {"sampled", "refined", "triggered"}) {
        Run run;
        run.scenario = name;
        run.mode = mode;
        run.seed = seed;
        TrafficLoopConfig cfg;
        cfg.seed = static_cast<unsigned>(seed);
        if (mode != "sampled") {
          cfg.post_process = hook(run, mode == "triggered" ? trigger_jerk : 0.0);
        }
        const auto r = runTrafficLoop(sc, vp, FrenetPlannerConfig{}, cfg);
        run.collisions = r.collisions;
        run.failures = r.failures;
        run.max_jerk = r.max_abs_jerk;
        run.rms_jerk = r.rms_jerk;
        run.max_sr = r.max_steer_rate;
        run.rms_sr = r.rms_steer_rate;
        run.max_ay = r.max_lat_accel;
        run.min_clear = r.min_clearance;
        runs.push_back(run);
      }
    }
  }
  std::ofstream csv(csv_path);
  csv << "scenario,mode,seed,collisions,failures,max_jerk,rms_jerk,max_steer_rate,rms_steer_rate,"
    "max_lat_accel,min_clearance,attempted,accepted,solve_ms_p95\n";
  for (const auto & r : runs) {
    csv << r.scenario << ',' << r.mode << ',' << r.seed << ',' << r.collisions << ',' << r.failures << ','
        << r.max_jerk << ',' << r.rms_jerk << ',' << r.max_sr << ',' << r.rms_sr << ',' << r.max_ay << ','
        << r.min_clear << ',' << r.attempted << ',' << r.accepted << ',' << pct(r.solve_ms, 0.95) << '\n';
  }
  std::printf("\n%-18s %-9s %5s %5s %9s %9s %9s %8s %8s %7s %8s\n", "scenario", "mode", "coll", "fail",
    "jerk_max", "jerk_rms", "sr_rms", "ay_max", "clr_min", "refined", "t95_ms");
  std::vector<std::string> names = roadScenarioNames();
  for (const auto & n : trafficScenarioNames()) {
    names.push_back(n);
  }
  for (const auto & name : names) {
    for (const std::string mode : {"sampled", "refined", "triggered"}) {
      int coll = 0, fail = 0, att = 0, acc = 0;
      std::vector<double> mj, rj, rs, ay, t;
      double clr = INFINITY;
      for (const auto & r : runs) {
        if (r.scenario != name || r.mode != mode) {
          continue;
        }
        coll += r.collisions;
        fail += r.failures;
        att += r.attempted;
        acc += r.accepted;
        mj.push_back(r.max_jerk);
        rj.push_back(r.rms_jerk);
        rs.push_back(r.rms_sr);
        ay.push_back(r.max_ay);
        if (std::isfinite(r.min_clear)) {
          clr = std::min(clr, r.min_clear);
        }
        t.insert(t.end(), r.solve_ms.begin(), r.solve_ms.end());
      }
      char accs[24] = "-";
      if (mode != "sampled" && att) {
        std::snprintf(accs, sizeof(accs), "%d/%d", acc, att);
      }
      std::printf("%-18s %-9s %5d %5d %9.2f %9.3f %9.4f %8.2f %8.2f %7s %8.1f\n", name.c_str(), mode.c_str(),
        coll, fail, med(mj), med(rj), med(rs), *std::max_element(ay.begin(), ay.end()), clr, accs,
        mode != "sampled" ? pct(t, 0.95) : NAN);
    }
  }
  std::printf("\njerk_max/jerk_rms [m/s^3], sr_rms [rad/s] = medians over runs of the EXECUTED motion;\n"
    "ay_max [m/s^2] = worst run; clr_min [m] = smallest exact clearance; refined = accepted/attempted\n"
    "refinements (accepted = passed the planner's own checks); t95 = refinement solve time p95.\nRejected:");
  for (const auto & [k, v] : reasons) {
    std::printf(" [%s]=%d", k.c_str(), v);
  }
  std::printf("\nCSV written to %s\n", csv_path.c_str());
  return 0;
}
