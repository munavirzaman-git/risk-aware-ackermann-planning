// Phase 6 M2: refines the same planning cycles as `dump_cases` (same scenarios, seeds and sampling,
// deterministic) with the C++ TrajectoryRefiner and writes one CSV row per cycle, so that
// scripts/compare_cpp_python.py can compare C++ and Python solutions case by case.
//
//   ros2 run av_trajectory_optimization refine_compare [--seeds N] [--every K] [--out file.csv]
//
// Columns: run,t,status,objective,solve_ms,iterations,x,y,v,delta,a,delta_dot (arrays ';'-separated)

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "av_local_planning/closed_loop.hpp"
#include "av_local_planning/road_scenarios.hpp"
#include "av_local_planning/traffic.hpp"
#include "av_trajectory_optimization/trajectory_refiner.hpp"

using namespace av_local_planning;
using av_trajectory_optimization::RefineInput;
using av_trajectory_optimization::TrajectoryRefiner;

namespace
{
std::string join(const std::vector<double> & v)
{
  std::ostringstream os;
  os.precision(12);
  for (std::size_t i = 0; i < v.size(); ++i) {
    os << (i ? ";" : "") << v[i];
  }
  return os.str();
}
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 5, every = 5;
  std::string out = "phase6_m2_cpp.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--every") && i + 1 < argc) {
      every = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) {
      out = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--every K] [--out file.csv]\n", argv[0]);
      return 2;
    }
  }
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  av_trajectory_optimization::RefinerConfig rcfg;
  rcfg.jerk_as_input = false;   // v1: the formulation of the Python prototype (M1/M2 cross-check)
  const TrajectoryRefiner refiner(rcfg);
  std::ofstream f(out);
  f << "run,t,status,objective,solve_ms,iterations,x,y,v,delta,a,delta_dot\n";
  int cases = 0;
  auto record = [&](const std::string & run, const PlanRecord & rec) {
      RefineInput in;
      for (const auto & p : rec.chosen->points) {
        in.x.push_back(p.x);
        in.y.push_back(p.y);
        in.yaw.push_back(p.yaw);
        in.v.push_back(p.v);
        in.a.push_back(p.a);
        in.kappa.push_back(p.kappa);
      }
      const auto r = refiner.refine(in);
      f << run << ',' << rec.t << ',' << r.status << ',' << r.objective << ',' << r.solve_ms << ','
        << r.iterations << ',' << join(r.x) << ',' << join(r.y) << ',' << join(r.v) << ','
        << join(r.delta) << ',' << join(r.a) << ',' << join(r.delta_dot) << '\n';
      ++cases;
    };
  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeRoadScenario(name, seed, vp, 300.0);
      const std::string run = name + "_" + std::to_string(seed);
      ClosedLoopConfig cl;
      int n = 0;
      cl.on_plan = [&](const PlanRecord & rec) {
          if (n++ % every == 0) {
            record(run, rec);
          }
        };
      runClosedLoop(sc, vp, FrenetPlannerConfig{}, cl);
    }
  }
  for (const auto & name : trafficScenarioNames()) {
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeTrafficScenario(name, seed);
      const std::string run = name + "_" + std::to_string(seed);
      TrafficLoopConfig cfg;
      cfg.seed = static_cast<unsigned>(seed);
      int n = 0;
      cfg.on_plan = [&](const PlanRecord & rec) {
          if (n++ % every == 0) {
            record(run, rec);
          }
        };
      runTrafficLoop(sc, vp, FrenetPlannerConfig{}, cfg);
    }
  }
  std::printf("refined %d cases in C++, written to %s\n", cases, out.c_str());
  return 0;
}
