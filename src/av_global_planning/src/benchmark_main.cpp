// Hybrid A* benchmark: randomised scenarios x planner variants, writes one CSV row per plan and
// prints a summary. Every successful path is re-checked against the exact obstacle geometry.
//
//   ros2 run av_global_planning hybrid_astar_benchmark [--seeds N] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "av_global_planning/hybrid_astar.hpp"
#include "av_global_planning/scenarios.hpp"
#include "path_check.hpp"

using namespace av_global_planning;

namespace
{
struct Variant
{
  std::string name;
  HybridAStarConfig cfg;
};

double percentile(std::vector<double> v, double q)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  const double idx = q * (v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(idx));
  const auto hi = static_cast<std::size_t>(std::ceil(idx));
  return v[lo] + (idx - lo) * (v[hi] - v[lo]);
}
}  // namespace

int main(int argc, char ** argv)
{
  int n_seeds = 50;
  std::string csv_path = "hybrid_astar_benchmark.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      n_seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--csv file.csv]\n", argv[0]);
      return 2;
    }
  }

  // Vehicle geometry: must match av_core/config/vehicle_params.yaml.
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  vp.validate();

  std::vector<Variant> variants;
  {
    HybridAStarConfig base;
    variants.push_back({"max", base});
    HybridAStarConfig c = base;
    c.heuristic = Heuristic::ReedsShepp;
    variants.push_back({"rs_only", c});
    c = base;
    c.heuristic = Heuristic::Grid;
    variants.push_back({"grid_only", c});
    c = base;
    c.heuristic_weight = 1.5;
    variants.push_back({"max_w1.5", c});
    c = base;
    c.collision_circles = 6;
    variants.push_back({"max_6circles", c});
  }

  std::ofstream csv(csv_path);
  csv << "scenario,seed,variant,success,valid,message,time_ms,heuristic_ms,expansions,nodes,"
    "length_m,gear_switches,analytic\n";

  struct Stats
  {
    int n{0}, ok{0}, invalid{0};
    std::vector<double> t, exp, len, gears;
  };
  std::map<std::pair<std::string, std::string>, Stats> stats;
  std::map<std::string, std::set<int>> solved_by_any;

  for (const auto & sname : scenarioNames()) {
    for (int seed = 1; seed <= n_seeds; ++seed) {
      const Scenario s = makeScenario(sname, seed, vp);
      const av_core::DistanceMap dm(s.grid);
      for (const auto & v : variants) {
        HybridAStar planner(vp, v.cfg);
        const PlanResult r = planner.plan(dm, s.start, s.goal);
        const std::string violation = r.success ? checkPath(r, s, vp, planner.kappaMax()) : "";
        const bool valid = r.success && violation.empty();
        auto & st = stats[{sname, v.name}];
        ++st.n;
        if (r.success) {
          ++st.ok;
          solved_by_any[sname].insert(seed);
          st.t.push_back(r.time_ms);
          st.exp.push_back(r.expansions);
          st.len.push_back(r.length);
          st.gears.push_back(r.gear_switches);
          if (!valid) {
            ++st.invalid;
            std::fprintf(stderr, "INVALID PATH %s seed %d %s: %s\n", sname.c_str(), seed,
              v.name.c_str(), violation.c_str());
          }
        }
        csv << sname << ',' << seed << ',' << v.name << ',' << r.success << ',' << valid << ",\""
            << (violation.empty() ? r.message : violation) << "\"," << r.time_ms << ','
            << r.heuristic_ms << ',' << r.expansions << ',' << r.nodes << ',' << r.length << ','
            << r.gear_switches << ',' << r.analytic << '\n';
      }
    }
    std::fprintf(stderr, "finished %s\n", sname.c_str());
  }

  std::printf("\n%-17s %-13s %8s %8s %9s %9s %9s %9s %7s\n", "scenario", "variant", "solved",
    "invalid", "t_med_ms", "t_p95_ms", "exp_med", "len_med", "gears");
  for (const auto & sname : scenarioNames()) {
    for (const auto & v : variants) {
      const auto & st = stats[{sname, v.name}];
      std::printf("%-17s %-13s %4d/%-3d %8d %9.1f %9.1f %9.0f %9.1f %7.1f\n", sname.c_str(),
        v.name.c_str(), st.ok, st.n, st.invalid, percentile(st.t, 0.5), percentile(st.t, 0.95),
        percentile(st.exp, 0.5), percentile(st.len, 0.5), percentile(st.gears, 0.5));
    }
    std::printf("%-17s solved by at least one variant: %zu/%d\n", sname.c_str(),
      solved_by_any[sname].size(), n_seeds);
  }
  std::printf("\nCSV written to %s\n", csv_path.c_str());
  return 0;
}
