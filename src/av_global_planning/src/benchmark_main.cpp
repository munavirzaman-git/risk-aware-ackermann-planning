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
#include "av_global_planning/smoother.hpp"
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
  std::string export_name, export_file;
  int export_seed = 0;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--export") && i + 3 < argc) {
      export_name = argv[++i];
      export_seed = std::atoi(argv[++i]);
      export_file = argv[++i];
    } else if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      n_seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--csv file.csv]\n"
        "       %s --export SCENARIO SEED file.yaml   (scenario: parking, narrow_passage, u_turn,"
        " random_obstacles)\n", argv[0], argv[0]);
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

  if (!export_name.empty()) {
    // Export one scenario for ROS/Gazebo and print the library's own plan for later comparison.
    const Scenario s = makeScenario(export_name, export_seed, vp);
    writeScenarioYaml(s, export_file);
    HybridAStar planner(vp, HybridAStarConfig{});
    const PlanResult r = planner.plan(av_core::DistanceMap(s.grid), s.start, s.goal);
    std::printf("wrote %s\nlibrary plan: success=%d length=%.6f m gears=%d expansions=%d "
      "points=%zu time=%.1f ms\n", export_file.c_str(), r.success, r.length, r.gear_switches,
      r.expansions, r.path.size(), r.time_ms);
    return r.success ? 0 : 1;
  }

  std::vector<Variant> variants;
  {
    HybridAStarConfig base;                 // max heuristic, exact collision refinement, smoothing
    variants.push_back({"default", base});
    HybridAStarConfig c = base;
    c.exact_collision = false;              // M2 collision model (circles only), for comparison
    variants.push_back({"circles_only", c});
    c = base;
    c.heuristic_weight = 1.5;
    variants.push_back({"w1.5", c});
  }
  const double max_steer_rate = 0.6;        // [rad/s] vehicle_params.yaml

  std::ofstream csv(csv_path);
  csv << "scenario,seed,variant,success,valid,raw_valid,message,time_ms,heuristic_ms,expansions,"
    "nodes,length_m,raw_length_m,gear_switches,analytic,segments,reverted,"
    "dkappa_ds_raw,dkappa_ds_smooth,steer_speed_raw,steer_speed_smooth\n";

  struct Stats
  {
    int n{0}, ok{0}, invalid{0}, raw_invalid{0}, segments{0}, reverted{0};
    std::vector<double> t, exp, len, gears, dk_raw, dk_sm, v_raw, v_sm;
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
        std::string violation, raw_violation;
        PathQuality q_raw, q_sm;
        if (r.success) {
          violation = checkPath(r, s, vp, planner.kappaMax());
          PlanResult raw = r;
          raw.path = r.raw_path;
          raw_violation = checkPath(raw, s, vp, planner.kappaMax());
          q_raw = pathQuality(r.raw_path, vp.wheelbase, max_steer_rate);
          q_sm = pathQuality(r.path, vp.wheelbase, max_steer_rate);
        }
        const bool valid = r.success && violation.empty();
        const bool raw_valid = r.success && raw_violation.empty();
        auto & st = stats[{sname, v.name}];
        ++st.n;
        if (r.success) {
          ++st.ok;
          solved_by_any[sname].insert(seed);
          st.t.push_back(r.time_ms);
          st.exp.push_back(r.expansions);
          st.len.push_back(r.length);
          st.gears.push_back(r.gear_switches);
          st.segments += r.smoothed_segments;
          st.reverted += r.reverted_segments;
          st.dk_raw.push_back(q_raw.max_abs_dkappa_ds);
          st.dk_sm.push_back(q_sm.max_abs_dkappa_ds);
          st.v_raw.push_back(q_raw.steer_feasible_speed);
          st.v_sm.push_back(q_sm.steer_feasible_speed);
          if (!valid) {
            ++st.invalid;
            std::fprintf(stderr, "INVALID PATH %s seed %d %s: %s\n", sname.c_str(), seed,
              v.name.c_str(), violation.c_str());
          }
          if (!raw_valid) {
            ++st.raw_invalid;
            std::fprintf(stderr, "INVALID RAW PATH %s seed %d %s: %s\n", sname.c_str(), seed,
              v.name.c_str(), raw_violation.c_str());
          }
        }
        csv << sname << ',' << seed << ',' << v.name << ',' << r.success << ',' << valid << ','
            << raw_valid << ",\"" << (violation.empty() ? r.message : violation) << "\","
            << r.time_ms << ',' << r.heuristic_ms << ',' << r.expansions << ',' << r.nodes << ','
            << r.length << ',' << (r.raw_path.empty() ? 0.0 : r.raw_path.back().s) << ','
            << r.gear_switches << ',' << r.analytic << ',' << r.smoothed_segments << ','
            << r.reverted_segments << ',' << q_raw.max_abs_dkappa_ds << ','
            << q_sm.max_abs_dkappa_ds << ',' << q_raw.steer_feasible_speed << ','
            << q_sm.steer_feasible_speed << '\n';
      }
    }
    std::fprintf(stderr, "finished %s\n", sname.c_str());
  }

  std::printf("\n%-17s %-13s %8s %5s %5s %8s %8s %6s %7s %15s %15s\n", "scenario", "variant",
    "solved", "inv", "rawinv", "t_med", "t_p95", "gears", "revert", "dk/ds raw>sm", "v_steer raw>sm");
  for (const auto & sname : scenarioNames()) {
    for (const auto & v : variants) {
      const auto & st = stats[{sname, v.name}];
      std::printf("%-17s %-13s %4d/%-3d %5d %6d %8.1f %8.1f %6.1f %6.0f%% %6.2f > %-6.2f %6.2f > %-6.2f\n",
        sname.c_str(), v.name.c_str(), st.ok, st.n, st.invalid, st.raw_invalid,
        percentile(st.t, 0.5), percentile(st.t, 0.95), percentile(st.gears, 0.5),
        st.segments ? 100.0 * st.reverted / st.segments : 0.0,
        percentile(st.dk_raw, 0.5), percentile(st.dk_sm, 0.5),
        percentile(st.v_raw, 0.5), percentile(st.v_sm, 0.5));
    }
    std::printf("%-17s solved by at least one variant: %zu/%d\n", sname.c_str(),
      solved_by_any[sname].size(), n_seeds);
  }
  std::printf("\nmedians; dk/ds = max |dkappa/ds| while moving [1/m^2]; v_steer = speed [m/s] at which\n"
    "the 0.6 rad/s steering-rate limit can follow the path's curvature changes.\n");
  std::printf("\nCSV written to %s\n", csv_path.c_str());
  return 0;
}
