// Frenet local planner benchmark: seeded road scenarios, single planning cycle from the scenario's
// initial state. Each chosen trajectory is re-checked independently against the exact geometry.
//
//   ros2 run av_local_planning frenet_benchmark [--seeds N] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "av_local_planning/frenet_planner.hpp"
#include "av_local_planning/road_scenarios.hpp"
#include "trajectory_check.hpp"

using namespace av_local_planning;

namespace
{
double pct(std::vector<double> v, double q)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  const double i = q * (v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(i)), hi = static_cast<std::size_t>(std::ceil(i));
  return v[lo] + (i - lo) * (v[hi] - v[lo]);
}

bool behaviourOk(const RoadScenario & sc, const Candidate & c, const av_core::VehicleParams & vp)
{
  const auto & e = c.points.back();
  const int end_lane = sc.road.laneOf(e.d);
  switch (sc.expected) {
    case Expected::KeepLane:
      return end_lane == sc.ego_lane && std::abs(e.d - sc.road.laneCenter(end_lane)) <= 0.5 + 1e-9;
    case Expected::LaneChange:
      return end_lane != sc.ego_lane;
    case Expected::Stop:
      return e.s + (vp.length - vp.rear_overhang) < sc.obstacle_s;   // never passes the blockage
  }
  return false;
}
}  // namespace

int main(int argc, char ** argv)
{
  int n_seeds = 50;
  std::string csv_path = "frenet_benchmark.csv";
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
        "       %s --export SCENARIO SEED file.yaml   (road extended by 300 m for driving)\n",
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
  const FrenetPlannerConfig cfg;
  if (!export_name.empty()) {
    const RoadScenario sc = makeRoadScenario(export_name, export_seed, vp, 300.0);
    writeRoadScenarioYaml(sc, export_file);
    std::printf("wrote %s (%s, seed %d, road %.0f m, %zu obstacles)\n", export_file.c_str(),
      export_name.c_str(), export_seed, sc.road.ref.length(), sc.obstacles.size());
    return 0;
  }

  std::ofstream csv(csv_path);
  csv << "scenario,seed,success,behaviour_ok,valid,message,time_ms,candidates,kinematic_ok,"
    "collision_checked,d1,t_lat,t_lon,v1,stop,end_d,end_v,max_lat_accel,min_clearance,max_abs_accel,"
    "max_abs_jerk\n";

  struct Stats
  {
    int n{0}, ok{0}, beh{0}, invalid{0};
    std::vector<double> t, cand, kin, coll, alat, clr, jerk;
  };
  std::map<std::string, Stats> stats;

  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= n_seeds; ++seed) {
      const RoadScenario sc = makeRoadScenario(name, seed, vp);
      const auto grid = buildRoadGrid(sc.road, sc.obstacles);
      const av_core::DistanceMap dm(grid);
      FrenetPlanner planner(vp, sc.road, cfg);
      const auto r = planner.plan(sc.ego, dm, sc.obstacles, sc.target_speed, sc.preferred_lane);
      auto & st = stats[name];
      ++st.n;
      TrajCheck chk;
      bool beh = false;
      if (r.success) {
        ++st.ok;
        chk = checkTrajectory(r.best, sc, vp, cfg.max_lat_accel);
        beh = behaviourOk(sc, r.best, vp);
        st.beh += beh;
        if (!chk.violation.empty()) {
          ++st.invalid;
          std::fprintf(stderr, "INVALID %s seed %d: %s\n", name.c_str(), seed, chk.violation.c_str());
        }
        st.t.push_back(r.time_ms);
        st.cand.push_back(r.n_candidates);
        st.kin.push_back(r.n_kinematic_ok);
        st.coll.push_back(r.n_collision_checked);
        st.alat.push_back(chk.max_lat_accel);
        if (std::isfinite(chk.min_clearance)) {
          st.clr.push_back(chk.min_clearance);
        }
        st.jerk.push_back(chk.max_abs_jerk);
      } else {
        std::fprintf(stderr, "FAILED %s seed %d: %s\n", name.c_str(), seed, r.message.c_str());
      }
      const auto & b = r.best;
      const bool has = r.success && !b.points.empty();
      csv << name << ',' << seed << ',' << r.success << ',' << beh << ','
          << (r.success && chk.violation.empty()) << ",\"" << (chk.violation.empty() ? r.message : chk.violation)
          << "\"," << r.time_ms << ',' << r.n_candidates << ',' << r.n_kinematic_ok << ','
          << r.n_collision_checked << ',' << b.d1 << ',' << b.t_lat << ',' << b.t_lon << ',' << b.v1 << ','
          << b.stop << ',' << (has ? b.points.back().d : NAN) << ',' << (has ? b.points.back().v : NAN) << ','
          << chk.max_lat_accel << ',' << chk.min_clearance << ',' << chk.max_abs_accel << ','
          << chk.max_abs_jerk << '\n';
    }
  }

  std::printf("\n%-13s %8s %8s %5s %8s %8s %6s %5s %5s %9s %9s %9s\n", "scenario", "solved", "behav",
    "inv", "t_med", "t_p95", "cand", "kin", "coll", "alat_max", "clr_min", "jerk_med");
  for (const auto & name : roadScenarioNames()) {
    const auto & st = stats[name];
    std::printf("%-13s %4d/%-3d %4d/%-3d %5d %8.2f %8.2f %6.0f %5.0f %5.0f %9.2f %9.2f %9.2f\n",
      name.c_str(), st.ok, st.n, st.beh, st.n, st.invalid, pct(st.t, 0.5), pct(st.t, 0.95),
      pct(st.cand, 0.5), pct(st.kin, 0.5), pct(st.coll, 0.5),
      st.alat.empty() ? NAN : *std::max_element(st.alat.begin(), st.alat.end()),
      st.clr.empty() ? NAN : *std::min_element(st.clr.begin(), st.clr.end()), pct(st.jerk, 0.5));
  }
  std::printf("\nt in ms; cand/kin/coll = median candidates / kinematically feasible / collision-checked;\n"
    "alat_max = worst lateral acceleration [m/s^2] (limit %.1f); clr_min = smallest exact clearance\n"
    "to an obstacle [m]; jerk_med = median of max |jerk| [m/s^3].\nCSV written to %s\n",
    cfg.max_lat_accel, csv_path.c_str());
  return 0;
}
