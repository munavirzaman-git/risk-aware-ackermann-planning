// Closed-loop replanning benchmark (10 Hz, ideal tracking): scenarios x seeds x {replanning start
// policy} x {localisation noise}. Writes one CSV row per run and prints a summary.
//
//   ros2 run av_local_planning frenet_closed_loop [--seeds N] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include "av_local_planning/closed_loop.hpp"

using namespace av_local_planning;

namespace
{
double med(std::vector<double> v)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
}  // namespace

int main(int argc, char ** argv)
{
  int n_seeds = 50;
  std::string csv_path = "frenet_closed_loop.csv";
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
  av_core::VehicleParams vp;   // must match av_core/config/vehicle_params.yaml
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  vp.validate();
  const FrenetPlannerConfig pcfg;

  std::ofstream csv(csv_path);
  csv << "policy,noise_m,scenario,seed,completed,collisions,failures,lane_changes,decision_flips,"
    "accel_sign_changes,resets,max_plan_jump,median_plan_jump,max_lat_accel,max_abs_accel,max_abs_jerk,"
    "max_steer_rate,min_clearance,final_speed,final_d,final_s,plan_time_p95_ms,message\n";

  struct Stats
  {
    int n{0}, ok{0}, coll{0}, fail{0};
    std::vector<double> flips, lc, jump, alat, steer, jerk, clr, vend, tp95;
  };
  std::map<std::tuple<std::string, double, std::string>, Stats> stats;
  const std::vector<std::pair<std::string, bool>> policies{{"plan", true}, {"measurement", false}};
  const std::vector<double> noises{0.0, 0.05};

  for (const auto & [pname, from_plan] : policies) {
    for (double noise : noises) {
      for (const auto & name : roadScenarioNames()) {
        for (int seed = 1; seed <= n_seeds; ++seed) {
          const auto sc = makeRoadScenario(name, seed, vp, 300.0);
          ClosedLoopConfig cl;
          cl.start_from_plan = from_plan;
          cl.noise_lateral = noise;
          cl.noise_heading = 0.1 * noise;
          cl.seed = static_cast<unsigned>(seed);
          const auto r = runClosedLoop(sc, vp, pcfg, cl);
          auto & st = stats[{pname, noise, name}];
          ++st.n;
          const bool ok = r.completed && r.collisions == 0;
          st.ok += ok;
          st.coll += r.collisions;
          st.fail += r.failures;
          st.flips.push_back(r.decision_flips);
          st.lc.push_back(r.lane_changes);
          st.jump.push_back(r.max_plan_jump);
          st.alat.push_back(r.max_lat_accel);
          st.steer.push_back(r.max_steer_rate);
          st.jerk.push_back(r.max_abs_jerk);
          if (std::isfinite(r.min_clearance)) {
            st.clr.push_back(r.min_clearance);
          }
          st.vend.push_back(r.final_speed);
          st.tp95.push_back(r.plan_time_p95_ms);
          csv << pname << ',' << noise << ',' << name << ',' << seed << ',' << r.completed << ','
              << r.collisions << ',' << r.failures << ',' << r.lane_changes << ',' << r.decision_flips << ','
              << r.accel_sign_changes << ',' << r.resets << ',' << r.max_plan_jump << ','
              << r.median_plan_jump << ',' << r.max_lat_accel << ',' << r.max_abs_accel << ','
              << r.max_abs_jerk << ',' << r.max_steer_rate << ',' << r.min_clearance << ','
              << r.final_speed << ',' << r.final_d << ',' << r.final_s << ',' << r.plan_time_p95_ms
              << ",\"" << r.message << "\"\n";
        }
      }
      std::fprintf(stderr, "finished policy=%s noise=%.2f\n", pname.c_str(), noise);
    }
  }

  std::printf("\n%-11s %5s %-13s %7s %4s %4s %5s %5s %7s %6s %6s %6s %6s %6s\n", "policy", "noise",
    "scenario", "ok", "coll", "fail", "flips", "lanes", "jump", "alat", "steer", "jerk", "clr", "t95");
  for (const auto & [pname, from_plan] : policies) {
    (void)from_plan;
    for (double noise : noises) {
      for (const auto & name : roadScenarioNames()) {
        const auto & st = stats[{pname, noise, name}];
        std::printf("%-11s %5.2f %-13s %3d/%-3d %4d %4d %5.0f %5.0f %7.2f %6.2f %6.2f %6.2f %6.2f %6.2f\n",
          pname.c_str(), noise, name.c_str(), st.ok, st.n, st.coll, st.fail, med(st.flips), med(st.lc),
          med(st.jump), st.alat.empty() ? NAN : *std::max_element(st.alat.begin(), st.alat.end()),
          st.steer.empty() ? NAN : *std::max_element(st.steer.begin(), st.steer.end()), med(st.jerk),
          st.clr.empty() ? NAN : *std::min_element(st.clr.begin(), st.clr.end()), med(st.tp95));
      }
    }
  }
  std::printf("\nok = completed without collision; coll/fail = totals; flips, lanes, jump [m], jerk [m/s^3],\n"
    "t95 [ms] = medians over runs; alat [m/s^2] and steer [rad/s] = worst run; clr [m] = smallest.\n"
    "Limits: alat 4.0, steering rate 0.6. CSV written to %s\n", csv_path.c_str());
  return 0;
}
