// Phase 7 M3b experiment: margin policies x traffic scenarios x perception noise x friction x seeds.
// Every policy sees the same seeds (paired comparison), the same perception (lane-following CV/CA
// prediction from noisy positions), the same box geometry and the same planned emergency stop.
// Friction mu limits the available tyre force a_cap = mu * g for the ego AND the traffic:
//   ego max_decel = min(6, 0.9 a_cap), lateral limit = min(4, 0.7 a_cap),
//   RSS / terminal braking assumption b_min = min(4, 0.6 a_cap), lead braking b_max = min(8, a_cap),
//   traffic hard braking = min(scenario value, 0.9 a_cap).
// The calibration is fitted once at sigma 0.15 m (Phase 5 generators): at larger noise it is
// deliberately miscalibrated (robustness to a wrong uncertainty model).
//
//   ros2 run av_local_planning risk_experiment [--seeds 30] [--threads 16] [--csv file.csv]
//       [--noise 0.15,0.3,0.5] [--mu 1.0,0.5] [--eps 0.01]

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "av_local_planning/traffic.hpp"
#include "av_risk/calibration_data.hpp"

using namespace av_local_planning;

namespace
{
std::vector<double> parseList(const std::string & s)
{
  std::vector<double> v;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    v.push_back(std::atof(item.c_str()));
  }
  return v;
}

struct Job
{
  std::string scenario, policy;
  double noise{0.15}, mu{1.0};
  int seed{1};
};
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 30, threads = 16;
  double eps = 0.01;
  std::vector<double> noises{0.15, 0.3, 0.5}, mus{1.0, 0.5};
  std::string csv_path = "risk_experiment.csv";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--seeds" && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (a == "--threads" && i + 1 < argc) {
      threads = std::max(1, std::atoi(argv[++i]));
    } else if (a == "--eps" && i + 1 < argc) {
      eps = std::atof(argv[++i]);
    } else if (a == "--noise" && i + 1 < argc) {
      noises = parseList(argv[++i]);
    } else if (a == "--mu" && i + 1 < argc) {
      mus = parseList(argv[++i]);
    } else if (a == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--threads T] [--csv f] [--noise a,b] [--mu a,b] [--eps e]\n", argv[0]);
      return 2;
    }
  }
  std::fprintf(stderr, "fitting calibration (Phase 5 generators, seeds 1-25, sigma 0.15 m)...\n");
  const auto cal = std::make_shared<const av_risk::ManeuverCalibration>(
    av_risk::fitManeuverCalibration(1, 25, 0.98, true, true, true));
  const std::vector<std::string> policies{"nominal", "worstcase", "risk_hyb"};
  std::vector<Job> jobs;
  for (const auto & sc : trafficScenarioNames()) {
    for (double n : noises) {
      for (double mu : mus) {
        for (int seed = 1; seed <= seeds; ++seed) {
          for (const auto & p : policies) {
            jobs.push_back(Job{sc, p, n, mu, seed});
          }
        }
      }
    }
  }
  std::ofstream csv(csv_path);
  csv << "scenario,policy,noise,mu,seed,collisions,failures,emergency,degraded,lane_changes,passed_lead,"
    "min_clearance,min_gap,min_time_gap,min_ttc,rss_violation_frac,distance,mean_speed,max_abs_jerk,"
    "rms_jerk,max_lat_accel,plan_time_p95_ms\n";
  std::mutex mtx;
  std::atomic<std::size_t> next{0}, done{0};
  std::atomic<int> errors{0};
  auto worker = [&]() {
      for (std::size_t k = next++; k < jobs.size(); k = next++) {
        const Job & j = jobs[k];
        const double a_cap = j.mu * 9.81;
        av_core::VehicleParams vp;
        vp.wheelbase = 2.865;
        vp.track_width = 1.54;
        vp.length = 4.62;
        vp.width = 1.82;
        vp.rear_overhang = 0.90;
        vp.max_decel = std::min(6.0, 0.9 * a_cap);
        FrenetPlannerConfig pc;
        pc.dynamic_geometry = DynamicGeometry::Boxes;
        pc.emergency_stop = true;
        pc.risk_eps = eps;
        pc.max_lat_accel = std::min(4.0, 0.7 * a_cap);
        pc.terminal_brake_decel = std::min(4.0, 0.6 * a_cap);
        pc.rss_brake_min = std::min(4.0, 0.6 * a_cap);
        pc.rss_brake_max = std::min(8.0, a_cap);
        if (j.policy == "worstcase") {
          pc.margin_policy = MarginPolicy::WorstCase;
        } else if (j.policy == "risk_hyb") {
          pc.margin_policy = MarginPolicy::RiskAware;
          pc.calibration = cal;
        }
        std::ostringstream os;
        try {
        auto sc = makeTrafficScenario(j.scenario, j.seed);
        for (auto & tv : sc.traffic) {
          tv.brake_decel = std::min(tv.brake_decel, 0.9 * a_cap);
        }
        TrafficLoopConfig tc;
        tc.seed = static_cast<unsigned>(j.seed);
        tc.meas_sigma = j.noise;
        tc.ca_when_braking = true;
        const auto r = runTrafficLoop(sc, vp, pc, tc);
        os << j.scenario << ',' << j.policy << ',' << j.noise << ',' << j.mu << ',' << j.seed << ','
           << r.collisions << ',' << r.failures << ',' << r.emergency << ',' << r.degraded << ','
           << r.lane_changes << ',' << r.passed_lead << ',' << r.min_clearance << ',' << r.min_gap << ','
           << r.min_time_gap << ',' << r.min_ttc << ',' << r.rss_violation_frac << ',' << r.distance << ','
           << r.mean_speed << ',' << r.max_abs_jerk << ',' << r.rms_jerk << ',' << r.max_lat_accel << ','
           << r.plan_time_p95_ms << '\n';
        } catch (const std::exception & e) {   // a failing drive must not take the experiment down
          std::lock_guard<std::mutex> lk(mtx);
          std::fprintf(stderr, "ERROR %s %s noise %.2f mu %.2f seed %d: %s\n", j.scenario.c_str(),
            j.policy.c_str(), j.noise, j.mu, j.seed, e.what());
          ++errors;
          continue;
        }
        std::lock_guard<std::mutex> lk(mtx);
        csv << os.str() << std::flush;
        const std::size_t d = ++done;
        if (d % 50 == 0 || d == jobs.size()) {
          std::fprintf(stderr, "  %zu / %zu drives\n", d, jobs.size());
        }
      }
    };
  std::vector<std::thread> pool;
  for (int t = 0; t < threads; ++t) {
    pool.emplace_back(worker);
  }
  for (auto & t : pool) {
    t.join();
  }
  std::fprintf(stderr, "done: %zu drives, %d errors -> %s\n", jobs.size(), errors.load(), csv_path.c_str());
  return 0;
}
