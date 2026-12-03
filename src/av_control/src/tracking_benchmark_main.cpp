// Phase 8 M2/M3: tracking benchmark on trajectories the planner actually executes.
//
// References: for each scenario and seed, the planner runs closed loop with IDEAL tracking and EVERY
// plan is recorded with its cycle time. The controllers are then given, at each control instant, only
// the latest plan (as the ROS node is), never the later decisions (tracking a stitched executed
// trajectory would let a long-horizon controller see decisions the planner had not made yet: found
// in M2). With plan-start replanning and scripted traffic this replay is exact unless the vehicle
// deviates beyond the planner's reset thresholds; such events are counted (would_reset).
//   road scenarios (Phase 4): straight, curve_speed, blocked_lane, both_blocked
//   traffic scenarios (Phase 7, hybrid risk-aware planner, shipped calibration): slow_lead_free,
//     slow_lead_blocked, cut_in, hard_brake
// Runs with a planner failure (a gap in the reference) are excluded and counted.
//
// Then Pure Pursuit, Stanley and MPC each track the same reference on the same plant
// (tracking_sim.hpp) from the reference's initial state. Every controller is given the same speed
// actuator knowledge: the geometric controllers read the speed profile Ts + speed_tau ahead, the MPC
// uses the actuator model a = (u - v) / speed_tau (M1) and commands its plan at Ts.
// lag_error > 0: the vehicle is AHEAD of where the plan has it at that time (towards a hazard the
// plan brakes for); ahead_max is the largest such value.
//
// Plant mismatch (M3): --steer-tau, --delay, --speed-tau set the PLANT; --model-speed-tau sets what the
// controllers are told (default: the plant's value).
//
//   tracking_benchmark [--seeds N] [--threads T] [--csv f] [--steer-tau s] [--delay s]
//                      [--speed-tau s] [--model-speed-tau s] [--dump scenario:seed:prefix]
//                      [--scenarios a,b] [--controllers pure_pursuit,stanley,mpc]
//                      [--label name] [--pp-lookahead-time s] [--pp-lookahead-min m] [--stanley-k k]
//                      [--mpc-v1] [--model-delay s]
// --mpc-v1 reproduces M1-M3 (speed command relative to the measured speed); default is v2 (M3b).
// --model-delay wraps EVERY controller in the same delay compensation (delay_compensation.hpp).
// One plant condition per process: the MPC's CasADi calls are serialised inside a process (thread
// safety), so the M3 sweep runs conditions as parallel PROCESSES (run_phase8_m3.sh).

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "av_control/delay_compensation.hpp"
#include "av_control/geometric_controllers.hpp"
#include "av_control/mpc_controller.hpp"
#include "av_control/tracking_sim.hpp"
#include "av_local_planning/closed_loop.hpp"
#include "av_local_planning/traffic.hpp"
#include "av_risk/maneuver_calibration.hpp"

using namespace av_control;
namespace lp = av_local_planning;

namespace
{

av_core::VehicleParams vehicle()
{
  av_core::VehicleParams vp;   // must match av_core/config/vehicle_params.yaml
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  vp.validate();
  return vp;
}

// The calibration shipped in av_simulation/config/risk_calibration.yaml (used in the Gazebo runs).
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

struct Reference
{
  std::string source, scenario;
  int seed{0};
  bool ok{false};
  std::string why;
  double duration{0.0};          // start time of the last plan
  PlanSequence seq;
  std::vector<double> executed_a;   // planned acceleration at each cycle start (what ideal tracking executes)
};

// Every plan, with its start time relative to the first plan.
struct Recorder
{
  PlanSequence seq;
  std::vector<double> executed_a;
  double t0{-1.0};
  void add(const lp::PlanRecord & rec)
  {
    if (t0 < 0.0) {t0 = rec.t;}
    const auto & pts = rec.chosen->points;
    std::vector<RefPoint> plan;
    plan.reserve(pts.size());
    for (const auto & p : pts) {
      plan.push_back(RefPoint{p.t - pts.front().t, p.x, p.y, p.yaw, p.v, p.a, p.kappa});
    }
    seq.start_times.push_back(rec.t - t0);
    seq.plans.push_back(std::move(plan));
    executed_a.push_back(pts.front().a);
  }
  void finish(Reference & r)
  {
    r.duration = seq.start_times.back();
    r.seq = std::move(seq);
    r.executed_a = std::move(executed_a);
  }
};

Reference roadReference(const std::string & name, int seed)
{
  Reference r;
  r.source = "road";
  r.scenario = name;
  r.seed = seed;
  const auto vp = vehicle();
  const auto sc = lp::makeRoadScenario(name, seed, vp, 300.0);
  Recorder st;
  lp::ClosedLoopConfig cl;
  cl.seed = static_cast<unsigned>(seed);
  cl.on_plan = [&](const lp::PlanRecord & rec) {st.add(rec);};
  const auto res = lp::runClosedLoop(sc, vp, lp::FrenetPlannerConfig{}, cl);
  if (res.failures > 0 || st.seq.plans.size() < 50) {
    r.why = "planner failures " + std::to_string(res.failures);
    return r;
  }
  st.finish(r);
  r.ok = true;
  return r;
}

Reference trafficReference(const std::string & name, int seed,
  const std::shared_ptr<const av_risk::ManeuverCalibration> & cal)
{
  Reference r;
  r.source = "traffic";
  r.scenario = name;
  r.seed = seed;
  const auto vp = vehicle();   // mu = 1.0 settings of the Phase 7 experiment
  lp::FrenetPlannerConfig pc;
  pc.dynamic_geometry = lp::DynamicGeometry::Boxes;
  pc.emergency_stop = true;
  pc.margin_policy = lp::MarginPolicy::RiskAware;
  pc.calibration = cal;
  pc.risk_eps = 0.01;
  pc.max_lat_accel = 4.0;
  pc.terminal_brake_decel = 4.0;
  pc.rss_brake_min = 4.0;
  pc.rss_brake_max = 8.0;
  const auto sc = lp::makeTrafficScenario(name, seed);
  Recorder st;
  lp::TrafficLoopConfig tc;
  tc.seed = static_cast<unsigned>(seed);
  tc.meas_sigma = 0.15;
  tc.ca_when_braking = true;
  tc.on_plan = [&](const lp::PlanRecord & rec) {st.add(rec);};
  const auto res = lp::runTrafficLoop(sc, vp, pc, tc);
  if (res.failures > 0 || st.seq.plans.size() < 50) {
    r.why = "planner failures " + std::to_string(res.failures);
    return r;
  }
  st.finish(r);
  r.ok = true;
  return r;
}

double rms(const std::vector<double> & v)
{
  double s = 0.0;
  for (double x : v) {s += x * x;}
  return v.empty() ? 0.0 : std::sqrt(s / v.size());
}
double maxAbs(const std::vector<double> & v)
{
  double m = 0.0;
  for (double x : v) {m = std::max(m, std::abs(x));}
  return m;
}
double pct(std::vector<double> v, double q, bool absval)
{
  if (v.empty()) {return 0.0;}
  if (absval) {for (auto & x : v) {x = std::abs(x);}}
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(q * (v.size() - 1))];
}

struct Options
{
  int seeds{20};
  int threads{0};
  std::string csv{"tracking_benchmark.csv"};
  PlantConfig plant;
  double model_speed_tau{-1.0};
  std::string dump;   // scenario:seed:prefix
  std::vector<std::string> scenarios;     // empty = all
  std::vector<std::string> controllers{"pure_pursuit", "stanley", "mpc"};
  std::string label{"default"};           // condition name written to the CSV (M3 sweep)
  PurePursuitConfig pp;                   // Phase 4 defaults unless overridden
  double stanley_k{1.0};
  bool mpc_v1{false};                     // M1-M3 speed command (relative to the measured speed)
  double model_delay{0.0};                // > 0: EVERY controller is delay-compensated (M3b)
};

std::vector<std::string> splitComma(const std::string & s)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (!item.empty()) {out.push_back(item);}
  }
  return out;
}

std::unique_ptr<TrackingController> makeBareController(const std::string & name, const Options & o)
{
  ControlLimits lim;
  lim.wheelbase = o.plant.wheelbase;
  const double tau = o.model_speed_tau >= 0.0 ? o.model_speed_tau : o.plant.speed_tau;
  // Same speed knowledge for all: the MPC commands v_plan(Ts) + tau a_plan(Ts) ~ v_plan(Ts + tau), so the
  // geometric controllers read the speed profile Ts + tau ahead.
  const double preview = tau + 1.0 / 20.0;
  if (name == "pure_pursuit") {
    PurePursuitConfig c = o.pp;
    c.speed_preview = preview;
    return std::make_unique<PurePursuitController>(lim, c);
  }
  if (name == "stanley") {
    StanleyConfig c;
    c.k = o.stanley_k;
    c.speed_preview = preview;
    return std::make_unique<StanleyController>(lim, c);
  }
  MpcConfig c;
  c.speed_tau = tau;
  c.absolute_setpoint = !o.mpc_v1;
  PurePursuitConfig fb;
  fb.speed_preview = preview;
  return std::make_unique<MpcController>(lim, c, fb);
}

// With a modelled delay, every controller gets the same delay compensation (fair comparison).
std::unique_ptr<TrackingController> makeController(const std::string & name, const Options & o)
{
  auto bare = makeBareController(name, o);
  if (o.model_delay <= 0.0) {
    return bare;
  }
  DelayCompensationConfig dc;
  dc.delay = o.model_delay;
  dc.wheelbase = o.plant.wheelbase;
  dc.speed_tau = o.model_speed_tau >= 0.0 ? o.model_speed_tau : o.plant.speed_tau;
  return std::make_unique<DelayCompensated>(std::move(bare), dc);
}

std::string runOne(const Reference & ref, const std::string & cname, const Options & o, bool dump,
  const std::string & dump_prefix)
{
  auto ctrl = makeController(cname, o);
  const RefPoint & r0 = ref.seq.plans.front().front();
  PlantState init;
  init.x = r0.x;
  init.y = r0.y;
  init.yaw = r0.yaw;
  init.v = r0.v;
  init.accel = r0.a;
  init.steer = std::atan(o.plant.wheelbase * r0.kappa);
  TrackingRunConfig rc;
  rc.duration = ref.duration;
  rc.plant = o.plant;
  const TrackingLog L = runTracking(*ctrl, ref.seq, init, rc);

  // Comfort and steering metrics on a common 0.1 s grid (the reference's own sampling).
  std::vector<double> jerk, act_sr, cmd_sr, ref_jerk, ay;
  const std::size_t stride = static_cast<std::size_t>(std::lround(0.1 * rc.rate_hz));
  for (std::size_t i = stride; i < L.t.size(); i += stride) {
    jerk.push_back((L.accel[i] - L.accel[i - stride]) / 0.1);
    act_sr.push_back((L.steer[i] - L.steer[i - stride]) / 0.1);
  }
  for (std::size_t i = 1; i < L.t.size(); ++i) {
    cmd_sr.push_back((L.cmd_steer[i] - L.cmd_steer[i - 1]) * rc.rate_hz);
  }
  for (std::size_t i = 0; i < L.t.size(); ++i) {
    ay.push_back(L.v[i] * L.v[i] * std::tan(L.steer[i]) / o.plant.wheelbase);
  }
  for (std::size_t i = 1; i < ref.executed_a.size(); ++i) {
    ref_jerk.push_back((ref.executed_a[i] - ref.executed_a[i - 1]) /
      (ref.seq.start_times[i] - ref.seq.start_times[i - 1]));
  }
  int fb = 0;
  std::vector<double> ms;
  for (std::size_t i = 0; i < L.t.size(); ++i) {
    fb += L.fallback[i];
    if (L.solve_ms[i] > 0.0) {ms.push_back(L.solve_ms[i]);}
  }
  if (dump) {
    std::ofstream f(dump_prefix + "_" + cname + ".csv");
    f << "t,x,y,yaw,v,steer,accel,cmd_steer,cmd_speed,cross_track,heading_error,lag_error,speed_error,"
      "ref_x,ref_y,ref_v,solve_ms,fallback\n";
    for (std::size_t i = 0; i < L.t.size(); ++i) {
      f << L.t[i] << ',' << L.x[i] << ',' << L.y[i] << ',' << L.yaw[i] << ',' << L.v[i] << ',' << L.steer[i]
        << ',' << L.accel[i] << ',' << L.cmd_steer[i] << ',' << L.cmd_speed[i] << ',' << L.cross_track[i]
        << ',' << L.heading_error[i] << ',' << L.lag_error[i] << ',' << L.speed_error[i] << ',' << L.ref_x[i]
        << ',' << L.ref_y[i] << ',' << L.ref_v[i] << ',' << L.solve_ms[i] << ',' << L.fallback[i] << '\n';
    }
  }
  std::ostringstream os;
  os << ref.source << ',' << ref.scenario << ',' << ref.seed << ',' << cname << ','
     << o.plant.steer_tau << ',' << o.plant.delay << ',' << o.plant.speed_tau << ','
     << (o.model_speed_tau >= 0.0 ? o.model_speed_tau : o.plant.speed_tau) << ',' << ref.duration << ','
     << rms(L.cross_track) << ',' << maxAbs(L.cross_track) << ',' << pct(L.cross_track, 0.95, true) << ','
     << rms(L.heading_error) << ',' << rms(L.lag_error) << ',' << maxAbs(L.lag_error) << ','
     << std::max(0.0, *std::max_element(L.lag_error.begin(), L.lag_error.end())) << ','
     << rms(L.speed_error) << ',' << rms(cmd_sr) << ',' << maxAbs(cmd_sr) << ',' << rms(act_sr) << ','
     << rms(jerk) << ',' << maxAbs(jerk) << ',' << rms(ref_jerk) << ',' << maxAbs(ay) << ','
     << pct(ms, 0.5, false) << ',' << pct(ms, 0.95, false) << ',' << (ms.empty() ? 0.0 : *std::max_element(ms.begin(), ms.end()))
     << ',' << fb << ',' << L.failures << ',' << L.would_reset << ',' << L.max_start_deviation << ',';
  for (const auto & [st, n] : L.fallback_status) {os << st << ':' << n << ' ';}
  os << ',' << o.label << ',' << o.pp.lookahead_time << ',' << o.pp.lookahead_min << ',' << o.stanley_k
     << ',' << (o.mpc_v1 ? 1 : 2) << ',' << o.model_delay << '\n';
  return os.str();
}

template<class F>
void parallel(std::size_t n, int threads, F f)
{
  std::atomic<std::size_t> next{0};
  std::vector<std::thread> pool;
  for (int t = 0; t < threads; ++t) {
    pool.emplace_back([&]() {for (std::size_t k = next++; k < n; k = next++) {f(k);}});
  }
  for (auto & th : pool) {th.join();}
}

}  // namespace

int main(int argc, char ** argv)
{
  Options o;
  o.plant.wheelbase = 2.865;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto num = [&]() {return std::atof(argv[++i]);};
    if (a == "--seeds" && i + 1 < argc) {o.seeds = std::atoi(argv[++i]);}
    else if (a == "--threads" && i + 1 < argc) {o.threads = std::atoi(argv[++i]);}
    else if (a == "--csv" && i + 1 < argc) {o.csv = argv[++i];}
    else if (a == "--steer-tau" && i + 1 < argc) {o.plant.steer_tau = num();}
    else if (a == "--delay" && i + 1 < argc) {o.plant.delay = num();}
    else if (a == "--speed-tau" && i + 1 < argc) {o.plant.speed_tau = num();}
    else if (a == "--model-speed-tau" && i + 1 < argc) {o.model_speed_tau = num();}
    else if (a == "--dump" && i + 1 < argc) {o.dump = argv[++i];}
    else if (a == "--scenarios" && i + 1 < argc) {o.scenarios = splitComma(argv[++i]);}
    else if (a == "--controllers" && i + 1 < argc) {o.controllers = splitComma(argv[++i]);}
    else if (a == "--label" && i + 1 < argc) {o.label = argv[++i];}
    else if (a == "--pp-lookahead-time" && i + 1 < argc) {o.pp.lookahead_time = num();}
    else if (a == "--pp-lookahead-min" && i + 1 < argc) {o.pp.lookahead_min = num();}
    else if (a == "--stanley-k" && i + 1 < argc) {o.stanley_k = num();}
    else if (a == "--mpc-v1") {o.mpc_v1 = true;}
    else if (a == "--model-delay" && i + 1 < argc) {o.model_delay = num();}
    else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--threads T] [--csv f] [--steer-tau s] [--delay s] "
        "[--speed-tau s] [--model-speed-tau s] [--dump scenario:seed:prefix] "
        "[--scenarios a,b] [--controllers pure_pursuit,stanley,mpc] [--label name] "
        "[--pp-lookahead-time s] [--pp-lookahead-min m] [--stanley-k k] [--mpc-v1] [--model-delay s]\n",
        argv[0]);
      return 2;
    }
  }
  if (o.threads <= 0) {
    o.threads = std::max(1u, std::min(32u, std::thread::hardware_concurrency()));
  }
  std::string dump_sc, dump_prefix;
  int dump_seed = -1;
  if (!o.dump.empty()) {
    const auto c1 = o.dump.find(':'), c2 = o.dump.rfind(':');
    dump_sc = o.dump.substr(0, c1);
    dump_seed = std::atoi(o.dump.substr(c1 + 1, c2 - c1 - 1).c_str());
    dump_prefix = o.dump.substr(c2 + 1);
  }

  // 1) references
  const auto cal = shippedCalibration();
  struct RJob {std::string src, sc; int seed{0};};
  std::vector<RJob> rjobs;
  for (const auto & s : lp::roadScenarioNames()) {
    if (!o.scenarios.empty() &&
      std::find(o.scenarios.begin(), o.scenarios.end(), s) == o.scenarios.end()) {continue;}
    for (int k = 1; k <= o.seeds; ++k) {rjobs.push_back({"road", s, k});}
  }
  for (const auto & s : lp::trafficScenarioNames()) {
    if (!o.scenarios.empty() &&
      std::find(o.scenarios.begin(), o.scenarios.end(), s) == o.scenarios.end()) {continue;}
    for (int k = 1; k <= o.seeds; ++k) {rjobs.push_back({"traffic", s, k});}
  }
  std::vector<Reference> refs(rjobs.size());
  std::fprintf(stderr, "generating %zu references (%d threads)...\n", rjobs.size(), o.threads);
  parallel(rjobs.size(), o.threads, [&](std::size_t k) {
      const auto & j = rjobs[k];
      refs[k] = j.src == "road" ? roadReference(j.sc, j.seed) : trafficReference(j.sc, j.seed, cal);
    });
  int excluded = 0;
  for (const auto & r : refs) {
    if (!r.ok) {
      ++excluded;
      std::fprintf(stderr, "  excluded %s seed %d: %s\n", r.scenario.c_str(), r.seed, r.why.c_str());
    }
  }

  // 2) tracking runs
  const std::vector<std::string> & ctrls = o.controllers;
  struct TJob {std::size_t ref{0}; std::string ctrl;};
  std::vector<TJob> tjobs;
  for (std::size_t k = 0; k < refs.size(); ++k) {
    if (refs[k].ok) {
      for (const auto & c : ctrls) {tjobs.push_back({k, c});}
    }
  }
  std::fprintf(stderr, "tracking: %zu runs (plant steer_tau %.3f delay %.3f speed_tau %.3f; model speed_tau %.3f)\n",
    tjobs.size(), o.plant.steer_tau, o.plant.delay, o.plant.speed_tau,
    o.model_speed_tau >= 0.0 ? o.model_speed_tau : o.plant.speed_tau);
  std::vector<std::string> rows(tjobs.size());
  std::atomic<std::size_t> done{0};
  parallel(tjobs.size(), o.threads, [&](std::size_t k) {
      const auto & j = tjobs[k];
      const auto & r = refs[j.ref];
      const bool dump = r.scenario == dump_sc && r.seed == dump_seed;
      rows[k] = runOne(r, j.ctrl, o, dump, dump_prefix);
      const auto d = ++done;
      if (d % 60 == 0) {std::fprintf(stderr, "  %zu / %zu\n", d, tjobs.size());}
    });

  std::ofstream csv(o.csv);
  csv << "source,scenario,seed,controller,plant_steer_tau,plant_delay,plant_speed_tau,model_speed_tau,duration,"
    "cte_rms,cte_max,cte_p95,heading_rms,lag_rms,lag_max,ahead_max,speed_err_rms,cmd_steer_rate_rms,cmd_steer_rate_max,"
    "steer_rate_rms,jerk_rms,jerk_max,ref_jerk_rms,lat_accel_max,solve_ms_median,solve_ms_p95,solve_ms_max,"
    "fallbacks,failures,would_reset,max_start_deviation,fallback_status,"
    "condition,pp_lookahead_time,pp_lookahead_min,stanley_k,mpc_version,model_delay\n";
  for (const auto & r : rows) {csv << r;}
  std::fprintf(stderr, "wrote %s (%zu rows); %d references excluded\n", o.csv.c_str(), rows.size(), excluded);
  return 0;
}
