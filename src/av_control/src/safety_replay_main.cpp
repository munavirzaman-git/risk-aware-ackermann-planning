// Phase 9 M2: offline evaluation of the independent trajectory validator (av_safety) on the plans the
// stack actually produces.
//
// The same 240 plan sequences as the Phase 8 tracking benchmark (8 scenarios x 30 seeds: the Phase 4
// road planner, and the Phase 7 hybrid risk-aware planner in traffic with the shipped calibration) are
// regenerated, and EVERY plan is validated at the moment it is published, with what a validator node
// would see at that moment: the planner's start state as the ego state, the perceived objects (Kalman
// estimates: position and velocity at planning time; static obstacles at zero velocity) and the road.
//
//  1) false vetoes: every clean plan that fails a check is a false veto (the closed loops here are
//     collision-free). Besides the verdict, the HEADROOM of each check is logged, so it is visible how
//     close the clean plans come to a veto (collision: the largest initial margin at which the plan still
//     passes; road: the largest margin; limits: max |jerk|, max v^2 kappa, max |kappa|, speed and accel).
//  2) detection: every 10th clean plan is corrupted in 11 ways, each aimed at one check; logged is whether
//     it was vetoed and by which check.
//
// Notes on what this offline replay does NOT exercise: with ideal tracking and plan-start replanning the
// ego state equals the plan's start state, and all inputs are fresh, so the consistency and freshness
// checks cannot false-veto here; they are exercised by the corruptions here and by the Gazebo runs (M3).
//
// Usage: safety_replay [--seeds N] [--threads T] [--csv plans.csv] [--faults-csv faults.csv]
//                      [--scenarios a,b] [--margin0 m] [--growth m_per_s] [--horizon s]

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "av_local_planning/closed_loop.hpp"
#include "av_local_planning/traffic.hpp"
#include "av_risk/maneuver_calibration.hpp"
#include "av_safety/validator.hpp"

namespace lp = av_local_planning;
namespace sf = av_safety;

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

// The calibration shipped in av_simulation/config/risk_calibration.yaml (as tracking_benchmark).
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

// One validator input as the node would see it at the moment the plan is published.
struct Snapshot
{
  double t{0.0};
  sf::Input in;
  bool emergency_like{false};   // the plan brakes harder than 4 m/s^2 somewhere (planned emergency stop)
};

sf::Road makeRoad(const lp::Road & road)
{
  sf::Road r;
  const double L = road.ref.length();
  for (double s = 0.0; s < L; s += 1.0) {
    const auto p = road.ref.at(s);
    r.centre.push_back({p.x, p.y});
  }
  const auto e = road.ref.at(L);
  r.centre.push_back({e.x, e.y});
  r.left = road.leftEdge();
  r.right = road.rightEdge();
  return r;
}

Snapshot snapshot(const lp::PlanRecord & rec, const sf::Road & road, bool have_perception)
{
  Snapshot s;
  s.t = rec.t;
  sf::Input & in = s.in;
  in.now = rec.t;
  in.plan_stamp = rec.t;
  in.plan_valid_for = 0.5;   // local_planner_node default (trajectory_valid_for)
  in.loc_stamp = rec.t;
  in.objects_stamp = rec.t;
  in.have_perception = have_perception;
  in.ego_x = rec.start.x;
  in.ego_y = rec.start.y;
  in.ego_yaw = rec.start.theta;
  in.ego_v = rec.start.v;
  const auto & pts = rec.chosen->points;
  for (const auto & p : pts) {
    in.plan.push_back(sf::PlanPoint{p.t - pts.front().t, p.x, p.y, p.yaw, p.v, p.a, p.kappa});
    s.emergency_like = s.emergency_like || p.a < -4.05;
  }
  for (const auto & b : *rec.static_obstacles) {
    sf::Object o;
    o.x = b.center.x();
    o.y = b.center.y();
    o.yaw = b.yaw;
    o.length = 2.0 * b.half_length;
    o.width = 2.0 * b.half_width;
    in.objects.push_back(o);
  }
  for (const auto & d : *rec.dynamic) {
    if (d.pred.empty()) {continue;}
    const auto & p0 = d.pred.front();   // the tracker's estimate at planning time
    sf::Object o;
    o.x = p0.pos.x();
    o.y = p0.pos.y();
    o.vx = p0.vel.x();
    o.vy = p0.vel.y();
    o.yaw = p0.yaw;
    o.length = d.length;
    o.width = d.width;
    in.objects.push_back(o);
  }
  in.road = road;
  return s;
}

struct Sequence
{
  std::string source, scenario;
  int seed{0};
  bool ok{false};
  std::string why;
  std::vector<Snapshot> snaps;
};

Sequence roadSequence(const std::string & name, int seed)
{
  Sequence q;
  q.source = "road";
  q.scenario = name;
  q.seed = seed;
  const auto vp = vehicle();
  const auto sc = lp::makeRoadScenario(name, seed, vp, 300.0);
  const sf::Road road = makeRoad(sc.road);
  lp::ClosedLoopConfig cl;
  cl.seed = static_cast<unsigned>(seed);
  cl.on_plan = [&](const lp::PlanRecord & rec) {q.snaps.push_back(snapshot(rec, road, false));};
  const auto res = lp::runClosedLoop(sc, vp, lp::FrenetPlannerConfig{}, cl);
  if (res.failures > 0 || q.snaps.size() < 50) {
    q.why = "planner failures " + std::to_string(res.failures);
    return q;
  }
  q.ok = true;
  return q;
}

Sequence trafficSequence(const std::string & name, int seed,
  const std::shared_ptr<const av_risk::ManeuverCalibration> & cal)
{
  Sequence q;
  q.source = "traffic";
  q.scenario = name;
  q.seed = seed;
  const auto vp = vehicle();   // identical to the Phase 8 references (Phase 7 settings, mu = 1)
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
  const sf::Road road = makeRoad(sc.road);
  lp::TrafficLoopConfig tc;
  tc.seed = static_cast<unsigned>(seed);
  tc.meas_sigma = 0.15;
  tc.ca_when_braking = true;
  tc.on_plan = [&](const lp::PlanRecord & rec) {q.snaps.push_back(snapshot(rec, road, true));};
  const auto res = lp::runTrafficLoop(sc, vp, pc, tc);
  if (res.failures > 0 || q.snaps.size() < 50) {
    q.why = "planner failures " + std::to_string(res.failures);
    return q;
  }
  q.ok = true;
  return q;
}

// ---- headroom of the clean plans ----------------------------------------------------------------

struct Headroom
{
  double collision{NAN};   // largest margin0 [m] at which the collision check passes (NaN: no objects)
  double road{NAN};        // largest road margin [m] at which the road check passes
  double max_jerk{0.0}, max_lat{0.0}, max_kappa{0.0}, max_v{0.0}, min_a{0.0}, max_a{0.0};
};

template<class Check>
double bisect(double lo, double hi, Check passes)
{
  // passes(lo) is true; find the largest value in [lo, hi] that passes
  if (passes(hi)) {return hi;}
  for (int k = 0; k < 14; ++k) {
    const double m = 0.5 * (lo + hi);
    (passes(m) ? lo : hi) = m;
  }
  return lo;
}

Headroom headroom(const sf::Input & in, const sf::Config & cfg)
{
  Headroom h;
  if (!in.objects.empty()) {
    sf::Config c = cfg;
    c.margin0 = -2.0;
    if (sf::checkCollision(in, c).ok) {
      h.collision = bisect(-2.0, 3.0, [&](double m) {c.margin0 = m; return sf::checkCollision(in, c).ok;});
    } else {
      h.collision = -2.0;
    }
  }
  if (in.road.valid()) {
    sf::Config c = cfg;
    c.road_margin = -2.0;
    if (sf::checkRoad(in, c).ok) {
      h.road = bisect(-2.0, 3.0, [&](double m) {c.road_margin = m; return sf::checkRoad(in, c).ok;});
    } else {
      h.road = -2.0;
    }
  }
  for (std::size_t i = 0; i < in.plan.size(); ++i) {
    const auto & p = in.plan[i];
    h.max_lat = std::max(h.max_lat, p.v * p.v * std::abs(p.kappa));
    h.max_kappa = std::max(h.max_kappa, std::abs(p.kappa));
    h.max_v = std::max(h.max_v, p.v);
    h.min_a = std::min(h.min_a, p.a);
    h.max_a = std::max(h.max_a, p.a);
    if (i > 0) {
      const auto & q = in.plan[i - 1];
      const bool stopping = p.v < 0.05 && q.v <= (cfg.vehicle.max_decel + cfg.tol_accel) * (p.t - q.t) + 0.05;
      if (!stopping) {
        h.max_jerk = std::max(h.max_jerk, std::abs(p.a - q.a) / (p.t - q.t));
      }
    }
  }
  return h;
}

// ---- corruptions (detection) --------------------------------------------------------------------

// Regenerate the plan along a new geometry/speed: from the plan's first point, integrate heading with
// curvature kappa(t) and speed v(t), so positions are CONSISTENT with the speeds (only the intended
// limit is violated).
std::vector<sf::PlanPoint> regenerate(const std::vector<sf::PlanPoint> & plan,
  const std::function<double(double, const sf::PlanPoint &)> & speed,
  const std::function<double(double, const sf::PlanPoint &)> & curvature)
{
  std::vector<sf::PlanPoint> out = plan;
  double x = plan.front().x, y = plan.front().y, yaw = plan.front().yaw;
  for (std::size_t i = 0; i < out.size(); ++i) {
    auto & p = out[i];
    p.v = speed(p.t, plan[i]);
    p.kappa = curvature(p.t, plan[i]);
    if (i > 0) {
      const double dt = p.t - out[i - 1].t;
      p.a = (p.v - out[i - 1].v) / dt;
      const double ds = 0.5 * (p.v + out[i - 1].v) * dt;
      const double k = 0.5 * (p.kappa + out[i - 1].kappa);
      const double yaw_mid = yaw + 0.5 * k * ds;
      x += ds * std::cos(yaw_mid);
      y += ds * std::sin(yaw_mid);
      yaw += k * ds;
    }
    p.x = x;
    p.y = y;
    p.yaw = yaw;
  }
  // first-sample acceleration as the second's (no artificial jerk at t = 0)
  if (out.size() > 1) {out[0].a = out[1].a;}
  return out;
}

struct Fault
{
  std::string name;
  sf::Check intended;
  bool traffic_only{false};
};

const std::vector<Fault> & faults()
{
  static const std::vector<Fault> f = {
    {"stale_plan", sf::Check::Freshness},
    {"localization_dropout", sf::Check::Freshness},
    {"perception_dropout", sf::Check::Freshness, true},
    {"pose_jump_1.5m", sf::Check::Consistency},
    {"heading_jump_0.4rad", sf::Check::Consistency},
    {"teleport_point_2m", sf::Check::Limits},
    {"nan_speed", sf::Check::Limits},
    {"overspeed_18mps", sf::Check::Limits},
    {"sharp_turn_k0.3", sf::Check::Limits},
    {"drift_off_road", sf::Check::Road},
    {"obstacle_on_path", sf::Check::Collision},
  };
  return f;
}

// Returns false if this fault does not apply to this plan.
bool corrupt(const Fault & f, sf::Input & in, std::mt19937 & rng)
{
  auto & plan = in.plan;
  const std::size_t n = plan.size();
  std::uniform_int_distribution<std::size_t> idx(n / 4, n - 2);
  if (f.name == "stale_plan") {
    in.now = in.plan_stamp + in.plan_valid_for + 0.5;   // planner frozen for 1 s
    const auto p = sf::samplePlan(plan, in.now - in.plan_stamp);
    in.ego_x = p.x;
    in.ego_y = p.y;
    in.ego_yaw = p.yaw;
    in.loc_stamp = in.now;
    in.objects_stamp = in.now;
  } else if (f.name == "localization_dropout") {
    in.loc_stamp = in.now - 0.5;
  } else if (f.name == "perception_dropout") {
    if (!in.have_perception) {return false;}
    in.objects_stamp = in.now - 1.0;
  } else if (f.name == "pose_jump_1.5m") {
    in.ego_x += -std::sin(in.ego_yaw) * 1.5;
    in.ego_y += std::cos(in.ego_yaw) * 1.5;
  } else if (f.name == "heading_jump_0.4rad") {
    in.ego_yaw += 0.4;
  } else if (f.name == "teleport_point_2m") {
    auto & p = plan[idx(rng)];
    p.x += -std::sin(p.yaw) * 2.0;
    p.y += std::cos(p.yaw) * 2.0;
  } else if (f.name == "nan_speed") {
    plan[idx(rng)].v = std::nan("");
  } else if (f.name == "overspeed_18mps") {
    // accelerate at 2 m/s^2 (within limits) to 18 m/s and hold, on the plan's own curvature
    const double v0 = plan.front().v;
    plan = regenerate(plan, [&](double t, const sf::PlanPoint &) {return std::min(18.0, v0 + 2.0 * t);},
        [](double, const sf::PlanPoint & q) {return q.kappa;});
    if (plan.back().v < 17.9) {return false;}   // horizon too short to reach it: not applied
  } else if (f.name == "sharp_turn_k0.3") {
    // curvature ramps to 0.3 1/m (beyond tan(0.55)/2.865 = 0.21) at the plan's own speeds
    if (plan.front().v < 0.5) {return false;}
    plan = regenerate(plan, [](double, const sf::PlanPoint & q) {return q.v;},
        [](double t, const sf::PlanPoint &) {return std::min(0.3, 0.3 * t);});
  } else if (f.name == "drift_off_road") {
    // a lateral drift to the right growing as 0.5 t^2 (geometry only: speeds and curvature unchanged)
    if (plan.front().v < 2.0) {return false;}
    for (auto & p : plan) {
      const double off = 0.5 * p.t * p.t;
      p.x += std::sin(p.yaw) * off;
      p.y -= std::cos(p.yaw) * off;
    }
  } else if (f.name == "obstacle_on_path") {
    // a stopped car-sized object on the plan 2 s ahead (only plans that move >= 5 m by then)
    const auto p = sf::samplePlan(plan, 2.0);
    if (std::hypot(p.x - plan.front().x, p.y - plan.front().y) < 5.0) {return false;}
    sf::Object o;
    o.x = p.x + 2.0 * std::cos(p.yaw);
    o.y = p.y + 2.0 * std::sin(p.yaw);
    o.yaw = p.yaw;
    in.objects.push_back(o);
    in.have_perception = true;
    in.objects_stamp = in.now;
  }
  return true;
}

std::vector<std::string> splitComma(const std::string & s)
{
  std::vector<std::string> out;
  std::size_t a = 0;
  while (a <= s.size()) {
    const auto b = s.find(',', a);
    out.push_back(s.substr(a, b == std::string::npos ? std::string::npos : b - a));
    if (b == std::string::npos) {break;}
    a = b + 1;
  }
  return out;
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

double pct(std::vector<double> v, double q)
{
  v.erase(std::remove_if(v.begin(), v.end(), [](double x) {return std::isnan(x);}), v.end());
  if (v.empty()) {return NAN;}
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(std::round(q * (v.size() - 1)))];
}

}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 30, threads = 0;   // 8 scenarios x 30 = the 240 sequences of Phase 8 M2
  std::string csv = "phase9_m2_plans.csv", fcsv = "phase9_m2_faults.csv";
  std::vector<std::string> only;
  sf::Config cfg;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--seeds" && i + 1 < argc) {seeds = std::atoi(argv[++i]);}
    else if (a == "--threads" && i + 1 < argc) {threads = std::atoi(argv[++i]);}
    else if (a == "--csv" && i + 1 < argc) {csv = argv[++i];}
    else if (a == "--faults-csv" && i + 1 < argc) {fcsv = argv[++i];}
    else if (a == "--scenarios" && i + 1 < argc) {only = splitComma(argv[++i]);}
    else if (a == "--margin0" && i + 1 < argc) {cfg.margin0 = std::atof(argv[++i]);}
    else if (a == "--growth" && i + 1 < argc) {cfg.margin_growth = std::atof(argv[++i]);}
    else if (a == "--horizon" && i + 1 < argc) {cfg.horizon = std::atof(argv[++i]);}
    else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--threads T] [--csv f] [--faults-csv f] [--scenarios a,b] "
        "[--margin0 m] [--growth m/s] [--horizon s]\n", argv[0]);
      return 2;
    }
  }
  if (threads <= 0) {threads = std::max(1u, std::min(32u, std::thread::hardware_concurrency()));}
  const sf::Vehicle & veh = cfg.vehicle;
  std::printf("validator: horizon %.1f s, margin %.2f m + %.2f m/s, jerk %.0f + %.0f, decel %.1f, lat %.1f + %.1f\n",
    cfg.horizon, cfg.margin0, cfg.margin_growth, veh.max_jerk, cfg.tol_jerk, veh.max_decel, veh.max_lat_accel,
    cfg.tol_lat_accel);

  // 1) sequences
  const auto cal = shippedCalibration();
  struct Job {std::string src, sc; int seed{0};};
  std::vector<Job> jobs;
  auto wanted = [&](const std::string & s) {
      return only.empty() || std::find(only.begin(), only.end(), s) != only.end();
    };
  for (const auto & s : lp::roadScenarioNames()) {
    if (wanted(s)) {for (int k = 1; k <= seeds; ++k) {jobs.push_back({"road", s, k});}}
  }
  for (const auto & s : lp::trafficScenarioNames()) {
    if (wanted(s)) {for (int k = 1; k <= seeds; ++k) {jobs.push_back({"traffic", s, k});}}
  }
  std::fprintf(stderr, "generating %zu plan sequences (%d threads)...\n", jobs.size(), threads);
  std::vector<Sequence> seqs(jobs.size());
  parallel(jobs.size(), threads, [&](std::size_t k) {
      const auto & j = jobs[k];
      seqs[k] = j.src == "road" ? roadSequence(j.sc, j.seed) : trafficSequence(j.sc, j.seed, cal);
    });

  // 2) validate every plan; corrupt every 10th clean plan
  struct PlanRow
  {
    std::size_t seq{0};
    double t{0.0};
    sf::Verdict v;
    Headroom h;
    bool emergency_like{false};
  };
  struct FaultRow {std::size_t seq{0}; double t{0.0}; std::size_t fault{0}; sf::Verdict v;};
  std::vector<std::vector<PlanRow>> rows(seqs.size());
  std::vector<std::vector<FaultRow>> frows(seqs.size());
  parallel(seqs.size(), threads, [&](std::size_t k) {
      const auto & q = seqs[k];
      if (!q.ok) {return;}
      std::mt19937 rng(1000u * static_cast<unsigned>(k) + 7u);
      std::size_t clean = 0;
      for (const auto & s : q.snaps) {
        PlanRow r;
        r.seq = k;
        r.t = s.t;
        r.v = sf::validate(s.in, cfg);
        r.h = headroom(s.in, cfg);
        r.emergency_like = s.emergency_like;
        rows[k].push_back(r);
        if (!r.v.ok || (clean++ % 10) != 0) {continue;}
        for (std::size_t f = 0; f < faults().size(); ++f) {
          if (faults()[f].traffic_only && q.source != "traffic") {continue;}
          sf::Input in = s.in;
          if (!corrupt(faults()[f], in, rng)) {continue;}
          frows[k].push_back(FaultRow{k, s.t, f, sf::validate(in, cfg)});
        }
      }
    });

  // 3) output
  std::ofstream out(csv);
  out << "source,scenario,seed,t,ok,check,reason,emergency_like,coll_headroom,road_headroom,max_jerk,max_lat_accel,"
    "max_kappa,max_v,min_a,max_a\n";
  for (const auto & rs : rows) {
    for (const auto & r : rs) {
      const auto & q = seqs[r.seq];
      std::string reason = r.v.reason;
      std::replace(reason.begin(), reason.end(), ',', ';');
      out << q.source << ',' << q.scenario << ',' << q.seed << ',' << r.t << ',' << r.v.ok << ','
          << sf::name(r.v.check) << ',' << reason << ',' << r.emergency_like << ',' << r.h.collision << ','
          << r.h.road << ',' << r.h.max_jerk << ',' << r.h.max_lat << ',' << r.h.max_kappa << ',' << r.h.max_v
          << ',' << r.h.min_a << ',' << r.h.max_a << '\n';
    }
  }
  std::ofstream fout(fcsv);
  fout << "source,scenario,seed,t,fault,intended,detected,check,reason\n";
  for (const auto & fs : frows) {
    for (const auto & r : fs) {
      const auto & q = seqs[r.seq];
      std::string reason = r.v.reason;
      std::replace(reason.begin(), reason.end(), ',', ';');
      fout << q.source << ',' << q.scenario << ',' << q.seed << ',' << r.t << ',' << faults()[r.fault].name << ','
           << sf::name(faults()[r.fault].intended) << ',' << !r.v.ok << ',' << sf::name(r.v.check) << ','
           << reason << '\n';
    }
  }

  // summary: false vetoes per scenario
  int excluded = 0;
  for (const auto & q : seqs) {
    if (!q.ok) {
      ++excluded;
      std::printf("  excluded %s seed %d: %s\n", q.scenario.c_str(), q.seed, q.why.c_str());
    }
  }
  std::printf("\nFALSE VETOES on clean plans (every published plan, validated at publication)\n");
  std::printf("%-18s %5s %7s %6s %6s %6s %6s %6s  %9s %9s %8s %8s\n", "scenario", "seqs", "plans", "veto",
    "limits", "road", "coll", "other", "coll_min", "coll_p01", "road_min", "jerk_max");
  std::map<std::string, std::vector<std::size_t>> by_sc;
  std::vector<std::string> order;
  for (std::size_t k = 0; k < seqs.size(); ++k) {
    if (!seqs[k].ok) {continue;}
    if (!by_sc.count(seqs[k].scenario)) {order.push_back(seqs[k].scenario);}
    by_sc[seqs[k].scenario].push_back(k);
  }
  long tot_plans = 0, tot_veto = 0, tot_seq_veto = 0, tot_seq = 0;
  for (const auto & sc : order) {
    long plans = 0, veto = 0, lim = 0, road = 0, coll = 0, other = 0;
    int seq_veto = 0;
    std::vector<double> ch, rh;
    double jmax = 0.0;
    for (auto k : by_sc[sc]) {
      bool any = false;
      for (const auto & r : rows[k]) {
        ++plans;
        ch.push_back(r.h.collision);
        rh.push_back(r.h.road);
        jmax = std::max(jmax, r.h.max_jerk);
        if (r.v.ok) {continue;}
        any = true;
        ++veto;
        if (r.v.check == sf::Check::Limits) {++lim;}
        else if (r.v.check == sf::Check::Road) {++road;}
        else if (r.v.check == sf::Check::Collision) {++coll;}
        else {++other;}
      }
      seq_veto += any;
    }
    tot_plans += plans;
    tot_veto += veto;
    tot_seq_veto += seq_veto;
    tot_seq += static_cast<long>(by_sc[sc].size());
    std::printf("%-18s %5zu %7ld %6ld %6ld %6ld %6ld %6ld  %9.3f %9.3f %8.3f %8.1f   (%d seqs with a veto)\n",
      sc.c_str(), by_sc[sc].size(), plans, veto, lim, road, coll, other, pct(ch, 0.0), pct(ch, 0.01),
      pct(rh, 0.0), jmax, seq_veto);
  }
  std::printf("TOTAL: %ld false vetoes in %ld plans (%.4f %%); %ld of %ld sequences would have been stopped; "
    "%d sequences excluded\n", tot_veto, tot_plans, 100.0 * tot_veto / std::max(1L, tot_plans), tot_seq_veto,
    tot_seq, excluded);
  std::printf("coll_min/p01 = smallest / 1st-percentile initial collision margin [m] at which the plan still passes "
    "(veto if < %.2f); road_min = smallest road margin [m] (veto if < %.2f); jerk_max excludes the step to standstill.\n",
    cfg.margin0, cfg.road_margin);

  std::printf("\nDETECTION of corrupted plans (every 10th clean plan, 11 corruptions)\n");
  std::printf("%-22s %-12s %7s %9s %10s  %s\n", "fault", "intended", "applied", "detected", "by_intended",
    "caught by");
  for (std::size_t f = 0; f < faults().size(); ++f) {
    long n = 0, det = 0, intended = 0;
    std::map<std::string, long> by;
    for (const auto & fs : frows) {
      for (const auto & r : fs) {
        if (r.fault != f) {continue;}
        ++n;
        det += !r.v.ok;
        intended += !r.v.ok && r.v.check == faults()[f].intended;
        ++by[sf::name(r.v.check)];
      }
    }
    std::string s;
    for (const auto & [k, c] : by) {s += k + " " + std::to_string(c) + "  ";}
    std::printf("%-22s %-12s %7ld %8.2f%% %9.2f%%  %s\n", faults()[f].name.c_str(), sf::name(faults()[f].intended), n,
      100.0 * det / std::max(1L, n), 100.0 * intended / std::max(1L, n), s.c_str());
  }
  std::printf("\nCSV: %s (one row per plan), %s (one row per corrupted plan)\n", csv.c_str(), fcsv.c_str());
  return 0;
}
