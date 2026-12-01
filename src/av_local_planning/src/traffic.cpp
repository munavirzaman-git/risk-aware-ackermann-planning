#include "av_local_planning/traffic.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>
#include <stdexcept>

#include "av_core/footprint.hpp"
#include "av_core/polynomial.hpp"
#include "av_prediction/kalman_tracker.hpp"
#include "av_prediction/predictor.hpp"
#include "av_risk/maneuver_calibration.hpp"

namespace av_local_planning
{

TrafficPose trafficPose(const TrafficVehicle & tv, const Road & road, double t)
{
  TrafficPose p;
  // longitudinal: constant speed, then constant deceleration to rest
  if (t <= tv.brake_time) {
    p.s = tv.s0 + tv.v0 * t;
    p.v = tv.v0;
  } else {
    const double tb = tv.brake_time;
    const double t_stop = tv.brake_decel > 0.0 ? tv.v0 / tv.brake_decel : 1e9;
    const double tau = std::min(t - tb, t_stop);
    p.s = tv.s0 + tv.v0 * tb + tv.v0 * tau - 0.5 * tv.brake_decel * tau * tau;
    p.v = std::max(0.0, tv.v0 - tv.brake_decel * (t - tb));
  }
  // lateral: lane centre, quintic lane change, new lane centre
  const double d0 = road.laneCenter(tv.lane0);
  double d_dot = 0.0;
  if (tv.lane1 < 0 || t <= tv.change_time) {
    p.d = d0;
  } else {
    const double d1 = road.laneCenter(tv.lane1);
    const av_core::QuinticPolynomial q(d0, 0, 0, d1, 0, 0, tv.change_duration);
    const double tau = std::min(t - tv.change_time, tv.change_duration);
    p.d = q.p(tau);
    d_dot = t - tv.change_time < tv.change_duration ? q.dp(tau) : 0.0;
  }
  p.yaw = std::atan2(d_dot, std::max(p.v, 0.1));
  return p;
}

std::vector<std::string> trafficScenarioNames()
{
  return {"slow_lead_free", "slow_lead_blocked", "cut_in", "hard_brake"};
}

TrafficScenario makeTrafficScenario(const std::string & name, int seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::vector<Eigen::Vector2d> wp;
  for (double x = 0.0; x <= 700.0 + 1e-9; x += 5.0) {
    wp.emplace_back(x, 0.0);
  }
  Road road{av_core::ReferencePath(wp), 2, 3.5};
  av_core::CartesianState ego;
  ego.x = 10.0;
  ego.y = 0.0;
  ego.v = 12.0;
  TrafficScenario sc{name, seed, road, {}, ego, 12.0, 0, TrafficExpected::Follow, 0};
  // Dense platoon in lane 1 at speed v: keeps the adjacent lane occupied for the whole run.
  auto platoon = [&](double v) {
      for (double s = -60.0; s <= 300.0; s += 14.0 + 2.0 * u(rng)) {
        TrafficVehicle tv;
        tv.lane0 = 1;
        tv.s0 = s;
        tv.v0 = v;
        sc.traffic.push_back(tv);
      }
    };
  TrafficVehicle lead;
  lead.lane0 = 0;
  if (name == "slow_lead_free") {
    lead.s0 = sc.ego.x + 35.0 + 15.0 * u(rng);
    lead.v0 = 6.0 + 3.0 * u(rng);
    sc.target_speed = 13.0;
    sc.expected = TrafficExpected::Overtake;
    sc.traffic.push_back(lead);
  } else if (name == "slow_lead_blocked") {
    lead.s0 = sc.ego.x + 35.0 + 15.0 * u(rng);
    lead.v0 = 7.0 + 2.0 * u(rng);
    sc.target_speed = 13.0;
    sc.expected = TrafficExpected::Follow;
    sc.traffic.push_back(lead);
    platoon(lead.v0 + 0.5);
  } else if (name == "cut_in") {
    TrafficVehicle cut;
    cut.lane0 = 1;
    cut.lane1 = 0;
    cut.s0 = sc.ego.x + 14.0 + 6.0 * u(rng);
    cut.v0 = 9.0 + 2.0 * u(rng);
    cut.change_time = 1.0 + 1.0 * u(rng);
    cut.change_duration = 3.0;
    sc.expected = TrafficExpected::CutIn;
    sc.traffic.push_back(cut);
  } else if (name == "hard_brake") {
    lead.s0 = sc.ego.x + 3.72 + 2.3 + 22.0 + 6.0 * u(rng);   // ~22-28 m bumper gap at 12 m/s
    lead.v0 = 12.0;
    lead.brake_time = 4.0 + 2.0 * u(rng);
    lead.brake_decel = 5.0 + 2.0 * u(rng);
    sc.expected = TrafficExpected::HardBrake;
    sc.traffic.push_back(lead);
    platoon(12.0);
  } else {
    throw std::invalid_argument("unknown traffic scenario: " + name);
  }
  sc.lead_index = static_cast<int>(sc.traffic.size()) - (name == "slow_lead_blocked" || name == "hard_brake" ?
    static_cast<int>(sc.traffic.size()) : 1);
  // lead index: the in-lane-0 vehicle we inserted (first non-platoon vehicle)
  for (std::size_t i = 0; i < sc.traffic.size(); ++i) {
    if (sc.traffic[i].lane0 == 0 || sc.traffic[i].lane1 == 0) {
      sc.lead_index = static_cast<int>(i);
      break;
    }
  }
  return sc;
}

TrafficLoopResult runTrafficLoop(
  const TrafficScenario & sc, const av_core::VehicleParams & vp, const FrenetPlannerConfig & pcfg,
  const TrafficLoopConfig & cfg)
{
  TrafficLoopResult res;
  const auto grid = buildRoadGrid(sc.road, {});
  const av_core::DistanceMap dm(grid);
  FrenetPlanner planner(vp, sc.road, pcfg);
  std::mt19937 rng(cfg.seed);
  std::normal_distribution<double> noise(0.0, cfg.meas_sigma);
  const double dt = pcfg.dt;
  const double ego_front = vp.length - vp.rear_overhang;

  std::vector<av_prediction::KalmanTracker> trackers, ca_trackers;   // CV: prediction; CA: evidence
  for (std::size_t i = 0; i < sc.traffic.size(); ++i) {
    trackers.emplace_back(av_prediction::MotionModel::CV, 1.0, cfg.meas_sigma);
    ca_trackers.emplace_back(av_prediction::MotionModel::CA, 2.0, cfg.meas_sigma);
  }
  av_core::CartesianState state = sc.ego;
  std::vector<TrajPoint> prev;
  double prev_d1 = std::numeric_limits<double>::quiet_NaN();
  int prev_lane = sc.road.laneOf(sc.ego.y);
  int lead_steps = 0, rss_viol = 0;
  double gap_sum = 0.0;
  int gap_n = 0;
  std::vector<double> times;
  double sum_j2 = 0.0, sum_sr2 = 0.0, last_a = 0.0, last_kappa = 0.0;
  int n_d = 0;
  bool have_last = false;
  const int steps = static_cast<int>(std::round(cfg.duration / dt));

  for (int k = 0; k < steps; ++k) {
    const double t = k * dt;
    // --- truth, safety metrics ---
    const auto ego_box = av_core::vehicleBox(vp, state.x, state.y, state.theta);
    const double ego_s = state.x;
    const int ego_lane = sc.road.laneOf(state.y);
    if (ego_lane != prev_lane) {
      ++res.lane_changes;
      prev_lane = ego_lane;
    }
    double lead_gap = std::numeric_limits<double>::infinity(), lead_v = 0.0;
    std::vector<DynamicObstacle> dyn;
    for (std::size_t i = 0; i < sc.traffic.size(); ++i) {
      const auto & tv = sc.traffic[i];
      const auto tp = trafficPose(tv, sc.road, t);
      av_core::OrientedBox ob;
      ob.center = {tp.s, tp.d};
      ob.yaw = tp.yaw;
      ob.half_length = 0.5 * tv.length;
      ob.half_width = 0.5 * tv.width;
      const double sep = av_core::satSeparation(ego_box, ob);
      res.min_clearance = std::min(res.min_clearance, sep);
      if (sep <= 0.0) {
        ++res.collisions;
      }
      if (sc.road.laneOf(tp.d) == ego_lane && std::abs(tp.d - state.y) < 0.5 * sc.road.lane_width + 0.5 &&
        tp.s > ego_s)
      {
        const double gap = tp.s - 0.5 * tv.length - (ego_s + ego_front);
        if (gap < lead_gap) {
          lead_gap = gap;
          lead_v = tp.v;
        }
      }
      // --- perception: noisy measurement -> Kalman filter -> prediction ---
      auto & trk = trackers[i];
      auto & ca = ca_trackers[i];
      if (trk.initialised()) {
        trk.predict(dt);
        ca.predict(dt);
      }
      // Draw order = GCC's (right-to-left) evaluation of the former call
      // update(s + noise(rng), d + noise(rng)): lateral first. Keeps Phase 5 results reproducible.
      const double zy = tp.d + noise(rng);
      const double zx = tp.s + noise(rng);
      trk.update(zx, zy);
      ca.update(zx, zy);   // same measurements: the CV noise sequence (and Phase 5 results) are unchanged
      if (k >= 10 && std::abs(tp.s - ego_s) < 150.0) {   // tracked >= 1 s and within 150 m
        DynamicObstacle d;
        d.id = static_cast<int>(i);
        d.length = tv.length;
        d.width = tv.width;
        d.pred = av_prediction::predictLaneFollowing(trk, sc.road.ref, cfg.prediction_horizon, dt, 0.05, 2.0, 2.0);
        d.evidence = av_risk::detectManeuver(trk, ca, d.pred.front().yaw);
        if (cfg.ca_when_braking && d.evidence.lon) {
          d.pred = av_prediction::predictLaneFollowingCA(trk, ca, sc.road.ref, cfg.prediction_horizon, dt, 0.05, 2.0, 2.0);
        }
        dyn.push_back(std::move(d));
      }
    }
    if (std::isfinite(lead_gap)) {
      ++lead_steps;
      const double v_r = std::max(0.0, state.v), v_f = lead_v, rho = cfg.rss_response;
      const double v_rho = v_r + rho * cfg.rss_accel_max;
      const double d_rss = std::max(0.0, v_r * rho + 0.5 * cfg.rss_accel_max * rho * rho +
          v_rho * v_rho / (2.0 * cfg.rss_brake_min) - v_f * v_f / (2.0 * cfg.rss_brake_max));
      rss_viol += lead_gap < d_rss;
      res.min_gap = std::min(res.min_gap, lead_gap);
      if (state.v > 1.0) {
        res.min_time_gap = std::min(res.min_time_gap, lead_gap / state.v);
        if (std::abs(state.v - lead_v) < 0.5 && std::abs(state.a) < 0.3) {   // steady following
          gap_sum += lead_gap / state.v;
          ++gap_n;
        }
      }
      if (state.v > lead_v + 0.1) {
        res.min_ttc = std::min(res.min_ttc, lead_gap / (state.v - lead_v));
      }
    }
    if (k < 10) {   // hold speed while trackers initialise (1 s)
      state.x += state.v * dt;
      continue;
    }
    // --- plan (start from the previous plan's next sample, as validated in Phase 4) ---
    av_core::CartesianState start = state;
    if (prev.size() > 1) {
      start = av_core::CartesianState{prev[1].x, prev[1].y, prev[1].yaw, prev[1].kappa, prev[1].v, prev[1].a};
    }
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = planner.plan(start, dm, {}, sc.target_speed, sc.preferred_lane, prev_d1, dyn);
    times.push_back(1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    if (r.success) {
      static const std::vector<av_core::OrientedBox> kNoStatic;
      const PlanRecord rec{t, &r.best, &dyn, &kNoStatic, r.degraded, &planner, &dm, start};
      if (cfg.on_plan) {
        cfg.on_plan(rec);
      }
      res.degraded += r.degraded;
      res.emergency += r.emergency;
      prev = r.best.points;
      if (cfg.post_process) {
        std::vector<TrajPoint> out;
        if (cfg.post_process(rec, out)) {
          prev = std::move(out);
        }
      }
      prev_d1 = r.best.d1;
      const auto & n = prev[1];
      state = av_core::CartesianState{n.x, n.y, n.yaw, n.kappa, n.v, n.a};
      res.max_lat_accel = std::max(res.max_lat_accel, n.v * n.v * std::abs(n.kappa));
      res.max_abs_accel = std::max(res.max_abs_accel, std::abs(n.a));
      if (have_last) {   // executed comfort (consecutive executed samples)
        const double j = (n.a - last_a) / dt;
        const double lk = vp.wheelbase * n.kappa;
        const double sr = vp.wheelbase * std::abs(n.kappa - last_kappa) / dt / (1.0 + lk * lk);
        res.max_abs_jerk = std::max(res.max_abs_jerk, std::abs(j));
        res.max_steer_rate = std::max(res.max_steer_rate, sr);
        sum_j2 += j * j;
        sum_sr2 += sr * sr;
        ++n_d;
      }
      last_a = n.a;
      last_kappa = n.kappa;
      have_last = true;
    } else {
      have_last = false;   // emergency braking is not a planned motion: restart comfort metrics
      ++res.failures;   // emergency: brake straight at the vehicle's limit
      prev.clear();
      const double v_new = std::max(0.0, state.v - vp.max_decel * dt);
      if (cfg.fallback_along_lane) {   // idealised lane keeping: along the road (straight roads: +x)
        state.x += 0.5 * (state.v + v_new) * dt;
        state.theta = 0.0;
      } else {                         // Phase 5 behaviour: along the current heading
        state.x += 0.5 * (state.v + v_new) * dt * std::cos(state.theta);
        state.y += 0.5 * (state.v + v_new) * dt * std::sin(state.theta);
      }
      state.v = v_new;
      state.a = -vp.max_decel;
      state.kappa = 0.0;
    }
  }
  res.completed = true;
  res.message = "ran full duration";
  if (n_d) {
    res.rms_jerk = std::sqrt(sum_j2 / n_d);
    res.rms_steer_rate = std::sqrt(sum_sr2 / n_d);
  }
  res.final_speed = state.v;
  res.distance = state.x - sc.ego.x;   // straight scenario roads: s = x
  res.mean_speed = res.distance / cfg.duration;
  res.rss_violation_frac = lead_steps ? static_cast<double>(rss_viol) / lead_steps : 0.0;
  if (gap_n) {
    res.mean_time_gap_following = gap_sum / gap_n;
  }
  const auto lp = trafficPose(sc.traffic[sc.lead_index], sc.road, cfg.duration);
  res.passed_lead = state.x > lp.s;
  if (!times.empty()) {
    std::sort(times.begin(), times.end());
    res.plan_time_p95_ms = times[static_cast<std::size_t>(0.95 * (times.size() - 1))];
  }
  return res;
}

namespace
{
std::string num(double v)
{
  if (!std::isfinite(v)) {
    v = 1e9;
  }
  std::ostringstream os;
  os << std::setprecision(12) << v;
  std::string t = os.str();
  if (t.find_first_of(".eE") == std::string::npos) {
    t += ".0";
  }
  return t;
}
template<typename F>
std::string list(const std::vector<TrafficVehicle> & tv, F f)
{
  std::string out = "[";
  for (std::size_t i = 0; i < tv.size(); ++i) {
    out += (i ? ", " : "") + num(f(tv[i]));
  }
  return out + "]";
}
}  // namespace

void writeTrafficScenarioYaml(const TrafficScenario & sc, const std::string & path)
{
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  std::string xs = "[", ys = "[";
  for (double s = 0.0; s <= sc.road.ref.length() + 1e-9; s += 1.0) {
    const auto r = sc.road.ref.at(s);
    xs += (s > 0 ? ", " : "") + num(r.x);
    ys += (s > 0 ? ", " : "") + num(r.y);
  }
  xs += "]";
  ys += "]";
  const auto & t = sc.traffic;
  f << "# Traffic scenario " << sc.name << " seed " << sc.seed << " (exported by traffic_benchmark).\n"
    << "/**:\n  ros__parameters:\n    road:\n"
    << "      name: " << sc.name << "_" << sc.seed << "\n"
    << "      lanes: " << sc.road.lanes << "\n"
    << "      lane_width: " << num(sc.road.lane_width) << "\n"
    << "      target_speed: " << num(sc.target_speed) << "\n"
    << "      preferred_lane: " << sc.preferred_lane << "\n"
    << "      start: [" << num(sc.ego.x) << ", " << num(sc.ego.y) << ", " << num(sc.ego.theta) << ", "
    << num(sc.ego.v) << "]\n"
    << "      x: " << xs << "\n      y: " << ys << "\n"
    << "      traffic:\n"
    << "        lane0: " << list(t, [](auto & v) {return static_cast<double>(v.lane0);}) << "\n"
    << "        s0: " << list(t, [](auto & v) {return v.s0;}) << "\n"
    << "        v0: " << list(t, [](auto & v) {return v.v0;}) << "\n"
    << "        brake_time: " << list(t, [](auto & v) {return v.brake_time;}) << "\n"
    << "        brake_decel: " << list(t, [](auto & v) {return v.brake_decel;}) << "\n"
    << "        change_time: " << list(t, [](auto & v) {return v.change_time;}) << "\n"
    << "        lane1: " << list(t, [](auto & v) {return static_cast<double>(v.lane1);}) << "\n"
    << "        change_duration: " << list(t, [](auto & v) {return v.change_duration;}) << "\n"
    << "        length: " << list(t, [](auto & v) {return v.length;}) << "\n"
    << "        width: " << list(t, [](auto & v) {return v.width;}) << "\n";
}

}  // namespace av_local_planning
