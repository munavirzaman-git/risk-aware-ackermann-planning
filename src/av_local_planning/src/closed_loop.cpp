#include "av_local_planning/closed_loop.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

#include "av_core/footprint.hpp"
#include "av_core/kinematic_bicycle.hpp"

namespace av_local_planning
{

namespace
{
double percentile(std::vector<double> v, double q)
{
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(std::round(q * (v.size() - 1)))];
}
}  // namespace

ClosedLoopResult runClosedLoop(
  const RoadScenario & sc, const av_core::VehicleParams & vp, const FrenetPlannerConfig & pcfg,
  const ClosedLoopConfig & cfg)
{
  ClosedLoopResult res;
  const auto grid = buildRoadGrid(sc.road, sc.obstacles);
  const av_core::DistanceMap dm(grid);
  FrenetPlanner planner(vp, sc.road, pcfg);
  std::mt19937 rng(cfg.seed);
  std::normal_distribution<double> n01(0.0, 1.0);

  av_core::CartesianState state = sc.ego;
  std::vector<TrajPoint> prev_plan;
  double prev_plan_t0 = 0.0;
  int prev_target_lane = -1;
  double prev_target_d = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> jumps, times;
  const int steps = static_cast<int>(std::round(cfg.duration / cfg.cycle));
  const double L = vp.wheelbase;
  res.min_clearance = std::numeric_limits<double>::infinity();

  for (int k = 0; k < steps; ++k) {
    const double t = k * cfg.cycle;
    // Stop when the road ahead no longer covers a full planning horizon.
    const double s_now = sc.road.ref.project(state.x, state.y);
    if (s_now + std::max(state.v, 1.0) * pcfg.horizon * 1.1 + 10.0 > sc.road.ref.length()) {
      res.completed = true;
      res.message = "reached end of usable road";
      break;
    }
    // Planner input: the (optionally noisy) state.
    av_core::CartesianState meas = state;
    if (cfg.noise_lateral > 0.0 || cfg.noise_heading > 0.0) {
      const double e = cfg.noise_lateral * n01(rng);
      meas.x += -std::sin(state.theta) * e;
      meas.y += std::cos(state.theta) * e;
      meas.theta += cfg.noise_heading * n01(rng);
    }
    av_core::CartesianState start = meas;
    if (cfg.start_from_plan && prev_plan.size() > 1) {
      const TrajPoint & e = prev_plan[1];   // where the previous plan says the vehicle is now
      const double dx = meas.x - e.x, dy = meas.y - e.y;
      const double lat = std::abs(-std::sin(e.yaw) * dx + std::cos(e.yaw) * dy);
      const double dh = std::abs(av_core::normalizeAngle(meas.theta - e.yaw));
      if (lat <= cfg.reset_lateral && dh <= cfg.reset_heading) {
        start = av_core::CartesianState{e.x, e.y, e.yaw, e.kappa, e.v, e.a};
      } else {
        ++res.resets;
      }
    }
    const auto r = planner.plan(start, dm, sc.obstacles, sc.target_speed, sc.preferred_lane, prev_target_d);
    times.push_back(r.time_ms);
    ++res.cycles;
    if (!r.success) {
      ++res.failures;
      res.message = "planner failed at t=" + std::to_string(t) + ": " + r.message;
      break;
    }
    static const std::vector<DynamicObstacle> kNone;
    const PlanRecord rec{t, &r.best, &kNone, &sc.obstacles, r.degraded, &planner, &dm, start};
    if (cfg.on_plan) {
      cfg.on_plan(rec);
    }
    std::vector<TrajPoint> plan = r.best.points;
    if (cfg.post_process) {
      std::vector<TrajPoint> out;
      if (cfg.post_process(rec, out)) {
        plan = std::move(out);
      }
    }

    // Consistency: compare with the previous plan at the same absolute times.
    if (!prev_plan.empty()) {
      double jump = 0.0;
      for (const auto & p : plan) {
        const double ta = t + p.t - prev_plan_t0;
        const int i = static_cast<int>(std::round(ta / pcfg.dt));
        if (i < 0 || i >= static_cast<int>(prev_plan.size())) {
          continue;
        }
        jump = std::max(jump, std::hypot(p.x - prev_plan[i].x, p.y - prev_plan[i].y));
      }
      jumps.push_back(jump);
    }
    const int target_lane = sc.road.laneOf(r.best.d1);
    if (prev_target_lane >= 0 && target_lane != prev_target_lane) {
      ++res.decision_flips;
    }
    prev_target_lane = target_lane;
    prev_target_d = r.best.d1;
    prev_plan = plan;
    prev_plan_t0 = t;

    // Execute one cycle with IDEAL TRACKING: a perfect controller keeps the vehicle on the plan, so
    // the true state becomes the plan's sample at t = cycle (world frame). With measurement-start
    // replanning, measurement noise therefore enters the commanded motion; with plan-start
    // replanning it only matters through the reset check.
    TrajPoint p0 = plan.front();
    p0.t = t;
    p0.x = state.x;
    p0.y = state.y;
    p0.yaw = state.theta;
    {
      const double s_true = sc.road.ref.project(state.x, state.y, s_now, 20.0);
      const auto ref = sc.road.ref.at(s_true);
      p0.s = s_true;
      p0.d = -std::sin(ref.theta) * (state.x - ref.x) + std::cos(ref.theta) * (state.y - ref.y);
    }
    res.executed.push_back(p0);
    state.x = plan[1].x;
    state.y = plan[1].y;
    state.theta = plan[1].yaw;
    state.v = plan[1].v;
    state.a = plan[1].a;
    state.kappa = plan[1].kappa;
    if (k == steps - 1) {
      res.completed = true;
      res.message = "ran full duration";
    }
  }

  // Executed-path metrics
  const auto & ex = res.executed;
  double sum_j2 = 0.0, sum_sr2 = 0.0;
  int n_d = 0;
  for (std::size_t i = 0; i < ex.size(); ++i) {
    const auto & p = ex[i];
    const auto car = av_core::vehicleBox(vp, p.x, p.y, p.yaw);
    for (const auto & o : sc.obstacles) {
      const double sep = av_core::satSeparation(car, o);
      res.min_clearance = std::min(res.min_clearance, sep);
      if (sep <= 0.0) {
        ++res.collisions;
      }
    }
    res.max_lat_accel = std::max(res.max_lat_accel, p.v * p.v * std::abs(p.kappa));
    res.max_abs_accel = std::max(res.max_abs_accel, std::abs(p.a));
    if (i > 0) {
      const auto & q = ex[i - 1];
      const double dt = p.t - q.t;
      res.max_abs_jerk = std::max(res.max_abs_jerk, std::abs(p.a - q.a) / dt);
      const double lk = L * p.kappa;
      const double sr = L * std::abs(p.kappa - q.kappa) / dt / (1.0 + lk * lk);
      res.max_steer_rate = std::max(res.max_steer_rate, sr);
      sum_j2 += (p.a - q.a) * (p.a - q.a) / (dt * dt);
      sum_sr2 += sr * sr;
      ++n_d;
      if (sc.road.laneOf(p.d) != sc.road.laneOf(q.d)) {
        ++res.lane_changes;
      }
    }
  }
  if (n_d) {
    res.rms_jerk = std::sqrt(sum_j2 / n_d);
    res.rms_steer_rate = std::sqrt(sum_sr2 / n_d);
  }
  int last_sign = 0;
  for (const auto & p : ex) {
    const int sgn = p.a > 0.2 ? 1 : (p.a < -0.2 ? -1 : 0);
    if (sgn != 0) {
      if (last_sign != 0 && sgn != last_sign) {
        ++res.accel_sign_changes;
      }
      last_sign = sgn;
    }
  }
  if (!jumps.empty()) {
    res.max_plan_jump = *std::max_element(jumps.begin(), jumps.end());
    res.median_plan_jump = percentile(jumps, 0.5);
  }
  res.plan_time_p95_ms = percentile(times, 0.95);
  if (!ex.empty()) {
    res.final_speed = ex.back().v;
    res.final_d = ex.back().d;
    res.final_s = ex.back().s;
  }
  return res;
}

}  // namespace av_local_planning
