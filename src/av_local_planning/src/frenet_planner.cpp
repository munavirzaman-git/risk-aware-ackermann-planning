#include "av_local_planning/frenet_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "av_core/kinematic_bicycle.hpp"   // normalizeAngle
#include "av_core/polynomial.hpp"

namespace av_local_planning
{

using av_core::CartesianState;
using av_core::FrenetState;
using av_core::QuarticPolynomial;
using av_core::QuinticPolynomial;
using av_core::RefPoint;

FrenetPlanner::FrenetPlanner(
  const av_core::VehicleParams & vp, const Road & road, const FrenetPlannerConfig & cfg)
: vp_(vp),
  road_(road),
  cfg_(cfg),
  kappa_max_(std::tan(vp.max_steer) / vp.wheelbase),
  checker_(vp, cfg.collision_circles, cfg.collision_margin, true)
{
  // The reference is queried thousands of times per cycle: tabulate it once (linear interpolation
  // over 5 cm; position error ~ ds^2 / (8 R) < 1e-5 m for R >= 30 m).
  const int n = static_cast<int>(std::ceil(road_.ref.length() / table_ds_)) + 1;
  table_.reserve(n);
  for (int i = 0; i < n; ++i) {
    table_.push_back(road_.ref.at(std::min(i * table_ds_, road_.ref.length())));
  }
}

RefPoint FrenetPlanner::refAt(double s) const
{
  const double u = std::clamp(s / table_ds_, 0.0, static_cast<double>(table_.size() - 1));
  const std::size_t i = std::min(static_cast<std::size_t>(u), table_.size() - 2);
  const double w = u - i;
  const RefPoint & a = table_[i];
  const RefPoint & b = table_[i + 1];
  RefPoint r;
  r.s = s;
  r.x = a.x + w * (b.x - a.x);
  r.y = a.y + w * (b.y - a.y);
  r.theta = av_core::normalizeAngle(a.theta + w * av_core::normalizeAngle(b.theta - a.theta));
  r.kappa = a.kappa + w * (b.kappa - a.kappa);
  r.dkappa = a.dkappa + w * (b.dkappa - a.dkappa);
  return r;
}

namespace
{
enum class Lon { Keep, Stop };

struct LonProfile
{
  Lon kind;
  double T;
  QuarticPolynomial keep;
  QuinticPolynomial stop;
  double s_at(double t, double & sd, double & sdd) const
  {
    if (kind == Lon::Keep) {
      if (t <= T) {
        sd = keep.dp(t);
        sdd = keep.ddp(t);
        return keep.p(t);
      }
      sd = keep.dp(T);
      sdd = 0.0;
      return keep.p(T) + sd * (t - T);
    }
    if (t <= T) {
      sd = stop.dp(t);
      sdd = stop.ddp(t);
      return stop.p(t);
    }
    sd = 0.0;
    sdd = 0.0;
    return stop.p(T);
  }
  double jerk() const {return kind == Lon::Keep ? keep.jerkSquaredIntegral() : stop.jerkSquaredIntegral();}
};
}  // namespace

FrenetPlanResult FrenetPlanner::plan(
  const CartesianState & ego, const av_core::DistanceMap & map,
  const std::vector<av_core::OrientedBox> & obstacles, double target_speed, int preferred_lane,
  double previous_target_d) const
{
  using Clock = std::chrono::steady_clock;
  const auto t0 = Clock::now();
  FrenetPlanResult res;

  // Ego state in Frenet coordinates
  FrenetState f0;
  try {
    const double s_ego = road_.ref.project(ego.x, ego.y);
    f0 = av_core::cartesianToFrenet(road_.ref.at(s_ego), ego);
  } catch (const std::domain_error & e) {
    res.message = std::string("ego state not representable in the road frame: ") + e.what();
    return res;
  }
  const double d_dot0 = f0.d_p * f0.s_d;
  const double d_ddot0 = f0.d_pp * f0.s_d * f0.s_d + f0.d_p * f0.s_dd;
  const int pref_lane = std::clamp(preferred_lane, 0, road_.lanes - 1);
  const int prev_lane = std::isfinite(previous_target_d) ? road_.laneOf(previous_target_d) : -1;

  // Stop target: in front of the nearest obstacle ahead that overlaps the road.
  double s_stop = -1.0;
  {
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto & o : obstacles) {
      double smin = std::numeric_limits<double>::infinity(), dmin = smin, dmax = -smin;
      for (const auto & c : o.corners()) {
        const double s = road_.ref.project(c.x(), c.y());
        const auto r = road_.ref.at(s);
        const double d = -std::sin(r.theta) * (c.x() - r.x) + std::cos(r.theta) * (c.y() - r.y);
        smin = std::min(smin, s);
        dmin = std::min(dmin, d);
        dmax = std::max(dmax, d);
      }
      const bool on_road = dmax > road_.rightEdge() && dmin < road_.leftEdge();
      if (on_road && smin > f0.s && smin < nearest) {
        nearest = smin;
      }
    }
    const double front = vp_.length - vp_.rear_overhang;   // rear axle -> front bumper
    if (std::isfinite(nearest)) {
      s_stop = nearest - cfg_.stop_buffer - front - cfg_.collision_margin;
    }
  }

  // Lateral targets: around each lane centre, kept inside the road edges.
  std::vector<double> d_targets;
  for (int i = 0; i < road_.lanes; ++i) {
    for (double off : cfg_.lane_offsets) {
      const double d = road_.laneCenter(i) + off;
      if (d >= road_.rightEdge() + cfg_.edge_margin - 1e-9 && d <= road_.leftEdge() - cfg_.edge_margin + 1e-9) {
        d_targets.push_back(d);
      }
    }
  }

  const int n_steps = static_cast<int>(std::round(cfg_.horizon / cfg_.dt));
  const double L = vp_.wheelbase;

  auto build = [&](double d1, double t_lat, const LonProfile & lon, double v1) {
      Candidate c;
      c.d1 = d1;
      c.t_lat = t_lat;
      c.t_lon = lon.T;
      c.v1 = v1;
      c.stop = lon.kind == Lon::Stop;
      // Lateral profile: time domain d(t) at speed; arc-length domain d(s) at low speed / stopping.
      const bool spatial = lon.kind == Lon::Stop || f0.s_d < cfg_.low_speed;
      double sd_tmp, sdd_tmp;
      const double lat_len = spatial ?
        std::max(cfg_.min_lateral_length,
        std::min(lon.s_at(t_lat, sd_tmp, sdd_tmp), lon.s_at(lon.T, sd_tmp, sdd_tmp)) - f0.s) : 1.0;
      const QuinticPolynomial lat = spatial ?
        QuinticPolynomial(f0.d, f0.d_p, f0.d_pp, d1, 0.0, 0.0, lat_len) :
        QuinticPolynomial(f0.d, d_dot0, d_ddot0, d1, 0.0, 0.0, t_lat);
      const int lane = road_.laneOf(d1);
      const double off = d1 - road_.laneCenter(lane);
      const double j_lat = cfg_.k_jerk * lat.jerkSquaredIntegral() + cfg_.k_time * t_lat +
        cfg_.k_lat_offset * off * off + (lane != pref_lane ? cfg_.k_lane_change : 0.0) +
        (prev_lane >= 0 && lane != prev_lane ? cfg_.k_switch : 0.0);
      c.points.reserve(n_steps + 1);
      // Braking to a standstill: once a zero-speed profile reaches s_dot = 0 the vehicle stays
      // stopped (brakes hold; deceleration cannot make it reverse). This can only end the motion
      // earlier than the polynomial would, i.e. it errs on the safe side.
      const bool to_rest = v1 <= 0.0;
      bool at_rest = false;
      double s_rest = 0.0;
      for (int i = 0; i <= n_steps; ++i) {
        const double t = i * cfg_.dt;
        FrenetState f;
        f.s = lon.s_at(t, f.s_d, f.s_dd);
        if (to_rest && !at_rest && i > 0 && f.s_d <= 1e-6) {
          at_rest = true;
          s_rest = std::min(f.s, c.points.back().s);
        }
        if (at_rest) {
          f.s = s_rest;
          f.s_d = 0.0;
          f.s_dd = 0.0;
        }
        if (f.s_d < -1e-6) {
          c.reject_reason = "reverses";
          return c;
        }
        if (f.s > road_.ref.length()) {
          c.reject_reason = "leaves road reference";
          return c;
        }
        if (spatial) {
          const double sig = f.s - f0.s;
          if (sig <= lat_len) {
            f.d = lat.p(sig);
            f.d_p = lat.dp(sig);
            f.d_pp = lat.ddp(sig);
          } else {
            f.d = d1;
          }
        } else {
          double d_d = 0.0, d_dd = 0.0;
          if (t <= t_lat) {
            f.d = lat.p(t);
            d_d = lat.dp(t);
            d_dd = lat.ddp(t);
          } else {
            f.d = d1;
          }
          if (f.s_d < 1e-3) {
            if (std::abs(d_d) > 1e-3) {
              c.reject_reason = "lateral motion while stopped";
              return c;
            }
            f.d_p = 0.0;
            f.d_pp = 0.0;
          } else {
            av_core::lateralTimeToSpatial(f.s_d, f.s_dd, d_d, d_dd, f.d_p, f.d_pp);
          }
        }
        CartesianState cs;
        try {
          cs = av_core::frenetToCartesian(refAt(f.s), f);
        } catch (const std::domain_error &) {
          c.reject_reason = "frenet singularity";
          return c;
        }
        if (cs.v > vp_.max_speed + 1e-6) {
          c.reject_reason = "speed limit";
          return c;
        }
        if (cs.a > vp_.max_accel + 1e-6 || cs.a < -vp_.max_decel - 1e-6) {
          c.reject_reason = "acceleration limit";
          return c;
        }
        if (std::abs(cs.kappa) > kappa_max_) {
          c.reject_reason = "curvature limit";
          return c;
        }
        if (cs.v * cs.v * std::abs(cs.kappa) > cfg_.max_lat_accel) {
          c.reject_reason = "lateral acceleration limit";
          return c;
        }
        if (i > 0) {
          const double kd = (cs.kappa - c.points.back().kappa) / cfg_.dt;
          const double lk = L * cs.kappa;
          if (L * std::abs(kd) / (1.0 + lk * lk) > vp_.max_steer_rate * cfg_.steer_rate_tolerance) {
            c.reject_reason = "steering rate limit";
            return c;
          }
        }
        c.points.push_back(TrajPoint{t, cs.x, cs.y, cs.theta, cs.v, cs.a, cs.kappa, f.s, f.d});
      }
      const double v_end = c.points.back().v;
      const double j_lon = cfg_.k_jerk * lon.jerk() + cfg_.k_time * lon.T +
        cfg_.k_speed * (v_end - target_speed) * (v_end - target_speed);
      c.cost = cfg_.k_lat * j_lat + cfg_.k_lon * j_lon;
      c.kinematic_ok = true;
      return c;
    };

  for (double t_lat : cfg_.lat_durations) {
    for (double d1 : d_targets) {
      // Speed targets: v_target - k * step, plus 0 ("come to / stay at rest"), which must always
      // exist so that a vehicle stopped in front of a blockage has a way to stay stopped.
      std::vector<double> speeds;
      for (int k = 0; k < cfg_.speed_samples; ++k) {
        const double v1 = std::max(0.0, target_speed - k * cfg_.speed_step);
        speeds.push_back(v1);
        if (v1 <= 0.0) {
          break;
        }
      }
      if (speeds.back() > 0.0) {
        speeds.push_back(0.0);
      }
      for (double f : cfg_.reachable_fractions) {
        const double v_reach = std::min(target_speed, f0.s_d + f * vp_.max_accel * t_lat);
        if (std::none_of(speeds.begin(), speeds.end(), [&](double v) {return std::abs(v - v_reach) < 0.05;})) {
          speeds.push_back(v_reach);
        }
      }
      for (double v1 : speeds) {
        LonProfile lon{Lon::Keep, t_lat, QuarticPolynomial(f0.s, f0.s_d, f0.s_dd, v1, 0.0, t_lat),
          QuinticPolynomial(0, 0, 0, 1, 0, 0, 1)};
        res.candidates.push_back(build(d1, t_lat, lon, v1));
      }
      // Stop candidates: to the obstacle stop point (if ahead) and to "natural" stopping points
      // (s0 + v0^2 / 2b) so that the final approach and coming to rest are always representable.
      std::vector<double> stop_targets;
      if (s_stop > f0.s + 0.01) {
        stop_targets.push_back(s_stop);
      }
      // Natural stopping points: a vehicle must be able to stop where it physically can; whether
      // that point is safe is decided by the collision check, not by comparing it with s_stop.
      // Offered when stopping is relevant: an obstacle ahead, or already at low speed.
      if (s_stop > 0.0 || f0.s_d < cfg_.low_speed) {
        std::vector<double> decels = cfg_.natural_stop_decels;
        if (f0.s_dd < -0.1) {
          decels.push_back(-f0.s_dd);   // the deceleration already in progress
        }
        for (double b : decels) {
          stop_targets.push_back(f0.s + std::max(1e-3, f0.s_d * f0.s_d / (2.0 * b)));
        }
      }
      const bool lat_moves = std::abs(d1 - f0.d) > 1e-3 || std::abs(d_dot0) > 1e-3;
      for (double s1 : stop_targets) {
        std::vector<double> durations = cfg_.stop_durations;
        for (double f : cfg_.stop_duration_factors) {
          durations.push_back(std::clamp(f * 2.0 * (s1 - f0.s) / std::max(f0.s_d, 0.1), 0.3, 8.0));
        }
        for (double t_stop : durations) {
          (void)lat_moves;   // stop candidates use the arc-length lateral form: no timing constraint
          LonProfile lon{Lon::Stop, t_stop, QuarticPolynomial(0, 0, 0, 0, 0, 1),
            QuinticPolynomial(f0.s, f0.s_d, f0.s_dd, s1, 0.0, 0.0, t_stop)};
          res.candidates.push_back(build(d1, t_lat, lon, 0.0));
        }
      }
    }
  }
  res.n_candidates = static_cast<int>(res.candidates.size());

  // Collision-check the kinematically feasible candidates in cost order.
  std::vector<std::size_t> order;
  for (std::size_t i = 0; i < res.candidates.size(); ++i) {
    if (res.candidates[i].kinematic_ok) {
      order.push_back(i);
    }
  }
  res.n_kinematic_ok = static_cast<int>(order.size());
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
      return res.candidates[a].cost < res.candidates[b].cost;
    });
  for (std::size_t idx : order) {
    Candidate & c = res.candidates[idx];
    ++res.n_collision_checked;
    bool free = true;
    // The first sample is the present state, which no plan can change: check the future only, so a
    // vehicle already inside the safety margin can still plan its way back out of it.
    for (std::size_t i = 1; i < c.points.size(); ++i) {
      const auto & p = c.points[i];
      if (checker_.collides(map, av_core::Pose2{p.x, p.y, p.yaw})) {
        free = false;
        break;
      }
    }
    // Fail-safe terminal braking from the final state (constant lateral offset).
    if (free) {
      const TrajPoint & e = c.points.back();
      const double v = e.v;
      const double t_stop = v / cfg_.terminal_brake_decel;
      for (double t = cfg_.dt; t < t_stop + cfg_.dt && free; t += cfg_.dt) {
        const double tt = std::min(t, t_stop);
        const double s = e.s + v * tt - 0.5 * cfg_.terminal_brake_decel * tt * tt;
        if (s > road_.ref.length()) {
          break;
        }
        const RefPoint r = refAt(s);
        const av_core::Pose2 p{r.x - std::sin(r.theta) * e.d, r.y + std::cos(r.theta) * e.d, r.theta};
        free = !checker_.collides(map, p);
      }
      if (!free) {
        c.reject_reason = "no collision-free terminal braking";
        continue;
      }
    }
    if (free) {
      res.best = c;
      res.success = true;
      res.message = "ok";
      break;
    }
    c.reject_reason = "collision";
  }
  if (!res.success) {
    res.message = res.n_kinematic_ok ? "all kinematically feasible candidates collide" :
      "no kinematically feasible candidate";
  }
  res.time_ms = 1e3 * std::chrono::duration<double>(Clock::now() - t0).count();
  return res;
}

}  // namespace av_local_planning
