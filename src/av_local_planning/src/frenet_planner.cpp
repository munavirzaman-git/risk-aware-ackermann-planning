#include "av_local_planning/frenet_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <utility>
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
enum class Lon { Keep, Stop, Follow, Brake };

struct LonProfile
{
  Lon kind;
  double T;
  QuarticPolynomial keep;
  QuinticPolynomial stop;
  // Brake: jerk-limited maximum braking from (s0, v0, a0): acceleration ramps down at jerk jb to
  // -bb, then stays there until standstill; the vehicle then holds (no reversing).
  double s0{0.0}, v0{0.0}, a0{0.0}, jb{10.0}, bb{5.0};
  double s_brake(double t, double & sd, double & sdd) const
  {
    const double a_start = std::max(a0, -bb);
    const double t1 = (a_start + bb) / jb;   // end of the jerk ramp
    double s = s0, v = v0, a = a_start;
    const double h = 0.005;                  // fine integration (exact enough, cheap: <= T / h steps)
    for (double tt = 0.0; tt < t - 1e-12; tt += h) {
      const double dt = std::min(h, t - tt);
      const double a_next = tt + dt < t1 ? a_start - jb * (tt + dt) : -bb;
      const double v_next = v + 0.5 * (a + a_next) * dt;
      if (v_next <= 0.0) {   // stops inside this step
        const double frac = v / std::max(1e-12, v - v_next);
        s += 0.5 * v * frac * dt;
        sd = 0.0;
        sdd = 0.0;
        return s;
      }
      s += 0.5 * (v + v_next) * dt;
      v = v_next;
      a = a_next;
    }
    sd = v;
    sdd = v > 0.0 ? a : 0.0;
    return s;
  }
  double s_at(double t, double & sd, double & sdd) const
  {
    if (kind == Lon::Brake) {
      return s_brake(t, sd, sdd);
    }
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
    sdd = 0.0;
    if (kind == Lon::Follow) {   // continue at the lead's speed after T
      sd = stop.dp(T);
      return stop.p(T) + sd * (t - T);
    }
    sd = 0.0;
    return stop.p(T);
  }
  double jerk() const {return kind == Lon::Keep ? keep.jerkSquaredIntegral() : stop.jerkSquaredIntegral();}
};
}  // namespace

namespace
{
// Checks against moving obstacles for one planning cycle (Frenet tracks of their predictions are
// computed once). Shared by FrenetPlanner::plan (candidates) and FrenetPlanner::validate
// (externally modified trajectories), so both use exactly the same rules.
class DynamicChecks
{
public:
  DynamicChecks(
    const Road & road, const av_core::VehicleParams & vp, const FrenetPlannerConfig & cfg,
    const av_core::FootprintChecker & checker, std::function<RefPoint(double)> refAt_fn,
    const FrenetState & f0_in, const std::vector<DynamicObstacle> & dynamic_in)
  : road_(road), vp_(vp), cfg_(cfg), checker_(checker), refAt(std::move(refAt_fn)), f0(f0_in),
    dynamic(dynamic_in), obs_sd_(dynamic_in.size()), ego_front(vp.length - vp.rear_overhang),
    kappa_(cfg.margin_policy == MarginPolicy::RiskAware ? av_risk::kappa(cfg.risk_eps) : 0.0)
  {
    for (std::size_t k = 0; k < dynamic.size(); ++k) {
      double so = -1.0;
      for (const auto & st : dynamic[k].pred) {
        if (so < 0.0) {
          so = road_.ref.project(st.pos.x(), st.pos.y());   // full search once per obstacle
        }
        double dd = 0.0;
        for (int it = 0; it < 4; ++it) {   // local Newton refinement on the tabulated reference
          const RefPoint r = refAt(so);
          const double c = std::cos(r.theta), sn = std::sin(r.theta);
          const double along = (st.pos.x() - r.x) * c + (st.pos.y() - r.y) * sn;
          dd = -(st.pos.x() - r.x) * sn + (st.pos.y() - r.y) * c;
          so = std::clamp(so + along / std::max(1e-3, 1.0 - r.kappa * dd), 0.0, road_.ref.length());
        }
        obs_sd_[k].emplace_back(so, dd);
      }
    }
  }

  std::pair<double, double> obsAt(std::size_t k, double t) const
  {
      const auto & tr = obs_sd_[k];
      return tr[std::min(tr.size() - 1, static_cast<std::size_t>(std::max(0.0, std::round(t / cfg_.dt))))];
    }

  bool collides(double x, double y, double yaw, double t) const
  {
    if (cfg_.dynamic_geometry == DynamicGeometry::Boxes) {
      return collidesBoxes(x, y, yaw, t);
    }
      const double c = std::cos(yaw), sn = std::sin(yaw);
      for (const auto & ob : dynamic) {
        if (ob.pred.empty()) {
          continue;
        }
        const auto & st = ob.at(t, cfg_.dt);
        if (std::abs(st.pos.x() - x) > 12.0 + ob.length || std::abs(st.pos.y() - y) > 12.0 + ob.length) {
          continue;   // far apart: cannot touch
        }
        const double ro = std::hypot(ob.length / 6.0, ob.width / 2.0);
        const double oc = std::cos(st.yaw), os = std::sin(st.yaw);
        const double geom = checker_.circleRadius() + ro;
        const bool risk = cfg_.margin_policy == MarginPolicy::RiskAware;
        const double fixed = cfg_.margin_policy == MarginPolicy::WorstCase ? cfg_.worstcase_margin : cfg_.dynamic_margin;
        Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
        if (risk) {
          cov = relativeCov(ob, st, t, yaw);
        }
        for (double eo : checker_.circleOffsets()) {
          const double ex = x + eo * c, ey = y + eo * sn;
          for (double k : {-1.0, 0.0, 1.0}) {
            const double ox = st.pos.x() + k * ob.length / 3.0 * oc, oy = st.pos.y() + k * ob.length / 3.0 * os;
            const double d2 = (ex - ox) * (ex - ox) + (ey - oy) * (ey - oy);
            double lim = geom + fixed;
            if (risk) {   // chance-constrained margin along the obstacle -> ego direction
              const double d = std::sqrt(d2);
              const Eigen::Vector2d n = d > 1e-6 ? Eigen::Vector2d((ex - ox) / d, (ey - oy) / d) : Eigen::Vector2d(1.0, 0.0);
              lim = geom + std::max(cfg_.risk_margin_floor, kappa_ * av_risk::directionalSigma(cov, n));
            }
            if (d2 < lim * lim) {
              return true;
            }
          }
        }
      }
      return false;
    }

  double margin(const std::vector<TrajPoint> & pts) const
  {
      double m = std::numeric_limits<double>::infinity();
      for (std::size_t k = 0; k < dynamic.size(); ++k) {
        if (dynamic[k].pred.empty()) {
          continue;
        }
        for (std::size_t i = 1; i < pts.size(); ++i) {
          const auto & p = pts[i];
          const auto [so, dd] = obsAt(k, p.t);
          if (std::abs(dd - p.d) >= 0.5 * (vp_.width + dynamic[k].width) + 0.5 || so < p.s) {
            continue;
          }
          m = std::min(m, so - 0.5 * dynamic[k].length - (p.s + ego_front) -
            requiredGap(k, p, true));
        }
      }
      return m;
    }

  bool violated(const std::vector<TrajPoint> & pts) const
  {
      const int ego_lane0 = road_.laneOf(f0.d);
      for (std::size_t k = 0; k < dynamic.size(); ++k) {
        if (dynamic[k].pred.empty()) {
          continue;
        }
        const bool other_lane_now = road_.laneOf(obsAt(k, 0.0).second) != ego_lane0;
        double prev_gap = std::numeric_limits<double>::quiet_NaN();
        bool from_start = true;   // overlap continuous since the first sample (pre-existing situation)
        for (std::size_t i = 1; i < pts.size(); ++i) {
          const auto & p = pts[i];
          const auto [so, dd] = obsAt(k, p.t);
          const double lat_overlap = 0.5 * (vp_.width + dynamic[k].width) + 0.5;
          if (std::abs(dd - p.d) >= lat_overlap) {
            prev_gap = std::numeric_limits<double>::quiet_NaN();
            from_start = false;
            continue;
          }
          double gap, required;
          if (so >= p.s) {   // vehicle ahead
            gap = so - 0.5 * dynamic[k].length - (p.s + ego_front);
            required = requiredGap(k, p, true);
          } else {           // vehicle behind: only constrains moving in front of someone
            if (!other_lane_now) {
              prev_gap = std::numeric_limits<double>::quiet_NaN();
              from_start = false;
              continue;
            }
            gap = (p.s - vp_.rear_overhang) - (so + 0.5 * dynamic[k].length);
            required = requiredGap(k, p, false);
          }
          // Who created the violation decides the rule. If it already existed at the start, or the
          // other vehicle came to us (we stayed in our lane), the gap may be too small but must not
          // shrink. If the plan itself moves us next to/in front of a vehicle, nothing is allowed.
          const bool others_doing = from_start || std::abs(p.d - f0.d) < 0.5;
          const bool recovering = others_doing && (!std::isfinite(prev_gap) || gap >= prev_gap - 1e-3);
          if (gap < required && !recovering) {
            return true;
          }
          prev_gap = gap;
        }
      }
      return false;
    }

  // Exact rectangles with per-axis margins (see DynamicGeometry::Boxes).
  bool collidesBoxes(double x, double y, double yaw, double t) const
  {
    const double off = 0.5 * vp_.length - vp_.rear_overhang;
    const Eigen::Vector2d ce(x + off * std::cos(yaw), y + off * std::sin(yaw));
    const double ehl = 0.5 * vp_.length, ehw = 0.5 * vp_.width;
    for (const auto & ob : dynamic) {
      if (ob.pred.empty()) {
        continue;
      }
      const auto & st = ob.at(t, cfg_.dt);
      const Eigen::Vector2d d = st.pos - ce;
      if (std::abs(d.x()) > 12.0 + ob.length || std::abs(d.y()) > 12.0 + ob.length) {
        continue;
      }
      const bool risk = cfg_.margin_policy == MarginPolicy::RiskAware;
      const double fixed = cfg_.margin_policy == MarginPolicy::WorstCase ? cfg_.worstcase_margin : cfg_.dynamic_margin;
      Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
      if (risk) {
        cov = relativeCov(ob, st, t, yaw);
      }
      const Eigen::Vector2d ea(std::cos(yaw), std::sin(yaw)), eb(-ea.y(), ea.x());
      const Eigen::Vector2d oa(std::cos(st.yaw), std::sin(st.yaw)), obv(-oa.y(), oa.x());
      const double ohl = 0.5 * ob.length, ohw = 0.5 * ob.width;
      bool separated = false;
      for (const Eigen::Vector2d & u : {ea, eb, oa, obv}) {
        const double re = ehl * std::abs(u.dot(ea)) + ehw * std::abs(u.dot(eb));
        const double rob = ohl * std::abs(u.dot(oa)) + ohw * std::abs(u.dot(obv));
        const double sep = std::abs(u.dot(d)) - re - rob;
        double margin = fixed;
        if (risk) {
          margin = kappa_ * av_risk::directionalSigma(cov, u);
          // No reversing: if closing the separation along u needs the obstacle to move BACKWARDS
          // along its heading, its reach is bounded by its current uncertainty plus the distance its
          // mean travels (a stopped car does not roll towards the car behind it).
          const double toward = -(u.dot(d) >= 0.0 ? 1.0 : -1.0) * u.dot(oa);   // obstacle motion needed
          if (toward < -0.5) {
            margin = std::min(margin, noReversalBound(ob, t, u, yaw));
          }
          margin = std::max(cfg_.risk_margin_floor, margin);
        }
        if (sep >= margin) {
          separated = true;
          break;
        }
      }
      if (!separated) {
        return true;
      }
    }
    return false;
  }

  // Following slot: the nominal 1.5 s time gap, but never closer than the policy's own hard floor
  // (+0.5 m), so following candidates are consistent with the safe-distance check.
  double followGap(std::size_t k, double t, double v_lead) const
  {
    const double nominal = cfg_.follow_standstill + cfg_.follow_time_gap * v_lead;
    if (cfg_.margin_policy == MarginPolicy::Nominal) {
      return nominal;
    }
    TrajPoint p;
    p.t = t;
    p.v = v_lead;
    p.yaw = dynamic[k].at(t, cfg_.dt).yaw;
    return std::max(nominal, requiredGap(k, p, true) + 0.5);
  }

  // Required gap to vehicle k at the ego sample p (obstacle ahead: ego is the rear vehicle; behind:
  // the obstacle is the rear vehicle and we must not move in front of it closer than this).
  double requiredGap(std::size_t k, const TrajPoint & p, bool obstacle_ahead) const
  {
    const auto & ob = dynamic[k];
    const double v_obs = ob.at(p.t, cfg_.dt).vel.norm();
    switch (cfg_.margin_policy) {
      case MarginPolicy::WorstCase:
        return cfg_.min_standstill + cfg_.worstcase_time_gap * (obstacle_ahead ? p.v : v_obs);
      case MarginPolicy::RiskAware: {
          const double v_r = obstacle_ahead ? p.v : v_obs, v_f = obstacle_ahead ? v_obs : p.v;
          const double rss = av_risk::rssDistance(v_r, v_f, cfg_.rss_response, vp_.max_accel,
              cfg_.rss_brake_min, cfg_.rss_brake_max);
          // position uncertainty along the road direction (obstacle + ego)
          const auto & st = ob.at(p.t, cfg_.dt);
          const Eigen::Matrix2d cov = relativeCov(ob, st, p.t, p.yaw);
          const Eigen::Vector2d along(std::cos(p.yaw), std::sin(p.yaw));
          double unc = kappa_ * av_risk::directionalSigma(cov, along);
          if (obstacle_ahead) {   // the car ahead does not roll back towards us (see collidesBoxes)
            unc = std::min(unc, noReversalBound(ob, p.t, along, p.yaw));
          }
          return cfg_.min_standstill + rss + unc;
        }
      case MarginPolicy::Nominal:
      default:
        return cfg_.min_standstill + cfg_.min_time_gap * (obstacle_ahead ? p.v : v_obs);
    }
  }

  // Bound on how far the obstacle can come back along -u (u roughly along its heading): current
  // uncertainty (kappa * sigma at t = 0) plus the distance its mean travels by t.
  double noReversalBound(const DynamicObstacle & ob, double t, const Eigen::Vector2d & u, double ego_yaw) const
  {
    const auto & s0 = ob.pred.front();
    const auto & st = ob.at(t, cfg_.dt);
    const double sigma0 = av_risk::directionalSigma(relativeCov(ob, s0, 0.0, ego_yaw), u);
    return kappa_ * sigma0 + (st.pos - s0.pos).norm();
  }

  // Relative position covariance (obstacle prediction, manoeuvre-calibrated if available, + ego).
  Eigen::Matrix2d relativeCov(
    const DynamicObstacle & ob, const av_prediction::PredictedState & st, double t, double ego_yaw) const
  {
    const Eigen::Matrix2d obs = cfg_.calibration ? cfg_.calibration->apply(st.cov, t, st.yaw, ob.evidence) : st.cov;
    return obs + cfg_.ego_uncertainty.covariance(ego_yaw);
  }

private:
  const Road & road_;
  const av_core::VehicleParams & vp_;
  const FrenetPlannerConfig & cfg_;
  const av_core::FootprintChecker & checker_;
  std::function<RefPoint(double)> refAt;
  FrenetState f0;
  const std::vector<DynamicObstacle> & dynamic;
  std::vector<std::vector<std::pair<double, double>>> obs_sd_;
  double ego_front;
  double kappa_{0.0};
};
}  // namespace

FrenetPlanResult FrenetPlanner::plan(
  const CartesianState & ego, const av_core::DistanceMap & map,
  const std::vector<av_core::OrientedBox> & obstacles, double target_speed, int preferred_lane,
  double previous_target_d, const std::vector<DynamicObstacle> & dynamic) const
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

  // Moving obstacles: same checks for candidates here and for validate() (DynamicChecks).
  const DynamicChecks dyn_checks(road_, vp_, cfg_, checker_, [this](double s) {return refAt(s);}, f0, dynamic);
  auto obsAt = [&](std::size_t k, double t) {return dyn_checks.obsAt(k, t);};
  const double ego_front = vp_.length - vp_.rear_overhang;
  auto dynCollides = [&](double x, double y, double yaw, double t) {return dyn_checks.collides(x, y, yaw, t);};
  auto safeDistanceMargin = [&](const std::vector<TrajPoint> & pts) {return dyn_checks.margin(pts);};
  auto safeDistanceViolated = [&](const std::vector<TrajPoint> & pts) {return dyn_checks.violated(pts);};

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
      c.stop = lon.kind == Lon::Stop || lon.kind == Lon::Brake;
      // Lateral profile: time domain d(t) at speed; arc-length domain d(s) at low speed / stopping.
      const bool spatial = lon.kind == Lon::Stop || lon.kind == Lon::Brake || f0.s_d < cfg_.low_speed;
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
          // same jerk test as the validator (step to standstill exempt)
          const auto & prev = c.points.back();
          const bool stopping = cs.v < 0.05 && prev.v <= vp_.max_decel * cfg_.dt + 0.05;
          if (cfg_.max_plan_jerk > 0.0 && !stopping && std::abs(cs.a - prev.a) / cfg_.dt > cfg_.max_plan_jerk) {
            c.reject_reason = "jerk limit";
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
      // Following candidates: behind the nearest vehicle predicted to be in the target lane at T.
      for (double t_f : cfg_.follow_durations) {
        int lead = -1;
        double lead_s = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < dynamic.size(); ++k) {
          if (dynamic[k].pred.empty() || obsAt(k, 0.0).first < f0.s) {
            continue;   // only vehicles ahead now
          }
          const auto [so, dd] = obsAt(k, t_f);
          if (road_.laneOf(dd) != road_.laneOf(d1) ||
            std::abs(dd - road_.laneCenter(road_.laneOf(dd))) > 0.5 * road_.lane_width)
          {
            continue;
          }
          if (so < lead_s) {
            lead_s = so;
            lead = static_cast<int>(k);
          }
        }
        if (lead < 0) {
          continue;
        }
        const double v_lead = dynamic[lead].at(t_f, cfg_.dt).vel.norm();
        const double s_tgt = lead_s - 0.5 * dynamic[lead].length - ego_front -
          dyn_checks.followGap(static_cast<std::size_t>(lead), t_f, v_lead);
        if (s_tgt <= f0.s + 0.5) {
          continue;
        }
        LonProfile lon{Lon::Follow, t_f, QuarticPolynomial(0, 0, 0, 0, 0, 1),
          QuinticPolynomial(f0.s, f0.s_d, f0.s_dd, s_tgt, v_lead, 0.0, t_f)};
        res.candidates.push_back(build(d1, t_lat, lon, v_lead));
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
  int fallback_idx = -1;
  double fallback_margin = -std::numeric_limits<double>::infinity();
  for (std::size_t idx : order) {
    Candidate & c = res.candidates[idx];
    ++res.n_collision_checked;
    bool free = true;
    // The first sample is the present state, which no plan can change: check the future only, so a
    // vehicle already inside the safety margin can still plan its way back out of it.
    for (std::size_t i = 1; i < c.points.size(); ++i) {
      const auto & p = c.points[i];
      if (checker_.collides(map, av_core::Pose2{p.x, p.y, p.yaw}) || dynCollides(p.x, p.y, p.yaw, p.t)) {
        free = false;
        break;
      }
    }
    bool sd_violation = false;
    if (free && !dynamic.empty() && safeDistanceViolated(c.points)) {
      sd_violation = true;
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
        free = !checker_.collides(map, p) && !dynCollides(p.x, p.y, p.yaw, e.t + tt);
      }
      if (!free) {
        c.reject_reason = "no collision-free terminal braking";
        continue;
      }
    }
    if (free && sd_violation) {
      c.reject_reason = "safe distance";
      if (cfg_.allow_degraded) {   // keep the least-violating collision-free candidate
        const double m = safeDistanceMargin(c.points);
        if (fallback_idx < 0 || m > fallback_margin) {
          fallback_idx = static_cast<int>(idx);
          fallback_margin = m;
        }
      }
      continue;
    }
    if (free) {
      res.best = c;
      res.success = true;
      res.message = "ok";
      break;
    }
    c.reject_reason = "collision";
  }
  if (!res.success && fallback_idx >= 0) {
    res.best = res.candidates[fallback_idx];
    res.success = true;
    res.degraded = true;
    res.message = "degraded: safe distance not achievable, collision-free candidate used";
  }
  if (!res.success && cfg_.emergency_stop) {
    // Planned emergency stop: jerk-limited maximum braking, easing to the nearest lane centre (or
    // holding the current offset). Checked for kinematics and for PHYSICAL collision (no chance
    // margins, no safe-distance rule): when no candidate can keep the margins, braking as well as
    // physically possible is the best remaining action. Preference: collision-free, then the one
    // that stops first.
    FrenetPlannerConfig phys = cfg_;
    phys.margin_policy = MarginPolicy::Nominal;
    phys.dynamic_margin = 0.0;
    phys.dynamic_geometry = DynamicGeometry::Boxes;
    const DynamicChecks phys_checks(road_, vp_, phys, checker_, [this](double s) {return refAt(s);}, f0, dynamic);
    LonProfile brake{Lon::Brake, cfg_.horizon, QuarticPolynomial(0, 0, 0, 0, 0, 1), QuinticPolynomial(0, 0, 0, 1, 0, 0, 1)};
    brake.s0 = f0.s;
    brake.v0 = f0.s_d;
    brake.a0 = f0.s_dd;
    brake.jb = cfg_.emergency_jerk;
    brake.bb = cfg_.emergency_decel_fraction * vp_.max_decel;
    int best_k = -1;
    bool best_free = false;
    for (double d1 : {road_.laneCenter(road_.laneOf(f0.d)), f0.d}) {
      Candidate e = build(d1, cfg_.lat_durations.back(), brake, 0.0);
      if (!e.kinematic_ok) {
        continue;
      }
      bool free = true;
      for (std::size_t i = 1; i < e.points.size() && free; ++i) {
        const auto & p = e.points[i];
        free = !checker_.collides(map, av_core::Pose2{p.x, p.y, p.yaw}) && !phys_checks.collides(p.x, p.y, p.yaw, p.t);
      }
      e.reject_reason = free ? "" : "emergency (physical collision predicted)";
      res.candidates.push_back(e);
      if (best_k < 0 || (free && !best_free)) {
        best_k = static_cast<int>(res.candidates.size()) - 1;
        best_free = free;
      }
    }
    if (best_k >= 0) {
      res.best = res.candidates[best_k];
      res.success = true;
      res.emergency = true;
      res.message = best_free ? "emergency stop (planned)" : "emergency stop (planned; collision predicted)";
    }
  }
  if (!res.success) {
    res.message = res.n_kinematic_ok ? "all kinematically feasible candidates collide" :
      "no kinematically feasible candidate";
  }
  res.time_ms = 1e3 * std::chrono::duration<double>(Clock::now() - t0).count();
  return res;
}

void FrenetPlanner::fillFrenet(std::vector<TrajPoint> & pts) const
{
  for (auto & p : pts) {
    double so = std::clamp(p.s, 0.0, road_.ref.length());
    double dd = 0.0;
    for (int it = 0; it < 4; ++it) {   // local Newton projection on the tabulated reference
      const RefPoint r = refAt(so);
      const double c = std::cos(r.theta), sn = std::sin(r.theta);
      const double along = (p.x - r.x) * c + (p.y - r.y) * sn;
      dd = -(p.x - r.x) * sn + (p.y - r.y) * c;
      so = std::clamp(so + along / std::max(1e-3, 1.0 - r.kappa * dd), 0.0, road_.ref.length());
    }
    p.s = so;
    p.d = dd;
  }
}

std::string FrenetPlanner::validate(
  const std::vector<TrajPoint> & pts, const av_core::DistanceMap & map, const CartesianState & ego,
  const std::vector<DynamicObstacle> & dynamic) const
{
  if (pts.size() < 2) {
    return "too short";
  }
  FrenetState f0;
  try {
    f0 = av_core::cartesianToFrenet(road_.ref.at(road_.ref.project(ego.x, ego.y)), ego);
  } catch (const std::domain_error &) {
    return "ego state not representable in the road frame";
  }
  // Kinematic limits: the same tests as for candidates.
  const double L = vp_.wheelbase;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const auto & p = pts[i];
    if (p.v < -1e-6) {
      return "reverses";
    }
    if (p.v > vp_.max_speed + 1e-6) {
      return "speed limit";
    }
    if (p.a > vp_.max_accel + 1e-6 || p.a < -vp_.max_decel - 1e-6) {
      return "acceleration limit";
    }
    if (std::abs(p.kappa) > kappa_max_ + 1e-9) {
      return "curvature limit";
    }
    if (p.v * p.v * std::abs(p.kappa) > cfg_.max_lat_accel + 1e-6) {
      return "lateral acceleration limit";
    }
    if (i > 0) {
      const double kd = (p.kappa - pts[i - 1].kappa) / cfg_.dt;
      const double lk = L * p.kappa;
      if (L * std::abs(kd) / (1.0 + lk * lk) > vp_.max_steer_rate * cfg_.steer_rate_tolerance) {
        return "steering rate limit";
      }
    }
  }
  // Collision (static grid incl. road edges, moving obstacles), safe distance, terminal braking.
  const DynamicChecks dyn_checks(road_, vp_, cfg_, checker_, [this](double s) {return refAt(s);}, f0, dynamic);
  for (std::size_t i = 1; i < pts.size(); ++i) {
    const auto & p = pts[i];
    if (checker_.collides(map, av_core::Pose2{p.x, p.y, p.yaw}) || dyn_checks.collides(p.x, p.y, p.yaw, p.t)) {
      return "collision";
    }
  }
  if (!dynamic.empty() && dyn_checks.violated(pts)) {
    return "safe distance";
  }
  const TrajPoint & e = pts.back();
  const double v = e.v;
  const double t_stop = v / cfg_.terminal_brake_decel;
  for (double t = cfg_.dt; t < t_stop + cfg_.dt; t += cfg_.dt) {
    const double tt = std::min(t, t_stop);
    const double s = e.s + v * tt - 0.5 * cfg_.terminal_brake_decel * tt * tt;
    if (s > road_.ref.length()) {
      break;
    }
    const RefPoint r = refAt(s);
    const av_core::Pose2 p{r.x - std::sin(r.theta) * e.d, r.y + std::cos(r.theta) * e.d, r.theta};
    if (checker_.collides(map, p) || dyn_checks.collides(p.x, p.y, p.yaw, e.t + tt)) {
      return "no collision-free terminal braking";
    }
  }
  return "";
}

}  // namespace av_local_planning
