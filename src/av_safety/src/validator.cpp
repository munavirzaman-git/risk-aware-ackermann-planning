#include "av_safety/validator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace av_safety
{

namespace
{
double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

std::string fmt(const char * f, double a, double b = 0.0, double c = 0.0)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}

Verdict fail(Check c, std::string reason, double t = 0.0)
{
  Verdict v;
  v.ok = false;
  v.check = c;
  v.reason = std::move(reason);
  v.t = t;
  return v;
}
}  // namespace

const char * name(Check c)
{
  switch (c) {
    case Check::None: return "ok";
    case Check::Freshness: return "freshness";
    case Check::Consistency: return "consistency";
    case Check::Limits: return "limits";
    case Check::Road: return "road";
    case Check::Collision: return "collision";
  }
  return "?";
}

// ---- geometry ----------------------------------------------------------------------------------

bool overlap(const Box & a, const Box & b)
{
  // Project both boxes on the four axes (two edge normals each); separated on any axis -> no overlap.
  const Box * boxes[2] = {&a, &b};
  for (const Box * box : boxes) {
    for (int k = 0; k < 2; ++k) {
      const double ang = box->yaw + k * M_PI / 2.0;
      const double ax = std::cos(ang), ay = std::sin(ang);
      auto radius = [&](const Box & q) {
          return q.hl * std::abs(std::cos(q.yaw) * ax + std::sin(q.yaw) * ay) +
                 q.hw * std::abs(-std::sin(q.yaw) * ax + std::cos(q.yaw) * ay);
        };
      const double dist = std::abs((b.c.x - a.c.x) * ax + (b.c.y - a.c.y) * ay);
      if (dist > radius(a) + radius(b)) {
        return false;
      }
    }
  }
  return true;
}

Box footprint(const Vehicle & veh, double x, double y, double yaw, double inflate)
{
  const double centre_from_rear_axle = 0.5 * veh.length - veh.rear_overhang;
  Box b;
  b.c.x = x + centre_from_rear_axle * std::cos(yaw);
  b.c.y = y + centre_from_rear_axle * std::sin(yaw);
  b.yaw = yaw;
  b.hl = 0.5 * veh.length + inflate;
  b.hw = 0.5 * veh.width + inflate;
  return b;
}

RoadProjection projectOnRoad(const Road & road, double x, double y, const std::size_t * hint,
  std::size_t window)
{
  RoadProjection out;
  if (!road.valid()) {
    return out;
  }
  double best = std::numeric_limits<double>::infinity();
  const std::size_t n = road.centre.size();
  std::size_t lo = 0, hi = n - 1;   // segments [lo, hi)
  if (hint) {
    lo = *hint > window ? *hint - window : 0;
    hi = std::min(n - 1, *hint + window + 1);
  }
  for (std::size_t i = lo; i < hi; ++i) {
    const auto & p = road.centre[i];
    const auto & q = road.centre[i + 1];
    const double dx = q.x - p.x, dy = q.y - p.y;
    const double l2 = dx * dx + dy * dy;
    if (l2 < 1e-12) {
      continue;
    }
    const double u_raw = ((x - p.x) * dx + (y - p.y) * dy) / l2;
    const double u = std::clamp(u_raw, 0.0, 1.0);
    const double px = p.x + u * dx, py = p.y + u * dy;
    const double d2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (d2 < best) {
      best = d2;
      const double l = std::sqrt(l2);
      out.offset = (dx * (y - p.y) - dy * (x - p.x)) / l;   // signed, left positive
      out.inside = !((i == 0 && u_raw < 0.0) || (i + 2 == n && u_raw > 1.0));
      out.segment = i;
    }
  }
  return out;
}

PlanPoint samplePlan(const std::vector<PlanPoint> & plan, double tau)
{
  if (plan.empty()) {
    return PlanPoint{};
  }
  if (tau <= plan.front().t) {
    return plan.front();
  }
  if (tau >= plan.back().t) {
    return plan.back();
  }
  const auto it = std::upper_bound(plan.begin(), plan.end(), tau,
      [](double t, const PlanPoint & p) {return t < p.t;});
  const PlanPoint & b = *it;
  const PlanPoint & a = *(it - 1);
  const double w = b.t > a.t ? (tau - a.t) / (b.t - a.t) : 0.0;
  PlanPoint p;
  p.t = tau;
  p.x = a.x + w * (b.x - a.x);
  p.y = a.y + w * (b.y - a.y);
  p.yaw = wrap(a.yaw + w * wrap(b.yaw - a.yaw));
  p.v = a.v + w * (b.v - a.v);
  p.a = a.a + w * (b.a - a.a);
  p.kappa = a.kappa + w * (b.kappa - a.kappa);
  return p;
}

// ---- checks ------------------------------------------------------------------------------------

Verdict checkFreshness(const Input & in, const Config & cfg)
{
  if (in.plan.size() < 2) {
    return fail(Check::Freshness, "no plan");
  }
  const double plan_age = in.now - in.plan_stamp;
  if (plan_age > in.plan_valid_for + cfg.plan_age_margin) {
    return fail(Check::Freshness, fmt("plan age %.2f s > valid_for %.2f + %.2f s", plan_age,
      in.plan_valid_for, cfg.plan_age_margin));
  }
  const double loc_age = in.now - in.loc_stamp;
  if (loc_age > cfg.loc_max_age) {
    return fail(Check::Freshness, fmt("localization age %.2f s > %.2f s", loc_age, cfg.loc_max_age));
  }
  if (in.have_perception) {
    const double obj_age = in.now - in.objects_stamp;
    if (obj_age > cfg.perception_max_age) {
      return fail(Check::Freshness, fmt("perception age %.2f s > %.2f s", obj_age, cfg.perception_max_age));
    }
  }
  return Verdict{};
}

Verdict checkConsistency(const Input & in, const Config & cfg)
{
  const double tau = in.now - in.plan_stamp;
  const PlanPoint p = samplePlan(in.plan, tau);
  const double d = std::hypot(p.x - in.ego_x, p.y - in.ego_y);
  const double dyaw = std::abs(wrap(p.yaw - in.ego_yaw));
  if (d > cfg.start_max_dist) {
    return fail(Check::Consistency, fmt("vehicle %.2f m from the plan (max %.2f)", d, cfg.start_max_dist), tau);
  }
  if (dyaw > cfg.start_max_yaw) {
    return fail(Check::Consistency, fmt("heading %.3f rad from the plan (max %.3f)", dyaw, cfg.start_max_yaw), tau);
  }
  return Verdict{};
}

Verdict checkLimits(const Input & in, const Config & cfg)
{
  const Vehicle & v = cfg.vehicle;
  const double kmax = std::tan(v.max_steer) / v.wheelbase + cfg.tol_curvature;
  for (std::size_t i = 0; i < in.plan.size(); ++i) {
    const PlanPoint & p = in.plan[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.v) || !std::isfinite(p.a)) {
      return fail(Check::Limits, fmt("non-finite plan state at t %.2f s", p.t), p.t);
    }
    if (p.v > v.max_speed + cfg.tol_speed || p.v < -0.1) {
      return fail(Check::Limits, fmt("speed %.2f m/s at t %.2f s (max %.2f)", p.v, p.t, v.max_speed), p.t);
    }
    if (p.a > v.max_accel + cfg.tol_accel || p.a < -(v.max_decel + cfg.tol_accel)) {
      return fail(Check::Limits, fmt("acceleration %.2f m/s^2 at t %.2f s", p.a, p.t), p.t);
    }
    if (std::abs(p.kappa) > kmax) {
      return fail(Check::Limits, fmt("curvature %.3f 1/m at t %.2f s (max %.3f)", p.kappa, p.t, kmax), p.t);
    }
    const double ay = p.v * p.v * std::abs(p.kappa);
    if (ay > v.max_lat_accel + cfg.tol_lat_accel) {
      return fail(Check::Limits, fmt("lateral acceleration %.2f m/s^2 at t %.2f s", ay, p.t), p.t);
    }
    if (i > 0) {
      const double dt = p.t - in.plan[i - 1].t;
      if (!(dt > 0.0)) {
        return fail(Check::Limits, fmt("plan time not increasing at t %.2f s", p.t), p.t);
      }
      const double jerk = (p.a - in.plan[i - 1].a) / dt;
      // the step to standstill (braking ends, a -> 0) is not a commanded jerk: exempt it. The last
      // moving sample can be up to max_decel * dt above zero.
      const bool stopping = p.v < 0.05 &&
        in.plan[i - 1].v <= (v.max_decel + cfg.tol_accel) * dt + 0.05;
      if (!stopping && std::abs(jerk) > v.max_jerk + cfg.tol_jerk) {
        return fail(Check::Limits, fmt("jerk %.1f m/s^3 at t %.2f s", jerk, p.t), p.t);
      }
      // positions consistent with the speeds (a corrupted or teleporting plan)
      const double step = std::hypot(p.x - in.plan[i - 1].x, p.y - in.plan[i - 1].y);
      const double expect = 0.5 * (p.v + in.plan[i - 1].v) * dt;
      if (std::abs(step - expect) > 0.5 + 0.2 * expect) {
        return fail(Check::Limits, fmt("plan moves %.2f m in a step where its speed implies %.2f m (t %.2f s)",
          step, expect, p.t), p.t);
      }
    }
  }
  return Verdict{};
}

Verdict checkRoad(const Input & in, const Config & cfg)
{
  if (!in.road.valid()) {
    return Verdict{};   // no map: not checked
  }
  const double tau0 = std::max(0.0, in.now - in.plan_stamp);
  bool have_hint = false;
  std::size_t hint = 0;
  for (const PlanPoint & p : in.plan) {
    if (p.t < tau0 - 1e-9) {
      continue;   // the past part of the plan
    }
    if (!have_hint) {   // one full search, then local ones around the previous projection
      hint = projectOnRoad(in.road, p.x, p.y).segment;
      have_hint = true;
    }
    const Box b = footprint(cfg.vehicle, p.x, p.y, p.yaw);
    for (int sx : {-1, 1}) {
      for (int sy : {-1, 1}) {
        const double cx = b.c.x + sx * b.hl * std::cos(b.yaw) - sy * b.hw * std::sin(b.yaw);
        const double cy = b.c.y + sx * b.hl * std::sin(b.yaw) + sy * b.hw * std::cos(b.yaw);
        const RoadProjection r = projectOnRoad(in.road, cx, cy, &hint);
        hint = r.segment;
        if (!r.inside) {
          continue;   // beyond the mapped road's ends: not checked
        }
        if (r.offset > in.road.left - cfg.road_margin || r.offset < in.road.right + cfg.road_margin) {
          return fail(Check::Road, fmt("footprint corner %.2f m from the centre line at t %.2f s (bounds %.2f)",
            r.offset, p.t, r.offset > 0 ? in.road.left : in.road.right), p.t);
        }
      }
    }
  }
  return Verdict{};
}

Verdict checkCollision(const Input & in, const Config & cfg)
{
  if (in.objects.empty()) {   // map obstacles are checked even without perception
    return Verdict{};
  }
  const double tau0 = std::max(0.0, in.now - in.plan_stamp);
  const double obj_age = in.now - in.objects_stamp;   // objects advanced to the plan's times
  for (double s = 0.0; s <= cfg.horizon + 1e-9; s += cfg.collision_dt) {
    const double tau = tau0 + s;
    if (tau > in.plan.back().t + 1e-9) {
      break;
    }
    const PlanPoint p = samplePlan(in.plan, tau);
    for (std::size_t k = 0; k < in.objects.size(); ++k) {
      const Object & o = in.objects[k];
      const bool moving = std::hypot(o.vx, o.vy) >= cfg.static_speed;
      const double margin = cfg.margin0 + (moving ? cfg.margin_growth * s : 0.0);
      const Box ego = footprint(cfg.vehicle, p.x, p.y, p.yaw, margin);
      const double dt = obj_age + s;
      Box ob;
      ob.c.x = o.x + o.vx * dt;
      ob.c.y = o.y + o.vy * dt;
      ob.yaw = o.yaw;
      ob.hl = 0.5 * o.length;
      ob.hw = 0.5 * o.width;
      if (overlap(ego, ob)) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "plan meets %s object %zu at t +%.1f s (margin %.2f m)",
          moving ? "moving" : "static", k, s, margin);
        return fail(Check::Collision, buf, tau);
      }
    }
  }
  return Verdict{};
}

Verdict validate(const Input & in, const Config & cfg)
{
  for (auto f : {checkFreshness, checkConsistency, checkLimits, checkRoad, checkCollision}) {
    Verdict v = f(in, cfg);
    if (!v.ok) {
      return v;
    }
  }
  return Verdict{};
}

}  // namespace av_safety
