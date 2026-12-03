#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "av_core/frenet.hpp"
#include "av_local_planning/frenet_planner.hpp"

namespace av_local_planning
{

// Braking fallback published when planning fails: from the measured state, constant deceleration along
// the last good plan's path, sampled every dt in time, until standstill.
//
// Phase 9 M3 fix. The previous version (in local_planner_node.hpp) started at the measured position but
// took every later point and its timing from the previous plan's samples, INCLUDING the ones the vehicle
// had already passed: its first step covered ~0.16 m where its speed implied ~0.9 m (the independent
// validator vetoed it), and after several failures in a row it could point backwards. Here only the part
// of the previous path at least 2 m AHEAD of the vehicle is used (the first sample keeps the measured
// heading), positions follow the braking distance
// s(t) = v t - d t^2 / 2 along that path, and beyond its end (or without one) the path continues
// straight along the last heading.
inline std::vector<TrajPoint> fallbackBrakeTrajectory(
  const av_core::CartesianState & meas, const std::vector<TrajPoint> & prev, double decel, double dt = 0.1)
{
  struct P {double x, y, kappa;};
  std::vector<P> path{{meas.x, meas.y, 0.0}};
  const double cx = std::cos(meas.theta), cy = std::sin(meas.theta);
  const double join = 2.0;   // [m]
  for (const auto & p : prev) {
    const double ahead = (p.x - path.back().x) * cx + (p.y - path.back().y) * cy;
    const double along = (p.x - meas.x) * cx + (p.y - meas.y) * cy;
    // ahead of the vehicle by at least `join` (so a lateral offset to the old path does not turn into a
    // sharp heading kink on the first segment) and ahead of the last kept point
    if (along > join && ahead > 1e-3) {
      path.push_back({p.x, p.y, p.kappa});
    }
  }
  std::vector<double> cum{0.0};
  for (std::size_t i = 1; i < path.size(); ++i) {
    cum.push_back(cum.back() + std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y));
  }
  const double v0 = std::max(0.0, meas.v);
  const double d = std::max(0.1, decel);
  const double t_stop = v0 / d;
  auto heading = [&](std::size_t i) {   // of segment i -> i + 1 (or the measured heading)
      if (path.size() < 2) {return meas.theta;}
      i = std::min(i, path.size() - 2);
      return std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
    };
  std::vector<TrajPoint> out;
  for (int k = 0;; ++k) {
    const double t = std::min(k * dt, t_stop);
    const double s = v0 * t - 0.5 * d * t * t;
    TrajPoint q;
    q.t = t;
    q.v = std::max(0.0, v0 - d * t);
    q.a = q.v > 0.0 ? -d : 0.0;
    if (s <= cum.back() && path.size() >= 2) {
      const std::size_t i = static_cast<std::size_t>(
        std::max<std::ptrdiff_t>(1, std::upper_bound(cum.begin(), cum.end(), s) - cum.begin())) - 1;
      const std::size_t j = std::min(i, path.size() - 2);
      const double len = cum[j + 1] - cum[j];
      const double u = len > 0.0 ? (s - cum[j]) / len : 0.0;
      q.x = path[j].x + u * (path[j + 1].x - path[j].x);
      q.y = path[j].y + u * (path[j + 1].y - path[j].y);
      q.yaw = heading(j);
      q.kappa = path[j + 1].kappa;
    } else {   // straight beyond the path
      const double h = heading(path.size());
      const double over = s - cum.back();
      q.x = path.back().x + over * std::cos(h);
      q.y = path.back().y + over * std::sin(h);
      q.yaw = h;
      q.kappa = 0.0;
    }
    if (k == 0) {q.yaw = meas.theta;}   // the plan starts where and how the vehicle is
    out.push_back(q);
    if (t >= t_stop) {break;}
  }
  if (out.size() < 2) {   // at standstill: a second sample holding the position (a valid 2-point plan)
    TrajPoint q = out.back();
    q.t = dt;
    out.push_back(q);
  }
  return out;
}

}  // namespace av_local_planning
