#include "av_control/pure_pursuit.hpp"

#include <algorithm>
#include <limits>

namespace av_control
{

std::optional<PurePursuitCommand> purePursuit(
  double x, double y, double yaw, double v, double tau, const std::vector<PathSample> & path,
  double wheelbase, double max_steer, const PurePursuitConfig & cfg)
{
  if (path.size() < 2) {
    return std::nullopt;
  }
  // Closest point (on the polyline) to the rear axle.
  std::size_t seg = 0;
  double best = std::numeric_limits<double>::infinity(), best_u = 0.0;
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const double ax = path[i].x, ay = path[i].y;
    const double dx = path[i + 1].x - ax, dy = path[i + 1].y - ay;
    const double l2 = dx * dx + dy * dy;
    const double u = l2 > 1e-12 ? std::clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0.0, 1.0) : 0.0;
    const double px = ax + u * dx - x, py = ay + u * dy - y;
    const double d2 = px * px + py * py;
    if (d2 < best) {
      best = d2;
      seg = i;
      best_u = u;
    }
  }
  PurePursuitCommand cmd;
  {
    const double dx = path[seg + 1].x - path[seg].x, dy = path[seg + 1].y - path[seg].y;
    const double l = std::hypot(dx, dy);
    const double cx = path[seg].x + best_u * dx, cy = path[seg].y + best_u * dy;
    cmd.cross_track = l > 1e-9 ? (dx * (y - cy) - dy * (x - cx)) / l : 0.0;
  }
  // Walk forward along the path by the lookahead distance.
  const double ld = std::clamp(cfg.lookahead_time * std::max(v, 0.0) + cfg.lookahead_min,
      cfg.lookahead_min, cfg.lookahead_max);
  double remaining = ld;
  double tx = path.back().x, ty = path.back().y;
  bool found = false;
  {
    double sx = path[seg].x + best_u * (path[seg + 1].x - path[seg].x);
    double sy = path[seg].y + best_u * (path[seg + 1].y - path[seg].y);
    for (std::size_t i = seg + 1; i < path.size(); ++i) {
      const double l = std::hypot(path[i].x - sx, path[i].y - sy);
      if (l >= remaining) {
        const double w = l > 1e-12 ? remaining / l : 0.0;
        tx = sx + w * (path[i].x - sx);
        ty = sy + w * (path[i].y - sy);
        found = true;
        break;
      }
      remaining -= l;
      sx = path[i].x;
      sy = path[i].y;
    }
  }
  if (!found) {
    // The path ends within the lookahead distance (e.g. a stopping plan). Aiming at its last point
    // makes the arc curvature 2 sin(alpha) / d unbounded as d -> 0: at standstill the steering went
    // to full lock (found in Phase 8 M2). Standard practice: extend the path beyond its end along its
    // final direction, so the lookahead point stays a full lookahead distance away. If the path has
    // no direction at all (every point identical), aim straight ahead.
    double hx = std::cos(yaw), hy = std::sin(yaw);
    for (std::size_t i = path.size() - 1; i > 0; --i) {
      const double dx = path[i].x - path[i - 1].x, dy = path[i].y - path[i - 1].y;
      const double l = std::hypot(dx, dy);
      if (l > 1e-3) {
        hx = dx / l;
        hy = dy / l;
        break;
      }
    }
    tx = path.back().x + remaining * hx;
    ty = path.back().y + remaining * hy;
  }
  // Bearing of the lookahead point in the vehicle frame -> arc curvature -> steering.
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double lx = c * (tx - x) + s * (ty - y), ly = -s * (tx - x) + c * (ty - y);
  const double dist = std::hypot(lx, ly);
  const double alpha = std::atan2(ly, lx);
  const double kappa = dist > 1e-6 ? 2.0 * std::sin(alpha) / dist : 0.0;
  cmd.steer = std::clamp(std::atan(wheelbase * kappa), -max_steer, max_steer);
  cmd.lookahead = dist;
  // Speed from the trajectory's time profile, slightly ahead to compensate actuator lag.
  const double tq = tau + cfg.speed_preview;
  cmd.speed = path.back().v;
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    if (tq <= path[i + 1].t) {
      const double w = path[i + 1].t > path[i].t ?
        std::clamp((tq - path[i].t) / (path[i + 1].t - path[i].t), 0.0, 1.0) : 0.0;
      cmd.speed = path[i].v + w * (path[i + 1].v - path[i].v);
      break;
    }
  }
  return cmd;
}

}  // namespace av_control
