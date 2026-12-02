#include "av_control/tracking.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace av_control
{

double wrapAngle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a <= 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

RefPoint sampleReference(const std::vector<RefPoint> & ref, double t)
{
  if (ref.empty()) {
    return RefPoint{};
  }
  if (t <= ref.front().t) {
    RefPoint p = ref.front();
    p.t = t;
    return p;
  }
  if (t >= ref.back().t) {
    RefPoint p = ref.back();
    p.t = t;
    return p;
  }
  // Binary search: first sample with time > t.
  const auto it = std::upper_bound(ref.begin(), ref.end(), t,
      [](double tv, const RefPoint & p) {return tv < p.t;});
  const RefPoint & b = *it;
  const RefPoint & a = *(it - 1);
  const double w = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
  RefPoint p;
  p.t = t;
  p.x = a.x + w * (b.x - a.x);
  p.y = a.y + w * (b.y - a.y);
  p.yaw = wrapAngle(a.yaw + w * wrapAngle(b.yaw - a.yaw));
  p.v = a.v + w * (b.v - a.v);
  p.a = a.a + w * (b.a - a.a);
  p.kappa = a.kappa + w * (b.kappa - a.kappa);
  return p;
}

std::optional<PathProjection> projectOnPolyline(
  const std::vector<double> & xs, const std::vector<double> & ys, double px, double py)
{
  const std::size_t n = xs.size();
  if (n < 2 || ys.size() != n) {
    return std::nullopt;
  }
  std::size_t seg = 0;
  double best = std::numeric_limits<double>::infinity(), best_u = 0.0;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double dx = xs[i + 1] - xs[i], dy = ys[i + 1] - ys[i];
    const double l2 = dx * dx + dy * dy;
    const double u = l2 > 1e-12 ? std::clamp(((px - xs[i]) * dx + (py - ys[i]) * dy) / l2, 0.0, 1.0) : 0.0;
    const double ex = xs[i] + u * dx - px, ey = ys[i] + u * dy - py;
    const double d2 = ex * ex + ey * ey;
    if (d2 < best) {
      best = d2;
      seg = i;
      best_u = u;
    }
  }
  // Vertex tangent: central difference (one-sided at the ends); skip zero-length neighbours.
  auto vertexYaw = [&](std::size_t i) {
      const std::size_t a = i > 0 ? i - 1 : 0, b = std::min(i + 1, n - 1);
      return std::atan2(ys[b] - ys[a], xs[b] - xs[a]);
    };
  const double y0 = vertexYaw(seg), y1 = vertexYaw(seg + 1);
  PathProjection p;
  p.segment = seg;
  p.u = best_u;
  p.x = xs[seg] + best_u * (xs[seg + 1] - xs[seg]);
  p.y = ys[seg] + best_u * (ys[seg + 1] - ys[seg]);
  p.yaw = wrapAngle(y0 + best_u * wrapAngle(y1 - y0));
  // Sign from the segment direction (exact side test); magnitude is the true distance.
  const double dx = xs[seg + 1] - xs[seg], dy = ys[seg + 1] - ys[seg];
  const double side = dx * (py - p.y) - dy * (px - p.x);
  p.cross_track = std::copysign(std::sqrt(best), side);
  if (best < 1e-24) {
    p.cross_track = 0.0;
  }
  return p;
}

std::optional<PathProjection> projectOnReference(const std::vector<RefPoint> & ref, double px, double py)
{
  std::vector<double> xs(ref.size()), ys(ref.size());
  for (std::size_t i = 0; i < ref.size(); ++i) {
    xs[i] = ref[i].x;
    ys[i] = ref[i].y;
  }
  return projectOnPolyline(xs, ys, px, py);
}

}  // namespace av_control
