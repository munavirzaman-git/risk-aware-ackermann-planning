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
  const std::vector<double> & xs_in, const std::vector<double> & ys_in, double px, double py,
  const std::vector<double> * yaws_in)
{
  if (xs_in.size() != ys_in.size() || (yaws_in && yaws_in->size() != xs_in.size())) {
    return std::nullopt;
  }
  // Drop repeated points (a stopped trajectory repeats its last position): zero-length segments have
  // no direction, and the tangent there would otherwise be undefined.
  std::vector<double> xs, ys, yw;
  xs.reserve(xs_in.size());
  ys.reserve(ys_in.size());
  for (std::size_t i = 0; i < xs_in.size(); ++i) {
    if (xs.empty() || std::hypot(xs_in[i] - xs.back(), ys_in[i] - ys.back()) > 1e-3) {
      xs.push_back(xs_in[i]);
      ys.push_back(ys_in[i]);
      if (yaws_in) {yw.push_back((*yaws_in)[i]);}
    }
  }
  const std::size_t n = xs.size();
  if (n == 0) {
    return std::nullopt;
  }
  if (n == 1) {   // a stopped plan: all points coincide. Its heading still defines "across".
    if (yw.empty()) {
      return std::nullopt;
    }
    PathProjection p;
    p.x = xs[0];
    p.y = ys[0];
    p.yaw = yw[0];
    p.cross_track = -std::sin(p.yaw) * (px - p.x) + std::cos(p.yaw) * (py - p.y);
    return p;
  }
  std::size_t seg = 0;
  double best = std::numeric_limits<double>::infinity(), best_u = 0.0;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double dx = xs[i + 1] - xs[i], dy = ys[i + 1] - ys[i];
    const double l2 = dx * dx + dy * dy;
    const double u = std::clamp(((px - xs[i]) * dx + (py - ys[i]) * dy) / l2, 0.0, 1.0);
    const double ex = xs[i] + u * dx - px, ey = ys[i] + u * dy - py;
    const double d2 = ex * ex + ey * ey;
    if (d2 < best) {
      best = d2;
      seg = i;
      best_u = u;
    }
  }
  // Vertex tangent: given yaw, else central difference inside and second-order one-sided at the ends
  // (chord direction corrected by the turn to the next chord, weighted by length: exact on circles
  // up to O(h^2)).
  auto chord = [&](std::size_t i) {return std::atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i]);};
  auto len = [&](std::size_t i) {return std::hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i]);};
  auto vertexYaw = [&](std::size_t i) {
      if (!yw.empty()) {return yw[i];}
      if (n == 2) {return chord(0);}
      if (i == 0) {
        return chord(0) - wrapAngle(chord(1) - chord(0)) * len(0) / (len(0) + len(1));
      }
      if (i == n - 1) {
        return chord(n - 2) + wrapAngle(chord(n - 2) - chord(n - 3)) * len(n - 2) / (len(n - 3) + len(n - 2));
      }
      return std::atan2(ys[i + 1] - ys[i - 1], xs[i + 1] - xs[i - 1]);
    };
  const double y0 = vertexYaw(seg), y1 = vertexYaw(seg + 1);
  PathProjection p;
  p.segment = seg;
  p.u = best_u;
  p.x = xs[seg] + best_u * (xs[seg + 1] - xs[seg]);
  p.y = ys[seg] + best_u * (ys[seg + 1] - ys[seg]);
  p.yaw = wrapAngle(y0 + best_u * wrapAngle(y1 - y0));
  // Cross-track = offset ACROSS the path tangent. Beside the path this is the distance to it; past
  // the end of the path (e.g. stopped short of a stop point) the along-path part is excluded.
  p.cross_track = -std::sin(p.yaw) * (px - p.x) + std::cos(p.yaw) * (py - p.y);
  return p;
}

std::optional<PathProjection> projectOnReference(const std::vector<RefPoint> & ref, double px, double py)
{
  std::vector<double> xs(ref.size()), ys(ref.size()), yaws(ref.size());
  for (std::size_t i = 0; i < ref.size(); ++i) {
    xs[i] = ref[i].x;
    ys[i] = ref[i].y;
    yaws[i] = ref[i].yaw;
  }
  return projectOnPolyline(xs, ys, px, py, &yaws);
}

}  // namespace av_control
