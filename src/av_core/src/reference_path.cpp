#include "av_core/reference_path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace av_core
{

namespace
{
constexpr double kGLx[5] = {-0.9061798459386640, -0.5384693101056831, 0.0, 0.5384693101056831,
  0.9061798459386640};
constexpr double kGLw[5] = {0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
  0.4786286704993665, 0.2369268850561891};
}  // namespace

ReferencePath::ReferencePath(const std::vector<Eigen::Vector2d> & wp)
{
  std::vector<double> u{0.0}, xs{wp.empty() ? 0.0 : wp[0].x()}, ys{wp.empty() ? 0.0 : wp[0].y()};
  for (std::size_t i = 1; i < wp.size(); ++i) {
    const double c = (wp[i] - wp[i - 1]).norm();
    if (c < 1e-6) {
      continue;  // drop duplicate waypoints
    }
    u.push_back(u.back() + c);
    xs.push_back(wp[i].x());
    ys.push_back(wp[i].y());
  }
  if (u.size() < 2) {
    throw std::invalid_argument("ReferencePath: need at least 2 distinct waypoints");
  }
  sx_ = CubicSpline1D(u, xs);
  sy_ = CubicSpline1D(u, ys);
  knot_u_ = u;
  knot_s_.assign(u.size(), 0.0);
  for (std::size_t i = 1; i < u.size(); ++i) {
    knot_s_[i] = knot_s_[i - 1] + arcLength(u[i - 1], u[i]);
  }
}

double ReferencePath::arcLength(double u0, double u1) const
{
  // Integrate |r'(u)| piecewise over the spline segments covered by [u0, u1] (u0 <= u1).
  double total = 0.0;
  double a = u0;
  while (a < u1 - 1e-15) {
    const auto it = std::upper_bound(knot_u_.begin(), knot_u_.end(), a + 1e-12);
    const double b = it == knot_u_.end() ? u1 : std::min(u1, *it);
    const double half = 0.5 * (b - a), mid = 0.5 * (a + b);
    for (int k = 0; k < 5; ++k) {
      const double uu = mid + half * kGLx[k];
      total += kGLw[k] * half * std::hypot(sx_.d1(uu), sy_.d1(uu));
    }
    a = b;
  }
  return total;
}

double ReferencePath::uOfS(double s) const
{
  s = std::clamp(s, 0.0, length());
  const auto it = std::upper_bound(knot_s_.begin(), knot_s_.end(), s);
  std::size_t i = it == knot_s_.end() ? knot_s_.size() - 2 :
    static_cast<std::size_t>(it - knot_s_.begin()) - 1;
  i = std::min(i, knot_s_.size() - 2);
  const double s0 = knot_s_[i], s1 = knot_s_[i + 1];
  const double u0 = knot_u_[i], u1 = knot_u_[i + 1];
  double u = u0 + (s1 > s0 ? (s - s0) / (s1 - s0) : 0.0) * (u1 - u0);
  for (int k = 0; k < 30; ++k) {
    const double f = knot_s_[i] + arcLength(u0, u) - s;
    const double speed = std::hypot(sx_.d1(u), sy_.d1(u));
    const double du = f / std::max(speed, 1e-12);
    u = std::clamp(u - du, u0, u1);
    if (std::abs(du) < 1e-13) {
      break;
    }
  }
  return u;
}

RefPoint ReferencePath::atU(double u, double s) const
{
  const double x1 = sx_.d1(u), y1 = sy_.d1(u);
  const double x2 = sx_.d2(u), y2 = sy_.d2(u);
  const double x3 = sx_.d3(u), y3 = sy_.d3(u);
  const double sp2 = x1 * x1 + y1 * y1;
  const double sp = std::sqrt(sp2);
  const double cross = x1 * y2 - y1 * x2;
  RefPoint r;
  r.s = s;
  r.x = sx_.value(u);
  r.y = sy_.value(u);
  r.theta = std::atan2(y1, x1);
  r.kappa = cross / (sp2 * sp);
  // d kappa / du, then divide by ds/du = |r'| to get d kappa / ds
  const double dcross = x1 * y3 - y1 * x3;
  const double dkdu = (dcross * sp2 - 3.0 * cross * (x1 * x2 + y1 * y2)) / (sp2 * sp2 * sp);
  r.dkappa = dkdu / sp;
  return r;
}

RefPoint ReferencePath::at(double s) const
{
  s = std::clamp(s, 0.0, length());
  return atU(uOfS(s), s);
}

double ReferencePath::project(double x, double y, double s_hint, double window) const
{
  double lo = 0.0, hi = length();
  if (s_hint >= 0.0 && window > 0.0) {
    lo = std::max(0.0, s_hint - window);
    hi = std::min(length(), s_hint + window);
  }
  // Coarse search
  const double step = std::min(0.5, std::max(1e-3, (hi - lo) / 50.0));
  double best_s = lo, best_d2 = std::numeric_limits<double>::infinity();
  for (double s = lo; s <= hi + 1e-12; s += step) {
    const RefPoint r = at(s);
    const double d2 = (r.x - x) * (r.x - x) + (r.y - y) * (r.y - y);
    if (d2 < best_d2) {
      best_d2 = d2;
      best_s = s;
    }
  }
  // Newton on f(s) = (p - r(s)) . t(s) = 0;  f'(s) = -(1 - kappa d)
  double s = best_s;
  for (int k = 0; k < 30; ++k) {
    const RefPoint r = at(s);
    const double c = std::cos(r.theta), sn = std::sin(r.theta);
    const double along = (x - r.x) * c + (y - r.y) * sn;
    const double d = -(x - r.x) * sn + (y - r.y) * c;
    const double denom = 1.0 - r.kappa * d;
    if (denom <= 1e-9) {
      break;  // beyond the centre of curvature: keep the coarse result
    }
    const double ds = along / denom;
    const double ns = std::clamp(s + ds, lo, hi);
    if (std::abs(ns - s) < 1e-12) {
      s = ns;
      break;
    }
    s = ns;
  }
  return s;
}

}  // namespace av_core
