#include "av_safety/safe_stop.hpp"

#include <algorithm>
#include <cmath>

namespace av_safety
{

namespace
{

// The last validated path as an arc-length parameterised polyline, starting at the vehicle's projection
// onto it, extended straight beyond its end.
class PathGeometry
{
public:
  PathGeometry(const StopStart & s, const std::vector<PlanPoint> & path)
  {
    // de-duplicate (a stopped plan repeats its last point)
    for (const auto & p : path) {
      if (xs_.empty() || std::hypot(p.x - xs_.back(), p.y - ys_.back()) > 1e-3) {
        xs_.push_back(p.x);
        ys_.push_back(p.y);
        yaw_.push_back(p.yaw);
      }
    }
    if (xs_.size() < 2) {
      // no usable path: straight ahead from the measured pose
      xs_ = {s.x};
      ys_ = {s.y};
      yaw_ = {s.yaw};
      cum_ = {0.0};
      s0_ = 0.0;
      return;
    }
    cum_.assign(xs_.size(), 0.0);
    for (std::size_t i = 1; i < xs_.size(); ++i) {
      cum_[i] = cum_[i - 1] + std::hypot(xs_[i] - xs_[i - 1], ys_[i] - ys_[i - 1]);
    }
    // projection of the vehicle onto the path
    double best = 1e18;
    for (std::size_t i = 0; i + 1 < xs_.size(); ++i) {
      const double dx = xs_[i + 1] - xs_[i], dy = ys_[i + 1] - ys_[i];
      const double l2 = dx * dx + dy * dy;
      const double u = std::clamp(((s.x - xs_[i]) * dx + (s.y - ys_[i]) * dy) / l2, 0.0, 1.0);
      const double px = xs_[i] + u * dx, py = ys_[i] + u * dy;
      const double d2 = (s.x - px) * (s.x - px) + (s.y - py) * (s.y - py);
      if (d2 < best) {
        best = d2;
        s0_ = cum_[i] + u * std::sqrt(l2);
      }
    }
    // a path far from the vehicle is not a path for it: brake straight ahead
    if (best > 2.0 * 2.0) {
      xs_ = {s.x};
      ys_ = {s.y};
      yaw_ = {s.yaw};
      cum_ = {0.0};
      s0_ = 0.0;
    }
  }

  // pose and curvature at distance d travelled from the start
  void at(double d, double & x, double & y, double & yaw, double & kappa) const
  {
    const double s = s0_ + d;
    if (xs_.size() == 1 || s >= cum_.back()) {
      const double over = s - cum_.back();
      const double h = endYaw();
      x = xs_.back() + over * std::cos(h);
      y = ys_.back() + over * std::sin(h);
      yaw = h;
      kappa = 0.0;
      return;
    }
    const std::size_t i = segment(s);
    const double l = cum_[i + 1] - cum_[i];
    const double u = (s - cum_[i]) / l;
    x = xs_[i] + u * (xs_[i + 1] - xs_[i]);
    y = ys_[i] + u * (ys_[i + 1] - ys_[i]);
    const double h0 = std::atan2(ys_[i + 1] - ys_[i], xs_[i + 1] - xs_[i]);
    // heading interpolated between segment headings, curvature from the heading change per length
    if (i + 2 < xs_.size()) {
      const double h1 = std::atan2(ys_[i + 2] - ys_[i + 1], xs_[i + 2] - xs_[i + 1]);
      const double dh = std::atan2(std::sin(h1 - h0), std::cos(h1 - h0));
      const double lm = 0.5 * (l + (cum_[i + 2] - cum_[i + 1]));
      kappa = dh / lm;
      yaw = std::atan2(std::sin(h0 + std::max(0.0, u - 0.5) * dh), std::cos(h0 + std::max(0.0, u - 0.5) * dh));
    } else {
      kappa = 0.0;
      yaw = h0;
    }
    if (i > 0 && u < 0.5) {
      const double hp = std::atan2(ys_[i] - ys_[i - 1], xs_[i] - xs_[i - 1]);
      const double dh = std::atan2(std::sin(h0 - hp), std::cos(h0 - hp));
      yaw = std::atan2(std::sin(h0 - (0.5 - u) * dh), std::cos(h0 - (0.5 - u) * dh));
    }
  }

private:
  double endYaw() const
  {
    const std::size_t n = xs_.size();
    if (n < 2) {
      return yaw_.back();
    }
    return std::atan2(ys_[n - 1] - ys_[n - 2], xs_[n - 1] - xs_[n - 2]);
  }

  std::size_t segment(double s) const
  {
    const auto it = std::upper_bound(cum_.begin(), cum_.end(), s);
    std::size_t i = static_cast<std::size_t>(std::max<std::ptrdiff_t>(1, it - cum_.begin())) - 1;
    return std::min(i, cum_.size() - 2);
  }

  std::vector<double> xs_, ys_, yaw_, cum_;
  double s0_{0.0};
};

}  // namespace

double stopDistance(double v0, double a0, double decel, double jerk)
{
  // integrate the same profile with a fine step (exact enough for tests: error ~ v * 1e-4)
  double v = v0, a = std::max(-decel, a0), d = 0.0;
  const double h = 1e-4;
  for (int k = 0; k < 10000000 && v > 0.0; ++k) {
    a = std::max(-decel, a - jerk * h);
    const double vn = std::max(0.0, v + a * h);
    d += 0.5 * (v + vn) * h;
    v = vn;
  }
  return d;
}

std::vector<PlanPoint> safeStop(const StopStart & s, const std::vector<PlanPoint> & path,
  const SafeStopConfig & cfg)
{
  const PathGeometry geo(s, path);
  std::vector<PlanPoint> out;
  const double h = 1e-3;   // integration step
  const int per_sample = std::max(1, static_cast<int>(std::lround(cfg.dt / h)));
  double v = std::max(0.0, s.v);
  double a = std::max(-cfg.decel, s.a);   // start from the current acceleration (bounded jerk)
  double d = 0.0, t = 0.0;

  auto emit = [&](double tt, double vv, double aa) {
      PlanPoint p;
      p.t = tt;
      geo.at(d, p.x, p.y, p.yaw, p.kappa);
      p.v = vv;
      p.a = aa;
      out.push_back(p);
    };

  emit(0.0, v, a);
  int k = 0;
  while (v > 0.0 && t < cfg.max_time) {
    a = std::max(-cfg.decel, a - cfg.jerk * h);
    double vn = v + a * h;
    double hh = h;
    if (vn <= 0.0) {
      hh = a < 0.0 ? v / -a : h;   // exact stop instant within this step
      vn = 0.0;
    }
    d += 0.5 * (v + vn) * hh;
    t += hh;
    v = vn;
    ++k;
    if (v <= 0.0) {
      emit(t, 0.0, a);   // the stop instant, still braking
      break;
    }
    if (k % per_sample == 0) {
      emit(t, v, a);
    }
  }
  // hold at standstill (a = 0 once stopped: the vehicle interface holds the brakes)
  emit(t + cfg.dt, 0.0, 0.0);
  return out;
}

}  // namespace av_safety
