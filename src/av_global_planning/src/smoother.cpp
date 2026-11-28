#include "av_global_planning/smoother.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "av_core/kinematic_bicycle.hpp"  // normalizeAngle

namespace av_global_planning
{

using av_core::Pose2;
using Vec = Eigen::Vector2d;

namespace
{

double signedTurn(const Vec & a, const Vec & b)
{
  return std::atan2(a.x() * b.y() - a.y() * b.x(), a.dot(b));
}

// Steering curvature at interior vertex j of a polyline driven in direction dir.
double vertexKappa(const std::vector<Vec> & x, std::size_t j, int dir)
{
  const Vec a = x[j] - x[j - 1], b = x[j + 1] - x[j];
  const double ds = 0.5 * (a.norm() + b.norm());
  if (ds < 1e-9) {
    return 0.0;
  }
  return dir * signedTurn(a, b) / ds;   // reverse: heading points against travel
}

double yawAt(const std::vector<Vec> & x, std::size_t j, int dir)
{
  const std::size_t a = j == 0 ? 0 : j - 1, b = std::min(j + 1, x.size() - 1);
  const Vec d = x[b] - x[a];
  return av_core::normalizeAngle(std::atan2(d.y(), d.x()) + (dir < 0 ? M_PI : 0.0));
}

struct Segment
{
  std::vector<PathPoint> raw;  // dense raw samples, first == previous segment's last
  int dir{1};
};

std::vector<Segment> splitAtCusps(const std::vector<PathPoint> & path)
{
  std::vector<Segment> segs;
  Segment cur;
  cur.dir = path.size() > 1 ? path[1].direction : 1;
  cur.raw.push_back(path[0]);
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (path[i].direction != cur.dir) {
      segs.push_back(cur);
      cur = Segment{};
      cur.dir = path[i].direction;
      cur.raw.push_back(path[i - 1]);
    }
    cur.raw.push_back(path[i]);
  }
  segs.push_back(cur);
  return segs;
}

}  // namespace

SmoothingResult smoothPath(
  const std::vector<PathPoint> & raw, const av_core::DistanceMap & map,
  const av_core::FootprintChecker & checker, double kappa_max, const SmootherConfig & cfg)
{
  SmoothingResult out;
  if (raw.size() < 2) {
    out.path = raw;
    return out;
  }
  const double res = map.grid().resolution();
  const double sqrt2res = std::sqrt(2.0) * res;
  const double k_lim = cfg.kappa_fraction * kappa_max;

  // Smooth clearance of one pose: min over footprint circles of interpolated distance - r.
  auto clearance = [&](const Pose2 & p) {
      double best = std::numeric_limits<double>::infinity();
      const double c = std::cos(p.yaw), s = std::sin(p.yaw);
      for (double off : checker.circleOffsets()) {
        best = std::min(best,
          map.interpolatedDistance(p.x + off * c, p.y + off * s) - checker.circleRadius() - sqrt2res);
      }
      return best;
    };

  std::vector<PathPoint> result;
  result.push_back(raw.front());

  for (const Segment & seg : splitAtCusps(raw)) {
    ++out.segments;
    const int dir = seg.dir;
    // Resample raw segment to ~spacing (always keep the exact last point).
    const double seg_len = seg.raw.back().s - seg.raw.front().s;
    const int n_int = std::max(1, static_cast<int>(std::round(seg_len / cfg.spacing)));
    std::vector<Vec> x;
    {
      std::size_t k = 0;
      for (int i = 0; i <= n_int; ++i) {
        const double target = seg.raw.front().s + seg_len * i / n_int;
        while (k + 1 < seg.raw.size() && seg.raw[k + 1].s <= target + 1e-9) {
          ++k;
        }
        x.emplace_back(seg.raw[k].pose.x, seg.raw[k].pose.y);
      }
      x.back() = Vec(seg.raw.back().pose.x, seg.raw.back().pose.y);
    }

    std::vector<PathPoint> smoothed;
    bool ok = x.size() >= 6;
    if (ok) {
      const std::size_t n = x.size();
      // Local objective of the terms that depend on vertex i.
      auto localCost = [&](std::size_t i) {
          double e = 0.0;
          for (std::size_t j = std::max<std::size_t>(1, i - 1); j <= std::min(n - 2, i + 1); ++j) {
            e += cfg.w_smooth * (x[j + 1] - 2.0 * x[j] + x[j - 1]).squaredNorm();
            const double over = std::abs(vertexKappa(x, j, dir)) - k_lim;
            if (over > 0.0) {
              e += cfg.w_curvature * over * over;
            }
          }
          const double c = clearance(Pose2{x[i].x(), x[i].y(), yawAt(x, i, dir)});
          if (c < cfg.obstacle_margin) {
            e += cfg.w_obstacle * (cfg.obstacle_margin - c) * (cfg.obstacle_margin - c);
          }
          return e;
        };
      const double h = 0.25 * res;  // finite-difference step (interpolated distance is smooth)
      for (int it = 0; it < cfg.iterations; ++it) {
        for (std::size_t i = 2; i + 2 < n; ++i) {
          Vec grad;
          for (int d = 0; d < 2; ++d) {
            const double orig = x[i][d];
            x[i][d] = orig + h;
            const double ep = localCost(i);
            x[i][d] = orig - h;
            const double em = localCost(i);
            x[i][d] = orig;
            grad[d] = (ep - em) / (2.0 * h);
          }
          Vec step = -cfg.learning_rate * grad;
          if (step.norm() > cfg.max_move) {
            step *= cfg.max_move / step.norm();
          }
          // Safeguarded (projected) step: accept only if it keeps every affected vertex within
          // the hard curvature limit (or no worse than before) and the pose collision-free.
          const std::size_t j0 = std::max<std::size_t>(1, i - 1), j1 = std::min(n - 2, i + 1);
          double before = 0.0;
          for (std::size_t j = j0; j <= j1; ++j) {
            before = std::max(before, std::abs(vertexKappa(x, j, dir)));
          }
          const Vec old = x[i];
          x[i] += step;
          double after = 0.0;
          for (std::size_t j = j0; j <= j1; ++j) {
            after = std::max(after, std::abs(vertexKappa(x, j, dir)));
          }
          const bool kappa_ok = after <= std::max(kappa_max, before) + 1e-12;
          if (!kappa_ok || checker.collides(map, Pose2{x[i].x(), x[i].y(), yawAt(x, i, dir)})) {
            x[i] = old;
          }
        }
      }

      // Vertex headings and curvatures; first/last keep the raw (exact) values.
      std::vector<double> yaw(n), kap(n, 0.0);
      for (std::size_t j = 0; j < n; ++j) {
        yaw[j] = yawAt(x, j, dir);
      }
      yaw.front() = seg.raw.front().pose.yaw;
      yaw.back() = seg.raw.back().pose.yaw;
      for (std::size_t j = 1; j + 1 < n; ++j) {
        kap[j] = vertexKappa(x, j, dir);
      }
      kap.front() = kap[1];
      kap.back() = kap[n - 2];
      // Chord-based curvature of an exact arc overestimates 1/R by ~theta^2/24 (< 0.1 % here);
      // allow 0.2 % so resampled full-lock arcs are not rejected for discretisation alone.
      for (double k : kap) {
        ok = ok && std::abs(k) <= kCurvatureTolerance * kappa_max;
      }
      // Densify chords to <= map resolution and check every sample independently.
      double s = result.back().s;
      for (std::size_t j = 0; j + 1 < n && ok; ++j) {
        const double len = (x[j + 1] - x[j]).norm();
        const int m = std::max(1, static_cast<int>(std::ceil(len / (0.999 * res))));
        for (int k = 1; k <= m && ok; ++k) {
          const double t = static_cast<double>(k) / m;
          const Vec p = x[j] + t * (x[j + 1] - x[j]);
          const double dyaw = av_core::normalizeAngle(yaw[j + 1] - yaw[j]);
          PathPoint q{Pose2{p.x(), p.y(), av_core::normalizeAngle(yaw[j] + t * dyaw)}, dir,
            kap[j] + t * (kap[j + 1] - kap[j]), s + len * t};
          ok = !checker.collides(map, q.pose);
          smoothed.push_back(q);
        }
        s += len;
      }
      if (ok) {
        smoothed.back().pose = seg.raw.back().pose;  // exact cusp / goal pose
      }
    }

    if (ok) {
      result.insert(result.end(), smoothed.begin(), smoothed.end());
    } else {
      ++out.reverted;
      const double s0 = result.back().s - seg.raw.front().s;
      for (std::size_t i = 1; i < seg.raw.size(); ++i) {
        PathPoint q = seg.raw[i];
        q.s += s0;
        result.push_back(q);
      }
    }
  }
  if (result.size() > 1) {
    result[0].direction = result[1].direction;
  }
  out.path = std::move(result);
  return out;
}

PathQuality pathQuality(const std::vector<PathPoint> & path, double wheelbase, double max_steer_rate)
{
  PathQuality q;
  if (path.size() < 2) {
    return q;
  }
  double sum = 0.0;
  for (const auto & p : path) {
    q.max_abs_kappa = std::max(q.max_abs_kappa, std::abs(p.curvature));
    sum += std::abs(p.curvature);
  }
  q.mean_abs_kappa = sum / path.size();
  for (std::size_t i = 2; i < path.size(); ++i) {   // i - 1 == 0 is the (stationary) start
    const double ds = path[i].s - path[i - 1].s;
    const bool moving = path[i].direction == path[i - 1].direction &&
      path[i - 1].direction == path[i - 2].direction;   // excludes the sample right after a cusp
    if (ds > 1e-6 && moving) {
      q.max_abs_dkappa_ds = std::max(q.max_abs_dkappa_ds,
        std::abs(path[i].curvature - path[i - 1].curvature) / ds);
    }
  }
  q.steer_feasible_speed = q.max_abs_dkappa_ds > 1e-9 ?
    max_steer_rate / (wheelbase * q.max_abs_dkappa_ds) : std::numeric_limits<double>::infinity();
  return q;
}

}  // namespace av_global_planning
