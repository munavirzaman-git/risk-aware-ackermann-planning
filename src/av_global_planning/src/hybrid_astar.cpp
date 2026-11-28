// Hybrid A* (Dolgov, Thrun, Montemerlo, Diebel, 2010) for a car-like vehicle.
// Nodes are indexed by a discrete cell (x, y, heading) but store the exact continuous pose
// reached by integrating motion primitives, so every returned path is drivable.

#include "av_global_planning/hybrid_astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "av_core/kinematic_bicycle.hpp"  // normalizeAngle
#include "av_global_planning/smoother.hpp"

namespace av_global_planning
{

using av_core::Pose2;

namespace
{

struct Node
{
  Pose2 pose;
  double g{0.0};
  int parent{-1};
  double kappa{0.0};
  int dir{1};
  std::int64_t key{0};
};

struct KeyGrid
{
  double ox, oy, res;
  int nx, ny, bins;

  std::int64_t key(const Pose2 & p) const
  {
    const int ix = static_cast<int>(std::floor((p.x - ox) / res));
    const int iy = static_cast<int>(std::floor((p.y - oy) / res));
    int it = static_cast<int>(std::floor((av_core::normalizeAngle(p.yaw) + M_PI) / (2.0 * M_PI) * bins));
    it = ((it % bins) + bins) % bins;
    return (static_cast<std::int64_t>(ix) * ny + iy) * bins + it;
  }
};

}  // namespace

HybridAStar::HybridAStar(const av_core::VehicleParams & params, const HybridAStarConfig & config)
: vp_(params),
  cfg_(config),
  kappa_max_(std::tan(params.max_steer) / params.wheelbase * config.kappa_scale),
  checker_(params, config.collision_circles, config.collision_margin, config.exact_collision),
  rs_(1.0 / kappa_max_)
{
  if (cfg_.steer_samples < 1 || cfg_.steer_samples % 2 == 0) {
    throw std::invalid_argument("HybridAStar: steer_samples must be odd and >= 1");
  }
  if (cfg_.step < cfg_.xy_resolution * std::sqrt(2.0) - 1e-9) {
    throw std::invalid_argument("HybridAStar: step must be >= xy_resolution * sqrt(2)");
  }
  if (cfg_.heading_bins < 8 || !(cfg_.kappa_scale > 0.0 && cfg_.kappa_scale <= 1.0)) {
    throw std::invalid_argument("HybridAStar: invalid heading_bins or kappa_scale");
  }
  const int n = cfg_.steer_samples;
  for (int i = 0; i < n; ++i) {
    kappas_.push_back(n == 1 ? 0.0 : kappa_max_ * (-1.0 + 2.0 * i / (n - 1)));
  }
}

std::vector<float> HybridAStar::gridHeuristic(
  const av_core::DistanceMap & map, const Pose2 & goal) const
{
  const auto & g = map.grid();
  const int w = g.width(), h = g.height();
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> dist(static_cast<std::size_t>(w) * h, inf);
  // The rear-axle point is at least min(half width, rear overhang) inside the body, so no
  // valid pose has its rear axle closer than that to an obstacle, whatever the heading.
  // Subtract the grid error to keep the bound conservative (admissible).
  const double block = std::max(0.0,
      std::min(0.5 * vp_.width, vp_.rear_overhang) - std::sqrt(2.0) * g.resolution());
  int gx, gy;
  if (!g.worldToCell(goal.x, goal.y, gx, gy)) {
    return dist;
  }
  using Item = std::pair<float, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  dist[gy * w + gx] = 0.0f;
  open.emplace(0.0f, gy * w + gx);
  const float r = static_cast<float>(g.resolution());
  const float rd = r * static_cast<float>(std::sqrt(2.0));
  const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  while (!open.empty()) {
    const auto [d, idx] = open.top();
    open.pop();
    if (d > dist[idx]) {
      continue;
    }
    const int ix = idx % w, iy = idx / w;
    for (int k = 0; k < 8; ++k) {
      const int nx = ix + dx[k], ny = iy + dy[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
        continue;
      }
      if (map.cellDistance(nx, ny) < block) {
        continue;
      }
      const float nd = d + (k < 4 ? r : rd);
      const int nidx = ny * w + nx;
      if (nd < dist[nidx]) {
        dist[nidx] = nd;
        open.emplace(nd, nidx);
      }
    }
  }
  return dist;
}

PlanResult HybridAStar::plan(
  const av_core::DistanceMap & map, const Pose2 & start, const Pose2 & goal) const
{
  using Clock = std::chrono::steady_clock;
  const auto t0 = Clock::now();
  auto elapsed = [&]() {return std::chrono::duration<double>(Clock::now() - t0).count();};

  PlanResult res;
  if (checker_.collides(map, start)) {
    res.message = "start pose in collision";
    return res;
  }
  if (checker_.collides(map, goal)) {
    res.message = "goal pose in collision";
    return res;
  }

  const auto & grid = map.grid();
  const double sub = grid.resolution();  // collision sampling interval along arcs
  const bool use_rs = cfg_.heuristic != Heuristic::Grid;
  const bool use_grid = cfg_.heuristic != Heuristic::ReedsShepp;
  std::vector<float> h2;
  if (use_grid) {
    h2 = gridHeuristic(map, goal);
    res.heuristic_ms = 1e3 * elapsed();
  }

  auto heuristic = [&](const Pose2 & p, double & h_rs) -> double {
      h_rs = rs_.distance(p, goal);  // also drives the analytic-expansion trigger
      double h = use_rs ? h_rs : 0.0;
      if (use_grid) {
        int ix, iy;
        if (!grid.worldToCell(p.x, p.y, ix, iy)) {
          return std::numeric_limits<double>::infinity();
        }
        h = std::max(h, static_cast<double>(h2[iy * grid.width() + ix]));
      }
      return cfg_.heuristic_weight * h;
    };

  const KeyGrid kg{grid.originX(), grid.originY(), cfg_.xy_resolution,
    static_cast<int>(std::ceil(grid.width() * grid.resolution() / cfg_.xy_resolution)) + 1,
    static_cast<int>(std::ceil(grid.height() * grid.resolution() / cfg_.xy_resolution)) + 1,
    cfg_.heading_bins};
  const std::int64_t goal_key = kg.key(goal);

  std::vector<Node> nodes;
  nodes.reserve(65536);
  std::unordered_map<std::int64_t, int> best;   // key -> node with lowest g so far
  std::unordered_set<std::int64_t> closed;
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;

  double h_rs = 0.0;
  nodes.push_back(Node{start, 0.0, -1, 0.0, 1, kg.key(start)});
  best[nodes[0].key] = 0;
  open.emplace(heuristic(start, h_rs), 0);

  // Re-integrates the primitive that produced `child` from its parent, appending samples.
  auto appendPrimitive = [&](const Node & child, std::vector<PathPoint> & out) {
      const Node & par = nodes[child.parent];
      const int n = std::max(1, static_cast<int>(std::ceil(cfg_.step / sub - 1e-9)));
      Pose2 p = par.pose;
      for (int k = 1; k <= n; ++k) {
        p = av_core::integrateArc(p, child.dir, child.dir * child.kappa, cfg_.step / n);
        out.push_back(PathPoint{p, child.dir, child.kappa, out.back().s + cfg_.step / n});
      }
    };

  auto finish = [&](int last, const std::vector<av_core::RSSample> * tail) {
      std::vector<int> chain;
      for (int i = last; i >= 0; i = nodes[i].parent) {
        chain.push_back(i);
      }
      std::reverse(chain.begin(), chain.end());
      std::vector<PathPoint> path;
      path.push_back(PathPoint{start, 1, 0.0, 0.0});
      for (std::size_t i = 1; i < chain.size(); ++i) {
        appendPrimitive(nodes[chain[i]], path);
      }
      if (tail) {
        const double s0 = path.back().s;
        for (std::size_t i = 1; i < tail->size(); ++i) {
          const auto & t = (*tail)[i];
          path.push_back(PathPoint{t.pose, t.direction, t.curvature, s0 + t.s});
        }
      }
      if (path.size() > 1) {
        path[0].direction = path[1].direction;
      }
      for (std::size_t i = 1; i < path.size(); ++i) {
        if (path[i].direction != path[i - 1].direction) {
          ++res.gear_switches;
        }
      }
      res.length = path.back().s;
      res.path = std::move(path);
      res.success = true;
      res.analytic = tail != nullptr;
      res.message = "ok";
    };

  while (!open.empty()) {
    const int id = open.top().second;
    open.pop();
    const Node cur = nodes[id];
    if (best[cur.key] != id || closed.count(cur.key)) {
      continue;  // superseded or already expanded
    }
    closed.insert(cur.key);
    ++res.expansions;
    if (res.expansions > cfg_.max_expansions || ((res.expansions & 255) == 0 && elapsed() > cfg_.time_limit)) {
      res.message = res.expansions > cfg_.max_expansions ? "expansion limit reached" : "time limit reached";
      break;
    }

    if (cfg_.accept_goal_cell && cur.key == goal_key) {
      finish(id, nullptr);
      break;
    }

    // Analytic expansion: try to connect straight to the goal with a Reeds-Shepp path.
    const double d_goal = rs_.distance(cur.pose, goal);
    if (!cfg_.accept_goal_cell && (res.expansions == 1 || res.expansions % cfg_.analytic_every == 0 ||
      d_goal < cfg_.analytic_near))
    {
      const auto shot = rs_.shortest(cur.pose, goal);
      bool free = true;
      if (!cfg_.allow_reverse) {   // forward-only: reject shots containing reverse segments
        for (double len : shot.lengths) {
          free = free && len >= -1e-12;
        }
      }
      const auto samples = free ? rs_.sample(cur.pose, shot, sub) : std::vector<av_core::RSSample>{};
      for (std::size_t i = 1; i < samples.size() && free; ++i) {
        free = !checker_.collides(map, samples[i].pose);
      }
      if (free) {
        finish(id, &samples);
        break;
      }
    }

    // Expand motion primitives.
    const int n_sub = std::max(1, static_cast<int>(std::ceil(cfg_.step / sub - 1e-9)));
    for (int dir : {1, -1}) {
      if (dir < 0 && !cfg_.allow_reverse) {
        continue;
      }
      for (double kappa : kappas_) {
        Pose2 p = cur.pose;
        bool ok = true;
        for (int k = 1; k <= n_sub && ok; ++k) {
          p = av_core::integrateArc(p, dir, dir * kappa, cfg_.step / n_sub);
          ok = !checker_.collides(map, p);
        }
        if (!ok) {
          continue;
        }
        const std::int64_t key = kg.key(p);
        if (key == cur.key || closed.count(key)) {
          continue;
        }
        double cost = cfg_.step * (dir < 0 ? cfg_.reverse_penalty : 1.0) +
          cfg_.steer_penalty * cfg_.step * std::abs(kappa) / kappa_max_;
        if (cur.parent >= 0) {
          cost += cfg_.steer_change_penalty * std::abs(kappa - cur.kappa) / kappa_max_;
          if (dir != cur.dir) {
            cost += cfg_.gear_switch_penalty;
          }
        }
        const double ng = cur.g + cost;
        auto it = best.find(key);
        if (it != best.end() && nodes[it->second].g <= ng) {
          continue;
        }
        double hrs;
        const double h = heuristic(p, hrs);
        if (!std::isfinite(h)) {
          continue;  // unreachable for the reference point: prune
        }
        nodes.push_back(Node{p, ng, id, kappa, dir, key});
        best[key] = static_cast<int>(nodes.size()) - 1;
        open.emplace(ng + h, static_cast<int>(nodes.size()) - 1);
      }
    }
  }

  if (!res.success && res.message.empty()) {
    res.message = "no path found (search space exhausted)";
  }
  if (res.success) {
    res.raw_path = res.path;
    if (cfg_.smooth) {
      auto sm = smoothPath(res.raw_path, map, checker_, kappa_max_, SmootherConfig{});
      res.path = std::move(sm.path);
      res.smoothed_segments = sm.segments;
      res.reverted_segments = sm.reverted;
      res.length = res.path.back().s;
    }
  }
  res.nodes = static_cast<int>(nodes.size());
  res.time_ms = 1e3 * elapsed();
  return res;
}

}  // namespace av_global_planning
