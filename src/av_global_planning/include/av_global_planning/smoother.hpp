#pragma once

#include <vector>

#include "av_core/footprint_checker.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_global_planning/hybrid_astar.hpp"

namespace av_global_planning
{

// Gradient-descent path smoother in the spirit of Dolgov et al. (2010).
//
// The raw Hybrid A* path is piecewise-constant curvature: it jumps between -kappa_max and
// +kappa_max at primitive boundaries, which needs infinite steering rate (the car must stop
// to re-steer). The smoother moves interior vertices to minimise
//   w_smooth  * sum |x[i+1] - 2 x[i] + x[i-1]|^2                    (even spacing, low curvature rate)
// + w_curv    * sum max(0, |kappa_i| - f * kappa_max)^2            (curvature limit with reserve)
// + w_obst    * sum max(0, margin - clearance_i)^2                 (keep away from obstacles)
// Segments are split at gear changes; cusp points and the first/last two vertices of each segment
// are fixed, so start, goal, cusps and their headings are preserved.
// Each vertex move is safeguarded: it is accepted only if it keeps the affected vertex curvatures
// within kappa_max (or no worse than before) and the pose collision-free, so the iterate stays
// feasible instead of being repaired afterwards.
// Each smoothed segment is then re-checked INDEPENDENTLY (exact footprint test at every dense
// sample, |kappa| <= kappa_max); if it fails, the raw segment is kept.
// Chord-based (discrete) curvature of an exact arc overestimates 1/R by ~theta^2/24, < 0.1 % at
// 0.5 m spacing. Every curvature-limit check on a smoothed path uses this same tolerance.
constexpr double kCurvatureTolerance = 1.002;

struct SmootherConfig
{
  double spacing{0.5};             // [m] vertex spacing
  int iterations{300};
  double learning_rate{0.05};
  double max_move{0.05};           // [m] per vertex per iteration (stability)
  double w_smooth{1.0};
  double w_curvature{20.0};
  double w_obstacle{2.0};
  double obstacle_margin{0.5};     // [m] desired clearance beyond the conservative footprint
  double kappa_fraction{0.9};      // smoother targets |kappa| <= fraction * kappa_max
};

struct SmoothingResult
{
  std::vector<PathPoint> path;     // dense (spacing <= map resolution)
  int segments{0};
  int reverted{0};
};

SmoothingResult smoothPath(
  const std::vector<PathPoint> & raw, const av_core::DistanceMap & map,
  const av_core::FootprintChecker & checker, double kappa_max, const SmootherConfig & cfg);

// Path quality metrics used by the benchmark.
struct PathQuality
{
  double max_abs_kappa{0.0};
  double mean_abs_kappa{0.0};
  double max_abs_dkappa_ds{0.0};   // [1/m^2], while moving: excludes the start and gear-change
                                   // points, where the vehicle is stationary and may steer in place
  // Highest speed at which the steering-rate limit can follow the curvature changes:
  // delta_dot ~= L * dkappa/ds * v  ->  v_max = delta_dot_max / (L * max|dkappa/ds|)
  double steer_feasible_speed{0.0};
};
PathQuality pathQuality(const std::vector<PathPoint> & path, double wheelbase, double max_steer_rate);

}  // namespace av_global_planning
