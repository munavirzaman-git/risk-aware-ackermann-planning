#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "av_core/footprint_checker.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_core/reeds_shepp.hpp"
#include "av_core/se2.hpp"
#include "av_core/vehicle_params.hpp"

namespace av_global_planning
{

enum class Heuristic { ReedsShepp, Grid, Max };

struct HybridAStarConfig
{
  // Search discretisation
  double xy_resolution{0.5};       // [m] node cell size
  int heading_bins{72};            // 5 deg
  double step{1.0};                // [m] primitive arc length; >= xy_resolution * sqrt(2)
  int steer_samples{5};            // odd number, includes straight
  bool allow_reverse{true};
  // Cost shaping (all in metres-equivalent)
  double reverse_penalty{2.0};       // multiplies length driven in reverse
  double steer_penalty{0.5};         // per metre at full curvature
  double steer_change_penalty{0.5};  // per unit change of normalised curvature
  double gear_switch_penalty{5.0};   // per forward/reverse switch
  // Heuristic
  Heuristic heuristic{Heuristic::Max};
  double heuristic_weight{1.0};      // > 1: faster, bounded-suboptimal
  // Analytic (Reeds-Shepp) expansion
  int analytic_every{10};            // try every N expansions ...
  double analytic_near{10.0};        // ... and on every expansion closer than this [m]
  // Limits
  int max_expansions{200000};
  double time_limit{5.0};            // [s]
  // Collision model
  int collision_circles{4};
  double collision_margin{0.0};
  bool exact_collision{true};        // two-stage check: circles, then exact rectangle vs cells
  bool smooth{true};                 // run the path smoother (smoother.hpp) after the search
  double kappa_scale{1.0};           // plan with kappa_max * scale (<= 1 keeps a steering reserve)
  // Testing only: stop when a node reaches the goal's search cell (path then ends near,
  // not exactly at, the goal). Used to cross-check Reeds-Shepp optimality.
  bool accept_goal_cell{false};
};

struct PathPoint
{
  av_core::Pose2 pose;
  int direction{1};       // +1 forward, -1 reverse
  double curvature{0.0};  // [1/m]
  double s{0.0};          // [m] distance along the path
};

struct PlanResult
{
  bool success{false};
  std::string message;
  std::vector<PathPoint> path;
  int expansions{0};
  int nodes{0};
  double time_ms{0.0};
  double heuristic_ms{0.0};  // part of time_ms spent building the grid heuristic
  double length{0.0};
  int gear_switches{0};
  bool analytic{false};      // finished with a Reeds-Shepp shot
  std::vector<PathPoint> raw_path;  // search output before smoothing (== path if not smoothed)
  int smoothed_segments{0};
  int reverted_segments{0};         // smoothing rejected by the independent check -> raw kept
};

class HybridAStar
{
public:
  HybridAStar(const av_core::VehicleParams & params, const HybridAStarConfig & config);

  PlanResult plan(
    const av_core::DistanceMap & map, const av_core::Pose2 & start,
    const av_core::Pose2 & goal) const;

  double kappaMax() const {return kappa_max_;}
  const av_core::FootprintChecker & checker() const {return checker_;}
  const av_core::ReedsShepp & reedsShepp() const {return rs_;}
  const HybridAStarConfig & config() const {return cfg_;}

  // 2D obstacle-aware heuristic: shortest 8-connected distance [m] from every map cell to the
  // goal, through cells where the rear-axle point could possibly be. +inf where unreachable.
  std::vector<float> gridHeuristic(const av_core::DistanceMap & map, const av_core::Pose2 & goal) const;

private:
  av_core::VehicleParams vp_;
  HybridAStarConfig cfg_;
  double kappa_max_;
  av_core::FootprintChecker checker_;
  av_core::ReedsShepp rs_;
  std::vector<double> kappas_;
};

}  // namespace av_global_planning
