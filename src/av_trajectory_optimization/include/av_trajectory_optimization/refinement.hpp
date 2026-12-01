#pragma once

#include <string>
#include <vector>

#include "av_local_planning/frenet_planner.hpp"
#include "av_trajectory_optimization/trajectory_refiner.hpp"

namespace av_trajectory_optimization
{

struct RefinementOutcome
{
  bool attempted{false};   // false: not refined (degraded cycle or unsuitable candidate)
  bool solved{false};
  bool accepted{false};    // passed FrenetPlanner::validate -> execute the refined trajectory
  std::string reason;      // why not attempted / not accepted
  double solve_ms{0.0};
};

// Refines the cycle's chosen candidate and validates the result with the planner's own candidate
// checks (rec.planner->validate, same map, start state and predicted traffic). Only on acceptance is
// `out` filled; otherwise the caller keeps the sampled candidate. Degraded cycles (safe distance
// not achievable by any candidate) are not refined: the least-violating candidate stays in charge.
// min_candidate_jerk > 0: event-triggered refinement. The candidate is only refined if its peak
// longitudinal jerk exceeds this value [m/s^3]; smooth candidates are executed unchanged.
RefinementOutcome refineAndValidate(
  const TrajectoryRefiner & refiner, const av_local_planning::PlanRecord & rec,
  std::vector<av_local_planning::TrajPoint> & out, double min_candidate_jerk = 0.0);

}  // namespace av_trajectory_optimization
