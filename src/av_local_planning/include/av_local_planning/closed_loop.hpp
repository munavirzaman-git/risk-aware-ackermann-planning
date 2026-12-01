#pragma once

#include <functional>
#include <string>
#include <vector>

#include "av_local_planning/frenet_planner.hpp"
#include "av_local_planning/road_scenarios.hpp"

namespace av_local_planning
{

// Closed-loop replanning at a fixed rate with IDEAL tracking: between cycles a perfect controller
// keeps the vehicle exactly on the trajectory chosen in the previous cycle. This isolates the planner's own
// temporal behaviour (consistency, oscillation, speed hunting) from tracking error, before any
// controller is involved. Optional localisation noise perturbs the state the planner starts from
// each cycle, to measure how sensitive its decisions are to small state changes.
struct ClosedLoopConfig
{
  double cycle{0.1};            // [s] replanning period (= one trajectory sample)
  double duration{20.0};        // [s]
  double noise_lateral{0.0};    // [m] std-dev of lateral position noise per cycle
  double noise_heading{0.0};    // [rad] std-dev of heading noise per cycle
  unsigned seed{1};
  // Replanning start state. true: the previous plan's state at the current time (standard practice,
  // e.g. Apollo/Autoware), reset to the measurement only if it deviates by more than the thresholds.
  // false: always the (noisy) measurement.
  bool start_from_plan{true};
  double reset_lateral{0.5};    // [m]
  double reset_heading{0.1};    // [rad]
  std::function<void(const PlanRecord &)> on_plan;   // optional: called after each successful plan
  // Optional post-processing of the chosen candidate (e.g. trajectory refinement). Return true and
  // fill `out` to execute `out` instead; the callee is responsible for validating it.
  std::function<bool(const PlanRecord &, std::vector<TrajPoint> & out)> post_process;
};

struct ClosedLoopResult
{
  bool completed{false};       // ran the full duration (or to the end of usable road) without failure
  std::string message;
  std::vector<TrajPoint> executed;
  int cycles{0};
  int failures{0};             // cycles where the planner found no trajectory
  int collisions{0};           // executed poses overlapping an obstacle (exact SAT)
  int lane_changes{0};         // executed lane-index changes
  int decision_flips{0};       // cycles where the chosen target lane differs from the previous cycle
  int accel_sign_changes{0};   // executed acceleration changing sign beyond +-0.2 m/s^2 (speed hunting)
  int resets{0};               // cycles where the start state was reset to the measurement
  double max_plan_jump{0.0};   // [m] max position difference between consecutive plans, same time
  double median_plan_jump{0.0};
  double max_lat_accel{0.0};
  double max_abs_accel{0.0};
  double max_abs_jerk{0.0};
  double max_steer_rate{0.0};  // [rad/s] from executed curvature
  double rms_jerk{0.0};        // [m/s^3] executed, RMS over the run
  double rms_steer_rate{0.0};  // [rad/s] executed, RMS over the run
  double min_clearance{0.0};
  double plan_time_p95_ms{0.0};
  double final_speed{0.0};
  double final_d{0.0};
  double final_s{0.0};
};

ClosedLoopResult runClosedLoop(
  const RoadScenario & sc, const av_core::VehicleParams & vp, const FrenetPlannerConfig & pcfg,
  const ClosedLoopConfig & cfg);

}  // namespace av_local_planning
