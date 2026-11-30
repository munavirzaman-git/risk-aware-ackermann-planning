#pragma once

#include <string>
#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/footprint_checker.hpp"
#include "av_core/frenet.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_local_planning/road.hpp"

namespace av_local_planning
{

// Sampling-based Frenet trajectory planner (Werling, Ziegler, Kammel, Thrun, ICRA 2010).
// Lateral d(t): quintic to a target offset; longitudinal s(t): quartic to a target speed
// (velocity keeping) or quintic to a stop point. Every candidate is converted to Cartesian space
// and checked against HARD limits there (speed, acceleration, curvature, lateral acceleration
// v^2 kappa, steering rate); the cheapest kinematically feasible candidates are then collision-
// checked in cost order and the first collision-free one is returned.
struct FrenetPlannerConfig
{
  double dt{0.1};                                  // [s] trajectory sample spacing
  double horizon{6.0};                             // [s]
  std::vector<double> lat_durations{3.0, 4.0, 5.0};
  std::vector<double> lane_offsets{-0.5, 0.0, 0.5};   // [m] lateral targets around each lane centre
  double edge_margin{1.0};                         // [m] targets stay this far inside the edges
  int speed_samples{13};                           // v1 = v_target - k * speed_step, k = 0..n-1
  double speed_step{0.5};                          // [m/s] (Frenet speed s_dot; see cost below)
  std::vector<double> stop_durations{4.0, 6.0};    // [s]
  double stop_buffer{3.0};                         // [m] front bumper to obstacle when stopped
  double max_lat_accel{4.0};                       // [m/s^2] capability limit (Phase 7 adapts it)
  double steer_rate_tolerance{1.02};
  // Fail-safe terminal condition: from the trajectory's final state, braking at this deceleration
  // (holding the final lateral offset) must also be collision-free. Without it a trajectory can end
  // in an inevitable collision state, collision-free only because the horizon ends.
  double terminal_brake_decel{4.0};                // [m/s^2] <= max_decel
  // Cost: k_lat * (k_jerk * int(d_jerk^2) + k_time * T_lat + k_lat_offset * (d1 - nearest lane
  // centre)^2 + k_lane_change * [lane(d1) != preferred lane])
  //     + k_lon * (k_jerk * int(s_jerk^2) + k_time * T_lon + k_speed * (v_end - v_target)^2).
  // v_end is the TRUE (Cartesian) end speed: the Frenet speed s_dot differs from it by (1 - kappa d),
  // and sampling/costing s_dot lets inside-of-curve offsets masquerade as feasible higher speeds.
  double k_jerk{0.1};
  double k_time{0.1};
  double k_lat_offset{10.0};
  double k_lane_change{5.0};
  double k_speed{1.0};
  double k_lat{1.0};
  double k_lon{1.0};
  // collision model
  int collision_circles{4};
  double collision_margin{0.3};                    // [m] added around the body
};

struct TrajPoint
{
  double t{0.0};
  double x{0.0}, y{0.0}, yaw{0.0};
  double v{0.0}, a{0.0}, kappa{0.0};
  double s{0.0}, d{0.0};   // Frenet coordinates of the rear axle
};

struct Candidate
{
  double d1{0.0}, t_lat{0.0}, t_lon{0.0}, v1{0.0};
  bool stop{false};
  double cost{0.0};
  bool kinematic_ok{false};
  std::string reject_reason;
  std::vector<TrajPoint> points;
};

struct FrenetPlanResult
{
  bool success{false};
  std::string message;
  Candidate best;
  int n_candidates{0};
  int n_kinematic_ok{0};
  int n_collision_checked{0};
  double time_ms{0.0};
  std::vector<Candidate> candidates;   // all candidates (for analysis and visualisation)
};

class FrenetPlanner
{
public:
  FrenetPlanner(const av_core::VehicleParams & vp, const Road & road, const FrenetPlannerConfig & cfg);

  FrenetPlanResult plan(
    const av_core::CartesianState & ego, const av_core::DistanceMap & map,
    const std::vector<av_core::OrientedBox> & obstacles, double target_speed,
    int preferred_lane) const;

  const av_core::FootprintChecker & checker() const {return checker_;}
  const FrenetPlannerConfig & config() const {return cfg_;}

private:
  av_core::RefPoint refAt(double s) const;   // fast interpolated lookup in a precomputed table

  av_core::VehicleParams vp_;
  const Road & road_;
  FrenetPlannerConfig cfg_;
  double kappa_max_;
  av_core::FootprintChecker checker_;
  std::vector<av_core::RefPoint> table_;
  double table_ds_{0.05};
};

}  // namespace av_local_planning
