#pragma once

#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "av_core/frenet.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_local_planning/frenet_planner.hpp"
#include "av_local_planning/road.hpp"

namespace av_local_planning
{

// Scripted, non-reactive traffic on a straight road (reference along +x): Frenet (s, d) = (x, y).
struct TrafficVehicle
{
  int lane0{0};
  double s0{0.0};
  double v0{10.0};
  double brake_time{std::numeric_limits<double>::infinity()};   // starts braking at this time
  double brake_decel{0.0};
  double change_time{std::numeric_limits<double>::infinity()};  // starts a lane change at this time
  int lane1{-1};
  double change_duration{3.0};
  double length{4.6};
  double width{1.9};
};

struct TrafficPose
{
  double s{0.0}, d{0.0}, yaw{0.0}, v{0.0};
};
TrafficPose trafficPose(const TrafficVehicle & tv, const Road & road, double t);

enum class TrafficExpected { Overtake, Follow, CutIn, HardBrake };

struct TrafficScenario
{
  std::string name;
  int seed{0};
  Road road;
  std::vector<TrafficVehicle> traffic;
  av_core::CartesianState ego;
  double target_speed{12.0};
  int preferred_lane{0};
  TrafficExpected expected{TrafficExpected::Follow};
  int lead_index{0};   // the vehicle ahead of the ego in its lane at the start
};

std::vector<std::string> trafficScenarioNames();

// Writes a traffic scenario as a ROS 2 parameter file: the road.* block of a road scenario plus
// road.traffic.* arrays (one entry per vehicle; infinite times written as 1e9). Loaded by
// traffic_node (av_perception_sim), local_planner_node and the launch file.
void writeTrafficScenarioYaml(const TrafficScenario & sc, const std::string & path);
TrafficScenario makeTrafficScenario(const std::string & name, int seed);

// Closed loop with traffic: truth -> noisy positions (sigma 0.15 m) -> per-vehicle CV Kalman filter
// -> lane-following prediction with lateral velocity (8 s) -> Frenet planner (plan-start replanning,
// 10 Hz) -> ideal tracking. Truth is checked with exact rectangles every step.
struct TrafficLoopConfig
{
  double duration{25.0};
  double meas_sigma{0.15};
  double prediction_horizon{8.0};
  // RSS longitudinal safe distance (Shalev-Shwartz et al. 2017)
  double rss_response{0.5};       // [s] rho
  double rss_accel_max{2.5};      // [m/s^2] ego acceleration during the response time
  double rss_brake_min{4.0};      // [m/s^2] ego braking guaranteed afterwards
  double rss_brake_max{8.0};      // [m/s^2] lead's maximum braking
  unsigned seed{1};
  bool fallback_along_lane{true};   // emergency fallback brakes along the lane (false: Phase 5 heading)
  // Perception model switch (Phase 7): vehicles with significant longitudinal evidence are predicted
  // with lane-following constant acceleration (av_prediction::predictLaneFollowingCA). Off by default
  // (Phase 5 reproduction).
  bool ca_when_braking{false};
  std::function<void(const PlanRecord &)> on_plan;   // optional: called after each successful plan
  // Optional post-processing of the chosen candidate (see ClosedLoopConfig::post_process).
  std::function<bool(const PlanRecord &, std::vector<TrajPoint> & out)> post_process;
};

struct TrafficLoopResult
{
  bool completed{false};
  std::string message;
  int collisions{0};
  int failures{0};              // planner cycles without a trajectory (ego then brakes at max_decel)
  int degraded{0};              // cycles where the safe distance could not be met (collision-free only)
  int emergency{0};             // cycles executing a PLANNED emergency stop (planner emergency_stop on)
  int lane_changes{0};
  double min_clearance{std::numeric_limits<double>::infinity()};
  double min_gap{std::numeric_limits<double>::infinity()};        // bumper gap to the in-lane lead [m]
  double min_time_gap{std::numeric_limits<double>::infinity()};   // gap / ego speed [s]
  double min_ttc{std::numeric_limits<double>::infinity()};        // [s], closing only
  double rss_violation_frac{0.0};   // share of in-lane-lead steps with gap < RSS distance
  double mean_time_gap_following{std::numeric_limits<double>::quiet_NaN()};   // steady following
  double max_lat_accel{0.0};
  double max_abs_accel{0.0};
  double max_abs_jerk{0.0};     // [m/s^3] executed
  double rms_jerk{0.0};         // [m/s^3] executed, RMS over the run
  double max_steer_rate{0.0};   // [rad/s] executed
  double rms_steer_rate{0.0};   // [rad/s] executed, RMS over the run
  double final_speed{0.0};
  double distance{0.0};         // [m] driven along the road (progress)
  double mean_speed{0.0};       // [m/s] distance / duration
  bool passed_lead{false};
  double plan_time_p95_ms{0.0};
};

TrafficLoopResult runTrafficLoop(
  const TrafficScenario & sc, const av_core::VehicleParams & vp, const FrenetPlannerConfig & pcfg,
  const TrafficLoopConfig & cfg);

}  // namespace av_local_planning
