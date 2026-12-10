#pragma once

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/footprint_checker.hpp"
#include "av_core/frenet.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_local_planning/road.hpp"
#include "av_prediction/predictor.hpp"
#include "av_risk/chance_constraint.hpp"
#include "av_risk/maneuver_calibration.hpp"

namespace av_local_planning
{

// Sampling-based Frenet trajectory planner (Werling, Ziegler, Kammel, Thrun, ICRA 2010).
// Lateral d(t): quintic to a target offset; longitudinal s(t): quartic to a target speed
// (velocity keeping) or quintic to a stop point. Every candidate is converted to Cartesian space
// and checked against HARD limits there (speed, acceleration, curvature, lateral acceleration
// v^2 kappa, steering rate); the cheapest kinematically feasible candidates are then collision-
// checked in cost order and the first collision-free one is returned.
// How safety margins to moving vehicles are set (Phase 7).
//   Nominal:   fixed 'dynamic_margin' and the time-gap floor min_standstill + min_time_gap * v.
//   WorstCase: fixed, larger 'worstcase_margin' and time gap 'worstcase_time_gap'.
//   RiskAware: hybrid. Circle margins kappa(risk_eps) * sigma_n(t) from the (manoeuvre-calibrated)
//              obstacle covariance plus ego covariance; the gap floor is the RSS distance (physical
//              bound on a lead braking at any moment) plus kappa * sigma_along(t) and min_standstill.
//              Cut-ins stay under the responsibility rule.
enum class MarginPolicy { Nominal, WorstCase, RiskAware };

// Geometry of the moving-obstacle check. Circles (Phase 5 default): ego and obstacle covered by
// circles, margin added to the radii. Boxes: exact rectangles; collision-free with margin if SOME
// separating axis u has separation >= margin_u (separating-axis theorem). For RiskAware,
// margin_u = kappa(eps) * sqrt(u^T Sigma u): the chance constraint along that axis is exact for
// rectangles (a shift delta of the relative position reduces the separation along u by u . delta).
enum class DynamicGeometry { Circles, Boxes };

struct FrenetPlannerConfig
{
  double dt{0.1};                                  // [s] trajectory sample spacing
  double horizon{6.0};                             // [s]
  std::vector<double> lat_durations{3.0, 4.0, 5.0};
  std::vector<double> lane_offsets{-0.5, 0.0, 0.5};   // [m] lateral targets around each lane centre
  double edge_margin{1.0};                         // [m] targets stay this far inside the edges
  int speed_samples{13};                           // v1 = v_target - k * speed_step, k = 0..n-1
  double speed_step{0.5};                          // [m/s] (Frenet speed s_dot; see cost below)
  // Reachable speed targets: v0 + f * max_accel * T (capped at the target speed). Without them, a
  // vehicle far below its target speed (e.g. starting from rest) may have no feasible accelerating
  // candidate, because every target-relative sample needs more than max_accel to reach in T.
  std::vector<double> reachable_fractions{0.3, 0.5, 0.7};
  std::vector<double> stop_durations{1.5, 2.5, 4.0, 6.0};   // [s] plus adaptive ones (see below)
  // Adaptive stop durations: T = f * 2 ds / v0 (constant-deceleration time to cover ds), so the
  // set of stop profiles keeps matching the situation as the stop point gets closer.
  std::vector<double> stop_duration_factors{1.0, 1.25, 1.6};
  double stop_buffer{3.0};                         // [m] front bumper to obstacle when stopped
  std::vector<double> natural_stop_decels{1.5, 3.0};  // [m/s^2] extra stop targets s0 + v0^2/(2b)
  // Low-speed mode (Werling et al. 2010): below this speed, and for every stopping candidate, lateral
  // motion is planned against distance, d(s), instead of time, d(t). The time form needs
  // d' = d_dot / s_dot, which diverges as the vehicle slows down.
  double low_speed{3.0};                           // [m/s]
  double min_lateral_length{8.0};                  // [m] low-speed lateral corrections span at least
                                                   // this distance (the vehicle may stop before the
                                                   // end, slightly angled, rather than over-steer)
  double max_lat_accel{4.0};                       // [m/s^2] capability limit (Phase 7 adapts it)
  double steer_rate_tolerance{1.02};
  // [m/s^3] Cartesian jerk of the sampled plan (a step / dt), the quantity the independent validator
  // checks (vehicle max_jerk 30 + tolerance 5). Added for CARLA (2026-12-10): on Town04's curved
  // road a lane-change candidate's Cartesian acceleration picked up curvature-derivative terms and the
  // validator vetoed it (jerk 36.7-44.8 m/s^3); the planner never checked jerk, so it could emit a plan
  // the validator rejects. 35 = the validator's threshold.
  // 0 = off (default): turned on (35) the check changed 1 of the 2160 committed Phase 7 runs (one more
  // emergency stop, clearance 1.635 -> 1.64 m), so Gazebo keeps the original planner and simulator:=carla
  // sets planner.max_plan_jerk 35.
  double max_plan_jerk{0.0};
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
  // Decision hysteresis: cost of choosing a different target lane than the previous cycle did.
  // Without it, near-equal candidates swap from cycle to cycle under small state noise.
  double k_switch{3.0};
  double k_speed{1.0};
  double k_lat{1.0};
  double k_lon{1.0};
  // Moving obstacles: circle-to-circle check at equal times, plus this margin (Nominal policy).
  double dynamic_margin{0.5};                      // [m]
  MarginPolicy margin_policy{MarginPolicy::Nominal};
  DynamicGeometry dynamic_geometry{DynamicGeometry::Circles};
  // WorstCase policy
  double worstcase_margin{1.5};                    // [m]
  double worstcase_time_gap{2.0};                  // [s]
  // RiskAware policy
  double risk_eps{0.01};                           // per-step collision-probability bound
  double risk_margin_floor{0.1};                   // [m] minimum circle margin
  std::shared_ptr<const av_risk::ManeuverCalibration> calibration;   // null: raw predicted covariance
  av_risk::EgoUncertainty ego_uncertainty;
  double rss_response{0.5};                        // [s] rho
  double rss_brake_min{4.0};                       // [m/s^2] ego braking guaranteed
  double rss_brake_max{8.0};                       // [m/s^2] lead's maximum braking
  // Following (Werling et al. 2010): longitudinal quintic to
  //   s_lead(T) - L_lead/2 - ego_front - (follow_standstill + follow_time_gap * v_lead(T)), speed v_lead(T)
  std::vector<double> follow_durations{2.0, 3.0, 4.0, 5.0};
  double follow_time_gap{1.5};                     // [s]
  double follow_standstill{3.0};                   // [m]
  // HARD safe distance to vehicles overlapping the ego laterally (collision-free is not enough:
  // without it, tailgating candidates are cheaper than following): gap >= min_standstill +
  // min_time_gap * v (v = ego speed for a vehicle ahead; that vehicle's speed for one behind in a
  // lane we move into). If already violated, the candidate must at least not let the gap shrink.
  double min_time_gap{1.0};                        // [s]
  double min_standstill{2.0};                      // [m]
  // If no candidate satisfies the safe distance (e.g. just after an aggressive cut-in), select the
  // best collision-free candidate instead of failing; reported via FrenetPlanResult::degraded.
  bool allow_degraded{true};
  // Planned emergency stop when no regular candidate passes (jerk-limited maximum braking).
  bool emergency_stop{false};                      // off by default: Phase 4-6 behaviour unchanged
  double emergency_jerk{30.0};                     // [m/s^3] AEB-like: full braking in ~0.2 s
  double emergency_decel_fraction{1.0};            // of vehicle max_decel
  // collision model
  int collision_circles{4};
  double collision_margin{0.3};                    // [m] added around the body
};

// A moving obstacle as seen by the planner: footprint plus predicted states at t = 0, dt, 2 dt, ...
// (same dt as the planner). Beyond the prediction horizon the last state is held.
struct DynamicObstacle
{
  int id{0};
  double length{4.6};
  double width{1.9};
  std::vector<av_prediction::PredictedState> pred;
  av_risk::ManeuverEvidence evidence;   // manoeuvre evidence at prediction time (risk-aware policy)
  const av_prediction::PredictedState & at(double t, double dt) const
  {
    const std::size_t i = std::min(pred.size() - 1, static_cast<std::size_t>(std::max(0.0, std::round(t / dt))));
    return pred[i];
  }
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
  bool degraded{false};   // chosen candidate violates the safe distance (none satisfied it)
  bool emergency{false};  // no regular candidate: a planned emergency stop was chosen
  double time_ms{0.0};
  std::vector<Candidate> candidates;   // all candidates (for analysis and visualisation)
};

class FrenetPlanner;

// Context of one planning cycle: for offline analysis and for post-processing the chosen candidate
// (e.g. trajectory refinement, which must then pass FrenetPlanner::validate with this context).
struct PlanRecord
{
  double t{0.0};                                       // simulation time of the cycle
  const Candidate * chosen{nullptr};
  const std::vector<DynamicObstacle> * dynamic{nullptr};
  const std::vector<av_core::OrientedBox> * static_obstacles{nullptr};
  bool degraded{false};
  const FrenetPlanner * planner{nullptr};
  const av_core::DistanceMap * map{nullptr};
  av_core::CartesianState start;                       // the state this cycle planned from
};

class FrenetPlanner
{
public:
  FrenetPlanner(const av_core::VehicleParams & vp, const Road & road, const FrenetPlannerConfig & cfg);

  // previous_target_d: lateral target chosen in the previous cycle (NaN = none) for hysteresis.
  FrenetPlanResult plan(
    const av_core::CartesianState & ego, const av_core::DistanceMap & map,
    const std::vector<av_core::OrientedBox> & obstacles, double target_speed,
    int preferred_lane, double previous_target_d = std::numeric_limits<double>::quiet_NaN(),
    const std::vector<DynamicObstacle> & dynamic = {}) const;

  // Checks an arbitrary trajectory (e.g. an optimiser's refinement of a candidate) with exactly the
  // candidate checks: kinematic limits, static (incl. road edges) and moving-obstacle collision,
  // safe distance with the responsibility rule, fail-safe terminal braking. "" = valid, else reason.
  // Points need t, x, y, yaw, v, a, kappa and s, d (see fillFrenet).
  std::string validate(
    const std::vector<TrajPoint> & pts, const av_core::DistanceMap & map,
    const av_core::CartesianState & ego, const std::vector<DynamicObstacle> & dynamic = {}) const;
  // Sets s, d of each point by local projection onto the reference, starting from its current s.
  void fillFrenet(std::vector<TrajPoint> & pts) const;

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
