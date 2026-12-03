#pragma once

#include <deque>
#include <map>
#include <string>
#include <vector>

#include "av_control/tracking.hpp"

namespace av_control
{

// Plant for tracking experiments: kinematic bicycle (rear axle) behind the same actuator interface as
// the Gazebo vehicle (steering angle + speed commands), reproducing av_vehicle_interface's
// CommandShaper and adding the imperfections a controller must cope with. All are configurable so
// that M3 can sweep MODEL MISMATCH:
//   steering: rate limit (as the CommandShaper; Phase 2 showed Gazebo reaches it) + optional
//             first-order lag steer_tau
//   speed:    setpoint slewed towards the command at max_accel / max_decel (CommandShaper), then an
//             optional first-order lag speed_tau (wheel / tyre response in Gazebo: not yet measured,
//             identified in M4). speed_tau = 0: the vehicle follows the slewed setpoint exactly.
//   delay:    pure transport delay on both commands
// Integration: explicit Euler at dt (default 2 ms; error far below the effects measured).
struct PlantConfig
{
  double wheelbase{2.865};
  double max_steer{0.55};
  double max_steer_rate{0.6};
  double steer_tau{0.0};     // [s]; 0 = only rate-limited
  double speed_tau{0.0};     // [s]; 0 = follows the slewed setpoint
  double max_accel{2.5};
  double max_decel{6.0};
  double delay{0.0};         // [s]
  double dt{0.002};
};

struct PlantState
{
  double x{0.0}, y{0.0}, yaw{0.0}, v{0.0}, steer{0.0};
  double accel{0.0};   // mean acceleration over the last step()
};

class Plant
{
public:
  explicit Plant(const PlantConfig & cfg, const PlantState & init = PlantState{});
  // Apply (steer, speed) commanded at time now(), then advance by duration.
  void step(double steer_cmd, double speed_cmd, double duration);
  const PlantState & state() const {return s_;}
  double now() const {return t_;}

private:
  PlantConfig cfg_;
  PlantState s_;
  double t_{0.0};
  struct Cmd {double t, steer, speed;};
  std::deque<Cmd> queue_;
  double steer_cmd_{0.0}, speed_cmd_{0.0};
  double setpoint_{0.0};   // CommandShaper's slewed speed setpoint
};

struct TrackingRunConfig
{
  double rate_hz{20.0};
  double duration{10.0};
  PlantConfig plant;
  // Planner reset thresholds (Phase 4): the planner replans from its previous plan's state unless the
  // vehicle deviates from it by more than these. Counted at each new plan (see PlanSequence).
  double reset_position{0.5};   // [m]
  double reset_heading{0.1};    // [rad]
};

// What a replanning system hands the controller: at any time only the LATEST plan. plans[i] starts at
// start_times[i] (start_times[0] = 0 = simulation start); its RefPoint times are relative to its start.
// With plan-start replanning and scripted traffic, the plan sequence does not depend on how well the
// vehicle tracks, as long as no reset would be triggered; the runner counts those (would_reset), so
// replaying a recorded sequence is exact whenever would_reset == 0.
struct PlanSequence
{
  std::vector<double> start_times;
  std::vector<std::vector<RefPoint>> plans;
};

// Time series of one closed-loop run. Errors are w.r.t. the reference at the same time.
struct TrackingLog
{
  std::vector<double> t, x, y, yaw, v, steer, accel;
  std::vector<double> cmd_steer, cmd_speed;
  std::vector<double> cross_track;   // to the reference path (geometry)
  std::vector<double> heading_error;
  std::vector<double> speed_error;   // v - v_ref(t)
  std::vector<double> lag_error;     // along-track position minus the reference's position at time t
  std::vector<double> ref_x, ref_y, ref_v;   // the active plan at time t
  std::vector<double> solve_ms;
  std::vector<int> fallback;
  std::map<std::string, int> fallback_status;   // solver status of each fallback
  int failures{0};                   // controller returned nothing
  int would_reset{0};                // new plans whose start state the vehicle deviated from beyond the thresholds
  double max_start_deviation{0.0};   // [m] vehicle vs new plan's start state, max over plans
};

// The controller sees the plant's true state, with steer/accel taken as the LAST COMMANDS (the Gazebo
// vehicle does not report them), and the latest plan with tau = time since that plan's start.
// Errors are logged against that same plan at that same time.
TrackingLog runTracking(TrackingController & ctrl, const PlanSequence & seq,
  const PlantState & init, const TrackingRunConfig & cfg);

// Single fixed reference (reference time = simulation time).
TrackingLog runTracking(TrackingController & ctrl, const std::vector<RefPoint> & ref,
  const PlantState & init, const TrackingRunConfig & cfg);

}  // namespace av_control
