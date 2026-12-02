#pragma once

#include <deque>
#include <vector>

#include "av_control/tracking.hpp"

namespace av_control
{

// Plant for tracking experiments: kinematic bicycle (rear axle) behind the same actuator interface as
// the Gazebo vehicle (steering angle + speed commands), with the imperfections a controller must cope
// with. All are configurable so that M3 can sweep MODEL MISMATCH (the MPC's model has none of them):
//   steering: rate limit + optional first-order lag steer_tau
//   speed:    first-order loop a = clamp((v_cmd - v) / speed_tau, -max_decel, max_accel)
//   delay:    pure transport delay on both commands
// Integration: explicit Euler at dt (default 2 ms; error far below the effects measured).
struct PlantConfig
{
  double wheelbase{2.865};
  double max_steer{0.55};
  double max_steer_rate{0.6};
  double steer_tau{0.0};     // [s]; 0 = only rate-limited
  double speed_tau{0.3};     // [s]
  double max_accel{2.5};
  double max_decel{6.0};
  double delay{0.0};         // [s]
  double dt{0.002};
};

struct PlantState
{
  double x{0.0}, y{0.0}, yaw{0.0}, v{0.0}, steer{0.0}, accel{0.0};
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
};

struct TrackingRunConfig
{
  double rate_hz{20.0};
  double duration{10.0};
  PlantConfig plant;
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
  std::vector<double> solve_ms;
  std::vector<int> fallback;
  int failures{0};                   // controller returned nothing
};

// Reference time = simulation time (the trajectory starts at t = 0). The controller sees the plant's
// true state, with steer/accel taken as the LAST COMMANDS (the Gazebo vehicle does not report them).
TrackingLog runTracking(TrackingController & ctrl, const std::vector<RefPoint> & ref,
  const PlantState & init, const TrackingRunConfig & cfg);

}  // namespace av_control
