#pragma once

#include <memory>
#include <string>
#include <vector>

#include <casadi/casadi.hpp>

#include "av_control/geometric_controllers.hpp"
#include "av_control/tracking.hpp"

namespace av_control
{

// Nonlinear MPC tracking a time-parameterised rear-axle trajectory (Phase 8).
//
//   state   X = [x, y, yaw, v, delta, a]       (rear axle, kinematic bicycle)
//   input   U = [delta_dot, jerk]
//   x' = v cos yaw, y' = v sin yaw, yaw' = v tan(delta) / L, v' = a, delta' = U0, a' = U1
//   RK4 over dt, horizon N (default 25 x 0.1 s = 2.5 s); X_0 = measured state (+ last commands).
//
// Steering and acceleration are STATES and their rates are the inputs (as in the Phase 6 v2 refiner):
// steering-rate and jerk limits become simple input bounds, and consecutive commands are continuous.
//
// Reference: the trajectory sampled at the SAME times, tau + k dt. Errors in the reference's frame:
//   e_lat = -sin(yaw_r)(x - x_r) + cos(yaw_r)(y - y_r)    contouring (cross-track) error
//   e_lon =  cos(yaw_r)(x - x_r) + sin(yaw_r)(y - y_r)    lag error (being early/late in time)
// cost  sum_k  w_lat e_lat^2 + w_lon e_lon^2 + w_yaw (yaw - yaw_r)^2 + w_v (v - v_r)^2
//            + w_accel_ff (a - a_r)^2 + w_steer_ff (delta - atan(L kappa_r))^2
//            + w_sr delta_dot^2 + w_jerk jerk^2 + w_slack (s_k + s_k^2)
//       The plan's acceleration and steering are FEED-FORWARD references: the planner already chose the
//       comfort / safety trade-off (including emergency stops at 30 m/s^3). With only absolute jerk
//       and steering-rate penalties the MPC smoothed a planned emergency stop and stopped 0.62 m
//       beyond the planned stopping point (found in M2). The rate penalties now only regularise.
//       + terminal weight (x w_terminal) on the k = N tracking terms
// hard  |delta| <= delta_max, a in [-b_max, a_max], 0 <= v <= v_max,
//       |delta_dot| <= rate_max, |jerk| <= j_max
//       j_max must not be below the planner's emergency-stop jerk (30 m/s^3): a controller that brakes
//       more gently than the plan runs ahead of it, towards the hazard (found in M2 with j_max = 5).
//       Comfort comes from the jerk cost, not from this bound.
// soft  |v^2 tan(delta) / L| <= ay_max + s_k, s_k >= 0   (k >= 1; configured friction, not estimated;
//       soft so that a state already beyond the limit cannot make the problem infeasible)
//
// Actuator model. The vehicle takes a SPEED command u; the vehicle interface slews its setpoint to u at
// the acceleration limits, and the vehicle may follow the setpoint with a first-order lag:
// a = (u - v) / speed_tau (speed_tau = 0: no lag). The MPC plans acceleration, so it sends the command that produces
// the planned acceleration, u = v_plan(t_c) + speed_tau * a_plan(t_c) (t_c = control_period), and
// estimates its current acceleration from its own last command, a_0 = (u_prev - v) / speed_tau.
// Without this the plan assumes acceleration the vehicle never delivers: the MPC falls behind in
// time, then over-corrects (oscillation; found in M1). speed_tau must be identified on the vehicle;
// M3 measures what a wrong value costs. speed_tau = 0: ideal actuator, u = v_plan(t_c).
//
// Real-time: warm start from the previous solution shifted by the elapsed time; IPOPT limited to
// max_cpu_time. If the solve fails or exceeds the budget, the command comes from Pure Pursuit and is
// marked fallback = true (counted in the benchmarks; never silent).
struct MpcConfig
{
  int N{25};
  double dt{0.1};
  double control_period{0.05};   // [s] the command is the plan at t = control_period
  double speed_tau{0.0};         // [s] actuator lag model (see above); 0 = none
  // v2 (M3b): build the speed command from the PREVIOUS COMMAND, not from the measured speed:
  //   u_k = u_{k-1} + Ts (a_0 + a_1) / 2 + speed_tau (a_1 - a_0)
  // (a_0, a_1: planned acceleration now and at Ts; a_0 = the acceleration last commanded). In v1
  // (u = v_measured + speed_tau a) any unmodelled lag or delay DIVIDED the achieved acceleration
  // (untold lag: by ~speed_tau_true / Ts): M3 found the MPC the least robust controller. v2 keeps the
  // command an absolute setpoint ramp, so unmodelled dynamics only delay it. Position / speed errors
  // are still corrected, by replanning from the measured state. Guard: |u - v_measured| <= band.
  bool absolute_setpoint{true};  // false = v1 (M1-M3 results)
  double setpoint_band{3.0};     // [m/s]
  double w_lat{10.0}, w_lon{2.0}, w_yaw{5.0}, w_v{1.0};
  double w_accel_ff{1.0}, w_steer_ff{10.0};
  double w_steer_rate{0.5}, w_jerk{0.01};
  double w_slack{1000.0};
  double w_terminal{5.0};
  int max_iter{100};
  double max_cpu_time{0.04};     // [s] solver budget per call
  double tol{1e-6};
  bool warm_start{true};
};

class MpcController : public TrackingController
{
public:
  // Thread safety: EVERY CasADi object (expressions, DM matrices, the solver) is created, used and
  // destroyed under one global mutex. CasADi shares nodes and sparsity patterns between objects with
  // non-atomic reference counts: unguarded parallel construction crashed 5 of 5 sandbox stress runs,
  // and on cclab DM arguments built outside the lock crashed in Sparsity::nnz() (gdb). Controllers
  // may live in parallel threads; their solves run one at a time. Solve time is measured inside
  // the lock. One thread per controller.
  MpcController(const ControlLimits & lim, const MpcConfig & cfg = MpcConfig{},
    const PurePursuitConfig & fallback_cfg = PurePursuitConfig{});
  ~MpcController() override;
  MpcController(const MpcController &) = delete;
  MpcController & operator=(const MpcController &) = delete;
  std::optional<TrackingCommand> compute(
    const TrackState & s, double tau, const std::vector<RefPoint> & ref) override;
  void reset() override;
  std::string name() const override {return "mpc";}

  const MpcConfig & config() const {return cfg_;}
  int fallbacks() const {return fallbacks_;}
  int solves() const {return solves_;}
  // Last successful plan, N + 1 states [x, y, yaw, v, delta, a] (for visualisation and tests).
  const std::vector<std::vector<double>> & lastPlan() const {return plan_;}

private:
  std::vector<double> warmGuess(const std::vector<double> & x0, const std::vector<RefPoint> & refk,
    double stamp) const;

  ControlLimits lim_;
  MpcConfig cfg_;
  PurePursuitController fallback_;
  casadi::Function solver_;
  std::vector<double> lbx_, ubx_, lbg_, ubg_;
  int nx_{6}, nu_{2};
  // warm start
  bool have_prev_{false};
  double prev_stamp_{0.0};
  std::vector<double> prev_w_, prev_lam_x_, prev_lam_g_;
  std::vector<std::vector<double>> plan_;
  int fallbacks_{0}, solves_{0};
  bool have_last_cmd_{false};
  double last_speed_cmd_{0.0};
  double last_accel_cmd_{0.0};
};

}  // namespace av_control
