#pragma once

#include <string>
#include <vector>

#include <casadi/casadi.hpp>

namespace av_trajectory_optimization
{

// Refinement NLP over a sampled candidate trajectory (Phase 6). Identical formulation to the M1
// Python prototype (src/av_local_planning/scripts/refine_prototype.py):
//   states X_k = [x, y, yaw, v, delta] (k = 0..N), inputs U_k = [a, delta_dot] (k = 0..N-1)
//   kinematic bicycle, RK4, dt; X_0 fixed to the candidate's first state
//   cost  w_track |p - p_ref|^2 + w_v (v - v_ref)^2 + w_jerk ((a_k - a_{k-1})/dt)^2
//       + w_sr delta_dot^2 + w_sa ((delta_dot_k - delta_dot_{k-1})/dt)^2 + w_lat (v^2 tan(delta)/L)^2
//   hard  |delta| <= delta_max, |delta_dot| <= rate_max, a in [-b_max, a_max], 0 <= v <= v_max,
//         |v^2 tan(delta)/L| <= ay_lim, trust region |lat dev| <= tr_lat, |lon dev| <= tr_lon
// The refiner only proposes; callers must re-check the result before using it.
//
// Formulation v2 (jerk_as_input = true, default, found in closed-loop testing, Phase 6 M3):
//   states X_k = [x, y, yaw, v, delta, a], inputs U_k = [jerk, delta_dot]; X_0 (including a) fixed
//   to the current state, so consecutive plans join with continuous acceleration (like the sampled
//   quintics); cost term w_jerk * jerk^2. With v1 (acceleration as a free input, the M1/M2
//   prototype) the first acceleration of each plan could step, and replanning at 10 Hz turned
//   smoother single plans into a rougher executed ride.
struct RefinerConfig
{
  double wheelbase{2.865};
  double delta_max{0.55}, rate_max{0.6};
  double a_max{2.5}, b_max{6.0}, v_max{15.0}, ay_lim{4.0};
  double dt{0.1};
  int N{60};
  double tr_lat{0.5}, tr_lon{1.0};
  double w_track{1.0}, w_v{0.5}, w_jerk{0.05}, w_sr{2.0}, w_sa{0.2}, w_lat{0.02};
  int max_iter{200};
  double tol{1e-6};
  double max_cpu_time{0.5};   // [s]
  bool jerk_as_input{true};   // v2 (see above); false = v1, the M1/M2 prototype formulation
  double jerk_max{15.0};      // [m/s^3] input bound (v2 only; numerical safeguard)
};

// Candidate samples k = 0..N at spacing dt (the Frenet planner's TrajPoints).
struct RefineInput
{
  std::vector<double> x, y, yaw, v, a, kappa;
};

struct RefineResult
{
  bool solved{false};          // IPOPT Solve_Succeeded or Solved_To_Acceptable_Level
  std::string status;
  double objective{0.0};
  double solve_ms{0.0};
  int iterations{0};
  std::vector<double> x, y, yaw, v, delta;   // N + 1
  std::vector<double> a, delta_dot;          // v1: N inputs; v2: a has N + 1 (state), delta_dot N
};

class TrajectoryRefiner
{
public:
  explicit TrajectoryRefiner(const RefinerConfig & cfg = RefinerConfig{});
  RefineResult refine(const RefineInput & in) const;
  const RefinerConfig & config() const {return cfg_;}

private:
  RefinerConfig cfg_;
  casadi::Function solver_;
  std::vector<double> lbx_, ubx_, lbg_, ubg_;
};

}  // namespace av_trajectory_optimization
