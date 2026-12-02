# Phase 8 — Trajectory tracking: Pure Pursuit vs. Stanley vs. MPC (design notes)

## Why this phase

Phase 6 found that in Gazebo the executed jerk was 2–3× the jerk of the plan: once the plan is
smooth, comfort and accuracy are limited by the tracking controller and the vehicle. Phase 8 asks
how much a model-predictive controller gains over the two classical geometric controllers on the
same trajectories, and how much of that survives model mismatch (actuator lag, delay).

All three controllers sit behind one interface (`av_control/tracking.hpp`). They track the same
time-parameterised rear-axle trajectory and produce the same command the vehicle takes (steering
angle + speed), so differences come from the control law alone.

## Pure Pursuit (baseline, unchanged since Phase 4)

Rear-axle reference. The arc through the rear axle and a look-ahead point at distance L_d and
bearing α has curvature κ = 2 sin α / L_d, so δ = atan(L κ). L_d = clamp(0.8 v + 3, 3, 15) m.
Speed from the time profile 0.2 s ahead. Known properties: exact on a circle when on the path; cuts
inside on curve transitions (it aims at a point that is already in the curve); ignores the time
schedule (it never corrects being early or late).

## Stanley (Hoffmann et al., 2007)

Front-axle law: δ = ψ_e − atan(k e_f / (k_soft + v)).

The planner's trajectory is for the REAR axle, so the front-axle path is built from it:
(x + L cos ψ, y + L sin ψ). If the rear axle follows the trajectory, the front axle follows exactly
this path. Proof on a circle of rear-axle radius R: the front axle runs on radius √(R² + L²), its
velocity points along ψ + δ, and that is the front path's tangent, so ψ_e = δ = atan(L/R) with
e_f = 0. Stanley has no steady-state error from the change of reference point (unit test
`Stanley.ExactOnCircle`). Tracking the rear-axle path with a front-axle law would leave a constant offset.

Path tangents are interpolated from central differences at the vertices (second order), not chord
directions, so a 0.02 rad sample spacing gives < 1e-4 rad tangent error.

k = 1.0 1/s, k_soft = 1.0 m/s. Speed handling identical to Pure Pursuit.

## MPC

Kinematic bicycle at the rear axle, with steering and acceleration as states and their rates as
inputs (as in the Phase 6 v2 refiner):

    X = [x, y, ψ, v, δ, a],  U = [δ̇, j]
    ẋ = v cos ψ, ẏ = v sin ψ, ψ̇ = v tan δ / L, v̇ = a, δ̇ = U₀, ȧ = U₁

RK4, dt = 0.1 s, N = 25 (2.5 s), multiple shooting, IPOPT via CasADi.

Reference sampled at the same times, τ + k dt (time-indexed, not nearest-point): the planner's
collision checks assume the vehicle is at the planned place at the planned time, so being late is
an error too. Errors in the reference frame:

    e_lat = −sin ψ_r (x − x_r) + cos ψ_r (y − y_r)     contouring error
    e_lon =  cos ψ_r (x − x_r) + sin ψ_r (y − y_r)     lag error

Cost: Σ w_lat e_lat² + w_lon e_lon² + w_ψ (ψ − ψ_r)² + w_v (v − v_r)² + w_δ̇ δ̇² + w_j j²
(terminal step ×5); weights 10, 2, 5, 1, 5, 0.2.

Constraints: |δ| ≤ 0.55, |δ̇| ≤ 0.6 rad/s, a ∈ [−6, 2.5], |j| ≤ 5 m/s³, 0 ≤ v ≤ 15 (hard,
input/state bounds). Lateral acceleration |v² tan δ / L| ≤ a_y,max + s_k with slack s_k ≥ 0 and
penalty 1000 (s + s²): soft, because a state already beyond the limit must not make the problem
infeasible. a_y,max = 4 m/s² is configured (μ g), not estimated.

Reference yaw is unwrapped continuously starting next to the vehicle yaw (no 2π jumps in the cost).

### Actuator model (found in M1)

The vehicle takes a speed command u through its own speed loop. The first MPC version assumed it
delivers the planned acceleration directly. In the tracking simulator (speed loop with τ_v = 0.3 s)
that version fell behind schedule while accelerating, then over-corrected: lag error oscillated up
to 1.0 m and had not settled 2 s after the reference had (Pure Pursuit: 0.75 m late and staying
late, since it never corrects the schedule).

Fix: model the actuator as a = (u − v)/τ_v. The MPC sends the command that produces its planned
acceleration, u = v_plan(T_s) + τ_v a_plan(T_s), and estimates its current acceleration from its
own last command, a₀ = (u_prev − v)/τ_v. Result on the same test: max lag error 0.25 m.

Consequence: τ_v is a vehicle parameter that must be identified (M4, step test in Gazebo), and M3
measures what a wrong τ_v costs. That is the honest price of a model-based controller.

### Real time and fallback

20 Hz. Warm start: previous solution evaluated at k dt + elapsed (linear between knots). IPOPT
limited to max_cpu_time = 40 ms. If the solve does not succeed (any status other than
Solve_Succeeded / Solved_To_Acceptable_Level), the command comes from Pure Pursuit, is flagged
`fallback`, counted, and the next solve starts cold. The command is the plan at t = 50 ms (one control
period). Steering is δ₀ + δ̇₀ T_s, with δ₀ the last command, so commanded steering is rate-limited
by construction.

## Tracking simulator

`tracking_sim.hpp`: kinematic bicycle behind the same command interface as the Gazebo vehicle, with
a steering rate limit, an optional first-order steering lag, a first-order speed loop and a pure
transport delay. Euler at 2 ms. The controller sees the true pose and speed; steering and
acceleration are taken as its last commands (the Gazebo vehicle does not report them). The MPC's
model contains none of these imperfections except the speed-loop τ_v, which it is told; M3 sweeps them.

## M1 unit tests (test_tracking, 15 tests + 3 existing Pure Pursuit tests)

- Helpers: tangent interpolation is second order; reference sampling interpolates and holds.
- Stanley: exact on a circle; correct signs; the heading-error case includes the front-axle offset
  L sin ψ_e.
- MPC: zero steering on a straight; steady state on a circle; lateral-acceleration limit slows the
  vehicle (12 m/s on R = 20 m would need 7.2 m/s²); falls back to Pure Pursuit with identical
  output when the solver fails.
- Closed loop, all three: 1 m offset step at 10 m/s (converges, overshoot < 0.3 m; the MPC's
  commanded steering rate ≤ 0.6 rad/s); steady circle R = 30 m at 8 m/s.
- MPC on a speed profile 5 → 11 → 5 m/s: no fallbacks, acceleration within limits, lag < 0.4 m.

These tests check correctness, not which controller is better. That comparison is M2 (benchmark
on planner trajectories) and M3 (robustness to model mismatch, paired seeds, Wilcoxon + Holm).

## Hypotheses stated before M2/M3

1. MPC reduces cross-track error on curve transitions (Pure Pursuit cuts inside) and lag error
   during speed changes.
2. On straights the three are similar.
3. MPC's advantage shrinks with unmodelled delay and steering lag; with enough mismatch, a
   geometric controller may be as good. Testing this matters more than showing MPC winning.
