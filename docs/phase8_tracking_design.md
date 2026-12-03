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

Cost: Σ w_lat e_lat² + w_lon e_lon² + w_ψ (ψ − ψ_r)² + w_v (v − v_r)²
+ w_a,ff (a − a_r)² + w_δ,ff (δ − atan(L κ_r))² + w_δ̇ δ̇² + w_j j² (terminal step ×5);
weights 10, 2, 5, 1, 1, 10, 0.5, 0.01. The plan's acceleration and steering are feed-forward
references (M2; M1 had only absolute rate penalties, weights 5 and 0.2).

Constraints: |δ| ≤ 0.55, |δ̇| ≤ 0.6 rad/s, a ∈ [−6, 2.5], |j| ≤ 30 m/s³, 0 ≤ v ≤ 15 (hard,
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

Fix: model the actuator lag as a = (u − v)/τ_v. The MPC sends the command that produces its planned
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

`tracking_sim.hpp`: kinematic bicycle behind the same command interface as the Gazebo vehicle,
reproducing av_vehicle_interface's CommandShaper: steering rate-limited (Phase 2 showed Gazebo
reaches the limit), speed setpoint slewed to the command at the acceleration limits. On top:
optional first-order steering lag, optional first-order speed lag τ_v (Gazebo wheel/tyre response,
not yet measured) and a pure transport delay. Euler at 2 ms. The controller sees the true pose and
speed; steering and acceleration are taken as its last commands (the Gazebo vehicle does not
report them). M1 used a plain first-order speed loop instead of the slew (see M2).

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

## M2 — benchmark on planner trajectories: method, and what the smoke runs found

### Method

References are produced by the planner itself: for every scenario and seed, the planner runs closed
loop with ideal tracking (Phase 4 road scenarios with the default planner; Phase 7 traffic scenarios
with the hybrid risk-aware planner, shipped calibration, μ = 1) and EVERY plan is recorded with its
cycle time. Each controller then tracks this plan sequence on the plant, seeing at each instant
only the latest plan, as the ROS node does.

Why the replay is exact: the planner replans from its previous plan's state (Phase 4), not from the
measurement, unless the vehicle deviates by more than 0.5 m or 0.1 rad; traffic is scripted. So
the plans do not depend on tracking quality as long as no reset would be triggered. Every run
counts would-be resets; results are only exact when that count is 0.

Fairness: all controllers get the same speed knowledge (the geometric controllers read the speed
profile T_s + τ_v ahead; the MPC commands v_plan(T_s) + τ_v a_plan(T_s) ≈ v_plan(T_s + τ_v)).
Pure Pursuit keeps its Phase 4 look-ahead; Stanley uses the textbook k = 1. Threat to validity: the
MPC's cost was revised during M2 (below); the baselines were not tuned. M3 adds a sensitivity check
on the baselines' gains.

Metrics per run (20 Hz, against the active plan at the same time): cross-track RMS / max / p95,
heading RMS, lag RMS, max ahead of plan (lag > 0: towards a hazard the plan brakes for), speed
error RMS, commanded and actual steering rate, jerk RMS / max on the 0.1 s grid (plan's own jerk
for reference), lateral acceleration, MPC solve time and fallbacks (with solver status).
Statistics: paired two-sided Wilcoxon signed-rank per scenario and metric (same plan sequence for
all three), Holm-corrected over all tests, as in Phase 7.

### Findings during development (sandbox smoke runs; the recorded results are from cclab)

1. **Look-ahead into the future.** The first version tracked the stitched executed trajectory. A
   2.5 s MPC horizon then sees braking decisions the planner had not yet made: the MPC started
   braking 0.6 s before the plan did. Replaced by the plan-sequence replay above.
2. **Cross-track error at standstill.** A stopped plan repeats its last point; the projection
   measured the remaining distance to the stop point as cross-track error (0.16–0.18 m), and
   Stanley steered at standstill (commanded rate up to 11.6 rad/s). Fix: repeated points dropped;
   cross-track is the offset across the path tangent; a plan that is entirely a standstill is a
   single point with a heading.
3. **Tangent at the first point of a plan.** With replanning every 0.1 s the vehicle is always at
   a plan's first point, where the estimated tangent was the chord direction (wrong by half the
   segment's turn, 0.014 rad on curve_speed). Stanley's heading term turned that into a 2-cycle limit
   cycle 0.13 m off the curve. Fix: tangents come from the plan's own heading (front-axle path:
   ψ + atan(L κ), exact); second-order end differences when only points are known.
4. **The plant's speed path.** M1's plant was a first-order speed loop; av_vehicle_interface
   actually slews the setpoint at the acceleration limits. With the first-order loop, braking fades
   as v → 0 and no controller could stop as planned. The plant now reproduces the CommandShaper;
   the remaining Gazebo lag τ_v is unknown: M2 uses τ_v = 0, M3 sweeps it, M4 measures it.
5. **The MPC smoothed planned emergency stops.** With only absolute jerk and steering-rate
   penalties it stopped 0.62 m beyond the planned stopping point (hard_brake). Fix: the plan's
   acceleration and steering as feed-forward references; rate penalties reduced to regularisation.
   7-seed check: max ahead of plan 0.62 → 0.06 m (hard_brake), 0.20 → 0.02 m (cut_in).
   (Raising the jerk bound from 5 to 30 m/s³, the planner's emergency jerk, is a consistency rule
   but was NOT the cause: it changed nothing.)
6. **CasADi in parallel threads.** The multi-threaded benchmark segfaulted inside libcasadi.
   Building/destroying symbolic expressions touches shared, non-atomic reference counts: stress test
   (4 threads, 100 controllers) without a lock crashed 5 of 5 runs, with a lock on construction and
   destruction 0 of 5. On cclab the benchmark still segfaulted with 16 threads, even after the solve
   call was locked too. gdb on cclab: the crash was in Sparsity::nnz() while CasADi built a DM
   argument, because the DM arguments were created (and results freed) just outside the lock. CasADi
   shares sparsity patterns between matrices of the same shape with non-atomic reference counts, so
   every CasADi object must live inside the lock. Now every CasADi object of a solve is created, used
   and destroyed under one global lock; solve time is measured inside it. The race needs true
   parallelism: the 2-core sandbox never reproduced it (16 threads x 300 solves, 0 of 6 crashes
   for either version); the evidence is the cclab backtrace and the cclab rerun.
7. **Logged acceleration.** The plant reported its last 2 ms substep's acceleration, which is 0
   once the slewed setpoint is reached; it now reports the mean over the control period.

8. **Pure Pursuit at the end of a path.** When the remaining path is shorter than the lookahead
   distance, purePursuit() (Phase 4) aimed at the path's last point; for a stopping plan that point
   is centimetres away and the curvature 2 sin α / d is unbounded: at standstill the commanded
   steering went to full lock (0.55 rad) and stayed there (both_blocked, 7° heading error). Fix
   (standard Pure Pursuit practice): extend the path beyond its end along its final direction, so the
   lookahead point stays a full lookahead distance away; a path with no direction aims straight ahead.
   Effect in the five affected runs: steering-rate RMS −30 to −45 %. The ROS node uses the same
   function, so this also changes the Gazebo vehicle at stops (M4).
9. **Replay validity on cclab (30 seeds).** In 5 of 30 both_blocked runs, Pure Pursuit cut the
   final lane change by up to 0.54 m and stopped 4.7–7° off the plan's heading: beyond the planner's
   reset thresholds (0.5 m / 0.1 rad), so a live planner would have reset to the measurement in
   these runs; Stanley and MPC never left the thresholds. This is a result about Pure Pursuit,
   not a benchmark defect; the replay cannot reproduce what follows such a reset. The analysis
   lists those references and is reported with and without them (--exact-only drops the reference
   for all three controllers, keeping the pairs paired).

M1 test numbers after these changes: MPC speed profile max lag 0.250 → 0.106 m, max speed error
0.684 → 0.200 m/s; MPC offset-step overshoot 0.074 → 0.052 m; MPC circle 0.0028 → 0.0025 m; Pure
Pursuit offset step 0.0007 → 0.0008 m (exact time grid).

Solve time is measured as wall time inside a multi-threaded benchmark, so CPU contention inflates
it (in the 2-core sandbox all fallbacks were Maximum_CpuTime_Exceeded with 43–194 ms wall time).
Real-time claims come from a separate single-threaded run.

## M3 — robustness to model mismatch, and baseline gain sensitivity

Question (hypothesis 3): the MPC's advantage comes from its model. How much of it survives when the
vehicle does not behave like the model, and are the baselines simply under-tuned?

Same plan sequences as M2 (same 8 scenarios x 30 seeds, same pairing). Plant conditions:

| condition | speed lag τ_v | told to controllers | steering lag | delay |
|---|---|---|---|---|
| nominal | 0 | – | 0 | 0 |
| lagXXX_told | 0.15 / 0.3 / 0.5 s | yes (MPC actuator model; geometric speed preview) | 0 | 0 |
| lagXXX_untold | 0.15 / 0.3 / 0.5 s | no (all assume 0) | 0 | 0 |
| steer010 / steer020 | 0 | – | 0.1 / 0.2 s (modelled by nobody) | 0 |
| delay005 / 010 / 015 | 0 | – | 0 | 0.05 / 0.10 / 0.15 s (modelled by nobody) |
| combined | 0.3 s (told) | yes | 0.1 s | 0.1 s |

"combined" is a plausible Gazebo-like vehicle; M4 measures the real one and says which row applies.

Baseline gains (the fairness check: only the MPC was revised in M2), each in the nominal and the
combined plant, against the MPC in the same plant: Pure Pursuit lookahead time 0.5 / 1.2 s (default
0.8) and minimum 2 / 5 m (default 3); Stanley k = 0.5 / 2 / 4 (default 1).

Metrics: cross-track max and steering-rate RMS on the scenarios where the vehicle turns (curve_speed,
blocked_lane, slow_lead_free); lag RMS, jerk RMS and max-ahead-of-plan (median and worst case) on
all. Paired Wilcoxon, Holm over every test of the sweep; references with would-be planner resets
listed per condition and dropped with --exact-only.

Execution: one condition per process (CasADi calls are serialised within a process), conditions in
parallel processes: run_phase8_m3.sh, then analyze_m3.py. Solve times in this parallel run are wall
times under load; real-time claims stay with the single-threaded M2 measurement.

Reading the results: under mismatch, a would-be planner reset is itself an outcome (the controller
left the envelope the planner assumes: 0.5 m / 0.1 rad), so the share of references with resets per
controller is a primary robustness metric, not only a validity check. Metrics after a reset are not
exact (the live planner would have replanned from the measurement); every table is reported with all
references and with --exact-only. The MPC design is frozen as in M2 for this sweep; any change
motivated by M3 (e.g. delay compensation) is a separate, labelled design step evaluated on the same
sweep.

## M3b — MPC v2: absolute speed setpoint and delay compensation (a design step motivated by M3)

M3 found the M1-M2 MPC (v1) the least robust controller under unmodelled speed lag or delay, and
traced why: v1 commands u = v_measured + τ a_plan, a speed command RELATIVE to the measured speed. Any
lag or delay it does not know divides the acceleration it actually gets (untold lag: by ≈ τ_true/T_s);
Pure Pursuit and Stanley command the plan's speed directly, so lag only delays them. Steering: v1
assumes the last commanded angle is already applied.

v2 changes two things and nothing else (weights, horizon, constraints as in M2):

1. **Absolute speed setpoint.** The command is built from the previous command, not the measurement:
   u_k = u_{k−1} + T_s (a_0 + a_1)/2 + τ (a_1 − a_0), with a_0 the acceleration last commanded and
   a_1 the plan's at T_s. With the actuator model right this equals v1; with it wrong, the setpoint
   still ramps at the planned acceleration, so unmodelled dynamics delay it instead of dividing it.
   Errors are still corrected, by replanning from the measured state. Guard: |u − v| ≤ 3 m/s.
2. **Delay compensation** (delay_compensation.hpp), a wrapper for ANY controller: the commands issued
   during the last d seconds are already in flight and determine the vehicle until t + d, so the state
   at t + d is predicted by replaying them through the actuator model (rate-limited steering, slewed
   setpoint, optional speed lag), and the inner controller computes the command for t + d. Steering
   angle and setpoint are not measured on the Gazebo vehicle, so they are estimated by running the
   same model on the issued commands. When the delay is told, every controller gets the same wrapper.

Unit tests: prediction vs the plant 2e-13 m (exact); untold 0.3 s speed lag on the speed profile: max
lag v1 18.8 m, v2 0.51 m; 0.1 s delay offset step: overshoot 0.39 m uncompensated, 0.05 m compensated
(same as without delay). Nominal speed profile (lag told): max lag 0.106 → 0.056 m.

Sweep: run_phase8_m3.sh ... m3b (17 conditions, same references and seeds): the M3 plants with MPC v2,
plus "told" delay rows where every controller is delay-compensated. Consistency check: in every row
that matches an M3 condition, Pure Pursuit and Stanley must reproduce M3 bit for bit (only the MPC
changed). analyze_m3b.py reports v2 against Stanley, Pure Pursuit and v1 (Holm over all tests). The
M3 record stays as it is: v1 is reproducible with --mpc-v1 (SET m3).

## M4 — Gazebo

**M4a, identification** (actuator_id_test.py): the Gazebo steering is the rate-limited kinematic model
(no delay, no lag, yaw gain 1.00-1.03); speed had no lag or delay either, but braking was capped at
~4.9 m/s^2 (rear-only braking, rear wheels sliding) against the stack's 6.0. Fixed by driving and
braking all four wheels (front wheels at exact Ackermann rolling speeds): 6.00 m/s^2, slip ~1 %, steering
unchanged, Phase 2 circle gate passes. The Gazebo vehicle is now M3's nominal plant.

**M4b, the controllers in ROS 2** (tracking_controller_node, `sim.launch.py controller:=pure_pursuit|
stanley|mpc`): the same controller objects as the benchmark, the latest plan (stale -> stop), state from
/localization/odom (noisy localization, unlike the benchmark's true state), steering and acceleration
taken as the last commands, 20 Hz, model delay and speed lag 0 as identified. Statistics file (MPC
solves, fallbacks, solve time, callback time). The Phase 4 pure_pursuit_node remains the default.
Validation: run_phase8_validation.sh, 5 scenarios x 3 controllers; road_run_monitor with extended:=true
adds lag, max ahead of plan and a cross-track error robust to stopped plans (checked against hand-made
plans: straight, stopped, curve), all against the plan active at each moment, from ground truth.
What Gazebo adds over the benchmark: real ROS timing, localization noise, the live planner reacting to
the actual vehicle (resets), and the vehicle's physics.
