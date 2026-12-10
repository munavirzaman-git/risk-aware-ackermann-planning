# Validation log

## Phase 2 — Vehicle simulation (2026-11-27, Gazebo Sim 8.15, ROS 2 Jazzy)

| Gate | Test | Result |
|---|---|---|
| 1 | Circle test, steer 0.3 rad, 3.0 m/s (a_y ≈ 1.03 m/s²) | R_fit = 8.671 m, R_pred = 8.728 m, error = −0.66 %, fit residual 0.015 m RMS — PASS |
| 2 | Steering step 0 → +0.4 → −0.4 → 0 rad | 100 Hz setpoints: peak 0.660 rad/s (50 ms window), FAIL — diagnosed as setpoint staircase (peak ≈ 0.6·(1+T/w)). Fixed: vehicle interface 500 Hz → peak 0.635 / 0.606 / 0.609 rad/s at 50 / 100 / 200 ms windows; 10–90 % times within 1 % of ideal; steady-state error 0; Ackermann geometry within 2.8 mrad — PASS |
| 3 | Odometry drift, 165.6 m course, IMU yaw (ideal gyro) | final 0.332 m (0.20 %), max 0.359 m, yaw +0.07 deg |
| 3 | Localization noise, configured sigma_xy 0.112 m | RMS x 0.137 m, y 0.098 m |
| 4 | TF tree (view_frames) | PASS — map→odom→base_link + all child frames; map→odom_gt |
| 5 | Scan overlay in RViz2 (box 5–10 m ahead) | PASS — scan outlines box face at correct range |

## Phase 2 re-validation — mesh-derived geometry (2026-11-28)

Vehicle parameters changed to the visual mesh's geometry: wheelbase 2.865 m, track 1.54 m,
wheel radius 0.305 m, length 4.62 m, width 1.82 m. Gates 1-3 repeated.

| Gate | Test | Result |
|---|---|---|
| 1 | Circle test, steer 0.3 rad, 3.0 m/s (a_y ≈ 0.97 m/s²) | R_fit = 9.225 m, R_pred = 9.262 m, error = −0.40 %, fit residual 0.004 m RMS — PASS |
| 2 | Steering step 0 → +0.4 → −0.4 → 0 rad, 500 Hz setpoints | peak 0.612 rad/s (50 ms window); 10–90 % times 0.533 / 1.068 / 0.534 s vs. ideal 0.533 / 1.067 / 0.533; steady-state error 0; geometry 0.0 mrad — PASS |
| 3 | Odometry drift, 161.3 m course, IMU yaw (ideal gyro) | final 0.642 m (0.40 %), max 0.650 m, yaw +0.01 deg — PASS (drift doubled vs. previous geometry; speed-scale error, likely effective rolling radius) |
| 3 | Localization noise, configured sigma_xy 0.112 m | RMS x 0.085 m, y 0.106 m |

## Phase 3 M1 — Reeds-Shepp, occupancy grid, distance map, footprint check (av_core unit tests)

| Check | Result |
|---|---|
| Reeds-Shepp candidates reach goal by integration | 66,593 candidates / 10,000 random queries, all within 1e-6 m, 1e-6 rad; all 18 word types used |
| Shortest <= all candidates, >= Euclidean, symmetric | pass, 10,000 queries |
| Samples consistent with integrateArc | pass, 1e-9 |
| Distance transform vs brute force | exact |
| Conservative footprint check vs exact SAT (4 circles, 0.1 m grid) | 7,429/7,429 collisions detected; false positives 8.8 % of free poses |

## Phase 3 M2 — Hybrid A* search benchmark (50 seeds x 4 scenarios x 5 variants)

Raw data: docs/results/phase3_m2_hybrid_astar.csv. Every successful path re-checked against exact
obstacle boxes (body rectangle at every sample, bounds, curvature <= kappa_max, exact goal).

| Scenario | max: solved / t_med / t_p95 / exp_med | best variant by time | notes |
|---|---|---|---|
| parking | 50/50, 11.3 ms, 22.8 ms, 246 | max_w1.5 (7.9 ms, 26 exp) | max = rs_only expansions |
| narrow_passage | 50/50, 27.4 ms, 161.5 ms, 1445 | max_w1.5 (14.6 ms, 388 exp) | grid_only expanded fewer than max (1080) |
| u_turn | 50/50, 87.8 ms, 102.5 ms, 7746 | max_w1.5 (72.0 ms, 5970 exp) | median 6 gear switches; 6 circles 48/50 |
| random_obstacles | 50/50, 15.7 ms, 134.4 ms, 275 | max_w1.5 (13.3 ms, 65 exp) | all 50 seeds feasible |

Totals: 998/1000 solved, 0 invalid paths. Default (max): 200/200 (exit criterion >= 95 %).
Open questions: max(h1,h2) not better than single heuristics on expansions (re-test with analytic
expansion disabled); excessive gear switches in u_turn (collision-model end overhang, M3).

## Phase 3 M3 — exact collision refinement + path smoother (50 seeds x 4 scenarios x 3 variants)

Raw data: docs/results/phase3_m3_hybrid_astar.csv. Unit tests: refined footprint check 7,429/7,429
collisions detected, false positives 8.8 % (circles) -> 2.1 % (refined).

| Scenario | default: solved / t_med / t_p95 / gears | revert | dk/ds raw -> smooth | v_steer raw -> smooth |
|---|---|---|---|---|
| parking | 50/50, 17.1 ms, 50.1 ms, 1 | 10 % | 2.77 -> 0.68 | 0.08 -> 0.31 m/s |
| narrow_passage | 50/50, 37.6 ms, 268.8 ms, 1 | 36 % | 2.19 -> 0.71 | 0.10 -> 0.30 m/s |
| u_turn | 50/50, 48.7 ms, 104.7 ms, 4 | 36 % | 1.07 -> 0.11 | 0.20 -> 1.95 m/s |
| random_obstacles | 50/50, 28.5 ms, 235.5 ms, 1 | 26 % | 2.18 -> 0.67 | 0.10 -> 0.31 m/s |

Totals: 600/600 solved; 0 invalid raw paths, 0 invalid smoothed paths (exit criterion).
Exact refinement vs circles only (u_turn): gears 6 -> 4, t_med 98.0 -> 48.7 ms, revert 53 % -> 36 %.
Bug found by tests and fixed: forward-only planning accepted Reeds-Shepp shots with reverse segments.
Limitations: 10-36 % of segments keep the raw path; ~0.3 m/s steering-feasible speed -> low-speed
manoeuvring planner; road-speed smoothness is handled by Phases 4 and 6.

## Phase 3 M4 — Hybrid A* in ROS 2 (global_planner_node, scenario files, Gazebo)

Scenario files (ROS parameter YAML) generate both the Gazebo world and the planner map.
Ground truth after spawning at the parking_7 start (2.824038, 19.504385): /ground_truth/odom reports
(2.824038, 19.504385) -> Gazebo OdometryPublisher reports world coordinates, as assumed.

| Scenario | Library (benchmark --export) | ROS (/plan_route action) | Match |
|---|---|---|---|
| parking_7 | 25.941125 m, 0 gears, 1 exp, 296 pts | 25.941125 m, 0 gears, 1 exp, 296 pts | exact |
| narrow_passage_3 | 34.703568 m, 1 gear, 550 exp, 379 pts | 34.703568 m, 1 gear, 550 exp, 379 pts | exact |
| u_turn_2 | 16.176075 m, 5 gears, 4543 exp, 180 pts | 16.176075 m, 5 gears, 4543 exp, 180 pts | exact |

RViz: obstacles, map, path with forward/reverse colouring and gear-change markers; 2D Goal Pose
re-plans from the localised pose.

Phase 3 complete.

## Phase 4 M1 — reference path, Frenet conversions, polynomials (av_core unit tests)

| Check | Result |
|---|---|
| Natural cubic spline: interpolation, C2 continuity, natural ends | pass (1e-7) |
| Reference path: s = true arc length (|dr/ds| = 1), dkappa/ds vs numerical | 1e-6, 1e-5 |
| Circle R = 30 m, ~1.5 m waypoints: curvature error (spline interpolation) | 2.0e-4 relative |
| Projection recovers s, 2,000 points at |d| <= 4 m | 1e-6 |
| Frenet <-> Cartesian round trip, 3,000 random states | all components 1e-6 |
| Formula curvature/speed/accel vs numerical differentiation (lane change on S-road) | 1e-4 / 1e-5 / 1e-3 |
| Quintic/quartic boundary conditions; exact jerk integral; quintic jerk-optimality | pass |

## Phase 4 M2 — Frenet local planner, single-cycle benchmark (50 seeds x 4 road scenarios)

Raw data: docs/results/phase4_m2_frenet.csv. Hard Cartesian checks per candidate: speed, accel,
curvature, lateral accel v^2 kappa <= 4.0 m/s^2, steering rate <= 0.6 rad/s; two-stage collision check
(0.3 m margin, road edges rasterised); fail-safe terminal braking (4 m/s^2) from the final state.
Independent check: exact body rectangle vs obstacles (SAT), body corners within road edges, limits.

| Scenario | Solved | Behaviour | Invalid | t_med / t_p95 | Notes |
|---|---|---|---|---|---|
| straight | 50/50 | 50/50 | 0 | 0.96 / 1.40 ms | keeps lane at target speed |
| curve_speed | 50/50 | 50/50 | 0 | 0.76 / 1.00 ms | worst a_y 4.00 m/s^2 (limit) |
| blocked_lane | 50/50 | 50/50 | 0 | 1.65 / 1.70 ms | lane change; min exact clearance 0.33 m |
| both_blocked | 50/50 | 50/50 | 0 | 2.96 / 3.31 ms | never passes; braking remains possible |

Fixed during development: inevitable-collision end states (fail-safe terminal braking added),
lane straddling, off-centre lane changes, Frenet-speed vs true-speed cost.
Documented trade-off: in some curves the planner uses a 0.5 m in-lane inside offset to carry
~0.25 m/s more speed under the a_y limit (cost weight k_lat_offset).

## Phase 4 M3 — closed-loop replanning (10 Hz, ideal tracking)

Correction to M2: the curve scenario joined a straight directly to an arc, so the reference curvature
jumped; following that lane at 12 m/s exceeds the steering-rate limit. The M2 "0.5 m inside offset"
was the planner cutting this jump, not a speed/offset trade-off. Curves now use 25 m clothoid
transitions; the planner stays centred. Blockage now = obstacle in the ego lane.

Planner fixes found by closed-loop testing: zero-speed target always sampled; low-speed (< 3 m/s)
and stopping lateral motion planned as d(s) (d(t) diverges as s_dot -> 0); adaptive stop durations
and natural stop targets; 1 mm stop floor (was 5 cm: creeping); hold-at-rest when a zero-speed profile
reaches standstill; present pose not collision-checked; 8 m minimum low-speed lateral length;
lane-switch hysteresis; replanning from the previous plan with reset thresholds (0.5 m, 0.1 rad).

Single cycle (re-run, 50 seeds): 200/200 solved with expected behaviour, 0 invalid, p95 <= 4.33 ms,
curve a_y max 4.00 m/s^2. Raw data: docs/results/phase4_m3_frenet_single.csv

Closed loop, 20 s runs, 50 seeds x 4 scenarios x 2 policies x 2 noise levels = 1,600 runs
(raw data: docs/results/phase4_m3_closed_loop.csv). Zero collisions in all 1,600.

| Noise (5 cm, 0.3 deg) | straight | curve | blocked | both blocked | total |
|---|---|---|---|---|---|
| none, either policy | 50/50 | 50/50 | 50/50 | 50/50 | 400/400 |
| plan-start | 50/50 | 50/50 | 50/50 | 50/50 | 200/200 |
| measurement-start | 26/50 | 8/50 | 21/50 | 22/50 | 77/200 |

Executed limits: a_y <= 4.00 m/s^2, steering rate <= 0.61 rad/s (tolerance 0.612). Blocked lane:
overtake and return (2 lane changes, 1 decision flip). Measurement-start noise passes into commanded
motion (straight: a_y 0.10 -> 1.12 m/s^2). Limitation: with ideal tracking, plan-start is noise-immune
by construction (0 resets); real tracking error is tested in M4 (controller in Gazebo).

## Phase 4 M4 — local planner in ROS 2 + Gazebo with Pure Pursuit (final code version)

Bug found in Gazebo and fixed: speed samples were only target-relative, so starting from rest with a
14.8 m/s target left no feasible accelerating candidate (car stayed stopped). Added reachable speed
targets v0 + f * a_max * T, f in {0.3, 0.5, 0.7}. All results below are from this final code.

Single cycle (50 seeds): 200/200 solved, expected behaviour 200/200, 0 invalid, p95 <= 4.46 ms,
curve a_y max 4.00 m/s^2. Raw: docs/results/phase4_m4_frenet_single.csv
Closed loop (1,600 runs): 0 collisions; noise-free 400/400; noisy plan-start 200/200 vs
measurement-start 77/200 (identical to M3). Raw: docs/results/phase4_m4_closed_loop.csv

Gazebo, localization -> Frenet planner (10 Hz) -> Pure Pursuit (50 Hz) -> vehicle, from rest.
Ground-truth monitor (exact SAT clearance; truth vs planned trajectory). Raw:
docs/results/phase4_m4_gazebo.csv, phase4_m4_gazebo_resets.csv

| Road | Outcome | CTE RMS / max | Min clearance | Collisions | Fallbacks | Resets |
|---|---|---|---|---|---|---|
| straight_2 | 511 m at 12 m/s | 0.099 / 0.234 m | - | 0 | 0 | 0 |
| curve_speed_3 | 401 m, slows for curve, 14.7 m/s after | 0.163 / 0.359 m | - | 0 | 0 | 0 |
| blocked_lane_3 | overtake and return | 0.105 / 0.234 m | 0.55 m | 0 | 0 | 0 |
| both_blocked_2 | stops and holds | 0.035 / 0.083 m | 3.59 m | 0 | 0 | 0 |

An earlier manual GUI run of blocked_lane_3 (pre-fix code) logged 2 replanning resets; resets are
rare but not zero. Pure Pursuit cross-track error is larger in curves (lookahead cuts inside); MPC
comparison in Phase 8. Phase 4 complete.

## Phase 5 M1 — Kalman tracking and obstacle prediction (av_prediction)

Unit tests (8): CV filter mean NEES 4.006 (ideal 4), CA 6.103 (ideal 6) on model-matched motion;
curve R = 50 m, 3 s ahead: straight-line CV error 13.95 m vs lane-following 0.05 m; CA braking
prediction never reverses; prediction covariance non-decreasing with horizon.

Evaluation on model-MISMATCHED traffic (50 seeds per scenario, 10 Hz, measurement sigma 0.15 m).
Raw: docs/results/phase5_m1_prediction.csv. RMSE [m] and mean NEES (2 = calibrated) at 3 s:

| Scenario | cv | ca | lane_cv | lane_cv_lat |
|---|---|---|---|---|
| cruise | 1.81 / 0.28 | 5.48 / 0.27 | 1.59 / 0.27 | 1.66 / 0.48 |
| braking | 8.63 / 6.43 | 8.29 / 0.63 | 8.58 / 6.40 | 8.59 / 6.63 |
| curve | 9.45 / 7.71 | 7.99 / 0.58 | 1.72 / 0.35 | 1.98 / 1.31 |
| lane_change | 1.97 / 0.34 | 6.07 / 0.34 | 1.57 / 10.38 | 1.55 / 1.85 |

Findings: no single model is accurate and calibrated everywhere. Lane-following with decaying
lateral velocity (tau 2 s) is selected as the planner default (accurate on curves, near-calibrated
in lane changes: coverage 89.3 % vs 75.4 %). Open issue for Phase 7: under hard braking every
model except CA is overconfident (95 % ellipse holds only ~76 % of truths).

## Phase 5 M2 — Frenet planner with moving traffic (closed loop, 10 Hz, ideal tracking)

Planner: spatiotemporal circle checks vs predicted obstacles (0.5 m margin); following candidates
(quintic to a 1.5 s time-gap slot); hard safe-distance floor 2 m + 1.0 s * v with responsibility
rule (moving towards a vehicle: never; vehicle moving towards us: gap must not shrink); degraded
fallback (least-violating collision-free candidate). Perception: noisy positions -> CV Kalman ->
lane-following prediction with lateral velocity, significance-gated at 2 sigma (phantom drift
> 0.5 m: 16/50 ungated -> 0/50 gated). Issues found and fixed: tailgating (collision-free != safe),
squeezing into platoon gaps (exemption loophole), phantom lane changes (ungated lateral velocity).

200 runs (50 seeds x 4 scenarios, 25 s). Raw: docs/results/phase5_m2_traffic.csv. 0 collisions.

| Scenario | Outcome | Worst gap / TTC | Failures | RSS viol. (median) |
|---|---|---|---|---|
| slow_lead_free | overtook 50/50 | 15.03 m / 2.74 s | 0 | 38 % (approach) |
| slow_lead_blocked | followed 50/50 at 1.53 s, 0 lane changes | 11.07 m / 5.06 s | 0 | 0 % |
| cut_in | kept lane, settled at 1.38 s | 0.96 m / 1.07 s | 16 | 80 % (recovery) |
| hard_brake | stopped behind lead 50/50, 0 lane changes | 1.85 m / 0.89 s | 37 | 12 % |

Findings: hard-brake failures (emergency braking, sufficient in all runs) stem from the prediction
model (lane-following assumes constant speed; M1 calibration issue) -> motivation for Phase 7.
RSS is met in steady following, violated in transients (stricter worst case than the 1.5 s target).
Cut-in "passed 5/50": the cutting car ended behind the ego, not an overtake.

## Phase 5 M3 — moving traffic in ROS 2 + Gazebo (final; Phase 5 complete)

traffic_node (av_perception_sim): scripted traffic truth; all cars moved in Gazebo with one batched
gz-transport set_pose_vector request at 20 Hz (verified on this setup); simulated perception at 10 Hz
(noise 0.15 m -> CV Kalman -> gated lane-following prediction, 8 s) published as PredictedObjects;
RViz shows predicted paths with 2-sigma ellipses at 1/3/5 s. Set-up phase (deliberate, unphysical):
traffic holds its scenario offset relative to the accelerating ego until the ego reaches 95 % of the
scenario speed; then the script runs. Library benchmark re-run: identical to M2 (200/200, 0 collisions).
Raw: docs/results/phase5_m3_traffic.csv, phase5_m3_gazebo.csv, phase5_m3_gazebo_resets.csv

| Gazebo run | Outcome | Min gap / TTC | CTE RMS | Collisions / fallbacks / resets |
|---|---|---|---|---|
| slow_lead_free_1 | overtook, 611 m, 13 m/s at end | 14.83 m / 4.81 s | 0.132 m | 0 / 0 / 0 |
| slow_lead_blocked_1 | followed, 8.74 m/s at end | 10.12 m / 7.85 s | 0.111 m | 0 / 0 / 0 |
| cut_in_2 | absorbed cut-in | 3.64 m / 22.4 s | 0.127 m | 0 / 0 / 0 |
| hard_brake_1 | stopped behind braking lead | 2.51 m / 1.11 s | 0.216 m | 0 / 0 / 0 |

Hard braking is again the tightest case (prediction assumes constant lead speed): input for Phase 7.

## Phase 6 M1 — trajectory refinement prototype (CasADi 3.8.2 + IPOPT, Python)

NLP over the chosen Frenet candidate: kinematic bicycle (RK4, 60 x 0.1 s), cost on tracking, jerk,
steering rate/acceleration and lateral acceleration; hard limits on steering, rate, acceleration,
speed, a_y <= 4.0 m/s^2, and a trust region (0.5 m lateral, 1.0 m longitudinal) around the verified
candidate. Every refinement is re-checked independently (limits, road edges, exact clearance to static
and predicted obstacles no worse than the candidate, terminal speed); rejected -> candidate is used.
1,760 dumped planning cycles (static + traffic scenarios, 5 seeds). Raw: docs/results/phase6_m1_refinement.csv

| Metric (mean over 373 active cycles) | Candidate | Refined |
|---|---|---|
| peak jerk [m/s^3] | 2.03 | 0.98 (-52 %) |
| RMS jerk [m/s^3] | 0.53 | 0.39 (-26 %) |
| hard_brake peak jerk [m/s^3] | 7.60 | 2.62 (-66 %) |
| steering-rate RMS [rad/s] | 0.008 | 0.007 |
| peak lateral accel [m/s^2] | 0.92 | 0.92 |

Solve time median 5.4 ms, p95 9.9 ms. Accepted 97.7 % (rejected: 26 road edge in curves, 14 terminal
speed). Finding: the gain is longitudinal (speed profiles, especially braking); lateral quintics are
already near jerk-optimal. Open: whether single-cycle smoothness survives closed-loop replanning (M3).

## Phase 6 M2 — C++ trajectory refiner (av_trajectory_optimization), verified against Python

CasADi 3.8.2 built from source into ~/opt/casadi with IPOPT + MUMPS (no root). METIS download servers
returned 503, so METIS 5.2 was built from github.com/KarypisLab (the Python wheel bundles METIS 5.1).
C++ TrajectoryRefiner implements the M1 NLP exactly. Unit tests: harsh braking (peak jerk 50 m/s^3)
smoothed within all limits and the trust region; malformed input rejected.
Cross-check on the same 1,760 planning cycles (5 seeds, every 5th cycle):
Raw: docs/results/phase6_m2_cpp_vs_python.csv

| Check | Result |
|---|---|
| status agreement | 1760/1760, all Solve_Succeeded |
| max state/input difference | 9.68e-07 (IPOPT tol 1e-6) |
| max objective difference | 4.91e-05 absolute (relative > 1e-3 only where objective <= 4.4e-08) |
| solve time median / p95 | C++ 4.6 / 8.3 ms, Python 5.0 / 9.6 ms |

The METIS version difference has no measurable effect. Solve time is dominated by IPOPT in both.

## Phase 6 M3 — refinement in closed loop (10 Hz replanning, ideal tracking)

Planner: validate() applies exactly the candidate checks (kinematic limits, static + moving collision,
safe distance with responsibility rule, terminal braking) to any trajectory; moving-obstacle checks
moved into one shared class (regression: Phase 5 traffic numbers reproduced exactly). Refinement is
executed only if it passes validate(); otherwise the sampled candidate is executed.

Finding 1 (formulation v1, acceleration as free input): refining every cycle made the EXECUTED ride
rougher in 5 of 8 scenarios (trial: e.g. slow_lead_blocked RMS jerk 0.385 -> 0.697), although each
single plan was smoother (M1). Cause: each new plan could start with an acceleration step.
Fix, formulation v2: acceleration is a state, jerk the input, initial acceleration fixed to the
current one (continuity across replanning, like the sampled quintics). M2's C++/Python equivalence
was verified for v1; v1 remains selectable (refine_compare uses it).

Results v2, 5 seeds x 8 scenarios x 3 modes (120 drives). Raw: docs/results/phase6_m3_closed_loop.csv
0 collisions in every mode.

| Scenario | RMS jerk sampled / every cycle / triggered (>3 m/s^3) | Peak jerk sampled -> triggered |
|---|---|---|
| straight, curve, blocked_lane, slow_lead_free, slow_lead_blocked | equal or slightly worse / identical | identical |
| both_blocked | 0.531 / 0.438 / 0.531 | 2.84 -> 2.46 |
| cut_in | 1.128 / 1.140 / 1.137 | 7.73 -> 7.73 |
| hard_brake | 3.124 / 1.929 / 1.962 | 44.13 -> 15.00 |

Finding 2: in normal driving refinement brings no comfort benefit (sampled quintics with consistent
replanning are already near-optimal). Finding 3: in harsh events it does (hard braking peak jerk
-66 %, RMS -37 %). Event-triggered refinement keeps normal driving unchanged and the hard-braking
benefit with ~10 refinements per run instead of ~220. Solve time p95 5-11 ms normally, 33 ms in
triggered hard braking: the node needs an explicit solver time limit (fallback = sampled candidate).
Hard-brake planner failures: 4 / 5 / 4 (prediction blind spot from Phase 5, not refinement).
Refinements rejected by validate(): 158 collision, 28 safe distance; 218 degraded cycles not refined.

## Phase 6 M4 — triggered refinement in ROS 2 + Gazebo (Phase 6 complete)

Node class is header-only (av_local_planning stays CasADi-free); refined_local_planner_node
(av_trajectory_optimization) adds refine -> validate() -> publish with refine_mode off/triggered/always,
trigger 3 m/s^3, solver limit 25 ms (solver built in 0.1 s on cclab). Launch: refine:=...
Four traffic drives, refine off vs triggered. Raw: docs/results/phase6_m4_gazebo_{off,triggered}.csv
0 collisions, 0 fallbacks, 0 resets in all 8 drives.

| Run | off: cmd jerk max / truth jerk max | triggered: cmd / truth | refined plans |
|---|---|---|---|
| slow_lead_free_1 | 1.73 / 5.62 | identical | 0 % |
| slow_lead_blocked_1 | 2.47 / 8.50 | identical | 0 % |
| cut_in_2 | 7.18 / 13.96 | identical | 0 % |
| hard_brake_1 | 7.39 / 18.82 | 7.13 / 18.70 | 5.1 % |

hard_brake_1: both runs faced the same encounter (script started with ego at 67.1 m, 11.4 m/s in both).
RMS values are NOT comparable: the off run ended ~18 s later (standstill speed jitter above the
monitor's 0.05 m/s stop threshold), averaging extra near-zero jerk. Peak values are equal within noise.

Phase 6 conclusions:
1. Single-plan smoothness (M1: -52 % peak jerk) did not transfer to the executed ride with formulation
   v1 (acceleration step at each replan); v2 (acceleration state, jerk input) fixed this.
2. In closed loop, refinement only helps harsh planned profiles (library hard braking: peak jerk
   44 -> 15 m/s^3); event-triggered refinement keeps normal driving unchanged.
3. In Gazebo, harsh planned profiles were rare (hard-brake commanded peak 7.4 vs 44 in the library)
   and executed (truth) jerk is 2-3x the commanded jerk in every run: comfort is dominated by the
   vehicle interface and physics, not by the plan. No measurable comfort effect in Gazebo.
Monitor limitation: RMS jerk over a whole run depends on run length; compute over motion only next time.

## Phase 7 M1 — chance-constraint margins (av_risk): math verified; raw/pooled uncertainty fails

Margin: n.mu - d_geom >= kappa(eps) sqrt(n^T Sigma n), kappa = Phi^-1(1 - eps). Unit tests (5):
Phi^-1 to 1e-12; Monte Carlo violation rate = eps (0.1/0.05/0.01, 200k samples, 4-sigma); disc
collision rate <= eps (conservative linearisation); union bound over 30 correlated steps holds but is
4x conservative (1.3 % vs 5 %); calibration recovers known directional scales.

Mismatched traffic (Phase 5 generators, planner's prediction pipeline), calibration fitted on seeds
1-25 (pooled, along/across motion, q = 0.98), evaluated on held-out seeds 26-50, worst side, eps = 1 %:
Raw: docs/results/phase7_m1_risk_eval.csv

| Scenario | raw | pooled calibration | along-track margin at 3 s raw -> calibrated |
|---|---|---|---|
| cruise | 0 % | 0 % | 7.92 -> 18.66 m |
| braking (along) | 25.86 % | 7.88 % | |
| curve (across) | 2.48 % | 0.72 % | |
| lane change (across) | 15.82 % | 7.29 % | |
| all | 6.46 / 4.58 % | 1.97 / 2.00 % | |

Findings: (1) a Gaussian chance constraint on the raw predictions does not keep its promise (a "1 %"
margin is exceeded 26 % of the time behind a braking car); (2) one pooled calibration cannot fix it:
braking/lane change still violate at ~8x eps while cruise margins become 2.4x larger although cruise
was already over-covered. Prediction uncertainty is manoeuvre-dependent -> next: manoeuvre-conditioned
calibration (M1b).

## Phase 7 M2 — hybrid risk-aware planner (RSS for onset + calibrated chance constraints)

Design B: braking onset -> RSS distance (verified: worst case from exactly d_RSS ends without contact);
cut-ins -> responsibility rule; Gaussian chance constraints only for what Gaussians describe.
Planner: MarginPolicy {Nominal, WorstCase, RiskAware}; exact box geometry with per-axis chance
constraint (sep_u >= kappa sqrt(u^T Sigma u) for some separating axis u; exact for rectangles); nominal
with circles reproduces Phase 5 bit for bit (0 differing fields, 40 runs). Lesson: Phase 5 code relied
on unspecified C++ argument-evaluation order for its noise draws; the order is now explicit.
Calibration: onset-excluded fit + horizon-dependent lane-keeping lateral cap (largest per-context
quantile): sigma 0.097..0.454 m at 1..6 s. Without the cap the planner froze beside neighbours
(~250 emergency cycles / 3 runs; freezing robot problem, Trautman & Krause 2010).

Calibration, held-out seeds 26-50, eps = 1 %, worst side (hybrid vs pooled): cruise 0.31/0.29 %,
curve 0.27/1.54 %, braking (along) 7.08 %, lane change (across) 11.55 % (onset/in-manoeuvre: RSS and
responsibility rule by design); margins at 3 s 5.51 / 0.39 m vs 18.66 / 3.04 m.
Raw: docs/results/phase7_m2_risk_eval.csv

Closed loop, 10 seeds x 4 scenarios x 4 policies, 0 collisions in all 160 drives.
Raw: docs/results/phase7_m2_policies.csv

| Scenario | progress nominal / worst-case / hybrid [m] | hybrid vs nominal safety |
|---|---|---|
| slow_lead_free | 320.1 / 255.7 / 311.9 (overtakes 10 / 5 / 10) | RSS viol. 40.1 -> 2.0 % |
| slow_lead_blocked | 225.3 / 132.8 / 215.5 | min gap 11.25 -> 19.66 m, RSS 4.5 -> 0.2 % |
| cut_in | 248.9 / 238.5 / 265.4 | min TTC 1.07 -> 1.41 s, RSS 78.5 -> 38.9 % |
| hard_brake | 95.6 / 166.7 / 86.4 | min gap 1.85 -> 10.41 m, min TTC 0.88 -> 1.99 s |

Open issues for M3: (1) hybrid hard_brake: 1029 emergency-braking cycles (detected braking inflates
the along margin beyond any planned candidate); (2) library fallback brakes along the current heading,
not the lane (suspected cause of worst-case "passing" the braking lead with 183 emergency cycles).

## Phase 7 M3a — planner fixes before the experiment (each found by diagnosis, not tuning)

1. Planned emergency stop (planner option, off by default): when no regular candidate passes,
   jerk-limited maximum braking easing to the nearest lane centre, physically collision-checked.
   Jerk 30 m/s^3, full max_decel (AEB-like, full braking in ~0.2 s). With 10 m/s^3 / 95 % the cut-in
   min gap dropped to 0.30 m (nominal; 10 seeds); with ~instant braking 0.93 m; chosen 30 m/s^3: 0.72 m.
   The difference to the old instant fallback (0.96 m) is the physical cost of a realistic brake onset.
2. Fallback brakes along the lane, not the current heading.
3. Perception model switch: significant longitudinal evidence -> lane-following constant-acceleration
   prediction (CA along the road, stops instead of reversing; lane following across). Straight-line
   CA first gave 5.8 % lateral violations behind slowing cars (noisy heading); lane-following CA 0.43 %.
   Braking margin at 3 s: 8.59 -> 5.01 m. Limitation: braking calibration factors fall to ~0 at long
   horizons (data contain only brake-to-standstill; a brake-and-release case would be under-covered).
4. No-reversal bound: a vehicle ahead cannot come back towards a follower further than kappa*sigma(0)
   plus the distance its mean travels. Without it 55 of 56 hybrid emergency cycles (hard_brake) were at
   standstill behind a stopped lead (Gaussian allowed it to "roll back" 13.6 m).
Phase 5 regression with all fixes: bit for bit (0 differing fields, 40 runs). Tests: 124 pass.

Policy benchmark, 10 seeds, all policies with identical geometry, emergency stop and perception;
0 collisions in all 160 drives. Raw: docs/results/phase7_m3a_policies.csv, phase7_m3a_risk_eval.csv

| Scenario | progress nominal / worst-case / hybrid [m] | min gap, min TTC: nominal -> hybrid | hybrid fail / emer |
|---|---|---|---|
| slow_lead_free | 320.1 / 259.8 / 311.9 | 15.03 m, 3.07 s -> 17.41 m, 4.45 s | 0 / 0 |
| slow_lead_blocked | 225.3 / 144.4 / 215.5 | 11.25 m, 5.17 s -> 19.66 m, 5.39 s | 0 / 0 |
| cut_in | 248.9 / 238.5 / 265.1 | 0.72 m, 0.65 s -> 0.75 m, 0.70 s | 0 / 3 |
| hard_brake | 95.2 / 159.3 / 94.7 | 2.71 m, 1.33 s -> 3.10 m, 1.98 s | 0 / 1 |

Worst-case in hard_brake "passes" the stopped lead in 9/10 runs: traced, legitimate. It stops ~10 m
back, and once the finite adjacent platoon has passed it drives around the stopped car; nominal and
hybrid stop ~3 m back, too close to steer around. Progress in hard_brake partly measures the standstill
gap, not only conservatism.

## Phase 7 M3b — experiment: nominal vs worst-case vs hybrid risk-aware (2,160 drives, 0 errors)

3 policies x 4 traffic scenarios x perception noise {0.15, 0.30, 0.50 m} x friction {1.0, 0.5} x 30
seeds, paired by seed; identical perception, geometry and planned emergency stop. Calibration fitted at
0.15 m only (miscalibrated at 0.30 / 0.50 m by design). Full table: docs/results/phase7_m3b_summary.md
Raw: docs/results/phase7_m3b_experiment.csv. Statistics: Wilcoxon signed-rank (paired, Holm-corrected).

Safety. Runs with a collision: nominal 3/720 (all cut-ins at noise >= 0.3 m), worst-case 0/720,
hybrid 0/720 (95 % upper bound 0.42 %). 3 vs 0 alone is not significant (exact test p ~ 0.25); the
robust evidence is the tail: hybrid has a higher 5th-percentile min TTC and min gap than nominal in all
24 conditions (hard brake TTC p5 1.58-2.33 vs 1.09-1.44 s; cut-in at 0.5 m noise 0.61-0.63 vs
0.37-0.40 s) and lower RSS-violation shares in all 24 (slow lead free 0.6-0.8 vs 32.8-33.6 %).

Progress. Hybrid vs worst-case: cut_in +8.5..+12.6 %, slow_lead_blocked +34..+61 %, slow_lead_free
+14..+37 % (all p_Holm <= 0.0005); hard_brake -33..-42 % (worst-case's ~10 m standstill gap lets it drive
around the stopped lead, see M3a). Worst-case needed 22-1933 planned emergency stops per condition,
hybrid 0-54. Hybrid vs nominal: -0.6..-6.9 % (significant) in slow lead / hard brake; cut_in +3..+7 %
mean (mostly not significant).

Robustness. With calibration fitted at 0.15 m, hybrid keeps 0 collisions and better tails than nominal
at 0.30 and 0.50 m noise; its emergency stops in hard_brake rise to 44-54 per condition at 0.5 m.

Hypothesis verdict. Supported: hybrid is far less conservative than worst-case and safer than nominal
(tails, RSS), especially under high uncertainty. Not supported in full: "as safe as worst-case" holds for
collisions (0 vs 0) but not for tails - in cut-ins worst-case keeps TTC p5 1.8-3.7 s vs hybrid 0.6-1.5 s.
Hybrid sits between the two: close to nominal in progress, close to worst-case in collision safety.

## Phase 7 M4 — hybrid risk-aware planner in ROS 2 + Gazebo (Phase 7 complete)

ROS integration: PredictedObject carries manoeuvre evidence; traffic_node runs a CA filter per vehicle,
detects manoeuvres, switches braking vehicles to lane-following CA prediction; local_planner_node takes
planner.margin_policy / dynamic_geometry / emergency_stop and the calibration (risk.calibration.*,
exported by av_risk fit_calibration; shipped file reproduced exactly on cclab).

Finding (real-time systems): the first Gazebo run collided (nominal AND risk-aware: up to 272 collision
samples) although the library experiment had 0 collisions in 2,160 drives. Cause: predictions reached
the planner ~1.0-1.2 s old. The lane-following CA predictor re-projected each of its 81 states onto the
700 m road (54.7 ms per vehicle); during the set-up phase all 25 platoon cars showed acceleration
evidence, so one perception tick took ~1.4 s. The stepped library simulation hid the cost entirely.
Fix: closed-form lateral offset shared by both lane-following predictors + seeded local projection:
1.27 ms per vehicle, worst tick 32 ms (budget 100 ms). Outputs identical to 1.1e-13; traffic and policy
benchmarks old vs new bit for bit (0 differing fields, 88 runs); all recorded results stand.
Guards added: perception warns when a tick exceeds 100 ms; validation script reports overruns.

Gazebo after the fix (one run each; demonstration, not statistics): 0 collisions, 0 fallbacks, 0
emergency stops, 0 resets, 0 stale predictions in all 8 drives.
Raw: docs/results/phase7_m4_gazebo_{nominal,risk_aware}.csv

| Run | nominal min gap / TTC | risk-aware min gap / TTC | Note |
|---|---|---|---|
| slow_lead_free_1 | 15.94 m / 5.03 s | 42.32 m / 110.9 s | both overtake |
| slow_lead_blocked_1 | 10.13 m / 8.26 s | 23.36 m / 14.94 s | truth jerk RMS 1.87 -> 1.13 |
| cut_in_2 | 3.64 m / 22.4 s | 3.67 m / 31.6 s | truth jerk RMS 1.48 -> 2.52 (cost) |
| hard_brake_1 | 2.90 m / 1.61 s | 12.59 m / 2.49 s | risk-aware stopped further back, then drove around the stopped lead (min clearance 0.94 m during it) |

## Phase 8 M1 — tracking controllers: Pure Pursuit, Stanley, CasADi MPC (cclab, 2026-12-02)

One interface (av_control/tracking.hpp): same time-parameterised rear-axle reference, same command
(steering angle + speed). Stanley on the front-axle path built from the rear-axle trajectory (exact
on a circle). MPC: kinematic bicycle, X = [x, y, yaw, v, delta, a], U = [delta_dot, jerk], N = 25 x 0.1 s,
time-indexed contouring + lag error, soft lateral-acceleration limit (configured 4 m/s^2), warm start,
40 ms IPOPT budget with counted Pure Pursuit fallback. Tracking simulator with steering-rate limit,
steering lag, speed-loop lag and delay (for M2/M3). Design: docs/phase8_tracking_design.md.

Finding: an MPC that assumes it gets its planned acceleration, driving a vehicle with a 0.3 s speed loop,
fell behind schedule and over-corrected (lag error oscillating up to 1.0 m on a 5 -> 11 -> 5 m/s profile;
Pure Pursuit 0.75 m late and staying late, as it never corrects the schedule). Fix: actuator model
a = (u - v)/tau_v, command u = v_plan + tau_v a_plan, a_0 estimated from the last command. Max lag
0.25 m. tau_v must be identified on the vehicle (M4); M3 measures the cost of a wrong value.

Tests: test_tracking 15/15 (workspace 141 tests, 0 failures).
| Test | Pure Pursuit | Stanley | MPC |
|---|---|---|---|
| 1 m offset step, |e| after 8 s | 0.0007 m | 0.0010 m | 0.0000 m |
| overshoot | 0.043 m | 0.000 m | 0.074 m |
| max commanded steer rate (limit 0.6) | 0.082 | 0.331 | 0.600 (limit enforced in the plan) |
| steady circle R 30 m, 8 m/s, max |e| | 0.0032 m | 0.0045 m | 0.0028 m |
MPC speed profile: max lag 0.250 m, max speed error 0.684 m/s (at reference acceleration steps),
0 fallbacks; solve time median 3.00 ms, p95 3.65 ms, max 4.46 ms.
These are correctness tests, not the comparison (M2/M3).

## Phase 8 M2 — tracking benchmark on the planner's own plans (cclab, 2026-12-03)

Method: for 8 scenarios (Phase 4 road: straight, curve_speed, blocked_lane, both_blocked; Phase 7
traffic, hybrid risk-aware planner: slow_lead_free, slow_lead_blocked, cut_in, hard_brake) x 30 seeds,
the planner runs with ideal tracking and every plan is recorded. Each controller then tracks that plan
sequence on a plant reproducing av_vehicle_interface (rate-limited steering, slewed speed setpoint),
seeing only the latest plan, as the ROS node does. Exact as long as no planner reset would be
triggered (counted). Plant ideal here (no lag, no delay); M3 sweeps mismatch. Paired Wilcoxon,
Holm over 168 tests. Design and method: docs/phase8_tracking_design.md.

Development findings (design notes, items 1-9): the stitched-trajectory reference let the MPC see
future planner decisions (replaced by plan replay); MPC smoothed planned emergency stops and stopped
0.62 m past the planned stop (fixed: plan acceleration/steering as feed-forward references);
Stanley 0.13 m limit cycle from a first-order tangent at each new plan's start (fixed: plan's own
heading); Pure Pursuit held full steering lock at standstill (fixed: path extended past its end;
also affects the ROS node); CasADi not thread-safe (gdb on cclab: Sparsity::nnz in DM construction;
all CasADi objects now under one lock; 16 vs 1 thread: 0 of 360 fields differ). M1 test numbers
changed accordingly (MPC speed-profile lag 0.250 -> 0.106 m).

Replay validity: 5 of 240 references non-exact, all both_blocked with Pure Pursuit, which cut the
final lane change by up to 0.54 m and stopped 4.7-7 deg off the plan heading (beyond the planner's
0.5 m / 0.1 rad reset thresholds); Stanley and MPC never did. Excluding them (--exact-only) changes
no conclusion. Raw: docs/results/phase8_m2_tracking.csv, summaries phase8_m2_summary{,_exact}.csv.

Medians (PP / Stanley / MPC), all differences p_holm <= 0.0007 unless noted:
| Scenario | cross-track RMS [m] | cross-track max [m] | lag RMS [m] | max ahead of plan [m] |
|---|---|---|---|---|
| curve_speed | 0.130 / 0.0043 / 0.0023 | 0.335 / 0.013 / 0.007 | 0.094 / 0.022 / 0.008 | 0.130 / 0 / 0.013 |
| blocked_lane | 0.051 / 0.0021 / 0.0009 | 0.134 / 0.007 / 0.003 | 0.056 / 0.035 / 0.006 | 0.063 / 0.039 / 0.015 |
| slow_lead_free | 0.050 / 0.0022 / 0.0011 | 0.170 / 0.010 / 0.005 | 0.031 / 0.017 / 0.007 | 0.037 / 0.015 / 0.017 (MPC-ST n.s.) |
| slow_lead_blocked | 0 / 0 / 0 | 0 / 0 / 0 | 0.072 / 0.072 / 0.011 | 0 / 0 / 0.0014 |
| cut_in | 0.0003 / 0 / 0 | 0.0015 / 0.0001 / 0.0001 | 0.025 / 0.025 / 0.012 | 0 / 0 / 0.018 |
| hard_brake | 0 / 0 / 0 | 0 / 0 / 0 | 0.118 / 0.118 / 0.020 | 0 / 0 / 0.008 |
| both_blocked | 0 / 0 / 0 (n.s.) | 0 / 0 / 0 (n.s.) | 0.125 / 0.134 / 0.021 | 0 / 0 / 0 |
| straight | 0.0020 / 0.0001 / 0.0000 | 0.007 / 0.0004 / 0.0002 | 0.030 / 0.030 / 0.005 | 0.022 / 0.022 / 0.009 |
Jerk RMS within 5 % across controllers in every scenario (MPC higher in cut_in 1.29 vs 1.24 and
slow_lead_blocked 0.385 vs 0.368; lower in hard_brake 1.04 vs 1.06 and both_blocked 0.37 vs 0.42).

Conclusions (ideal actuator): lateral MPC < Stanley << Pure Pursuit wherever the vehicle turns;
Stanley gets almost all of the gain, MPC vs Stanley is millimetres. Timing: MPC lag 4-8x lower in
every scenario; the price is being ahead of the plan by ~1-2 cm (median) in braking scenarios where
the geometric controllers always fall behind. Comfort is set by the plan, not the tracker, with an
ideal actuator. Hypotheses 1 and 2 supported; 3 (mismatch) is M3.
Real time (single thread, cclab): MPC solve median 2.61 ms, p95 5.76 ms, max 7.11 ms (budget 40 ms);
0 fallbacks in 720 benchmark runs. Figures: docs/results/phase8_m2_{curve_speed,hard_brake}_1.png.

## Phase 8 M3 — robustness to model mismatch; baseline gain sensitivity (cclab, 2026-12-03)

Same 240 plan sequences as M2; 27 plant conditions as parallel processes (973 s): speed-loop lag
0.15/0.3/0.5 s told or not told to the controllers, steering lag 0.1/0.2 s and delay 0.05/0.1/0.15 s
(modelled by nobody), "combined" (lag 0.3 told + steering lag 0.1 + delay 0.1), and baseline gains
(PP lookahead time 0.5/1.2, min 2/5 m; Stanley k 0.5/2/4) in the nominal and combined plants.
MPC frozen as in M2. Paired Wilcoxon, Holm over 200 tests. Raw and summaries: docs/results/phase8_m3/.
Under mismatch a would-be planner reset is an outcome (controller left the planner's 0.5 m / 0.1 rad
envelope): references with resets per controller below. After a reset the replay is not exact, so
magnitudes in rows with many resets describe a vehicle the live planner would have reset; every
table also with --exact-only (summary_exact.csv), which agrees in direction wherever testable.

References with would-be resets (of 240), PP / ST / MPC:
nominal 5/0/0; lag0.5 told 12/6/2; lag 0.15/0.3/0.5 untold 106/99/223, 179/174/232, 207/206/236;
steer 0.1/0.2: 3/0/0, 2/0/0; delay 0.05/0.1/0.15: 6/1/174, 60/59/217, 102/104/223; combined 64/62/163.

Medians PP / ST / MPC:
| condition | cross-track max, turning [m] | steer rate RMS, turning | lag RMS [m] | jerk RMS |
|---|---|---|---|---|
| nominal | 0.176 / 0.010 / 0.0045 | 0.017 / 0.015 / 0.014 | 0.062 / 0.034 / 0.010 | 0.35 / 0.35 / 0.33 |
| lag 0.5 told | 0.177 / 0.009 / 0.0045 | 0.017 / 0.015 / 0.014 | 0.103 / 0.072 / 0.009 | 0.56 / 0.56 / 0.34 |
| lag 0.3 untold | 0.177 / 0.013 / 0.087 | 0.017 / 0.015 / 0.014 | 0.59 / 0.59 / 3.36 | 0.28 / 0.28 / 0.16 |
| steer lag 0.1 | 0.132 / 0.041 / 0.016 | 0.014 / 0.016 / 0.015 | 0.056 / 0.038 / 0.010 | 0.35 / 0.35 / 0.33 |
| steer lag 0.2 | 0.102 / 0.079 / 0.081 (MPC-ST n.s.) | 0.013 / 0.017 / 0.044 | 0.033 / 0.042 / 0.011 | 0.35 / 0.35 / 0.33 |
| delay 0.05 | 0.154 / 0.027 / 0.014 | 0.017 / 0.016 / 0.014 | 0.090 / 0.074 / 0.345 | 0.35 / 0.35 / 0.28 |
| delay 0.15 | 0.107 / 0.072 / 0.304 | 0.017 / 0.020 / 0.154 | 0.28 / 0.28 / 1.34 | 0.35 / 0.35 / 0.35 |
| combined | 0.086 / 0.095 / 0.532 | 0.015 / 0.020 / 0.194 | 0.190 / 0.193 / 0.071 | 0.46 / 0.46 / 0.36 |
Max ahead of plan, worst case [m] PP / ST / MPC: nominal 0.14 / 0.06 / 0.06; lag 0.5 told 1.92 / 1.92 /
1.33; delay 0.05 0.50 / 0.50 / 6.78; lag 0.3 untold 3.48 / 3.48 / 31.7 (after resets; see above).
MPC fallbacks: 0 except lag 0.3/0.5 untold (24, 93).

Baseline gains vs MPC (cross-track max, turning): PP lookahead time 0.5 s 0.085 (nominal, default
0.176) and 0.023 in combined (best lateral there; MPC 0.532). Stanley k 2 / 4: 0.0077 / 0.0054 nominal
(MPC 0.0045; k 4 n.s.); k 4 unstable in combined (17 m, 192 references with resets). No gain closes
the longitudinal gap (shared speed law). Default baseline gains were not optimal.

Conclusions: with the actuator model right (speed lag told), the MPC is robust and best (lag RMS ~0.01
m at every lag, jerk 0.34 vs 0.56). Hypothesis 3 supported more strongly than expected: unmodelled
speed lag or delay hurts the MPC MORE than the geometric controllers (delay 0.05 s: resets 73 % vs 3 %
/ 0.4 %; lateral still best up to 0.1 s; 0.15 s and combined: lateral oscillation, steering rate
8-10x). Mechanism (traced in the sandbox, hard_brake, delay 0.05: MPC overran the planned stop by
2.6 m vs 0.4 m): the MPC's speed command is relative to the MEASURED speed (u = v + tau a, from M1),
so any unmodelled lag or delay divides the achieved acceleration (untold lag: ~Ts/tau); PP/Stanley
command the plan's speed directly, so lag only delays them. Steering: the MPC assumes the commanded
steering angle is already applied.

## Phase 8 M3b — MPC v2: absolute speed setpoint + delay compensation (cclab, 2026-12-03)

Design step motivated by M3 (docs/phase8_tracking_design.md, "M3b"): (1) the MPC builds its speed
command from its previous command, u_k = u_{k-1} + Ts (a0 + a1)/2 + tau (a1 - a0), not from the
measured speed (v1 divided the achieved acceleration under any unmodelled lag/delay); (2) delay
compensation as a wrapper for ANY controller (state predicted over the delay by replaying the commands
in flight; prediction vs plant 2e-13 m). Weights, horizon, constraints unchanged. 17 conditions, same
240 references, 1376 s. v1 stays the M3 record (--mpc-v1). Consistency: Pure Pursuit and Stanley
reproduce the matching M3 conditions bit for bit (0 of 43,680 fields differ); only the MPC changed.
Raw and summaries: docs/results/phase8_m3b/.

References with would-be planner resets (of 240), PP / ST / MPC v2 / MPC v1:
speed lag untold 0.15/0.3/0.5: 106/99/1/223, 179/174/46/232, 207/206/78/236; delay untold
0.05/0.1/0.15: 6/1/0/174, 60/59/0/217, 102/104/3/223; delay told (all compensated) 0.05/0.1/0.15:
6/0/0, 6/0/0, 6/0/1; combined delay untold 64/62/139/163; combined delay told 8/4/2; steering lag
0.1/0.2: 3/0/0/0, 2/0/0/0. MPC v2 fallbacks 0 in all conditions.

Medians PP / ST / MPC v2 (MPC v1):
| condition | cross-track max, turning [m] | lag RMS [m] | max ahead, worst [m] | jerk RMS |
|---|---|---|---|---|
| lag 0.3 told | 0.176 / 0.010 / 0.0045 (0.0045) | 0.073 / 0.046 / 0.0034 (0.013) | 0.86 / 0.85 / 0.61 (0.64) | 0.46 / 0.46 / 0.34 (0.34) |
| lag 0.3 untold | 0.177 / 0.013 / 0.0051 (0.087) | 0.59 / 0.59 / 0.054 (3.36) | 3.48 / 3.48 / 1.26 (31.7) | 0.28 / 0.28 / 0.35 (0.16) |
| delay 0.1 untold | 0.131 / 0.048 / 0.018 (0.036) | 0.18 / 0.18 / 0.020 (0.77) | 1.10 / 1.10 / 0.44 (17.3) | 0.35 / 0.35 / 0.36 (0.37) |
| delay 0.15 untold | 0.107 / 0.072 / 0.287 (0.304) | 0.28 / 0.28 / 0.032 (1.34) | 1.70 / 1.70 / 0.69 (25.2) | 0.35 / 0.35 / 0.39 (0.35) |
| delay 0.15 told | 0.174 / 0.015 / 0.0072 | 0.062 / 0.036 / 0.011 | 0.20 / 0.20 / 0.66 | 0.94 / 0.94 / 0.41 |
| combined untold | 0.086 / 0.095 / 0.533 (0.532) | 0.19 / 0.19 / 0.039 (0.071) | 1.44 / 1.44 / 1.18 (1.49) | 0.46 / 0.46 / 0.39 (0.36) |
| combined told | 0.123 / 0.058 / 0.030 | 0.060 / 0.054 / 0.0028 | 1.31 / 1.31 / 1.11 | 0.62 / 0.62 / 0.40 |
| steer lag 0.2 | 0.102 / 0.079 / 0.081 (0.081, MPC-ST n.s.) | 0.033 / 0.042 / 0.011 | 0.07 / 0.06 / 0.06 | 0.35 / 0.35 / 0.33 |
--exact-only agrees in direction wherever testable (combined untold: no turning reference without a reset).

Conclusions: the absolute setpoint removes the MPC's longitudinal fragility: fewest resets of all
controllers under every untold speed lag and delay (v1: most); lag RMS 3-30x lower than v1. With the
delay told (every controller compensated), MPC v2 is best on cross-track, lag and jerk, also in the
combined Gazebo-like plant. Not fixed: unmodelled LATERAL dynamics. Steering lag 0.2 s: MPC = Stanley
with 3x steering rate; untold delay 0.15 s and combined untold: lateral oscillation (steering rate
0.19 rad/s, 139 references with resets). So the delay must be known (measured on the vehicle, M4).
Costs: with delay told, MPC v2 worst-case ahead-of-plan 0.22-0.66 m vs Stanley 0.06-0.20 (medians ~1
cm); where lag is untold, v2's jerk is higher than v1/PP/ST because it actually follows the plan's speed
changes (the others stay 0.6-8 m off schedule). Delay compensation also raised PP/ST jerk at 0.15 s
(0.94 vs 0.35): their speed preview reads further into the plan.

## Phase 8 M4a — Gazebo actuator identification (cclab, 2026-12-03)

actuator_id_test.py (av_simulation): scripted commands at 20 Hz on /control/ackermann_cmd (speed steps
0-3-8-3 m/s; steering steps 0/+0.15/-0.15/0 rad at 5 m/s); ground-truth speed and yaw rate, steering
joint; grid fit of delay + first-order lag after the CommandShaper's known rate limit / slew (fitting
self-test recovers known values exactly). Two runs, same results:
- steering: joint delay 0, lag <= 0.01 s; yaw-rate based delay 0, lag <= 0.02 s; steady-state yaw gain
  1.00-1.03 (kinematic; no understeer at 1.3 m/s^2). Gazebo steering = the rate-limited kinematic model.
- speed: steady holds exact (std 0); acceleration follows the 2.5 m/s^2 setpoint exactly; NO lag or
  delay. But braking is capped: measured 4.83-5.10 m/s^2 against the commanded 6.0, with the rear
  wheels sliding (slip -9 to -23 %, wheel 5.5 vs vehicle 6.0 m/s). The fitted "speed lag" 0.075-0.08 s
  only absorbs this cap.
Cause: the simulated vehicle brakes on the rear wheels only (front wheels free-spinning), mu 1.0, 50/50
axle load: traction limit ~ mu g / 2 = 4.9 m/s^2, consistent with the measurement.
Consequence: the stack (vehicle_params max_decel 6.0) plans braking the Gazebo vehicle cannot execute,
including the Phase 7 planned emergency stop (full max_decel): from 15 m/s, 18.8 m planned vs ~23 m
executed. The Phase 7 Gazebo runs (M4) were made with this vehicle. Raw: docs/results/phase8_m4_actuator_id_run{1,2}.*

## Phase 8 M4a (fix) — vehicle drives and brakes on all four wheels (cclab, 2026-12-03)

Change: the front wheels are speed-controlled like the rear (JointController on wheel_f{l,r}_joint, bridge
topics /vehicle/wheel_f{l,r}_cmd), at their exact Ackermann rolling speeds (av_core::frontWheelSpeeds:
v sqrt((L k)^2 + (1 -/+ (W/2) k)^2) / r, unit-tested; = v / r straight) so they brake and drive without
scrubbing. Re-identification, two runs, identical:
- braking 6.00 m/s^2 from 8 and from 5 m/s (commanded 6.0; before 4.83-5.10), rear slip -0.5 to -1.1 %
  (before -9 to -23 %);
- speed: delay 0, lag 0, rms 0.009-0.010 m/s (noise level);
- steering unchanged: joint and yaw-rate delay 0, lag <= 0.01 s; yaw gain 0.996-1.013;
- Phase 2 gate 1 (circle, steer 0.3 rad, 3 m/s): R 9.270 vs 9.262 m (+0.09 %), PASS.
The Gazebo vehicle now matches the planning / control model: the M3 "nominal" plant. Open item: the
Phase 7 Gazebo runs (M4) used the rear-braked vehicle (max ~4.9 m/s^2) and should be repeated.
Raw: docs/results/phase8_m4_actuator_id_4wd_run{1,2}.*

## Phase 8 M4b-e — the three controllers in ROS 2 + Gazebo (Phase 8 complete; cclab, 2026-12-03)

tracking_controller_node (sim.launch.py controller:=pure_pursuit|stanley|mpc): the benchmark's controller
objects at 20 Hz on the latest plan and /localization/odom (noisy localization; the benchmark used the
true state); MPC v2; model delay and speed lag 0 as identified (M4a). run_phase8_validation.sh: 5
scenarios (curve_speed_3, blocked_lane_3; traffic with the Phase 7 hybrid planner: slow_lead_free_1,
cut_in_2, hard_brake_1) x 3 controllers; road_run_monitor extended: lag, max ahead of plan, cross-track
robust to stopped plans, all vs the active plan from ground truth. One run per scenario (demonstration;
localization noise seeded identically for all controllers).
Bring-up: node crashed at start (CasADi IPOPT plugin could not find libmetis: non-interactive shells do
not read ~/.bashrc); the script now sets the library path itself and stops if the files are missing.

Finding (M4b -> M4c -> M4d): with the M2 prediction (MPC timing 4-8x better) the MPC was WORST at timing in
Gazebo (lag RMS 0.12-0.18 m vs 0.04-0.11 m), errors growing with speed. Measured cause, in two parts:
(1) the pose is stale when used: one 50 Hz ground-truth sample behind (20 ms at the monitor; 10 ms median,
20 ms max at the controller). The MPC's time-indexed position feedback reads a stale pose as "behind" and
drives ahead (worst ahead 0.27-0.29 m). Fix: pose-age compensation for every controller (extrapolate from
the message stamp with speed and yaw rate). (2) the localization noise itself (time-aligned RMS 0.09-0.14 m
per axis, matching the model's 0.11 m): after (1), the MPC's lag equals 0.85-0.9 x the along-road noise in
every scenario. Pure Pursuit / Stanley set speed from the plan only, so localization never reaches their
timing. A first explanation (noise only) predicted MPC lag vs the estimate of 0.01-0.02 m; measured
0.09-0.10 m: refuted, which led to the staleness measurement.

Record run (M4e, pose-age compensation on): 15/15 reached the end of the road, 0 collisions, 0 planner
fallbacks, 0 resets, 0 warnings. MPC solve p95 <= 5.9 ms, max 7.3 ms, callback max 7.4 ms, 0 fallbacks.
| scenario | cross-track RMS PP/ST/MPC [m] | cross-track max | lag RMS | worst ahead | truth jerk RMS |
|---|---|---|---|---|---|
| curve_speed_3 | 0.165 / 0.131 / 0.134 | 0.36 / 0.36 / 0.36 | 0.117 / 0.041 / 0.077 | 0.26 / 0.10 / 0.13 | 0.81 / 0.88 / 0.95 |
| blocked_lane_3 | 0.107 / 0.111 / 0.078 | 0.24 / 0.27 / 0.19 | 0.088 / 0.036 / 0.119 | 0.09 / 0.04 / 0.12 | 0.64 / 0.66 / 0.73 |
| slow_lead_free_1 | 0.127 / 0.138 / 0.095 | 0.40 / 0.43 / 0.29 | 0.079 / 0.071 / 0.119 | 0.10 / 0.09 / 0.13 | 0.63 / 0.65 / 0.72 |
| cut_in_2 | 0.125 / 0.136 / 0.094 | 0.37 / 0.39 / 0.28 | 0.059 / 0.053 / 0.120 | 0.08 / 0.08 / 0.13 | 1.29 / 1.30 / 1.39 |
| hard_brake_1 | 0.121 / 0.124 / 0.090 | 0.39 / 0.41 / 0.29 | 0.041 / 0.039 / 0.113 | 0.10 / 0.09 / 0.09 | 1.02 / 1.03 / 1.09 |
Without compensation (M4b) the MPC's worst ahead was 0.27-0.29 m and its curve lag 0.179 m; PP/ST unchanged.
Safety equal across controllers (min gap hard_brake 15.6 / 14.5 / 14.5 m; cut_in TTC 6.4 / 6.4 / 9.1 s).

Conclusions: laterally the MPC is best in Gazebo too (cross-track RMS and max 25-30 % lower in 4 of 5
scenarios; equal on the curve), but every controller is limited by localization (~0.1 m), not by its
control law: the benchmark's millimetre differences are invisible here. Longitudinally the MPC's timing
advantage does not survive realistic localization: its position feedback reproduces the estimator's
along-road error (and its staleness, until compensated) and adds 6-15 % jerk, while the open-loop speed
law of PP/Stanley is immune. A controller cannot be more accurate than the state it closes the loop on.
Raw: docs/results/phase8_m4{,c,d,e}_gazebo*.csv

## Phase 7 M4 rerun — on the all-wheel-braking vehicle (cclab, 2026-12-03)

Same 8 drives (run_phase7_validation.sh) after the Phase 8 M4a fix (braking 6.0 instead of ~4.9 m/s^2)
and the Phase 8 M2 Pure Pursuit end-of-path fix. Previous results kept as
docs/results/phase7_m4_gazebo_*_rearbrake.csv. 8/8: 0 collisions, 0 fallbacks, 0 planned emergency
stops, 0 resets. Min gap / TTC nominal: 15.94/5.03, 10.13/8.26, 3.65/22.8, 2.91/1.62; risk-aware:
42.32/110.9, 23.36/14.94, 3.67/32.4, 12.62/2.49 (before: identical within 0.03 m and 0.8 s).
Predicted a larger nominal hard_brake gap; not observed: no drive demanded more than the old ~4.9 m/s^2
(no planned emergency stop was triggered; normal stops brake below the cap), so the cap never acted and
the Phase 7 Gazebo results stand. Consequence: the planned emergency stop at full max_decel has never been
executed in Gazebo; Phase 9 fault injection should exercise it.

## Phase 9 M1 — av_safety: independent validator and safe stop (2026-12-03, cclab)
- New package av_safety (no dependencies on the stack): own footprint, rectangle-overlap test, road projection.
- Five checks in order: freshness, consistency (1.0 m / 0.25 rad), dynamic limits, road, collision (3 s).
- Safe stop: braking builds up at 30 m/s^3 to 6 m/s^2 along the last validated path, straight beyond it.
- colcon test av_safety: 17/17 passed.

## Phase 9 M2 — offline validator replay (2026-12-03, cclab)
- Margin change before any logged run: collision margin 0.1 m (+0.1 m/s only for moving objects), from the planner's design clearances; av_safety tests 18/18.
- safety_replay: 240 plan sequences (8 scenarios x 30 seeds), every published plan validated at publication.
- False vetoes: 0 / 52800 plans; 0 / 240 sequences stopped.
- Headroom (min): collision margin 0.305 m blocked_lane (veto < 0.10), 0.61 m cut_in; road 0.309 m slow_lead_free.
- Jerk max 30.0 m/s^3 in cut_in / hard_brake (planned emergency stops); validator limit 35: margin is the 5 m/s^3 tolerance only.
- Detection: 11 corruptions, every 10th clean plan, 100% detected each; by the intended check 100% except drift_off_road 93.5% (limits 6.5%).
- Offline, consistency and freshness cannot false-veto (ideal tracking, fresh inputs): tested in Gazebo (M3).

## Phase 9 M3 — validator node in Gazebo, clean runs (2026-12-03, cclab)
- trajectory_validator_node (av_safety_monitor) between planner and MPC (sim.launch.py safety:=true); run_phase9_validation.sh, 5 scenarios.
- M3 (first run): 0 vetoes in 4 runs; cut_in_2 vetoed 4.0 s AFTER the end of the road: planner fallback_brake plan malformed (first step 0.16 m where its speed implied 0.90 m). Planner bug, fixed (fallback.hpp, 5 tests). Validation 1.5-2.1 ms median.
- M3b: INVALID (script started twice; two simulations in one ROS graph). Results deleted, not used.
- M3c: 0 vetoes and 0 planner failures during all 5 runs; tracking equal to M3. Validation 0.87-0.95 ms median, max 2.45 ms (road check now searches nearby road segments only; M2 replay output byte-for-byte identical). After the end of the road, cut_in_2 vetoed again (consistency, 1.06 m): the planner restarted from a stale pre-failure plan. Fixed: the next plan starts from the measured state.
- M3d (cut_in_2 rerun): 0 vetoes during and after the run; fallback and measured-state restart logged as expected.
- hard_brake_1: plans reach the validator 10 ms after their stamp (median), max 51-57 ms; all passed.

## Phase 9 M4 — Gazebo fault campaign (2026-12-03, cclab)
- fault_injector.py in the plan / localization / perception paths; run_phase9_faults.sh; MPC + validator; fault 15 s after the first plan.
- No veto before any fault; no collisions in any run.
- F1 frozen planner: freshness, 0.78 s; stop 20.7 m (planned 19.6) from 14.74 m/s, peak 6.04 m/s^2.
- F2 localization dropout, as built: freshness 0.18 s, but the car NEVER stopped (controller tracked a frozen pose; MPC setpoint within 3 m/s of the frozen 14.6 m/s): 11.6 m/s to the end of the road.
- F2 with controller watchdog odom_timeout 0.3 s: stop 19.7 m (19.2), peak 6.00. Watchdog now default in sim.launch.py.
- F3 localization jump 1.5 m: consistency, 0.03 s; stop 20.5 m (19.3), peak 6.18.
- F4 perception dropout: freshness, 0.48 s; stop 16.2 m (15.3), peak 6.06.
- F5 corrupted plan point: limits, 0.08 s; stop 14.0 m (13.2), peak 6.07.
- F6 plan to 18 m/s: limits, 0.08 s; stop 20.3 m (19.3), peak 6.08.
- Safe stops: first full 6 m/s^2 stops executed in Gazebo; actual distance 0.5-1.1 m (~5%) beyond planned (~70 ms at the old speed).
- F7 planner stops braking (hard_brake_1): first version invalid (car never reached speed). Versions 2 and 3 identical: consistency veto ~23 s in, when the planner itself began braking for the stopped lead; stop 12.96 m from 11.57 m/s, min gap 27.65 m. The collision check never fired in Gazebo; tested offline only (M2).

## Phase 10 — figures, documentation, clean-checkout reproduction (2026-12-04, cclab)
- M1: tools/make_figures.py builds docs/figures/*.png and docs/results/key_results.md from the committed CSVs only.
- M2: README overview-first (key results, Mermaid architecture, limitations); docs/REPRODUCING.md; vehicle mesh optional (launch default 'primitive' without it).
- M3 first check (commit a485952): build OK; 2 unit-test failures, one test counted twice: test_traffic PlannedEmergencyStopReplacesFallback asserted 0 planner failures with WORST-CASE margins (its comment said hybrid). The logged Phase 7 experiment itself has worst-case planner failures in 149/180 hard-brake runs; the test was wrong since it was added (fails at every commit since Phase 7 M3a in a sandbox build). Corrected: hybrid asserted (0 collisions, 0 failures, 3 seeds); worst-case asserts 0 collisions and allows single-cycle failures. Also: the Phase 8 M2 benchmark needs --mpc-v1 (default MPC is v2 since M3b); with it, identical.
- M3 final check (commit d0f624d), report below: ALL IDENTICAL.
    === clean-checkout check 2026-12-04T13:11:26+05:30 on cclab
    commit: d0f624d Phase 10 M3: correct traffic test (asserted worst-case had no planner failures, contradicting the logged experiment); reproduction-check fixes
    --- build (colcon build --symlink-install, RelWithDebInfo)
    build OK: Summary: 15 packages finished [1min 19s] (79 s)
    --- unit tests (colcon test)
    tests: Summary: 178 tests, 0 errors, 0 failures, 0 skipped (55 s)
    Summary: 178 tests, 0 errors, 0 failures, 0 skipped
    --- phase9_safety_replay
    ran in 23 s
    IDENTICAL: /tmp/av_clean_zaman/rerun/p9.csv vs /tmp/av_clean_zaman/ws/docs/results/phase9_m2_plans.csv: rows 52800 / 52800, 844800 fields compared, 0 differ
    IDENTICAL: /tmp/av_clean_zaman/rerun/p9f.csv vs /tmp/av_clean_zaman/ws/docs/results/phase9_m2_faults.csv: rows 52050 / 52050, 468450 fields compared, 0 differ
    --- phase8_tracking_benchmark
    ran in 391 s
    IDENTICAL: /tmp/av_clean_zaman/rerun/p8.csv vs /tmp/av_clean_zaman/ws/docs/results/phase8_m2_tracking.csv: rows 720 / 720, 20880 fields compared, 0 differ; ignored timing columns: solve_ms_median, solve_ms_p95, solve_ms_max; columns added since the committed run (not compared): condition, pp_lookahead_time, pp_lookahead_min, stanley_k, mpc_version, model_delay
    --- phase7_risk_experiment
    ran in 216 s
    IDENTICAL: /tmp/av_clean_zaman/rerun/p7.csv vs /tmp/av_clean_zaman/ws/docs/results/phase7_m3b_experiment.csv: rows 2160 / 2160, 45360 fields compared, 0 differ; ignored timing columns: plan_time_p95_ms
    --- figures from the committed results (tools/make_figures.py)
    key_results.md regenerated identically
    === ALL IDENTICAL 2026-12-04T13:24:16+05:30

## Phase 10 — README media and driving the Hybrid A* paths (2026-12-04, cclab)
- tools/record_media.sh: chase + top-down cameras (av_description media_cameras:=true, 20 Hz), fixed overview camera for Hybrid A* scenarios; real-time MP4 and GIF. Gazebo renders a camera only while its topic has a subscriber (first attempt saved 0 frames); a ROS bridge is that subscriber.
- New: global_path_follower.py drives Hybrid A* paths (Phase 3 only planned them): curvature feed-forward + lateral/heading feedback on the rear axle, forward and reverse; pre-steers at gear changes; slows where the steering must change faster than 0.6 rad/s.
- Kinematic test (sandbox, not Gazebo) on the three Phase 3 paths: plain pure pursuit was up to 1.4 m off the u_turn_2 path, because Hybrid A* plans at full lock and leaves no steering to correct errors. With paths planned at 90 % lock (new node parameter planner.kappa_scale; default unchanged at 1.0, used 0.9 when driven): <= 0.07 m off without noise, <= 0.16 m with localization noise.
- Gazebo (ground-truth clearance to obstacle boxes): parking_7 26.3 m, 1 gear change, goal error 0.17 m / -2.2 deg, min clearance 0.42 m; u_turn_2 17.8 m, 5 gear changes, goal error 0.54 m / 15.5 deg, min clearance 0.19 m. No contact.

## Phase 10 — media scenery (2026-12-08, cclab)
- New launch arg scenery:=true (default false): car-shaped visuals for traffic and car-sized obstacles, textured road, kerbs, pavement, street lamps, trees, buildings; parking lot with bay lines. New ego visual:=styled (car shape from boxes) replaces the Prius mesh in media. Textures generated by tools/make_textures.py; no third-party assets.
- Checks (sandbox): with scenery:=false all 11 generated worlds are byte-identical to before; with scenery:=true every collision element and model pose is identical; the mesh/primitive URDFs differ only by 6 unused material definitions.
- Recorded all 6 clips with scenery (cclab): cut_in min clearance 3.32 m, overtake 0.60 m, hard_brake 1.21 m, all 0 collision samples, 0 fallbacks; safe_stop stopped (F1 at 12 s); parking goal error 0.17 m / -2.2 deg, min clearance 0.42 m (same as the first recording); u_turn 0.50 m / 14.5 deg, min clearance 0.15 m (first recording 0.54 m / 15.5 deg / 0.19 m: run-to-run Gazebo variation, one run each).
- GIF size: textured scenes compress badly. 900 px, 15 fps: overtake 16 MB; 900 px, 12 fps, 96 colours, no dither: 6.3-14 MB. Calmer asphalt texture did not measurably help (overtake 10 MB vs 9.4 MB estimated with the old texture). Default now 720 px (GIF_ONLY=1 re-encodes from the MP4s).
- Prius mesh licence confirmed (Fuel API, 2026-12-08): "Creative Commons Zero v1.0 Universal". Clips re-recorded with the mesh ego (VISUAL=mesh; now the default when the mesh exists): same results as the styled-car recording (cut_in 3.32 m, overtake 0.60 m, hard_brake 1.21 m, 0 collisions; parking 0.17 m / -2.2 deg / 0.42 m; u_turn 0.50 m / 14.5 deg / 0.15 m). GIFs 4.5-9.1 MB at 720 px.
- Photo materials (2026-12-08): tools/fetch_media_assets.py downloads CC0 textures (Poly Haven asphalt_02, cobblestone_floor_04, concrete_floor_worn_001, aerial_grass_rock); ambientCG failed from cclab (SSL WRONG_VERSION_NUMBER on every request). Road, pavement, grass and parking lot are tiled OBJ meshes (UVs in metres); collisions and poses unchanged (sandbox check on all 11 worlds).
- Problems found from the frames: (1) every material showed the asphalt photo: Gazebo's renderer caches textures by file NAME and all were called color.jpg; fixed with unique names. (2) The grass photo is dry and olive: tinted. (3) Photo facades: painted plaster gave windowless grey boxes, concrete_tile_facade rendered the walls black: the generated facades are kept. (4) Photo sky: a DDS cubemap in <sky> (first washed out to white by my tone mapping, then correct in the preview) and an emissive textured dome both left the sensor cameras' sky plain grey. Stopped; plain background colour.
- MP4 CRF 22 -> 26 (photo textures made overtake.mp4 19 MB).

## Phase 11 (CARLA port) — C1/C2: the same stack in CARLA 0.9.16 (2026-12-10, cclab)
- Setup: CARLA 0.9.16 (Town01-05, Town10HD; no Town06), Python 3.12 venv with the carla wheel and --system-site-packages. sim.launch.py simulator:=carla replaces Gazebo with scripts/carla_bridge.py (synchronous CARLA, dt 0.02 s, paced to real time, /clock; ego vehicle.toyota.prius, rear-axle /ground_truth/odom; scenario obstacles as parked vehicles; /traffic/ground_truth mirrored onto kinematic CARLA vehicles). Planner, validator, MPC, traffic and localization nodes unchanged.
- Road: tools/carla/make_carla_scenarios.py picked Town04 road 45 lane 4 (720 m, two same-direction lanes, 3.50 m, min radius 180 m, about 140 deg of total turn; not straight) and warped the 7 straight-road scenarios onto it (curve_speed_3 skipped). Reference line Gaussian-smoothed (sigma 4 m): max 8.0 cm from the lane centre.
- CARLA Prius: wheelbase 2.819 m (stack assumes 2.865 m; not changed), max steer 70 deg.
- Problems found, in order:
  1. CARLA's built-in Ackermann controller braked far too weakly (brake 0.01-0.18 while the safe stop commanded 6 m/s^2): the car overran the safe-stop path and the tracker steered it 90 deg off the road. Replaced by a speed PI + rate-limited steering in the bridge; gains 0.25/0.05 left ~1 m/s lag and a 1.02 m consistency veto, 0.5/0.15 fixed it.
  2. Before the first command the bridge drove straight on the R 180 m bend: 1.07 m consistency veto at t = 0.92 s. Fixed with a pure-pursuit warm-up on the start lane.
  3. Jerk vetoes of the first lane-change plan (44.8 m/s^3, limit 35): my 2 m walk + 1 m resampling was NOT the cause (the planner fits a spline); smoothing the reference lowered it to 36.7. Root cause: the planner never checked jerk, the validator does; on a curved road the Cartesian acceleration of an off-centre plan picks up curvature terms. Fixed in the planner: candidates with |delta a|/dt > 35 m/s^3 (the validator's own test and threshold) are rejected. av_local_planning tests: 4/4 pass. My prediction that Gazebo results would not change was WRONG: the clean-checkout check (commit 8df35cc) reproduced Phase 8 and 9 identically but changed 1 of 2160 Phase 7 runs (one more emergency stop, 47 -> 48; min clearance 1.635 -> 1.64 m), so a chosen Gazebo plan had exceeded 35 m/s^3 at least once (Phase 7 runs have no validator; the Phase 9 replays did not cover it). The check is now a parameter, planner.max_plan_jerk: 0 = off (default, Gazebo unchanged), 35 under simulator:=carla.
  4. The run monitor started after the overtake (min clearance 74.5 m): the bridge now holds the world at t = 0 for 8 s.
- Results (one run each, MPC, safety on; traffic scenarios with risk_aware, boxes, emergency_stop, ca_when_braking). No safety veto in any run, 0 planner fallbacks, 0 collision samples.

| scenario | outcome | min exact clearance [m] |
|---|---|---|
| straight_2 | reached end of road | - |
| blocked_lane_3 | reached end of road | 0.59 (Gazebo media run: 0.60) |
| both_blocked_2 | stopped for 5 s (both lanes blocked: expected) | 3.15 |
| cut_in_2 | reached end of road | 1.63 |
| hard_brake_1 | stopped for 5 s (see C4 note: stays behind the stopped lead; in the Gazebo media run it passed) | 1.36 |
| slow_lead_free_1 | reached end of road | 12.75 |
| slow_lead_blocked_1 | reached end of road | 1.30 |

## Phase 11 C4 — CARLA media (2026-12-10, cclab)
- carla_bridge.py: chase (960x540, 90 deg) and top-down (540x960, rotated in ffmpeg so forward is to the right) RGB cameras on the ego at 25 Hz, weather preset (ClearNoon), spectator following the ego (CARLA window). First clip was washed out: exposure_compensation -1.0; ego colour set to silver (CARLA picked red).
- tools/carla/record_carla_media.sh: docs/media/carla_{cut_in,overtake,hard_brake}.{mp4,gif,jpg}. cut_in 1.63 m, overtake 0.60 m, hard_brake 1.34-1.36 m, all 0 collision samples.
- hard_brake_1 in CARLA does not pass the stopped lead (Gazebo media run did). Bugs found on the way: (1) record script passed stop_timeout as an integer (ROS rejected it); (2) the bridge held full brake below 0.05 m/s and gave throttle too small to move: the planner's 0.04-0.06 m/s creep commands were never executed. Fixed (hold below 0.01 m/s; break-away throttle 0.25). After the fix the car creeps (s 117 -> 119 m) but still never changes lane: the planner reports "degraded: safe distance not achievable" and commands ~0.01 m/s; the ego stopped 1.36 m behind the lead. Likely boxed in (too close to steer out); NOT investigated further, so not claimed as the cause. The README clip is captioned as a safe stop behind a hard-braking car, not a pass.
