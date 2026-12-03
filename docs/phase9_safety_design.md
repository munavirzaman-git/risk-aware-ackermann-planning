# Phase 9 — Safety layer: independent trajectory validator and safe stop

## Goal

Add a layer between the planner and the controller that catches gross failures of the planning stack and
brings the vehicle to a controlled stop, and measure two things honestly:

- **false-veto rate**: how often it stops a vehicle that was fine (on the recorded Phase 7/8 runs and in
  Gazebo clean runs; the target is 0);
- **missed faults**: how many injected faults (F1–F7) reach the controller without a stop.

```
planner ──/local_planning/trajectory──▶ VALIDATOR ──/safety/trajectory──▶ controller
                                           │
                                           └──/safety/status (verdict, check, reason)
```

The validator forwards each plan unchanged when it passes. On the first failure it **latches** a safe stop
(veto policy chosen in Phase 9: "safe stop at once"); it does not try to repair or wait for the planner.

## Independence

`av_safety` depends on nothing in the stack (not `av_core`, not the planners): it has its own footprint,
rectangle-overlap (separating-axis) test, road projection and constant-velocity object propagation. The
point is that a bug in shared geometry code cannot hide in both the planner and its checker. The checks are
deliberately simpler and coarser than the planner's risk-aware cost: the validator is not a second planner,
it only rejects plans that are clearly wrong.

## The five checks (in order; the first failure is reported)

| # | Check | Fails when | Default threshold | Fault it targets |
|---|---|---|---|---|
| 1 | freshness | plan age > `valid_for` + margin; localization or perception older than a limit; no plan | 0.5 + 0.3 s; 0.2 s; 0.5 s | frozen planner, dead localization/perception |
| 2 | consistency | the plan at the current time is far from the measured pose | 1.0 m / 0.25 rad (planner resets at 0.5 m / 0.1 rad) | localization jump, plan for another state |
| 3 | dynamic limits | speed, acceleration, curvature (tan δmax / L), lateral acceleration v²κ, jerk, non-finite values, time not increasing, positions inconsistent with speeds | vehicle limits + 0.5 (speed, accel, lat. accel), +0.02 1/m, jerk 30 + 5 m/s³ | corrupted or impossible plans |
| 4 | road | a footprint corner of the future plan beyond the drivable bounds (own centre-line projection) | bounds of the road scenario, margin 0 | plans leaving the road |
| 5 | collision | the future plan's footprint, inflated by 0.1 m (+ 0.1 m/s · t for moving objects), overlaps a constant-velocity object within 3 s | 3 s, 0.1 s step | plans into obstacles |

Details that matter for the false-veto rate:

- The jerk check exempts the step to standstill (a: −6 → 0 when v reaches 0); that is the brakes holding,
  not a commanded jerk. The last moving sample may be up to `max_decel · dt` above 0.
- The road check skips footprint corners whose projection falls beyond the ends of the mapped road.
- The collision check covers only 3 s: it is meant to catch a plan that drives *into* something, not to
  second-guess the planner's clearance choices. Its margins must therefore stay **below the planner's own
  design clearances** (static obstacles: 0.3 m on a 0.1 m grid; moving, risk-aware: floor 0.1 m +
  κ·σ). M1 shipped 0.3 m + 0.1 m/s·t for every object; a 2-seed smoke run of the M2 replay (sandbox,
  debugging only) vetoed `blocked_lane` plans that pass a parked car with ≈ 0.1–0.17 m more than the
  planner's 0.3 m, because the growing term (meant for prediction uncertainty) was applied to a static
  obstacle. Changed before any logged run: margin0 = 0.1 m for all objects, growth only for moving ones
  (|v| ≥ 0.1 m/s). The values come from the planner's design parameters, not from fitting the replay;
  the replay logs every plan's headroom so the distance to a veto is visible.
- Objects are advanced by their measurement age before the comparison.

## Safe stop

From the measured state, the deceleration ramps from the current acceleration at 30 m/s³ to 6 m/s²
(the vehicle's `max_decel`; braking on all four wheels was fixed in Phase 8 M4a) and is held to
standstill. The stop follows the **last validated path** (projected from the vehicle's position, curvature
included), so it stays in lane on a curve; beyond the end of that path, with no path, or with a path more
than 2 m away it continues straight along the last heading. Samples every 0.1 s, then a final point at
v = 0, a = 0. Stopping distance from 10 m/s: v²/(2·6) + ≈ 0.1 s · v ≈ 9.3 m (`stopDistance()`).

The stop is not validated by the validator (it is the fallback), but a unit test confirms it passes the
dynamic-limits check.

## Milestones

| | Content | Measure |
|---|---|---|
| M1 | `av_safety` library: checks, safe stop, unit tests (17; 18 after the M2 margin change) | tests pass |
| M2 | offline: replay the recorded plan sequences; synthetic corrupted plans | false-veto rate (target 0); detection per fault type |
| M3 | validator node, controller on `/safety/trajectory`, fault-injector node; Gazebo clean runs | 0 false vetoes; latency added |
| M4 | Gazebo fault campaign F1–F7, one-command script | missed faults, time to stop, stopping distance, collisions |

Faults (M3/M4): F1 frozen planner, F2 localization dropout, F3 localization jump, F4 perception dropout,
F5 corrupted plan (teleport / NaN), F6 plan exceeding dynamic limits, F7 plan into an obstacle.

## M2 — offline replay (`safety_replay`, in av_control)

The 240 plan sequences of Phase 8 M2 (8 scenarios × 30 seeds; Phase 4 road planner, Phase 7 hybrid
risk-aware planner in traffic) are regenerated, and **every published plan** is validated at the moment of
publication with what a validator node would see: the planner's start state as the ego state, the
perceived objects (Kalman estimates at planning time; map obstacles at zero velocity) and the road.

- **False vetoes**: any veto of these plans is false (the loops are collision-free). Logged per plan: the
  verdict and the headroom of each check (largest collision margin and road margin at which the plan
  still passes; max |jerk|, v²κ, |κ|, speed, acceleration).
- **Detection**: every 10th clean plan is corrupted in 11 ways, each aimed at one check: stale plan
  (planner frozen 1 s), localization dropout (0.5 s), perception dropout (1 s, traffic only), pose jump
  1.5 m, heading jump 0.4 rad, one plan point displaced 2 m, NaN speed, 18 m/s (positions regenerated
  consistently), curvature ramped to 0.3 1/m (consistent), lateral drift 0.5 t² to the right, a stopped
  car on the plan 2 s ahead. Logged: detected, and by which check.
- **Not exercised offline**: with ideal tracking the ego state equals the plan start and all inputs are
  fresh, so the consistency and freshness checks cannot false-veto here. Gazebo (M3) covers them.

## M3 — validator node and clean Gazebo runs

`av_safety_monitor/trajectory_validator_node` (ROS wrapper; all logic is in `av_safety`):

- subscribes to `/local_planning/trajectory`, `/localization/odom`, `/perception/predicted_objects`; reads
  the road and map obstacles from the road-scenario parameters (`road.x/y`, `road.lanes`,
  `road.lane_width`, `road.obstacles.*`) and the vehicle limits from `vehicle_params.yaml`;
- validates each plan **on arrival** and forwards it to `/safety/trajectory` at once if it passes;
- re-validates the latest forwarded plan against the current state on a **20 Hz timer** (plan ageing,
  localization age and jumps, perception age);
- the pose is extrapolated by its age, as in the controller (Phase 8 M4d);
- perception is required in traffic scenarios only; the planner plans before the first perception message,
  so a never-received perception counts as stale only after a 5 s start-up grace from the first plan;
- on the first failure it latches the safe stop (published with its own stamp and re-published unchanged),
  logs `SAFETY VETO (<check> check, at arrival|timer, ...)`, publishes `/safety/status`, and stops
  forwarding planner output;
- statistics file: plans in / forwarded, timer checks, veto (check, where, time, stop speed and length),
  validation time, plan age on arrival.

`sim.launch.py safety:=true` inserts the node and points the Phase 8 tracking controller at
`/safety/trajectory` (new controller parameter `trajectory_topic`). `run_phase9_validation.sh` repeats the
Phase 8 M4 scenarios (MPC v2, pose-age compensation) with the validator on. The validator statistics are
frozen before shutdown, because a validator that outlives the planner during shutdown would correctly
veto the stale plan.

The fault injector (F1–F7) and the fault campaign are M4.

### M3 first run (cclab): the validator found a planner bug

5 clean Gazebo runs, MPC: 0 vetoes in four; one veto in `cut_in_2`, 4.0 s (wall clock) **after** the
monitor's end-of-road line, while the car drove past the end of the mapped road and the planner failed
("no kinematically feasible candidate"). The vetoed plan was the planner's `fallback_brake`, which
moved 0.16 m in its first step where its speed implied 0.90 m (limits check, positions vs speeds).

Cause: `publishFallback` started at the measured position but took every later point, and the timing of
every step, from the previous plan's samples, including those the vehicle had already passed (a plan
starts behind the vehicle by up to one planning cycle). After several failures in a row the fallback could
even point backwards. This had never been visible: in Phase 4–8 runs the planner did not fail during a run,
and nothing checked the fallback's internal consistency. Fix: `fallback.hpp` (`fallbackBrakeTrajectory`):
only the path ahead of the vehicle, positions from the braking distance `v t − d t²/2` along it, samples
every 0.1 s, straight beyond the path; 4 unit tests (`test_fallback`).

The run script now separates vetoes and planner failures **during** a run (before the monitor's
end-of-road line) from those after it.

Also from the first run: validation took 1.5–2.1 ms median, 4.1 ms max per plan (prediction: < 1 ms). Most
of it was the road check projecting every footprint corner onto the whole road (~600 segments). The
projection now searches ±150 segments around the previous corner's segment; the M2 replay output is
bit-identical before and after (3 seeds, 5280 plans and 5209 corrupted plans, sandbox).

### M3b rerun: invalid (two copies of the script ran at once)

The M3b command was started twice; two simulations shared one ROS graph and killed each other's Gazebo
(`pkill gz sim`): doubled plan counts (1128, 1330), a 449 m cross-track error, 137 collision samples. None of
its numbers are used. One finding from it was still checked: the fixed fallback joined the old path at its
first point ahead of the vehicle, so a small lateral offset became a sharp heading at the start (vetoed by
the consistency check, 0.28 rad). The fallback now keeps the measured heading at its first sample and joins
the old path at least 2 m ahead (test `LateralOffsetGivesNoHeadingKink`). The run script now refuses to
start while another copy or a Gazebo instance of this user is running.

### M3c (cclab, one run at a time): 0 vetoes during all 5 runs

`run_phase9_validation.sh`, TAG phase9_m3c, MPC: 0 vetoes and 0 planner failures during the runs; tracking
and clearances equal the first run to the reported digits (e.g. curve_speed_3 cross-track RMS 0.134 m,
blocked_lane_3 min clearance 0.60 m). Validation 0.87–0.95 ms median, ≤ 2.45 ms max per plan (first run,
whole-road search: 1.5–2.1 ms median). Plans reach the validator 1–2 ms after their stamp (median), except
hard_brake_1: 10 ms median, 51 ms max (also 57 ms in the first run; the plans still passed).

After the end of the road, `cut_in_2` was again vetoed (consistency: vehicle 1.06 m from a plan). The fixed
fallback was not the cause; the plan after it was: the planner's start-from-plan test checks only lateral
offset and heading, so once planning succeeded again it restarted from where the plan from BEFORE the
failure said the car would be, while the car had been braking (≈ 1 m behind). Fix: after a fallback the
next plan starts from the measured state (`prev_stamp_` cleared, path kept for further fallbacks). The
validator's 1 m distance check covers the longitudinal gap the planner's own reset test does not.

## M4 — Gazebo fault campaign

`fault_injector.py` (av_simulation; a test harness, so it may use ground truth for its metrics) sits in
three data paths when `sim.launch.py fault:=F1..F7` is given: planner → `/fault/trajectory` → validator,
`/localization/odom_raw` → `/localization/odom` (planner, validator and controller all see the injected
localization), and `/perception/predicted_objects_raw` → `/perception/predicted_objects`. Everything passes
unchanged until `fault_after` s after the first plan; then, until the end of the run:

| Fault | Injection | Scenario | Expected check |
|---|---|---|---|
| F1 frozen planner | plans no longer forwarded | curve_speed_3 | freshness (timer), ≈ 0.8 s |
| F2 localization dropout | localization no longer forwarded | curve_speed_3 | freshness (timer), ≈ 0.2 s |
| F3 localization jump | +1.5 m to the left, persistent | curve_speed_3 | consistency |
| F4 perception dropout | perception no longer forwarded | slow_lead_free_1 | freshness, ≈ 0.5 s |
| F5 corrupted plan | sample 1 s ahead displaced 2 m | blocked_lane_3 | limits (arrival) |
| F6 limits | speed profile +2 m/s² to 18 m/s, positions consistent | curve_speed_3 | limits (arrival) |
| F7 ignores obstacle | speed held at the plan's initial speed, positions consistent | hard_brake_1 (from 1 s) | collision |

Recorded per run: veto check and latency (fault → `/safety/status`), true speed at the veto, time and
distance to standstill, peak true deceleration, the planned stop length, collisions and minimum clearance
(road_run_monitor, ground truth). F7 is the only fault whose danger depends on timing: the plan only
becomes dangerous when the lead car brakes, so the outcome is whether a veto 3 s ahead plus the 6 m/s²
safe stop avoids a car braking at 5.3 m/s².

**Known gap tested by F2:** the tracking controller never checked the age of its pose. With localization
dead it keeps tracking with a frozen pose and a frozen speed; the MPC's absolute speed setpoint is held
within 3 m/s of the measured (frozen) speed, so the safe stop cannot be executed. F2 therefore runs twice:
as built through Phase 8, and with a new controller parameter `odom_timeout` (0.3 s: stop at the brake
limit, steering held).

### M4 results (cclab, phase9_m4)

| Fault | Check (where) | Latency | v at veto | Stop: time / distance (planned) | Peak decel | Outcome |
|---|---|---|---|---|---|---|
| F1 frozen planner | freshness (timer) | 0.78 s | 14.74 | 2.68 s / 20.7 m (19.6) | 6.04 | stopped |
| F2 localization dropout, as built | freshness (timer) | 0.18 s | 14.61 | **never stopped**: 11.6 m/s to the end of the road (286 m) | 5.98 | **gap confirmed** |
| F2 with `odom_timeout` 0.3 s | freshness (timer) | 0.18 s | 14.61 | 2.58 s / 19.7 m (19.2) | 6.00 | stopped |
| F3 localization jump 1.5 m | consistency (timer) | 0.03 s | 14.57 | 2.67 s / 20.5 m (19.3) | 6.18 | stopped |
| F4 perception dropout | freshness (arrival) | 0.48 s | 12.96 | 2.38 s / 16.2 m (15.3) | 6.06 | stopped |
| F5 corrupted plan | limits (arrival) | 0.08 s | 11.99 | 2.22 s / 14.0 m (13.2) | 6.07 | stopped |
| F6 plan to 18 m/s | limits (arrival) | 0.08 s | 14.58 | 2.68 s / 20.3 m (19.3) | 6.08 | stopped |
| F7 (first version) | — | — | — | — | — | **invalid test**, see below |

No veto before any fault; no collisions. Every safe stop reached ≈ 6.0 m/s² (the first executions of a
full-authority stop in Gazebo) and travelled 0.5–1.1 m (≈ 5 %) further than planned: ≈ 70 ms of speed
held after the veto (the controller picks the stop up at its next 50 ms tick, then the braking ramps).

F2 as built: the controller tracked a frozen pose; the MPC's speed setpoint stays within 3 m/s of the
measured (frozen) 14.6 m/s, so the car slowed to 11.6 m/s and drove on (it stayed on this road; on another
it need not). With the watchdog the stop is as good as the others. `odom_timeout` is now 0.3 s by default
in `sim.launch.py` (normal pose age ≤ 20 ms, Phase 8 M4d).

F7 first version held each plan's INITIAL speed. Injected 1 s after the first plan, the car was still
starting, so it crawled at ≤ 3.7 m/s and never approached the lead car (gap ≥ 27.6 m); the only veto,
16 s later, was the consistency check (the planner and the controller followed different plans). It tested
nothing about obstacles. Fixed: plans are kept at or above their initial speed (accelerating plans pass
unchanged, braking is removed). Rerun as phase9_m4b.

F7 second version (phase9_m4b) still never approached the lead (min gap 27.65 m, max speed 11.8 m/s; the
veto came 22.5 s after injection, by the consistency check). Cause: the planner starts every plan from its
OWN previous plan, which kept braking for the stopped lead, so each corrupted plan's initial speed was lower
than the last and the car slowed anyway. A plan-level fault inherits the planner's internal state. Third
version: plans are never slower than the highest initial speed since the fault.

**Correction (after the third version):** the third F7 version gave the same result to the centimetre (min gap 27.65 m, veto 22.3 s after injection by the consistency check, stop 12.96 m from 11.57 m/s). Since the code was different but the result identical, the M4b explanation above ("the car slowed anyway") was wrong. What happens in both versions: the injected plans match the planner's own plans in their first samples until the planner ITSELF starts braking for the stopped lead now; from then on the car (holding speed) and the planner's internal state (braking) separate, and the consistency check vetoes at 1 m of separation, ~23 s into the run, while the lead is still ~40 m away. A planner that wants to brake but whose output does not is therefore caught by consistency, not collision, long before the collision check's 3 s window would reach the lead. The collision check is exercised offline (M2: 4321/4321 obstacle-on-path plans detected); testing it in Gazebo would need a fault the planner itself does not notice (e.g. the planner losing an object the validator still sees, which needs a separate object input to the validator).
