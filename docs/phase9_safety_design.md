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
