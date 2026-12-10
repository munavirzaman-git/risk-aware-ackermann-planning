# Risk-Aware Adaptive Motion Planning and Trajectory Optimization for Autonomous Ackermann Vehicles

A complete autonomous-driving stack for a custom Ackermann-steered vehicle in **ROS 2 Jazzy** and
**Gazebo Harmonic**, built and validated in ten phases: Hybrid A* global planning, Frenet local planning,
Kalman tracking and prediction of traffic, CasADi trajectory refinement, **risk-aware margins** (the
research contribution), Pure Pursuit / Stanley / MPC tracking, and an **independent trajectory validator
with a safe stop**. Every number in this README comes from a logged run
([`docs/validation_log.md`](docs/validation_log.md)); the figures and the key-results table are generated
from the committed raw results by [`tools/make_figures.py`](tools/make_figures.py).

## See it run

[![Demo video: passing a parked car, hard-braking lead, safe stop, parking (62 s)](docs/media/demo_thumb.jpg)](docs/media/demo.mp4)

**62 s demo** (click to play): passing a parked car, a lead car braking hard to a stop, a safe stop after an
injected fault, and parking with Hybrid A\* (the parking part at 2x speed, labelled).

Real Gazebo Harmonic runs of the full stack (risk-aware planner, independent validator, MPC). Left: chase
camera; right: top-down camera following the car; real time. The GIFs show each run's key moment; the
full runs are in [`docs/media/`](docs/media/) (MP4, 20 fps).
Recorded with [`tools/record_media.sh`](tools/record_media.sh), with optional scenery (`scenery:=true`:
car-shaped traffic, textured road, kerbs, trees, buildings). It is visual only: no collision shape or pose
changes, and the validation runs do not use it. Its models are built from primitives; the road,
pavement, kerb and grass textures are CC0 photographs from [Poly Haven](https://polyhaven.com), downloaded by
[`tools/fetch_media_assets.py`](tools/fetch_media_assets.py) (not stored here; without them the generated
textures of [`tools/make_textures.py`](tools/make_textures.py) are used). The ego car is the "Prius Hybrid" model by
Open Robotics (Gazebo Fuel, CC0 1.0), generated locally; without it, `visual:=styled` gives a car shape
built from primitives.

**A car cuts in** from the next lane: the planner keeps a risk-aware gap behind it.

![Cut-in](docs/media/cut_in.gif)

**Passing a parked car** in the ego lane (static obstacle, lane change and return).

![Overtake](docs/media/overtake.gif)

**The lead car brakes hard to a stop:** the planner slows behind it, then passes the stopped car once the
platoon in the next lane has gone.

![Hard-braking lead](docs/media/hard_brake.gif)

**Safe stop:** the planner freezes 12 s into the run (injected fault F1); the validator detects the stale
plan and brakes the car along its last validated path at 6 m/s^2, just after a curve (as in the logged fault
campaign, docs/validation_log.md, Phase 9 M4).

![Safe stop](docs/media/safe_stop.gif)

**Parking with Hybrid A\*:** the global planner finds a path with one reverse move into the bay; the car
drives it and ends 0.17 m and 2.2 deg from the goal, never closer than 0.42 m to a parked car (ground truth).
Right: fixed overhead camera.

![Parking](docs/media/parking.gif)

**Turning round in a narrow corridor:** five reversals; in this recording the car ends 0.50 m and 14.5 deg
from the goal (the last reverse move is only 0.7 m, too short to settle), never closer than 0.15 m to a wall
(first recording: 0.54 m, 15.5 deg, 0.19 m).

![U-turn](docs/media/u_turn.gif)

The Hybrid A\* paths are driven by `global_path_follower.py` (added in Phase 10; Phase 3 only planned and
displayed them), with the paths planned at 90 % of full steering lock: at full lock the follower had no
steering left to correct errors.

### Same stack in CARLA

The planner, the validator and the MPC also run unchanged in **CARLA 0.9.16** (`simulator:=carla`, Phase 11):
[`carla_bridge.py`](src/av_simulation/scripts/carla_bridge.py) replaces Gazebo (synchronous CARLA, CARLA's
own Prius, scripted traffic mirrored onto CARLA vehicles) and
[`make_carla_scenarios.py`](tools/carla/make_carla_scenarios.py) maps the road scenarios onto a 720 m
two-lane section of the Town04 highway (a bend, minimum radius 180 m). Perception is still ground truth
plus noise. In the recorded clips, all with 0 collisions and no safety veto: overtake 0.59 m closest
(Gazebo 0.60 m), cut-in 1.63 m; behind the hard-braking car it stops 1.36 m back but, unlike in Gazebo,
does not pass afterwards (open, see [`docs/validation_log.md`](docs/validation_log.md)). Porting found a
real gap: the planner did not check jerk, the validator does, and on a curved road the planner emitted
plans the validator vetoed; the planner now applies the validator's jerk test (on under CARLA).

![CARLA cut-in](docs/media/carla_cut_in.gif)

![CARLA overtake](docs/media/carla_overtake.gif)

![CARLA hard brake](docs/media/carla_hard_brake.gif)

## Key results

**1. Risk-aware margins: as collision-free as worst-case, nearly as fast as nominal.** 3 margin policies x
4 traffic scenarios x 3 perception-noise levels x 2 friction values x 30 paired seeds (2,160 drives):

| Policy | Runs with a collision | Min TTC, 5th pct (median over 24 conditions) | Progress vs nominal (median) |
|---|---|---|---|
| Nominal margins | 3 / 720 | 2.15 s | — |
| Worst-case margins | 0 / 720 | 4.15 s | −11.0 % |
| **Hybrid risk-aware** | **0 / 720** | **3.48 s** | **−1.7 %** |

Hybrid made 8–61 % more progress than worst-case in three of the four scenarios (Wilcoxon,
Holm-corrected, p ≤ 0.0005) and kept 0 collisions at perception noise 3x beyond its calibration. Not
supported in full: in cut-ins worst-case keeps larger safety tails, and behind a hard-braking lead
worst-case went further (its ~10 m standstill gap let it drive around the stopped car).

![Phase 7 trade-off](docs/figures/phase7_risk_tradeoff.png)

**2. Tracking: the controller matters less than the state it closes the loop on.** On 240 replayed plan
sequences the MPC tracks to 1–2 mm and Pure Pursuit to 5–13 cm (cross-track RMS); in Gazebo, with ~0.1 m
localization error, all three sit at 8–17 cm and the MPC's timing advantage disappears.

![Phase 8 tracking](docs/figures/phase8_tracking.png)

**3. Independent validator: 0 false vetoes, every injected fault stopped.** 0 vetoes on 52,800 recorded
clean plans (closest 0.305 m from a veto) and in 5 clean Gazebo runs; 6 fault types caught in 30–780 ms
and stopped at ~6 m/s² without collision. The validator also exposed two latent planner bugs, and the
fault campaign a controller gap (no localization watchdog), all fixed.

![Phase 9 faults](docs/figures/phase9_faults.png)

More: [validator headroom](docs/figures/phase9_headroom.png), [all key numbers](docs/results/key_results.md).

## Architecture

```mermaid
flowchart LR
  GZ["Gazebo Harmonic<br/>vehicle + scripted traffic"]
  LOC["localization_noise<br/>Gauss-Markov error"]
  TRF["traffic_node<br/>Kalman tracking, prediction"]
  LP["local_planner<br/>Frenet sampling, risk-aware margins,<br/>CasADi refinement"]
  GP["global_planner<br/>Hybrid A*: parking, U-turns<br/>(separate scenarios)"]
  VAL["trajectory_validator<br/>independent checks, safe stop"]
  CTL["tracking_controller<br/>Pure Pursuit / Stanley / MPC"]
  VI["vehicle_interface<br/>limits as in the planning model"]
  GZ -->|ground truth| LOC
  GZ -->|traffic truth| TRF
  LOC -->|/localization/odom| LP
  TRF -->|/perception/predicted_objects| LP
  LP -->|/local_planning/trajectory| VAL
  LOC --> VAL
  TRF --> VAL
  VAL -->|/safety/trajectory| CTL
  LOC --> CTL
  CTL -->|/control/ackermann_cmd| VI
  VI -->|joint commands| GZ
```

The validator is optional (`safety:=true`); without it the controller follows the planner directly, as in
Phases 4–8.

## Limitations

- Simulation only. Gazebo uses Coulomb friction, not a tire model: behaviour near the friction limit
  describes Gazebo, not a real car. Friction enters the planner as a configured parameter.
- Statistics come from the library simulations (thousands of seeded drives); Gazebo runs are one run per
  scenario and demonstrate integration, not statistical claims.
- The validator's collision check is verified offline (4,321 of 4,321 injected obstacles detected) but
  never fired in Gazebo: a planner that stops braking is caught first by the consistency check.
- The Prius visual mesh (Open Robotics, Gazebo Fuel, CC0 1.0) is not stored in the repository; it is
  generated locally ([`src/av_description/meshes/README.md`](src/av_description/meshes/README.md)).
  Without it the vehicle renders as primitives.

## Roadmap

| Phase | Content | Status |
|---|---|---|
| 1 | Requirements, architecture, core library (`av_core`), interfaces | Done |
| 2 | Custom Ackermann vehicle in Gazebo, actuation, odometry, localization, TF | Done |
| 3 | Hybrid A* global planner | Done |
| 4 | Frenet local planner (static obstacles) | Done |
| 5 | Dynamic-obstacle prediction, spatiotemporal collision checking | Done |
| 6 | Trajectory optimization (CasADi) | Done |
| 7 | Risk-aware adaptive planning (research contribution) | Done |
| 8 | MPC tracking vs. Pure Pursuit / Stanley | Done |
| 9 | Full integration, validator, safe stop | Done |
| 10 | Benchmarking, documentation, clean-checkout reproduction check | Done |

## Packages

| Package | Role |
|---|---|
| `av_core` | ROS-independent C++ library: kinematic bicycle model (RK4, actuator limits), footprint geometry (circle decomposition, separating-axis test), Ackermann geometry, Reeds-Shepp, occupancy grid, splines, Frenet frame, Gauss–Markov noise. Unit-tested with gtest. |
| `av_interfaces` | Custom messages: time-parameterized trajectories, predicted obstacles with covariance, vehicle capability. |
| `av_description` | URDF/Xacro of the vehicle, generated from the shared `vehicle_params.yaml`. |
| `av_vehicle_interface` | `AckermannDriveStamped` → per-wheel steering angles and wheel speeds (all four wheels drive and brake), enforcing the same limits as the planning model; brakes to a stop on command timeout. |
| `av_state_estimation` | Wheel/IMU odometry and ground-truth-plus-noise localization with separately configurable true noise and reported covariance. |
| `av_global_planning` | Hybrid A* (Reeds-Shepp expansion, dual heuristic, smoother), benchmark and ROS action server. |
| `av_local_planning` | Frenet local planner with hard Cartesian feasibility checks, traffic and margin policies, braking fallback, benchmarks and ROS node. |
| `av_prediction` | Kalman tracking (CV/CA) and obstacle prediction with covariance propagation. |
| `av_risk` | Chance-constraint margins, uncertainty calibration and its evaluation on mismatched traffic. |
| `av_trajectory_optimization` | CasADi/IPOPT refinement of Frenet candidates; C++/Python cross-check. |
| `av_control` | Pure Pursuit, Stanley and CasADi MPC behind one interface; tracking simulator and benchmark; validator replay. |
| `av_perception_sim` | Scripted traffic, Gazebo visualisation, simulated perception (noise, tracking, prediction). |
| `av_safety` | ROS-independent safety layer (no dependency on the stack): trajectory validator (freshness, consistency, dynamic limits, road, collision) and safe-stop generator. Unit-tested with gtest. |
| `av_safety_monitor` | Validator node between planner and controller: forwards valid plans, latches a safe stop on the first veto. |
| `av_simulation` | Gazebo world generation, ROS–Gazebo bridge, launch files, RViz2 config, validation and fault-campaign scripts. |

## Quick start

Requirements: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), `ros_gz`, `ackermann_msgs`;
CasADi with IPOPT for the trajectory refiner and the MPC (build steps below).

```bash
mkdir -p ~/autonomous_vehicle_ws && cd ~/autonomous_vehicle_ws
git clone https://github.com/munavirzaman-git/risk-aware-ackermann-planning.git .
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
# traffic scenario: risk-aware planner, validator, MPC
ros2 launch av_simulation sim.launch.py \
  road_scenario:=$(ros2 pkg prefix av_simulation)/share/av_simulation/traffic_scenarios/cut_in_2.yaml \
  margin_policy:=risk_aware dynamic_geometry:=boxes emergency_stop:=true ca_when_braking:=true \
  controller:=mpc safety:=true
```

Tests, every benchmark and every Gazebo validation, with expected outputs: **[docs/REPRODUCING.md](docs/REPRODUCING.md)**.

On machines with several network interfaces (Docker, VPN), Gazebo's processes may not discover each
other (empty GUI, `Timed out when getting world names`). Fix: `export GZ_IP=127.0.0.1`.

## Design conventions

- **One reference point.** Every pose in the stack (planner, controller, odometry, ground truth) is the
  **rear-axle centre** (`base_link`), where the kinematic bicycle model is exact.
- **One source of truth.** Vehicle geometry and limits live in `av_core/config/vehicle_params.yaml`
  and are read by the URDF, the vehicle interface and every node.
- **Simulator matches the model.** The vehicle interface enforces exactly the steering-rate and
  acceleration limits of `av_core::KinematicBicycle`, so plan/motion mismatch comes from physics,
  not from inconsistent limits.
- **Controlled uncertainty.** Localization error is a Gauss–Markov bias plus white noise; the
  reported covariance is a separate parameter, so the planner can be tested with calibrated and
  overconfident uncertainty.
- **Capability is configured, not estimated.** Friction and acceleration limits enter as scenario
  parameters; online capability estimation is out of scope.

## Phase details

### Phase 2 — Vehicle simulation

Scripts are in `av_simulation/scripts/`; full records in [`docs/validation_log.md`](docs/validation_log.md).

| Gate | Check | Result |
|---|---|---|
| 1 | Constant-steer circle (0.3 rad, 3.0 m/s, a_y ≈ 0.97 m/s²) vs. R = L / tan δ | R_fit 9.225 m vs. 9.262 m (−0.40 %), fit residual 0.004 m RMS |
| 2 | Steering step response (500 Hz setpoints) | peak 0.612 rad/s vs. 0.6 limit; step timing within 1 ms of ideal; geometry exact |
| 3 | Wheel/IMU odometry drift over a 161.3 m course (ideal, noise-free gyro) | 0.642 m final (0.40 % of distance), yaw error +0.01° |
| 3 | Localization noise vs. configured σ_xy = 0.112 m | RMS 0.085 m (x), 0.106 m (y) |
| 4 | TF tree | complete: map → odom → base_link → chassis, wheels, sensors |
| 5 | LiDAR scan overlay in RViz2 | scan outlines a box placed ahead at the correct range |

Known limitation: Gazebo's contact model uses Coulomb friction, not a tire model, so behaviour near
the friction limit describes Gazebo rather than a real car. Dynamics-sensitive experiments will use
a separate dynamic-bicycle simulator.

### Phase 3 — Hybrid A*

Reeds-Shepp paths and the conservative footprint checker are verified by unit tests (every
Reeds-Shepp candidate integrated to its goal; no missed collisions against exact geometry).
Benchmark over 4 randomised scenario types x 50 seeds (raw data in `docs/results/`):

| Scenario | Solved (default) | Median / p95 planning time |
|---|---|---|
| Perpendicular parking | 50/50 | 11.3 / 22.8 ms |
| Narrow passage (3.0-3.6 m gap) | 50/50 | 27.4 / 161.5 ms |
| U-turn in 7-8.5 m corridor | 50/50 | 87.8 / 102.5 ms |
| Random obstacles | 50/50 | 15.7 / 134.4 ms |

Zero invalid paths across 1,000 plans and five planner variants. A heuristic weight of 1.5 cut
expansions 2-9x with no longer paths; six collision circles instead of four failed 2/50 U-turns
because the end circles overhang the bumpers further.

A two-stage collision check (circles, then the exact body rectangle against occupied cells) keeps
the no-missed-collision guarantee while cutting false positives from 8.8 % to 2.1 %; in U-turns it
reduced gear switches from 6 to 4 and halved planning time. A safeguarded gradient smoother lowers
the curvature rate 3-10x, raising the speed at which the 0.6 rad/s steering-rate limit can follow
the path from ~0.1 to ~0.3 m/s (U-turns: 0.2 to 1.95 m/s), with 0/600 invalid paths.

In ROS 2, `global_planner_node` serves a `PlanRoute` action and RViz's 2D Goal Pose. One scenario
file generates both the Gazebo world and the planner map; ROS plans reproduce the library exactly
(length, gear changes, node expansions) on all three test scenarios.

```bash
ros2 launch av_simulation sim.launch.py \
  scenario:=$(ros2 pkg prefix av_simulation)/share/av_simulation/scenarios/u_turn_2.yaml
ros2 run av_global_planning plan_route_client.py \
  $(ros2 pkg prefix av_simulation)/share/av_simulation/scenarios/u_turn_2.yaml
```

### Phase 4 — Frenet local planner

Sampling-based Frenet planner (Werling et al. 2010) on a C2 spline reference with exact
Frenet/Cartesian conversions. Every candidate is checked in Cartesian space against hard limits
(lateral acceleration, steering rate, curvature, acceleration), collision-checked with the Phase 3
two-stage checker, and must leave a collision-free braking manoeuvre from its final state.
Single-cycle benchmark, 50 seeds per scenario: 200/200 solved with the expected behaviour
(lane keeping, curve speed reduction at exactly the 4 m/s^2 limit, lane change around a blocked
lane, stopping before a full blockage), 0 invalid trajectories, p95 planning time <= 4.3 ms.

Closed-loop replanning at 10 Hz (1,600 runs of 20 s): zero collisions; replanning from the
previous plan completed 200/200 noisy runs versus 77/200 when replanning from the raw
measurement, where localisation noise drove decision flips and failures.

In Gazebo the full chain (localisation, Frenet planner at 10 Hz, Pure Pursuit at 50 Hz) drives
four road scenarios from rest with zero collisions and zero planner fallbacks: lane keeping,
curve speed reduction, overtaking a blocked lane with 0.55 m exact clearance, and stopping
3.59 m before a full blockage; truth-vs-plan cross-track error 0.04-0.16 m RMS. Reproduce with
`bash src/av_simulation/scripts/run_phase4_validation.sh`.

### Phase 5 — Moving traffic

Kalman tracking with three prediction models, evaluated for accuracy and calibration (NEES) on
mismatched traffic: lane-following prediction with significance-gated lateral velocity is accurate on
curves and near-calibrated in lane changes; all models except constant-acceleration are overconfident
under hard braking. The Frenet planner checks candidates against predicted vehicles at equal times,
follows at a 1.5 s time gap, and enforces a hard safe distance with a responsibility rule (never move
towards a vehicle; if one moves towards us, the gap must not shrink). 200 closed-loop runs and four
Gazebo drives with moving traffic (overtake, follow, cut-in, hard braking): zero collisions. Reproduce
with `bash src/av_simulation/scripts/run_phase5_validation.sh`.

### Phase 6 — Trajectory refinement

A CasADi/IPOPT nonlinear program refines the chosen Frenet candidate (kinematic bicycle, trust region,
hard steering/acceleration/lateral-acceleration limits); the result is used only if it passes the
planner's own candidate checks. C++ and Python implementations agree to 1e-6 on 1,760 cycles. Single
plans became 52 % smoother in peak jerk, but in closed loop the first formulation made the executed
ride rougher (acceleration steps at each replan); with acceleration as a state the effect vanishes in
normal driving, and the benefit is confined to harsh events (library hard braking: peak jerk 44 -> 15
m/s^3). Event-triggered refinement therefore runs only for harsh candidates. In Gazebo, harsh plans
were rare and executed jerk is dominated by the vehicle and physics: no measurable comfort effect.

### Phase 7 — Risk-aware planning (research contribution)

Question: can uncertainty-sized margins be safer than fixed nominal margins and far less conservative
than worst-case margins? Linearised chance constraints were verified exactly by Monte Carlo, but on
realistic traffic a Gaussian built on the predictions broke its promise (a "1 %" margin was exceeded
26 % of the time behind a braking car), and no calibration of present evidence could fix it: the onset
of a manoeuvre is unpredictable. The resulting hybrid design gives each risk the tool that fits it:
RSS distance for braking onset, a responsibility rule for cut-ins, and chance constraints only for what
Gaussians describe, with onset-excluded, manoeuvre-conditioned calibration and a lane-keeping cap
(without it the planner froze beside neighbours: the freezing robot problem).

Experiment: 3 policies x 4 traffic scenarios x 3 noise levels x 2 friction values x 30 paired seeds
(2,160 drives). Hybrid: 0/720 runs with a collision (nominal 3/720), better 5th-percentile TTC and gap
than nominal in all 24 conditions, 8-61 % more progress than worst-case in three of four scenarios
(Wilcoxon, Holm-corrected, p <= 0.0005; behind a hard-braking lead worst-case went 33-42 % further,
driving around the stopped car) at a 1-7 % progress cost vs nominal; robust to perception noise 3x beyond its calibration.
Not supported in full: worst-case keeps larger tails in cut-ins. In Gazebo (8 drives) 0 collisions,
after finding that a prediction step too slow for real time had made predictions ~1 s stale; a stepped
simulation hid it. Details: docs/validation_log.md, docs/results/phase7_*.

### Phase 8 — MPC tracking vs. Pure Pursuit / Stanley

Three controllers behind one interface track the planner's own plans: Pure Pursuit, Stanley (front-axle
path built from the rear-axle plan, exact on circles) and a CasADi/IPOPT MPC (kinematic bicycle, time-indexed
contouring + lag error, plan acceleration/steering as feed-forward, 3-8 ms per solve at 20 Hz).
Benchmark on 240 recorded plan sequences (replayed exactly as the ROS node sees them): with an ideal
actuator the MPC is best laterally and keeps the plan's timing 4-8x better. A 27-condition model-mismatch
sweep found the first MPC the LEAST robust controller under unmodelled lag or delay; the cause (speed command
relative to the measured speed) was fixed in v2 (absolute setpoint + delay compensation for every controller),
after which it had the fewest planner resets of all three. Gazebo identification found the simulated car
could brake at only 4.9 of the planned 6 m/s^2 (rear-only braking); fixed (all-wheel braking). In Gazebo the
MPC remains best laterally, but its timing advantage disappears: its position feedback reproduces the
localization error (and a 10-20 ms stale pose, until compensated), while the geometric controllers' open-loop
speed law is immune. Details: docs/phase8_tracking_design.md, docs/validation_log.md, docs/results/phase8_*.

### Phase 9 — Independent trajectory validator and safe stop

A validator sits between planner and controller and shares no code with the planner: its own footprint,
separating-axis test and road projection. It checks every plan on arrival and the latest plan again at 20 Hz
(freshness of plan, localization and perception; distance and heading of the car from the plan; speed,
acceleration, curvature, lateral acceleration, jerk and position-vs-speed consistency; road bounds;
collision with constant-velocity objects over 3 s). The first failure latches a safe stop: braking ramped
at 30 m/s^3 to 6 m/s^2 along the last validated path. Offline, on the 240 recorded plan sequences: 0 false
vetoes in 52,800 plans, and 11 kinds of corrupted plans all detected. In Gazebo: 0 false vetoes in clean
runs (< 1 ms per check), and every injected fault (frozen planner, localization dropout and jump,
perception dropout, corrupted plan, plan beyond the limits) was caught in 0.03-0.8 s and stopped at
~6 m/s^2, ~5 % beyond the planned distance, without collision. The validator exposed two latent planner
bugs (a malformed braking fallback and a stale restart after it), and the campaign exposed a controller
gap: with localization dead it tracked a frozen pose and never stopped; fixed with a localization
watchdog. A planner that stops braking is caught by the consistency check; the collision check is
verified offline only. Details: docs/phase9_safety_design.md, docs/validation_log.md, docs/results/phase9_*.

## Building CasADi (needed from Phase 6)

`av_trajectory_optimization` needs CasADi with IPOPT in C++. It is not a ROS package; build it into
your home directory (no root needed; requires gfortran and system BLAS/LAPACK):

```bash
git clone --depth 1 --branch 3.8.2 https://github.com/casadi/casadi.git && mkdir casadi/build && cd casadi/build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/opt/casadi -DWITH_IPOPT=ON -DWITH_BUILD_IPOPT=ON \
  -DWITH_MUMPS=ON -DWITH_BUILD_MUMPS=ON -DWITH_BUILD_METIS=ON -DWITH_LAPACK=ON -DWITH_EXAMPLES=OFF
make -j8 && make install
echo 'export LD_LIBRARY_PATH=$HOME/opt/casadi/lib:$LD_LIBRARY_PATH' >> ~/.bashrc
```

If the bundled METIS download fails, build METIS from github.com/KarypisLab (GKlib + METIS) and point
CasADi to a folder containing both `metis.h` and `libmetis.so` via the `METIS` environment variable,
with `-DWITH_BUILD_METIS=OFF`; add METIS's `lib` folder to `LD_LIBRARY_PATH` too.

## License

Apache-2.0
