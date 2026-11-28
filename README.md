# Risk-Aware Adaptive Motion Planning and Trajectory Optimization for Autonomous Ackermann Vehicles

A modular autonomous-driving stack for a custom Ackermann-steered vehicle in **ROS 2 Jazzy** and
**Gazebo Harmonic**: Hybrid A* global planning, Frenet local planning, dynamic-obstacle prediction,
trajectory optimization, an independent trajectory validator and MPC tracking. The research
component is risk-aware planning under localization and obstacle-prediction uncertainty, evaluated
against fixed-margin baselines with repeated, recorded experiments.

> **Status:** work in progress. Phase 2 of 10 (vehicle simulation) is complete.
> Every number in this README comes from a logged run in [`docs/validation_log.md`](docs/validation_log.md).

## Roadmap

| Phase | Content | Status |
|---|---|---|
| 1 | Requirements, architecture, core library (`av_core`), interfaces | Done |
| 2 | Custom Ackermann vehicle in Gazebo, actuation, odometry, localization, TF | Done |
| 3 | Hybrid A* global planner | Next |
| 4 | Frenet local planner (static obstacles) | |
| 5 | Dynamic-obstacle prediction, spatiotemporal collision checking | |
| 6 | Trajectory optimization (CasADi) | |
| 7 | Risk-aware adaptive planning (research contribution) | |
| 8 | MPC tracking vs. Pure Pursuit / Stanley | |
| 9 | Full integration, validator, safe stop | |
| 10 | Benchmarking, documentation | |

## Architecture (current)

```
Gazebo Harmonic (truth)
 ├─ /joint_states, /vehicle/imu ──► wheel_odometry ──────► odom → base_link, /vehicle/odom
 ├─ /ground_truth/odom ──────────► localization_noise ──► map → odom, /localization/odom (+ covariance)
 └─ /vehicle/scan_front (2D LiDAR)
/control/ackermann_cmd ──► vehicle_interface ──► steering-joint angles, rear-wheel speeds ──► Gazebo
```

Planning and control (Phases 3–9) attach above `/localization/odom` and below `/control/ackermann_cmd`.

## Packages

| Package | Role |
|---|---|
| `av_core` | ROS-independent C++ library: kinematic bicycle model (RK4, actuator limits), footprint geometry (circle decomposition, separating-axis test), Ackermann geometry, SE(2) helpers, Gauss–Markov noise. Unit-tested with gtest. |
| `av_interfaces` | Custom messages: time-parameterized trajectories, predicted obstacles with covariance, vehicle capability. |
| `av_description` | URDF/Xacro of the vehicle, generated from the shared `vehicle_params.yaml`. |
| `av_vehicle_interface` | `AckermannDriveStamped` → per-wheel steering angles and rear-wheel speeds, enforcing the same limits as the planning model; brakes to a stop on command timeout. |
| `av_state_estimation` | Wheel/IMU odometry and ground-truth-plus-noise localization with separately configurable true noise and reported covariance. |
| `av_simulation` | Gazebo world, ROS–Gazebo bridge, launch files, RViz2 config, validation scripts. |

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

## Build and run

Requirements: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), `ros_gz`, `ackermann_msgs`.

```bash
mkdir -p ~/autonomous_vehicle_ws && cd ~/autonomous_vehicle_ws
git clone https://github.com/munavirzaman-git/risk-aware-ackermann-planning.git .
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test && colcon test-result --verbose
source install/setup.bash
ros2 launch av_simulation sim.launch.py
```

On machines with several network interfaces (Docker, VPN), Gazebo's processes may not discover each
other (empty GUI, `Timed out when getting world names`). Fix: `export GZ_IP=127.0.0.1`.

Drive manually:

```bash
ros2 topic pub -r 20 /control/ackermann_cmd ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {steering_angle: 0.2, speed: 2.0}}"
```

## Phase 2 validation

Scripts are in `av_simulation/scripts/`; full records in [`docs/validation_log.md`](docs/validation_log.md).

| Gate | Check | Result |
|---|---|---|
| 1 | Constant-steer circle (0.3 rad, 3.0 m/s, a_y ≈ 1.03 m/s²) vs. R = L / tan δ | R_fit 8.671 m vs. 8.728 m (−0.66 %), fit residual 0.015 m RMS |
| 2 | Steering step response (500 Hz setpoints) | peak 0.635 rad/s vs. 0.6 limit at 50 ms window; step timing within 1 %; geometry within 2.8 mrad |
| 3 | Wheel/IMU odometry drift over a 165.6 m course (ideal, noise-free gyro) | 0.332 m final (0.20 % of distance), yaw error +0.07° |
| 3 | Localization noise vs. configured σ_xy = 0.112 m | RMS 0.137 m (x), 0.098 m (y) |
| 4 | TF tree | complete: map → odom → base_link → chassis, wheels, sensors |
| 5 | LiDAR scan overlay in RViz2 | scan outlines a box placed ahead at the correct range |

Known limitation: Gazebo's contact model uses Coulomb friction, not a tire model, so behaviour near
the friction limit describes Gazebo rather than a real car. Dynamics-sensitive experiments will use
a separate dynamic-bicycle simulator.

## License

Apache-2.0
