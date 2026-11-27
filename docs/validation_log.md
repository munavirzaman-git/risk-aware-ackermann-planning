# Validation log

## Phase 2 — Vehicle simulation (2026-11-27, Gazebo Sim 8.15, ROS 2 Jazzy)

| Gate | Test | Result |
|---|---|---|
| 1 | Circle test, steer 0.3 rad, 3.0 m/s (a_y ≈ 1.03 m/s²) | R_fit = 8.671 m, R_pred = 8.728 m, error = −0.66 %, fit residual 0.015 m RMS — PASS |
| 3 | Odometry drift, 165.6 m course, IMU yaw (ideal gyro) | final 0.332 m (0.20 %), max 0.359 m, yaw +0.07 deg |
| 3 | Localization noise, configured sigma_xy 0.112 m | RMS x 0.137 m, y 0.098 m |
| 4 | TF tree (view_frames) | PASS — map→odom→base_link + all child frames; map→odom_gt |
| 5 | Scan overlay in RViz2 | ? |
