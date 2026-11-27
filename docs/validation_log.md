# Validation log

## Phase 2 — Vehicle simulation (2026-11-27, Gazebo Sim 8.15, ROS 2 Jazzy)

| Gate | Test | Result |
|---|---|---|
| 1 | Circle test, steer 0.3 rad, 3.0 m/s | R_fit = ? m, R_pred = 8.728 m, error = ? % |
| 3 | Odometry drift, 165.6 m course, IMU yaw (ideal gyro) | final 0.332 m (0.20 %), max 0.359 m, yaw +0.07 deg |
| 3 | Localization noise, configured sigma_xy 0.112 m | RMS x 0.137 m, y 0.098 m |
| 4 | TF tree (view_frames) | ? |
| 5 | Scan overlay in RViz2 | ? |
