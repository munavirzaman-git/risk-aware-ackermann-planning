# One sample of a time-parameterized trajectory.
# Pose is the REAR-AXLE CENTRE, expressed in Trajectory.header.frame_id.
float64 t           # time since Trajectory.header.stamp [s]
float64 s           # arc length along this trajectory [m]
float64 x           # [m]
float64 y           # [m]
float64 yaw         # [rad]
float64 v           # longitudinal speed [m/s], negative = reverse
float64 a           # longitudinal acceleration [m/s^2]
float64 curvature   # [1/m]
float64 steer       # bicycle-equivalent front road-wheel angle [rad]
float64 steer_rate  # [rad/s]
