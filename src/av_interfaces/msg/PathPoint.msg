# One sample of a geometric global path (no timing). Pose = rear-axle centre.
float64 x
float64 y
float64 yaw
float64 curvature   # steering curvature [1/m], yaw_rate = v * curvature
float64 s           # distance along the path [m]
int8 direction      # +1 forward, -1 reverse
