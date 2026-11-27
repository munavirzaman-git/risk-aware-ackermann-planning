# header.stamp    : time origin of points[i].t
# header.frame_id : planning frame (e.g. "map")
std_msgs/Header header

# The controller must not follow this trajectory after header.stamp + valid_for.
# Past that point it is stale and the controller switches to the safe-stop trajectory.
builtin_interfaces/Duration valid_for

uint32 plan_id      # monotonically increasing per producer
string source       # "frenet", "trajopt", "safe_stop", ...
TrajectoryPoint[] points
