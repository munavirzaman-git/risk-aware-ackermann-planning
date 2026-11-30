#pragma once

#include <cmath>
#include <optional>
#include <vector>

namespace av_control
{

// Pure Pursuit at the rear axle (Coulter, 1992). For a lookahead point at distance Ld whose bearing
// in the vehicle frame is alpha, the arc through the rear axle and that point has curvature
// kappa = 2 sin(alpha) / Ld, so the bicycle steering angle is delta = atan(L * kappa).
// The rear axle is this project's reference point, so the geometry is exact (no offset terms).
struct PathSample
{
  double t{0.0};   // time since trajectory start [s]
  double x{0.0};
  double y{0.0};
  double v{0.0};
};

struct PurePursuitConfig
{
  double lookahead_time{0.8};   // Ld = clamp(lookahead_time * v + lookahead_min, min, max)
  double lookahead_min{3.0};    // [m]
  double lookahead_max{15.0};   // [m]
  double speed_preview{0.2};    // [s] read the speed profile this far ahead (actuator lag)
};

struct PurePursuitCommand
{
  double steer{0.0};       // [rad], bicycle-equivalent
  double speed{0.0};       // [m/s]
  double cross_track{0.0}; // [m] signed distance to the path (left positive), for monitoring
  double lookahead{0.0};   // [m]
};

// pose: rear axle (x, y, yaw); path: densely sampled trajectory; tau: time since trajectory start.
std::optional<PurePursuitCommand> purePursuit(
  double x, double y, double yaw, double v, double tau, const std::vector<PathSample> & path,
  double wheelbase, double max_steer, const PurePursuitConfig & cfg);

}  // namespace av_control
