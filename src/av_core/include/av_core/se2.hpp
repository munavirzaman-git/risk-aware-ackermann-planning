#pragma once

namespace av_core
{

// Planar pose (x, y, yaw). compose(a, b) = a (+) b : pose b expressed in frame a,
// mapped into a's parent frame. Used for TF arithmetic (map->odom) and odometry.
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

Pose2 compose(const Pose2 & a, const Pose2 & b);
Pose2 inverse(const Pose2 & a);

// Exact motion for constant forward speed v and yaw rate omega over dt (a circular arc;
// a straight line when omega ~ 0). Exact for piecewise-constant (v, omega), unlike Euler.
Pose2 integrateArc(const Pose2 & p, double v, double omega, double dt);

}  // namespace av_core
