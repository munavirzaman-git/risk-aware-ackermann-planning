#include "av_core/se2.hpp"

#include <cmath>

#include "av_core/kinematic_bicycle.hpp"  // normalizeAngle

namespace av_core
{

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, normalizeAngle(a.yaw + b.yaw)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2{-c * a.x - s * a.y, s * a.x - c * a.y, normalizeAngle(-a.yaw)};
}

Pose2 integrateArc(const Pose2 & p, double v, double omega, double dt)
{
  const double dpsi = omega * dt;
  Pose2 out = p;
  if (std::abs(dpsi) < 1e-9) {
    out.x += v * dt * std::cos(p.yaw + 0.5 * dpsi);
    out.y += v * dt * std::sin(p.yaw + 0.5 * dpsi);
  } else {
    const double r = v / omega;
    out.x += r * (std::sin(p.yaw + dpsi) - std::sin(p.yaw));
    out.y += r * (std::cos(p.yaw) - std::cos(p.yaw + dpsi));
  }
  out.yaw = normalizeAngle(p.yaw + dpsi);
  return out;
}

}  // namespace av_core
