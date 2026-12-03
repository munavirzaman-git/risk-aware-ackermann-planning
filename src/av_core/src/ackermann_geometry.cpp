#include "av_core/ackermann_geometry.hpp"

#include <cmath>
#include <stdexcept>

namespace av_core
{

namespace
{
void checkGeometry(double steer, double wheelbase, double spacing)
{
  if (!(wheelbase > 0.0) || !(spacing > 0.0)) {
    throw std::invalid_argument("ackermann: wheelbase and pivot spacing/track must be > 0");
  }
  if (!(std::abs(steer) < M_PI_2)) {
    throw std::invalid_argument("ackermann: |steer| must be < pi/2");
  }
}
}  // namespace

SteerPair ackermannSteerAngles(double steer, double wheelbase, double pivot_spacing)
{
  checkGeometry(steer, wheelbase, pivot_spacing);
  const double t = std::tan(steer);
  const double half = 0.5 * pivot_spacing;
  const double den_left = wheelbase - half * t;
  const double den_right = wheelbase + half * t;
  if (den_left <= 0.0 || den_right <= 0.0) {
    throw std::invalid_argument("ackermann: steer too large, inner wheel would exceed 90 deg");
  }
  return SteerPair{std::atan(wheelbase * t / den_left), std::atan(wheelbase * t / den_right)};
}

WheelSpeedPair rearWheelSpeeds(
  double speed, double steer, double wheelbase, double track, double wheel_radius)
{
  checkGeometry(steer, wheelbase, track);
  if (!(wheel_radius > 0.0)) {
    throw std::invalid_argument("ackermann: wheel_radius must be > 0");
  }
  const double kappa = std::tan(steer) / wheelbase;
  const double half = 0.5 * track;
  return WheelSpeedPair{
    speed * (1.0 - half * kappa) / wheel_radius,
    speed * (1.0 + half * kappa) / wheel_radius};
}

WheelSpeedPair frontWheelSpeeds(
  double speed, double steer, double wheelbase, double track, double wheel_radius)
{
  checkGeometry(steer, wheelbase, track);
  if (!(wheel_radius > 0.0)) {
    throw std::invalid_argument("ackermann: wheel_radius must be > 0");
  }
  const double kappa = std::tan(steer) / wheelbase;
  const double half = 0.5 * track;
  const double lk = wheelbase * kappa;
  return WheelSpeedPair{
    speed * std::sqrt(lk * lk + (1.0 - half * kappa) * (1.0 - half * kappa)) / wheel_radius,
    speed * std::sqrt(lk * lk + (1.0 + half * kappa) * (1.0 + half * kappa)) / wheel_radius};
}

}  // namespace av_core
