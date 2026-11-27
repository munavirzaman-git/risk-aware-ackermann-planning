#include "av_core/kinematic_bicycle.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace av_core
{

double normalizeAngle(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle <= 0.0) {
    angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

KinematicBicycle::KinematicBicycle(const VehicleParams & params)
: params_(params)
{
  params_.validate();
}

KinematicBicycle::StateVector KinematicBicycle::toVector(const KinematicState & s)
{
  StateVector v;
  v << s.x, s.y, s.yaw, s.v, s.steer;
  return v;
}

KinematicState KinematicBicycle::fromVector(const StateVector & v)
{
  return KinematicState{v(0), v(1), v(2), v(3), v(4)};
}

KinematicInput KinematicBicycle::saturate(const StateVector & s, const KinematicInput & u) const
{
  const auto & p = params_;
  KinematicInput out;

  out.steer_rate = std::clamp(u.steer_rate, -p.max_steer_rate, p.max_steer_rate);
  const double steer = s(4);
  if ((steer >= p.max_steer && out.steer_rate > 0.0) ||
    (steer <= -p.max_steer && out.steer_rate < 0.0))
  {
    out.steer_rate = 0.0;
  }

  out.accel = std::clamp(u.accel, -p.max_decel, p.max_accel);
  const double v = s(3);
  if ((v >= p.max_speed && out.accel > 0.0) ||
    (v <= -p.max_reverse_speed && out.accel < 0.0))
  {
    out.accel = 0.0;
  }
  return out;
}

KinematicBicycle::StateVector KinematicBicycle::derivative(
  const StateVector & s, const KinematicInput & u) const
{
  const KinematicInput us = saturate(s, u);
  StateVector d;
  d(0) = s(3) * std::cos(s(2));
  d(1) = s(3) * std::sin(s(2));
  d(2) = s(3) * std::tan(s(4)) / params_.wheelbase;
  d(3) = us.accel;
  d(4) = us.steer_rate;
  return d;
}

KinematicState KinematicBicycle::step(
  const KinematicState & s, const KinematicInput & u, double dt) const
{
  if (!(dt > 0.0) || !std::isfinite(dt)) {
    throw std::invalid_argument("KinematicBicycle::step: dt must be finite and > 0");
  }
  const StateVector x0 = toVector(s);
  const StateVector k1 = derivative(x0, u);
  const StateVector k2 = derivative(x0 + 0.5 * dt * k1, u);
  const StateVector k3 = derivative(x0 + 0.5 * dt * k2, u);
  const StateVector k4 = derivative(x0 + dt * k3, u);
  StateVector x1 = x0 + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

  // Projection removes overshoot when a limit is reached inside a step.
  x1(2) = normalizeAngle(x1(2));
  x1(3) = std::clamp(x1(3), -params_.max_reverse_speed, params_.max_speed);
  x1(4) = std::clamp(x1(4), -params_.max_steer, params_.max_steer);
  return fromVector(x1);
}

KinematicState KinematicBicycle::propagate(
  const KinematicState & s, const KinematicInput & u,
  double duration, double max_dt) const
{
  if (duration < 0.0 || !(max_dt > 0.0)) {
    throw std::invalid_argument("KinematicBicycle::propagate: need duration >= 0, max_dt > 0");
  }
  if (duration == 0.0) {
    return s;
  }
  const int n = static_cast<int>(std::ceil(duration / max_dt - 1e-12));
  const double h = duration / n;
  KinematicState out = s;
  for (int i = 0; i < n; ++i) {
    out = step(out, u, h);
  }
  return out;
}

}  // namespace av_core
