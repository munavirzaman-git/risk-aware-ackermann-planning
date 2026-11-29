#include "av_core/frenet.hpp"

#include <cmath>
#include <stdexcept>

#include "av_core/kinematic_bicycle.hpp"  // normalizeAngle

namespace av_core
{

namespace
{
constexpr double kEps = 1e-6;
}

FrenetState cartesianToFrenet(const RefPoint & r, const CartesianState & c)
{
  const double cr = std::cos(r.theta), sr = std::sin(r.theta);
  const double dx = c.x - r.x, dy = c.y - r.y;
  FrenetState f;
  f.s = r.s;
  f.d = -sr * dx + cr * dy;
  const double one_minus_kd = 1.0 - r.kappa * f.d;
  const double dtheta = normalizeAngle(c.theta - r.theta);
  const double cos_dt = std::cos(dtheta);
  if (one_minus_kd <= kEps || cos_dt <= kEps) {
    throw std::domain_error("cartesianToFrenet: state at a Frenet singularity");
  }
  const double tan_dt = std::tan(dtheta);
  f.d_p = one_minus_kd * tan_dt;
  const double kr_d_p = r.dkappa * f.d + r.kappa * f.d_p;
  f.d_pp = -kr_d_p * tan_dt +
    one_minus_kd / (cos_dt * cos_dt) * (c.kappa * one_minus_kd / cos_dt - r.kappa);
  f.s_d = c.v * cos_dt / one_minus_kd;
  const double dtheta_p = one_minus_kd / cos_dt * c.kappa - r.kappa;
  f.s_dd = (c.a * cos_dt - f.s_d * f.s_d * (f.d_p * dtheta_p - kr_d_p)) / one_minus_kd;
  return f;
}

CartesianState frenetToCartesian(const RefPoint & r, const FrenetState & f)
{
  const double cr = std::cos(r.theta), sr = std::sin(r.theta);
  const double one_minus_kd = 1.0 - r.kappa * f.d;
  if (one_minus_kd <= kEps) {
    throw std::domain_error("frenetToCartesian: state at a Frenet singularity");
  }
  CartesianState c;
  c.x = r.x - sr * f.d;
  c.y = r.y + cr * f.d;
  const double dtheta = std::atan2(f.d_p, one_minus_kd);
  const double cos_dt = std::cos(dtheta), tan_dt = std::tan(dtheta);
  c.theta = normalizeAngle(dtheta + r.theta);
  const double kr_d_p = r.dkappa * f.d + r.kappa * f.d_p;
  c.kappa = (((f.d_pp + kr_d_p * tan_dt) * cos_dt * cos_dt) / one_minus_kd + r.kappa) *
    cos_dt / one_minus_kd;
  const double d_dot = f.d_p * f.s_d;
  c.v = std::sqrt(one_minus_kd * one_minus_kd * f.s_d * f.s_d + d_dot * d_dot);
  const double dtheta_p = one_minus_kd / cos_dt * c.kappa - r.kappa;
  c.a = f.s_dd * one_minus_kd / cos_dt +
    f.s_d * f.s_d / cos_dt * (f.d_p * dtheta_p - kr_d_p);
  return c;
}

void lateralTimeToSpatial(double s_d, double s_dd, double d_d, double d_dd, double & d_p, double & d_pp)
{
  if (!(s_d > 0.0)) {
    throw std::domain_error("lateralTimeToSpatial: s_dot must be > 0");
  }
  d_p = d_d / s_d;
  d_pp = (d_dd - d_p * s_dd) / (s_d * s_d);
}

}  // namespace av_core
