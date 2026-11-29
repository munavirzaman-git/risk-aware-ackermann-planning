#pragma once

#include "av_core/reference_path.hpp"

namespace av_core
{

// Frenet state with lateral motion expressed in ARC LENGTH (d' = dd/ds), the standard form of
// Werling et al. (2010) / Apollo. Time-domain lateral rates convert with lateralTimeToSpatial().
struct FrenetState
{
  double s{0.0};
  double s_d{0.0};    // ds/dt [m/s]
  double s_dd{0.0};   // d2s/dt2 [m/s^2]
  double d{0.0};      // lateral offset, positive left [m]
  double d_p{0.0};    // dd/ds [-]
  double d_pp{0.0};   // d2d/ds2 [1/m]
};

struct CartesianState
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};  // heading [rad]
  double kappa{0.0};  // path curvature [1/m]
  double v{0.0};      // speed >= 0 (forward driving) [m/s]
  double a{0.0};      // tangential acceleration [m/s^2]
};

// Exact conversions. `ref` must be the reference point at the state's arc length (for
// cartesianToFrenet: the projection of (x, y)). Both throw std::domain_error near the
// singularities: 1 - kappa_r * d <= 1e-6 (at/beyond the centre of curvature) or a heading
// difference of 90 deg or more to the reference (not "driving along the road").
FrenetState cartesianToFrenet(const RefPoint & ref, const CartesianState & c);
CartesianState frenetToCartesian(const RefPoint & ref, const FrenetState & f);

// d_dot, d_ddot (time domain) -> d', d'' (arc-length domain):  d' = d_dot / s_dot,
// d'' = (d_ddot - d' s_ddot) / s_dot^2. Requires s_dot > 0.
void lateralTimeToSpatial(double s_d, double s_dd, double d_d, double d_dd, double & d_p, double & d_pp);

}  // namespace av_core
