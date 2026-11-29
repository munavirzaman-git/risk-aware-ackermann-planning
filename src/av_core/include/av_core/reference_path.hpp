#pragma once

#include <vector>

#include <Eigen/Core>

#include "av_core/cubic_spline.hpp"

namespace av_core
{

struct RefPoint
{
  double s{0.0};       // arc length [m]
  double x{0.0};
  double y{0.0};
  double theta{0.0};   // tangent heading [rad]
  double kappa{0.0};   // curvature [1/m], positive = turning left
  double dkappa{0.0};  // d kappa / ds [1/m^2]
};

// C2 reference curve (e.g. a lane centreline) through waypoints.
// x(u), y(u) are natural cubic splines in the chord-length parameter u. Heading, curvature and
// its derivative are computed from the parametric derivatives (curvature does not depend on the
// parametrisation), and s is the TRUE arc length, integrated with 5-point Gauss-Legendre
// quadrature; s -> u is inverted with Newton's method. Queries outside [0, length] are clamped.
class ReferencePath
{
public:
  explicit ReferencePath(const std::vector<Eigen::Vector2d> & waypoints);

  double length() const {return knot_s_.back();}
  RefPoint at(double s) const;

  // Arc length of the point on the curve closest to (x, y). With s_hint >= 0 and window > 0 the
  // search is restricted to [s_hint - window, s_hint + window] (needed where the road passes close
  // to itself); otherwise the whole curve is searched. Coarse sampling, then Newton refinement.
  double project(double x, double y, double s_hint = -1.0, double window = -1.0) const;

private:
  double uOfS(double s) const;
  double arcLength(double u0, double u1) const;    // within one or more segments
  RefPoint atU(double u, double s) const;

  CubicSpline1D sx_, sy_;
  std::vector<double> knot_u_, knot_s_;
};

}  // namespace av_core
