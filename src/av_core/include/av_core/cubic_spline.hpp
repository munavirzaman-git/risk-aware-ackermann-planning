#pragma once

#include <vector>

namespace av_core
{

// Natural cubic spline y(t) through (t_i, y_i), t strictly increasing, >= 2 points.
// C2-continuous; second derivative zero at both ends. Evaluation clamps t to [t_0, t_n].
class CubicSpline1D
{
public:
  CubicSpline1D() = default;
  CubicSpline1D(const std::vector<double> & t, const std::vector<double> & y);

  double value(double t) const;
  double d1(double t) const;
  double d2(double t) const;
  double d3(double t) const;

  double tMin() const {return t_.front();}
  double tMax() const {return t_.back();}
  const std::vector<double> & knots() const {return t_;}

private:
  std::size_t segment(double t) const;
  std::vector<double> t_, y_, m_;  // m_ = second derivatives at the knots
};

}  // namespace av_core
