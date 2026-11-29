#include "av_core/polynomial.hpp"

#include <stdexcept>

namespace av_core
{

QuinticPolynomial::QuinticPolynomial(
  double x0, double v0, double a0, double x1, double v1, double a1, double T)
: T_(T)
{
  if (!(T > 0.0)) {
    throw std::invalid_argument("QuinticPolynomial: T must be > 0");
  }
  const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  const double h = x1 - x0;
  c_[0] = x0;
  c_[1] = v0;
  c_[2] = 0.5 * a0;
  c_[3] = (20.0 * h - (8.0 * v1 + 12.0 * v0) * T - (3.0 * a0 - a1) * T2) / (2.0 * T3);
  c_[4] = (-30.0 * h + (14.0 * v1 + 16.0 * v0) * T + (3.0 * a0 - 2.0 * a1) * T2) / (2.0 * T4);
  c_[5] = (12.0 * h - 6.0 * (v1 + v0) * T + (a1 - a0) * T2) / (2.0 * T5);
}

double QuinticPolynomial::p(double t) const
{
  return c_[0] + t * (c_[1] + t * (c_[2] + t * (c_[3] + t * (c_[4] + t * c_[5]))));
}
double QuinticPolynomial::dp(double t) const
{
  return c_[1] + t * (2.0 * c_[2] + t * (3.0 * c_[3] + t * (4.0 * c_[4] + t * 5.0 * c_[5])));
}
double QuinticPolynomial::ddp(double t) const
{
  return 2.0 * c_[2] + t * (6.0 * c_[3] + t * (12.0 * c_[4] + t * 20.0 * c_[5]));
}
double QuinticPolynomial::dddp(double t) const
{
  return 6.0 * c_[3] + t * (24.0 * c_[4] + t * 60.0 * c_[5]);
}
double QuinticPolynomial::jerkSquaredIntegral() const
{
  // j(t) = A + B t + C t^2 with A = 6 c3, B = 24 c4, C = 60 c5
  const double A = 6.0 * c_[3], B = 24.0 * c_[4], C = 60.0 * c_[5], T = T_;
  return A * A * T + A * B * T * T + (B * B + 2.0 * A * C) * T * T * T / 3.0 +
         B * C * T * T * T * T / 2.0 + C * C * T * T * T * T * T / 5.0;
}

QuarticPolynomial::QuarticPolynomial(double x0, double v0, double a0, double v1, double a1, double T)
: T_(T)
{
  if (!(T > 0.0)) {
    throw std::invalid_argument("QuarticPolynomial: T must be > 0");
  }
  const double A = v1 - v0 - a0 * T, B = a1 - a0;
  c_[0] = x0;
  c_[1] = v0;
  c_[2] = 0.5 * a0;
  c_[3] = (3.0 * A - B * T) / (3.0 * T * T);
  c_[4] = (B * T - 2.0 * A) / (4.0 * T * T * T);
}

double QuarticPolynomial::p(double t) const
{
  return c_[0] + t * (c_[1] + t * (c_[2] + t * (c_[3] + t * c_[4])));
}
double QuarticPolynomial::dp(double t) const
{
  return c_[1] + t * (2.0 * c_[2] + t * (3.0 * c_[3] + t * 4.0 * c_[4]));
}
double QuarticPolynomial::ddp(double t) const
{
  return 2.0 * c_[2] + t * (6.0 * c_[3] + t * 12.0 * c_[4]);
}
double QuarticPolynomial::dddp(double t) const
{
  return 6.0 * c_[3] + t * 24.0 * c_[4];
}
double QuarticPolynomial::jerkSquaredIntegral() const
{
  const double A = 6.0 * c_[3], B = 24.0 * c_[4], T = T_;
  return A * A * T + A * B * T * T + B * B * T * T * T / 3.0;
}

}  // namespace av_core
