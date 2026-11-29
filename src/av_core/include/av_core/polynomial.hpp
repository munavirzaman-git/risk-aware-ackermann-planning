#pragma once

#include <array>

namespace av_core
{

// Quintic x(t) on [0, T] meeting position, velocity and acceleration at both ends.
// Among all such curves it minimises integral of jerk^2 (Takahashi et al.; Werling et al. 2010).
class QuinticPolynomial
{
public:
  QuinticPolynomial(double x0, double v0, double a0, double x1, double v1, double a1, double T);
  double p(double t) const;
  double dp(double t) const;
  double ddp(double t) const;
  double dddp(double t) const;
  double duration() const {return T_;}
  // integral over [0, T] of (d3x/dt3)^2, exact
  double jerkSquaredIntegral() const;

private:
  std::array<double, 6> c_{};
  double T_;
};

// Quartic x(t) on [0, T]: position, velocity, acceleration at t = 0; velocity and acceleration at
// t = T (final position free) — the "velocity keeping" longitudinal profile.
class QuarticPolynomial
{
public:
  QuarticPolynomial(double x0, double v0, double a0, double v1, double a1, double T);
  double p(double t) const;
  double dp(double t) const;
  double ddp(double t) const;
  double dddp(double t) const;
  double duration() const {return T_;}
  double jerkSquaredIntegral() const;

private:
  std::array<double, 5> c_{};
  double T_;
};

}  // namespace av_core
