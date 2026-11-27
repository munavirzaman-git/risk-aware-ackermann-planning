#pragma once

#include <cmath>
#include <cstdint>
#include <random>

namespace av_core
{

// First-order Gauss-Markov process with stationary std-dev sigma and correlation time tau:
//   x_{k+1} = a x_k + sigma sqrt(1 - a^2) w_k,   a = exp(-dt / tau),   w_k ~ N(0, 1).
// Exact discretisation, so the stationary variance is sigma^2 for ANY dt.
// tau <= 0 gives white noise. Starts in the stationary distribution (no warm-up bias).
// Use: slowly varying localization bias (correlated errors are what hurt a planner;
// white noise averages out over a planning horizon).
class GaussMarkov
{
public:
  GaussMarkov(double sigma, double tau, std::uint32_t seed)
  : sigma_(sigma), tau_(tau), rng_(seed)
  {
    x_ = sigma_ * normal_(rng_);
  }

  double step(double dt)
  {
    if (tau_ <= 0.0) {
      x_ = sigma_ * normal_(rng_);
    } else if (dt > 0.0) {
      const double a = std::exp(-dt / tau_);
      x_ = a * x_ + sigma_ * std::sqrt(1.0 - a * a) * normal_(rng_);
    }
    return x_;
  }

  double value() const {return x_;}

private:
  double sigma_;
  double tau_;
  double x_{0.0};
  std::mt19937 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace av_core
