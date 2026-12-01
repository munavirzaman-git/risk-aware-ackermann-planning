#pragma once

#include <vector>

#include <Eigen/Dense>

namespace av_risk
{

// Linearised chance constraints for collision avoidance (Blackmore et al. 2011; Zhu & Alonso-Mora
// 2019). With the relative position r = p_ego - p_obs ~ N(mu, Sigma) and the unit direction n from
// the obstacle to the ego,
//   P(n . r < d_geom) <= eps   <=>   n . mu - d_geom >= kappa(eps) * sqrt(n^T Sigma n),
// kappa(eps) = Phi^-1(1 - eps). The half-plane {n . r < d_geom} contains the disc {|r| < d_geom}, so
// the actual collision probability of two circles is at most eps (conservative).

double inverseNormalCdf(double p);   // Phi^-1(p), p in (0, 1); Acklam + one Halley step (~1e-15)
double kappa(double eps);            // Phi^-1(1 - eps)
double directionalSigma(const Eigen::Matrix2d & cov, const Eigen::Vector2d & n);   // n normalised
// Extra clearance needed beyond the geometric one: kappa(eps) * directionalSigma(cov, n).
double chanceMargin(double eps, const Eigen::Matrix2d & cov, const Eigen::Vector2d & n);
// Risk allocation over a horizon (Boole's inequality): eps_step = eps_total / steps keeps the
// probability of ANY violation over the steps at or below eps_total, whatever their correlation.
double perStepRisk(double eps_total, int steps);

// RSS minimum safe longitudinal distance (Shalev-Shwartz, Shammah, Shashua 2017): the rear vehicle
// (speed v_r) may accelerate at a_max during its response time rho, then brakes at least b_min; the
// front vehicle (speed v_f) may brake at up to b_max at any moment. A physical bound on manoeuvre
// ONSET (a lead starting to brake), which no prediction from present evidence can anticipate.
double rssDistance(double v_r, double v_f, double rho, double a_max, double b_min, double b_max);

// Ego position uncertainty: localisation (isotropic) + tracking error (along / across the heading).
struct EgoUncertainty
{
  double sigma_loc{0.112};        // [m] localisation (Phase 2 noise model)
  double sigma_track_lon{0.15};   // [m] tracking error along the heading
  double sigma_track_lat{0.15};   // [m] tracking error across the heading (Gazebo CTE ~0.10-0.22 m RMS)
  Eigen::Matrix2d covariance(double yaw) const;
};

// Per-horizon calibration of predicted position covariances, separately ALONG and ACROSS the
// direction of motion (prediction errors are directional: braking -> along, lane change -> across).
//   cov_calibrated = R diag(sqrt(c_lon), sqrt(c_lat)) R^T cov R diag(...) R^T   (R: motion frame)
// Factors are fitted so that a chosen tail quantile q of the normalised errors is covered:
//   c(h) = quantile_q(e_h^2 / sigma_h^2) / chi2_1(q),  chi2_1(q) = Phi^-1((1 + q) / 2)^2.
class CovarianceCalibration
{
public:
  CovarianceCalibration() = default;   // identity (no scaling)
  CovarianceCalibration(std::vector<double> horizons, std::vector<double> c_lon, std::vector<double> c_lat);

  // samples[h]: normalised squared errors (e^2 / sigma^2) at horizons[h], along and across.
  static CovarianceCalibration fit(
    const std::vector<double> & horizons, const std::vector<std::vector<double>> & z2_lon,
    const std::vector<std::vector<double>> & z2_lat, double q);

  double scaleLon(double t) const;   // linear interpolation, clamped; t <= first horizon -> first
  double scaleLat(double t) const;
  Eigen::Matrix2d apply(const Eigen::Matrix2d & cov, double t, double motion_yaw) const;
  const std::vector<double> & horizons() const {return h_;}

private:
  static double interp(const std::vector<double> & h, const std::vector<double> & c, double t);
  std::vector<double> h_, c_lon_, c_lat_;
};

}  // namespace av_risk
