#include "av_risk/chance_constraint.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace av_risk
{

double inverseNormalCdf(double p)
{
  if (!(p > 0.0 && p < 1.0)) {
    throw std::domain_error("inverseNormalCdf: p must be in (0, 1)");
  }
  // Acklam's rational approximation (relative error < 1.2e-9) ...
  static const double a[] = {-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02,
    1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00};
  static const double b[] = {-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02,
    6.680131188771972e+01, -1.328068155288572e+01};
  static const double c[] = {-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00,
    -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00};
  static const double d[] = {7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00,
    3.754408661907416e+00};
  const double pl = 0.02425;
  double x;
  if (p < pl) {
    const double q = std::sqrt(-2.0 * std::log(p));
    x = (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) /
      ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1.0);
  } else if (p <= 1.0 - pl) {
    const double q = p - 0.5, r = q * q;
    x = (((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q /
      (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1.0);
  } else {
    const double q = std::sqrt(-2.0 * std::log(1.0 - p));
    x = -(((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) /
      ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1.0);
  }
  // ... refined by one Halley step on Phi(x) - p (machine precision).
  const double e = 0.5 * std::erfc(-x / std::sqrt(2.0)) - p;
  const double u = e * std::sqrt(2.0 * M_PI) * std::exp(0.5 * x * x);
  return x - u / (1.0 + 0.5 * x * u);
}

double kappa(double eps)
{
  return inverseNormalCdf(1.0 - eps);
}

double directionalSigma(const Eigen::Matrix2d & cov, const Eigen::Vector2d & n)
{
  const double len = n.norm();
  if (!(len > 0.0)) {
    throw std::invalid_argument("directionalSigma: zero direction");
  }
  const Eigen::Vector2d u = n / len;
  return std::sqrt(std::max(0.0, u.dot(cov * u)));
}

double chanceMargin(double eps, const Eigen::Matrix2d & cov, const Eigen::Vector2d & n)
{
  return kappa(eps) * directionalSigma(cov, n);
}

double perStepRisk(double eps_total, int steps)
{
  if (steps < 1 || !(eps_total > 0.0 && eps_total < 1.0)) {
    throw std::invalid_argument("perStepRisk: need steps >= 1 and eps in (0, 1)");
  }
  return eps_total / steps;
}

double rssDistance(double v_r, double v_f, double rho, double a_max, double b_min, double b_max)
{
  if (!(b_min > 0.0 && b_max > 0.0 && rho >= 0.0)) {
    throw std::invalid_argument("rssDistance: need b_min, b_max > 0 and rho >= 0");
  }
  v_r = std::max(0.0, v_r);
  v_f = std::max(0.0, v_f);
  const double v_rho = v_r + rho * a_max;
  return std::max(0.0, v_r * rho + 0.5 * a_max * rho * rho + v_rho * v_rho / (2.0 * b_min) -
           v_f * v_f / (2.0 * b_max));
}

Eigen::Matrix2d EgoUncertainty::covariance(double yaw) const
{
  Eigen::Matrix2d R;
  R << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
  Eigen::Matrix2d track = Eigen::Matrix2d::Zero();
  track(0, 0) = sigma_track_lon * sigma_track_lon;
  track(1, 1) = sigma_track_lat * sigma_track_lat;
  return sigma_loc * sigma_loc * Eigen::Matrix2d::Identity() + R * track * R.transpose();
}

CovarianceCalibration::CovarianceCalibration(
  std::vector<double> horizons, std::vector<double> c_lon, std::vector<double> c_lat)
: h_(std::move(horizons)), c_lon_(std::move(c_lon)), c_lat_(std::move(c_lat))
{
  if (h_.empty() || h_.size() != c_lon_.size() || h_.size() != c_lat_.size()) {
    throw std::invalid_argument("CovarianceCalibration: sizes differ");
  }
}

CovarianceCalibration CovarianceCalibration::fit(
  const std::vector<double> & horizons, const std::vector<std::vector<double>> & z2_lon,
  const std::vector<std::vector<double>> & z2_lat, double q)
{
  const double k = inverseNormalCdf(0.5 * (1.0 + q));
  const double chi2_1 = k * k;
  auto quant = [q](std::vector<double> v) {
      if (v.empty()) {
        throw std::invalid_argument("CovarianceCalibration::fit: no samples");
      }
      std::sort(v.begin(), v.end());
      return v[std::min(v.size() - 1, static_cast<std::size_t>(q * (v.size() - 1)))];
    };
  std::vector<double> cl, ct;
  for (std::size_t i = 0; i < horizons.size(); ++i) {
    cl.push_back(quant(z2_lon.at(i)) / chi2_1);
    ct.push_back(quant(z2_lat.at(i)) / chi2_1);
  }
  return CovarianceCalibration(horizons, cl, ct);
}

double CovarianceCalibration::interp(const std::vector<double> & h, const std::vector<double> & c, double t)
{
  if (h.empty()) {
    return 1.0;
  }
  if (t <= h.front()) {
    return c.front();
  }
  if (t >= h.back()) {
    return c.back();
  }
  const auto it = std::upper_bound(h.begin(), h.end(), t);
  const std::size_t i = static_cast<std::size_t>(it - h.begin());
  const double w = (t - h[i - 1]) / (h[i] - h[i - 1]);
  return c[i - 1] + w * (c[i] - c[i - 1]);
}

double CovarianceCalibration::scaleLon(double t) const {return interp(h_, c_lon_, t);}
double CovarianceCalibration::scaleLat(double t) const {return interp(h_, c_lat_, t);}

Eigen::Matrix2d CovarianceCalibration::apply(const Eigen::Matrix2d & cov, double t, double motion_yaw) const
{
  if (h_.empty()) {
    return cov;
  }
  Eigen::Matrix2d R;
  R << std::cos(motion_yaw), -std::sin(motion_yaw), std::sin(motion_yaw), std::cos(motion_yaw);
  const Eigen::Matrix2d S = Eigen::Vector2d(std::sqrt(scaleLon(t)), std::sqrt(scaleLat(t))).asDiagonal();
  return R * S * (R.transpose() * cov * R) * S * R.transpose();
}

}  // namespace av_risk
