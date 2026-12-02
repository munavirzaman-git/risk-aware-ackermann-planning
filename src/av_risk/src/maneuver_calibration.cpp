#include "av_risk/maneuver_calibration.hpp"

#include <cmath>
#include <limits>

namespace av_risk
{

ManeuverEvidence detectManeuver(
  const av_prediction::KalmanTracker & cv, const av_prediction::KalmanTracker & ca, double road_yaw,
  double gate)
{
  ManeuverEvidence ev;
  // along the CV velocity (falls back to the road direction when nearly stopped)
  const Eigen::Vector2d v(cv.state()(2), cv.state()(3));
  const Eigen::Vector2d t = v.norm() > 0.5 ? Eigen::Vector2d(v / v.norm()) :
    Eigen::Vector2d(std::cos(road_yaw), std::sin(road_yaw));
  if (ca.initialised() && ca.dim() == 6) {
    const Eigen::Vector2d a(ca.state()(4), ca.state()(5));
    const Eigen::Matrix2d Pa = ca.covariance().block<2, 2>(4, 4);
    ev.a_lon = a.dot(t);
    ev.a_lon_std = std::sqrt(std::max(0.0, t.dot(Pa * t)));
    ev.lon = std::abs(ev.a_lon) > gate * ev.a_lon_std;
  }
  const Eigen::Vector2d n(-std::sin(road_yaw), std::cos(road_yaw));
  const Eigen::Matrix2d Pv = cv.covariance().block<2, 2>(2, 2);
  ev.v_lat = v.dot(n);
  ev.v_lat_std = std::sqrt(std::max(0.0, n.dot(Pv * n)));
  ev.lat = std::abs(ev.v_lat) > gate * ev.v_lat_std;
  return ev;
}

double ManeuverCalibration::lateralCap(double t) const
{
  if (cap_.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (t <= cap_h_.front()) {
    return cap_.front();
  }
  if (t >= cap_h_.back()) {
    return cap_.back();
  }
  std::size_t i = 1;
  while (cap_h_[i] < t) {
    ++i;
  }
  const double w = (t - cap_h_[i - 1]) / (cap_h_[i] - cap_h_[i - 1]);
  return cap_[i - 1] + w * (cap_[i] - cap_[i - 1]);
}

ManeuverCalibration ManeuverCalibration::fit(
  const std::vector<double> & horizons, const std::vector<std::vector<double>> (&z2_lon)[2],
  const std::vector<std::vector<double>> (&z2_lat)[2], double q)
{
  ManeuverCalibration m;
  for (int r = 0; r < 2; ++r) {
    m.cal_[r] = CovarianceCalibration::fit(horizons, z2_lon[r], z2_lat[r], q);
  }
  return m;
}

ManeuverCalibration ManeuverCalibration::fromScales(
  const std::vector<double> & horizons, const std::vector<double> & steady_lon,
  const std::vector<double> & steady_lat, const std::vector<double> & man_lon,
  const std::vector<double> & man_lat, const std::vector<double> & lat_cap)
{
  ManeuverCalibration m;
  m.cal_[0] = CovarianceCalibration(horizons, steady_lon, steady_lat);
  m.cal_[1] = CovarianceCalibration(horizons, man_lon, man_lat);
  if (!lat_cap.empty()) {
    m.setLateralCap(horizons, lat_cap);
  }
  return m;
}

Eigen::Matrix2d ManeuverCalibration::apply(
  const Eigen::Matrix2d & cov, double t, double motion_yaw, const ManeuverEvidence & ev) const
{
  Eigen::Matrix2d R;
  R << std::cos(motion_yaw), -std::sin(motion_yaw), std::sin(motion_yaw), std::cos(motion_yaw);
  const Eigen::Matrix2d S = Eigen::Vector2d(std::sqrt(scaleLon(t, ev.lon)), std::sqrt(scaleLat(t, ev.lat))).asDiagonal();
  Eigen::Matrix2d M = S * (R.transpose() * cov * R) * S;   // motion frame: (along, across)
  const double cap = lateralCap(t);
  if (!ev.lat && std::isfinite(cap) && M(1, 1) > cap * cap) {
    const double k = cap / std::sqrt(M(1, 1));   // scale the across row/column: keeps correlation
    M(1, 1) *= k * k;
    M(0, 1) *= k;
    M(1, 0) *= k;
  }
  return R * M * R.transpose();
}

}  // namespace av_risk
