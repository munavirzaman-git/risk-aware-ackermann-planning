#pragma once

#include <limits>
#include <vector>

#include <Eigen/Dense>

#include "av_prediction/kalman_tracker.hpp"
#include "av_risk/chance_constraint.hpp"

namespace av_risk
{

// Manoeuvre evidence from the trackers, by significance tests (|estimate| > gate * its std-dev):
//   longitudinal: acceleration along the motion from a constant-ACCELERATION filter (braking or
//                 accelerating);
//   lateral:      velocity across the road direction from the constant-velocity filter (lane change).
struct ManeuverEvidence
{
  bool lon{false};
  bool lat{false};
  double a_lon{0.0}, a_lon_std{0.0};   // [m/s^2]
  double v_lat{0.0}, v_lat_std{0.0};   // [m/s]
};
ManeuverEvidence detectManeuver(
  const av_prediction::KalmanTracker & cv, const av_prediction::KalmanTracker & ca, double road_yaw,
  double gate = 2.0);

// Manoeuvre-conditioned calibration: separate per-horizon scale factors for steady and manoeuvring
// vehicles, per axis (along: by longitudinal evidence; across: by lateral evidence). Fitted on
// normalised squared errors with the tail quantile q, like CovarianceCalibration.
class ManeuverCalibration
{
public:
  ManeuverCalibration() = default;
  // z2_*[regime][horizon]: regime 0 = steady, 1 = manoeuvre
  static ManeuverCalibration fit(
    const std::vector<double> & horizons,
    const std::vector<std::vector<double>> (&z2_lon)[2],
    const std::vector<std::vector<double>> (&z2_lat)[2], double q);
  // Rebuild from stored factors (e.g. a parameter file written by fit_calibration).
  static ManeuverCalibration fromScales(
    const std::vector<double> & horizons, const std::vector<double> & steady_lon,
    const std::vector<double> & steady_lat, const std::vector<double> & man_lon,
    const std::vector<double> & man_lat, const std::vector<double> & lat_cap);
  Eigen::Matrix2d apply(const Eigen::Matrix2d & cov, double t, double motion_yaw, const ManeuverEvidence & ev) const;
  double scaleLon(double t, bool maneuver) const {return cal_[maneuver ? 1 : 0].scaleLon(t);}
  double scaleLat(double t, bool maneuver) const {return cal_[maneuver ? 1 : 0].scaleLat(t);}

  // Lane keeping: for a vehicle WITHOUT lateral manoeuvre evidence the across-motion std-dev is capped
  // at the measured in-lane wander (a lane change starting is a cut-in, covered by the responsibility
  // rule, not by the Gaussian). Without a cap the lateral spread grows with the horizon until the
  // planner cannot drive beside anyone (the "freezing robot problem", Trautman & Krause 2010).
  // Per-horizon cap (linear interpolation, clamped), largest over lane-keeping contexts.
  void setLateralCap(std::vector<double> horizons, std::vector<double> sigma)
  {
    cap_h_ = std::move(horizons);
    cap_ = std::move(sigma);
  }
  double lateralCap(double t) const;

private:
  CovarianceCalibration cal_[2];   // [steady, manoeuvre]; lon factors from lon regime, lat from lat
  std::vector<double> cap_h_, cap_;   // empty: no cap
};

}  // namespace av_risk
