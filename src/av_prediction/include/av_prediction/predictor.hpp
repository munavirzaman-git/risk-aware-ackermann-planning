#pragma once

#include <vector>

#include <Eigen/Dense>

#include "av_core/reference_path.hpp"
#include "av_prediction/kalman_tracker.hpp"

namespace av_prediction
{

struct PredictedState
{
  double t{0.0};
  Eigen::Vector2d pos{Eigen::Vector2d::Zero()};
  Eigen::Vector2d vel{Eigen::Vector2d::Zero()};
  double yaw{0.0};                                   // direction of motion
  Eigen::Matrix2d cov{Eigen::Matrix2d::Zero()};      // position covariance [m^2]
};

// Straight-line prediction with the tracker's own motion model:
//   mean x(t) = F(t) x0,  covariance P(t) = F(t) P0 F(t)^T + Q(t)  (exact for the model).
// CA: once the predicted velocity reverses direction relative to the initial velocity, the
// obstacle is held at rest (a braking car stops; it does not reverse).
std::vector<PredictedState> predictLinear(
  const KalmanTracker & trk, double horizon, double dt);

// Lane-following constant-velocity prediction along a reference path: the obstacle keeps its
// Frenet speed s_dot. Laterally it keeps its offset d, or, with lateral_tau > 0, continues its
// current lateral velocity with an exponential decay: d(t) = d0 + d_dot0 * tau (1 - e^(-t/tau)),
// which captures lane changes in progress. Along-track uncertainty grows as in a 1-D CV model
// (white acceleration, PSD = tracker's); lateral uncertainty = initial + propagated lateral-velocity
// uncertainty + slow random walk (lateral_psd). The 2x2 covariance is rotated into the road
// direction at the predicted s.
std::vector<PredictedState> predictLaneFollowing(
  const KalmanTracker & trk, const av_core::ReferencePath & ref, double horizon, double dt,
  double lateral_psd = 0.05, double lateral_tau = 0.0, double lateral_gate = 0.0);
// lateral_gate > 0: the lateral velocity is used only if |d_dot| > lateral_gate * its own std-dev
// (a significance test). Freshly initialised filters have noisy velocities; without the gate that
// noise is extrapolated into phantom lane changes of neighbouring vehicles.

// Lane-following prediction with constant ACCELERATION along the road (for vehicles with significant
// longitudinal evidence, e.g. braking): along-track s(t) = s0 + s_dot t + a t^2 / 2 until standstill
// (held, never reverses), with the along-track state and covariance projected from the CA filter and
// propagated with the 1-D CA model (white jerk, the CA filter's PSD); lateral exactly as
// predictLaneFollowing with the CV filter (lateral velocity gated). Avoids the straight-line CA model's
// lateral drift when its heading (from a slowing velocity) becomes noisy.
std::vector<PredictedState> predictLaneFollowingCA(
  const KalmanTracker & cv, const KalmanTracker & ca, const av_core::ReferencePath & ref, double horizon,
  double dt, double lateral_psd = 0.05, double lateral_tau = 0.0, double lateral_gate = 0.0);

// Normalised estimation error squared of a 2-D position error under covariance cov
// (chi-square with 2 dof if the covariance is calibrated: mean 2).
double positionNees(const Eigen::Vector2d & err, const Eigen::Matrix2d & cov);

}  // namespace av_prediction
