#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>

#include "av_risk/maneuver_calibration.hpp"

namespace av_risk
{

// Prediction errors of the planner's prediction pipeline (CV Kalman + gated lane-following
// prediction; CA Kalman for manoeuvre evidence) on the Phase 5 traffic generators, at horizons
// 1..6 s, split along / across the predicted motion.
struct Sample
{
  int h;                  // horizon index into av_prediction::eval::kHorizons
  double e_lon, e_lat;    // error along / across the predicted motion
  Eigen::Matrix2d cov;    // raw predicted position covariance
  double yaw;             // predicted motion direction
  ManeuverEvidence ev;    // at prediction time
  bool onset{false};      // a manoeuvre STARTS inside the prediction window (t_k, t_k + h]
};
// ca_when_braking: vehicles with significant longitudinal (braking/accelerating) evidence are predicted
// with lane-following CONSTANT ACCELERATION along the road (stops instead of reversing; Phase 5 M1 found
// the CA model calibrated under braking) and lane-following laterally; others with lane-following CV.
std::vector<Sample> collectSamples(const std::string & scenario, int seed, bool ca_when_braking = false);

// Manoeuvre-conditioned calibration fitted on seeds [seed_from, seed_to] of all four scenarios.
// exclude_onset: leave out samples whose window contains a manoeuvre onset. In the hybrid design
// onset is covered by RSS (braking) and the responsibility rule (cut-ins), so the Gaussian model is
// calibrated only on what it is meant to describe.
// lateral_cap: also fit the lane-keeping lateral cap: quantile_q(|e_across|) / Phi^-1((1+q)/2) over all
// horizons, per scenario WITHOUT lane changes (cruise, curve; no lateral evidence), largest of the two.
ManeuverCalibration fitManeuverCalibration(
  int seed_from, int seed_to, double q, bool exclude_onset = false, bool lateral_cap = false,
  bool ca_when_braking = false);

}  // namespace av_risk
