#include "av_prediction/predictor.hpp"

#include <algorithm>
#include <cmath>

namespace av_prediction
{

std::vector<PredictedState> predictLinear(const KalmanTracker & trk, double horizon, double dt)
{
  std::vector<PredictedState> out;
  const Eigen::VectorXd x0 = trk.state();
  const Eigen::MatrixXd P0 = trk.covariance();
  const Eigen::Vector2d v0(x0(2), x0(3));
  const int n = static_cast<int>(std::round(horizon / dt));
  bool stopped = false;
  PredictedState rest;
  for (int i = 0; i <= n; ++i) {
    const double t = i * dt;
    const Eigen::MatrixXd F = trk.F(t);
    const Eigen::VectorXd x = F * x0;
    const Eigen::MatrixXd P = F * P0 * F.transpose() + trk.Q(t);
    PredictedState s;
    s.t = t;
    s.pos = x.head<2>();
    s.vel = Eigen::Vector2d(x(2), x(3));
    s.cov = P.topLeftCorner<2, 2>();
    if (trk.model() == MotionModel::CA && !stopped && i > 0 && s.vel.dot(v0) <= 0.0) {
      stopped = true;
      rest = out.back();
      rest.vel.setZero();
    }
    if (stopped) {
      const Eigen::Matrix2d cov = s.cov;   // keep the (still growing) uncertainty
      s = rest;
      s.t = t;
      s.cov = cov;
    }
    const Eigen::Vector2d heading = s.vel.norm() > 0.1 ? s.vel : v0;
    s.yaw = std::atan2(heading.y(), heading.x());
    out.push_back(s);
  }
  return out;
}

std::vector<PredictedState> predictLaneFollowing(
  const KalmanTracker & trk, const av_core::ReferencePath & ref, double horizon, double dt,
  double lateral_psd, double lateral_tau, double lateral_gate)
{
  std::vector<PredictedState> out;
  const Eigen::VectorXd x0 = trk.state();
  const Eigen::MatrixXd P0 = trk.covariance();
  // Frenet state from the tracked Cartesian state.
  const double s0 = ref.project(x0(0), x0(1));
  const auto r0 = ref.at(s0);
  const Eigen::Vector2d t0(std::cos(r0.theta), std::sin(r0.theta)), n0(-std::sin(r0.theta), std::cos(r0.theta));
  const Eigen::Vector2d p0(x0(0) - r0.x, x0(1) - r0.y);
  const double d0 = p0.dot(n0);
  const Eigen::Vector2d v0(x0(2), x0(3));
  const double sdot = std::max(0.0, v0.dot(t0) / std::max(1e-3, 1.0 - r0.kappa * d0));
  double ddot = lateral_tau > 0.0 ? v0.dot(n0) : 0.0;
  if (lateral_gate > 0.0) {
    const double var_d = n0.dot(P0.block<2, 2>(2, 2) * n0);
    if (std::abs(ddot) < lateral_gate * std::sqrt(std::max(var_d, 0.0))) {
      ddot = 0.0;
    }
  }
  // Covariances in the road frame (rotate position and velocity blocks).
  Eigen::Matrix2d Rr;
  Rr << t0.x(), t0.y(), n0.x(), n0.y();   // world -> (along, across)
  const Eigen::Matrix2d Ppos = Rr * P0.topLeftCorner<2, 2>() * Rr.transpose();
  const Eigen::Matrix2d Pposvel = Rr * P0.block<2, 2>(0, 2) * Rr.transpose();
  const Eigen::Matrix2d Pvel = Rr * P0.block<2, 2>(2, 2) * Rr.transpose();
  const double q = trk.processPsd();
  const int n = static_cast<int>(std::round(horizon / dt));
  for (int i = 0; i <= n; ++i) {
    const double t = i * dt;
    const double s = std::min(s0 + sdot * t, ref.length());
    const auto r = ref.at(s);
    // lateral: offset plus decaying lateral velocity (g = integral of the decay kernel)
    const double g = lateral_tau > 0.0 ? lateral_tau * (1.0 - std::exp(-t / lateral_tau)) : 0.0;
    const double d = d0 + ddot * g;
    PredictedState st;
    st.t = t;
    st.pos = Eigen::Vector2d(r.x - std::sin(r.theta) * d, r.y + std::cos(r.theta) * d);
    st.yaw = r.theta;
    st.vel = sdot * (1.0 - r.kappa * d) * Eigen::Vector2d(std::cos(r.theta), std::sin(r.theta));
    // along-track: 1-D CV; across-track: initial + lateral-velocity uncertainty + random walk
    const double p_ss = Ppos(0, 0) + 2.0 * t * Pposvel(0, 0) + t * t * Pvel(0, 0) + q * t * t * t / 3.0;
    const double p_dd = Ppos(1, 1) + 2.0 * g * Pposvel(1, 1) + g * g * Pvel(1, 1) + lateral_psd * t;
    const double p_sd = Ppos(0, 1);
    Eigen::Matrix2d C;
    C << p_ss, p_sd, p_sd, p_dd;
    Eigen::Matrix2d Rt;   // (along, across) -> world at the predicted point
    Rt << std::cos(r.theta), -std::sin(r.theta), std::sin(r.theta), std::cos(r.theta);
    st.cov = Rt * C * Rt.transpose();
    out.push_back(st);
  }
  return out;
}

double positionNees(const Eigen::Vector2d & err, const Eigen::Matrix2d & cov)
{
  return err.dot(cov.ldlt().solve(err));
}

}  // namespace av_prediction
