#include "av_prediction/predictor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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

namespace
{
// Frenet initial state of a CV-tracked vehicle and its lateral model d(t) = d0 + d_dot * g(t),
// g(t) = tau (1 - e^(-t/tau)); shared by predictLaneFollowing and predictLaneFollowingCA so that
// both use exactly the same lateral prediction.
struct LaneModel
{
  double s0{0.0}, d0{0.0}, sdot{0.0}, ddot{0.0};
  av_core::RefPoint r0;
  Eigen::Vector2d t0, n0;
};
LaneModel laneModel(
  const KalmanTracker & trk, const av_core::ReferencePath & ref, double lateral_tau, double lateral_gate)
{
  LaneModel m;
  const Eigen::VectorXd x0 = trk.state();
  const Eigen::MatrixXd P0 = trk.covariance();
  m.s0 = ref.project(x0(0), x0(1));
  m.r0 = ref.at(m.s0);
  m.t0 = Eigen::Vector2d(std::cos(m.r0.theta), std::sin(m.r0.theta));
  m.n0 = Eigen::Vector2d(-std::sin(m.r0.theta), std::cos(m.r0.theta));
  m.d0 = Eigen::Vector2d(x0(0) - m.r0.x, x0(1) - m.r0.y).dot(m.n0);
  const Eigen::Vector2d v0(x0(2), x0(3));
  m.sdot = std::max(0.0, v0.dot(m.t0) / std::max(1e-3, 1.0 - m.r0.kappa * m.d0));
  m.ddot = lateral_tau > 0.0 ? v0.dot(m.n0) : 0.0;
  if (lateral_gate > 0.0) {
    const double var_d = m.n0.dot(P0.block<2, 2>(2, 2) * m.n0);
    if (std::abs(m.ddot) < lateral_gate * std::sqrt(std::max(var_d, 0.0))) {
      m.ddot = 0.0;
    }
  }
  return m;
}
double lateralOffset(const LaneModel & m, double t, double lateral_tau)
{
  const double g = lateral_tau > 0.0 ? lateral_tau * (1.0 - std::exp(-t / lateral_tau)) : 0.0;
  return m.d0 + m.ddot * g;
}
}  // namespace

std::vector<PredictedState> predictLaneFollowing(
  const KalmanTracker & trk, const av_core::ReferencePath & ref, double horizon, double dt,
  double lateral_psd, double lateral_tau, double lateral_gate)
{
  std::vector<PredictedState> out;
  const Eigen::MatrixXd P0 = trk.covariance();
  // Frenet state from the tracked Cartesian state.
  const LaneModel lm = laneModel(trk, ref, lateral_tau, lateral_gate);
  const double s0 = lm.s0, sdot = lm.sdot;
  const Eigen::Vector2d t0 = lm.t0, n0 = lm.n0;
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
    const double d = lateralOffset(lm, t, lateral_tau);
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

std::vector<PredictedState> predictLaneFollowingCA(
  const KalmanTracker & cv, const KalmanTracker & ca, const av_core::ReferencePath & ref, double horizon,
  double dt, double lateral_psd, double lateral_tau, double lateral_gate)
{
  // Lateral part (and the road geometry) from the CV lane-following prediction.
  std::vector<PredictedState> out = predictLaneFollowing(cv, ref, horizon, dt, lateral_psd, lateral_tau, lateral_gate);
  const Eigen::VectorXd x = ca.state();
  const Eigen::MatrixXd P = ca.covariance();
  const LaneModel lm = laneModel(cv, ref, lateral_tau, lateral_gate);
  const double s0 = ref.project(x(0), x(1), lm.s0, 5.0);   // CA and CV track the same car: local search
  const auto r0 = ref.at(s0);
  const Eigen::Vector2d t0(std::cos(r0.theta), std::sin(r0.theta)), n0(-t0.y(), t0.x());
  const double d0 = (Eigen::Vector2d(x(0) - r0.x, x(1) - r0.y)).dot(n0);
  const double k0 = std::max(1e-3, 1.0 - r0.kappa * d0);
  const double v = std::max(0.0, Eigen::Vector2d(x(2), x(3)).dot(t0) / k0);
  const double a = Eigen::Vector2d(x(4), x(5)).dot(t0);
  // along-track (s, v, a) covariance of the CA filter
  Eigen::Matrix3d C;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      C(i, j) = t0.dot(P.block<2, 2>(2 * i, 2 * j) * t0);
    }
  }
  const double q = ca.processPsd();
  const double t_stop = a < -1e-6 ? v / -a : std::numeric_limits<double>::infinity();
  for (auto & st : out) {
    const double t = st.t;
    const double te = std::min(t, t_stop);   // standstill is held
    const double s = std::min(s0 + v * te + 0.5 * a * te * te, ref.length());
    const double sdot = t < t_stop ? v + a * t : 0.0;
    // lateral offset from the CV lane-following prediction, re-anchored at the new s
    // lateral offset of the CV lane-following prediction, in closed form (re-projecting each predicted
    // position onto the road cost ~0.7 ms per state, ~55 ms per vehicle: found in Gazebo, Phase 7 M4)
    const double d = lateralOffset(lm, t, lateral_tau);
    const auto r = ref.at(s);
    const Eigen::Vector2d tt(std::cos(r.theta), std::sin(r.theta)), nn(-tt.y(), tt.x());
    // along-track variance: 1-D CA propagation (uncertainty keeps growing after the mean stops)
    Eigen::Matrix3d F;
    F << 1, t, 0.5 * t * t, 0, 1, t, 0, 0, 1;
    const double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
    Eigen::Matrix3d Q;
    Q << t5 / 20, t4 / 8, t3 / 6, t4 / 8, t3 / 3, t2 / 2, t3 / 6, t2 / 2, t;
    const double var_s = (F * C * F.transpose() + q * Q)(0, 0);
    // replace the along-track part of the covariance, keep the across part
    Eigen::Matrix2d R;
    R << tt.x(), nn.x(), tt.y(), nn.y();   // columns: along, across
    Eigen::Matrix2d M = R.transpose() * st.cov * R;
    const double corr = M(0, 1) / std::sqrt(std::max(1e-12, M(0, 0) * M(1, 1)));
    M(0, 0) = var_s;
    M(0, 1) = M(1, 0) = corr * std::sqrt(var_s * M(1, 1));
    st.pos = Eigen::Vector2d(r.x, r.y) + d * nn;
    st.yaw = r.theta;
    st.vel = sdot * tt;
    st.cov = R * M * R.transpose();
  }
  return out;
}

double positionNees(const Eigen::Vector2d & err, const Eigen::Matrix2d & cov)
{
  return err.dot(cov.ldlt().solve(err));
}

}  // namespace av_prediction
