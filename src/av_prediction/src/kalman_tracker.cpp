#include "av_prediction/kalman_tracker.hpp"

#include <stdexcept>

namespace av_prediction
{

KalmanTracker::KalmanTracker(MotionModel model, double sigma_process, double sigma_meas)
: model_(model), q_(sigma_process * sigma_process), r_(sigma_meas * sigma_meas)
{
  if (!(sigma_process > 0.0) || !(sigma_meas > 0.0)) {
    throw std::invalid_argument("KalmanTracker: noise std-devs must be > 0");
  }
}

Eigen::MatrixXd KalmanTracker::F(double dt) const
{
  const int n = dim();
  Eigen::MatrixXd f = Eigen::MatrixXd::Identity(n, n);
  f(0, 2) = dt;
  f(1, 3) = dt;
  if (model_ == MotionModel::CA) {
    f(0, 4) = 0.5 * dt * dt;
    f(1, 5) = 0.5 * dt * dt;
    f(2, 4) = dt;
    f(3, 5) = dt;
  }
  return f;
}

Eigen::MatrixXd KalmanTracker::Q(double dt) const
{
  const int n = dim();
  Eigen::MatrixXd q = Eigen::MatrixXd::Zero(n, n);
  const double t2 = dt * dt, t3 = t2 * dt, t4 = t3 * dt, t5 = t4 * dt;
  for (int axis = 0; axis < 2; ++axis) {
    const int p = axis, v = 2 + axis, a = 4 + axis;
    if (model_ == MotionModel::CV) {   // continuous white acceleration
      q(p, p) = q_ * t3 / 3.0;
      q(p, v) = q(v, p) = q_ * t2 / 2.0;
      q(v, v) = q_ * dt;
    } else {                           // continuous white jerk
      q(p, p) = q_ * t5 / 20.0;
      q(p, v) = q(v, p) = q_ * t4 / 8.0;
      q(p, a) = q(a, p) = q_ * t3 / 6.0;
      q(v, v) = q_ * t3 / 3.0;
      q(v, a) = q(a, v) = q_ * t2 / 2.0;
      q(a, a) = q_ * dt;
    }
  }
  return q;
}

void KalmanTracker::initialise(double x, double y, double speed_std, double accel_std)
{
  const int n = dim();
  x_ = Eigen::VectorXd::Zero(n);
  x_(0) = x;
  x_(1) = y;
  P_ = Eigen::MatrixXd::Zero(n, n);
  P_(0, 0) = P_(1, 1) = r_;
  P_(2, 2) = P_(3, 3) = speed_std * speed_std;
  if (model_ == MotionModel::CA) {
    P_(4, 4) = P_(5, 5) = accel_std * accel_std;
  }
  init_ = true;
}

void KalmanTracker::predict(double dt)
{
  if (!init_ || !(dt > 0.0)) {
    return;
  }
  const Eigen::MatrixXd f = F(dt);
  x_ = f * x_;
  P_ = f * P_ * f.transpose() + Q(dt);
}

void KalmanTracker::update(double x, double y)
{
  if (!init_) {
    initialise(x, y);
    return;
  }
  const int n = dim();
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, n);
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  const Eigen::Vector2d z(x, y);
  const Eigen::Vector2d innov = z - H * x_;
  const Eigen::Matrix2d S = H * P_ * H.transpose() + r_ * Eigen::Matrix2d::Identity();
  const Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();
  x_ += K * innov;
  // Joseph form: keeps P symmetric positive semi-definite despite rounding.
  const Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity(n, n) - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * (r_ * Eigen::Matrix2d::Identity()) * K.transpose();
}

}  // namespace av_prediction
