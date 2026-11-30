#pragma once

#include <Eigen/Dense>

namespace av_prediction
{

// Linear Kalman filter for one obstacle, position-only measurements.
//   CV: state [x, y, vx, vy],          continuous white-ACCELERATION noise, PSD q = sigma_a^2
//   CA: state [x, y, vx, vy, ax, ay],  continuous white-JERK noise,         PSD q = sigma_j^2
// Discretisation is exact for the continuous model (Bar-Shalom, Li, Kirubarajan 2001, ch. 6),
// so the filter is statistically consistent when the true motion matches its model; consistency
// is checked with NEES in the tests and in prediction_eval.
enum class MotionModel { CV, CA };

class KalmanTracker
{
public:
  // sigma_process: sigma_a [m/s^2] for CV, sigma_j [m/s^3] for CA; sigma_meas: position std [m].
  KalmanTracker(MotionModel model, double sigma_process, double sigma_meas);

  // Initialise from a first position measurement (unknown velocity: large initial variance).
  void initialise(double x, double y, double initial_speed_std = 10.0, double initial_accel_std = 5.0);
  void predict(double dt);
  void update(double x, double y);

  bool initialised() const {return init_;}
  MotionModel model() const {return model_;}
  int dim() const {return model_ == MotionModel::CV ? 4 : 6;}
  const Eigen::VectorXd & state() const {return x_;}
  const Eigen::MatrixXd & covariance() const {return P_;}

  // Transition and process-noise matrices for a step dt (also used for multi-step prediction).
  Eigen::MatrixXd F(double dt) const;
  Eigen::MatrixXd Q(double dt) const;
  double processPsd() const {return q_;}

private:
  MotionModel model_;
  double q_, r_;
  bool init_{false};
  Eigen::VectorXd x_;
  Eigen::MatrixXd P_;
};

}  // namespace av_prediction
