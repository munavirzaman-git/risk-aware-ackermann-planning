#pragma once

#include <Eigen/Core>

#include "av_core/vehicle_params.hpp"

namespace av_core
{

// Kinematic bicycle model, rear-axle reference.
//   x_dot     = v cos(yaw)
//   y_dot     = v sin(yaw)
//   yaw_dot   = v tan(steer) / L
//   v_dot     = accel
//   steer_dot = steer_rate
// Steering is a STATE, its rate is the input: steering-rate limits become simple input bounds.
struct KinematicState
{
  double x{0.0};      // [m]
  double y{0.0};      // [m]
  double yaw{0.0};    // [rad], kept in (-pi, pi]
  double v{0.0};      // [m/s], negative = reverse
  double steer{0.0};  // [rad]
};

struct KinematicInput
{
  double accel{0.0};       // [m/s^2]
  double steer_rate{0.0};  // [rad/s]
};

class KinematicBicycle
{
public:
  using StateVector = Eigen::Matrix<double, 5, 1>;  // [x, y, yaw, v, steer]

  explicit KinematicBicycle(const VehicleParams & params);  // validates params

  // Input after limits: rate bounds, plus zeroing any component that would push a
  // state that is already at its bound further outward.
  KinematicInput saturate(const StateVector & s, const KinematicInput & u) const;

  // Continuous-time dynamics with saturation applied.
  StateVector derivative(const StateVector & s, const KinematicInput & u) const;

  // One RK4 step (zero-order-hold input). The state is projected back onto
  // [-max_steer, max_steer] and [-max_reverse_speed, max_speed] after the step.
  KinematicState step(const KinematicState & s, const KinematicInput & u, double dt) const;

  // Constant input for `duration`, split into equal substeps no longer than max_dt.
  KinematicState propagate(
    const KinematicState & s, const KinematicInput & u,
    double duration, double max_dt) const;

  const VehicleParams & params() const {return params_;}

  static StateVector toVector(const KinematicState & s);
  static KinematicState fromVector(const StateVector & v);

private:
  VehicleParams params_;
};

// Wrap to (-pi, pi].
double normalizeAngle(double angle);

}  // namespace av_core
