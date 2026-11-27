#pragma once

#include <algorithm>
#include <cmath>

#include "av_core/vehicle_params.hpp"

namespace av_vehicle_interface
{

// Turns a target (steer, speed) into setpoints that obey EXACTLY the limits of
// av_core::KinematicBicycle, so the simulated vehicle and the planning/control model agree:
//   |steer| <= max_steer, |steer_rate| <= max_steer_rate,
//   a in [-max_decel, max_accel] (signed, as in av_core), v in [-max_reverse_speed, max_speed].
// ackermann_msgs semantics: a zero steering_angle_velocity / acceleration request means
// "as fast as the limits allow"; a non-zero request is used as a (smaller) limit.
class CommandShaper
{
public:
  explicit CommandShaper(const av_core::VehicleParams & p)
  : p_(p)
  {
    p_.validate();
    setTarget(0.0, 0.0);
  }

  void setTarget(double steer, double speed, double steer_rate = 0.0, double accel = 0.0)
  {
    target_steer_ = std::clamp(steer, -p_.max_steer, p_.max_steer);
    target_speed_ = std::clamp(speed, -p_.max_reverse_speed, p_.max_speed);
    const double sr = std::abs(steer_rate);
    const double ac = std::abs(accel);
    steer_rate_ = sr > 0.0 ? std::min(sr, p_.max_steer_rate) : p_.max_steer_rate;
    accel_up_ = ac > 0.0 ? std::min(ac, p_.max_accel) : p_.max_accel;
    accel_down_ = ac > 0.0 ? std::min(ac, p_.max_decel) : p_.max_decel;
  }

  // Advance setpoints by dt [s]. Non-positive dt (paused sim, clock reset) is ignored.
  void update(double dt)
  {
    if (!(dt > 0.0)) {
      return;
    }
    steer_ += std::clamp(target_steer_ - steer_, -steer_rate_ * dt, steer_rate_ * dt);
    speed_ += std::clamp(target_speed_ - speed_, -accel_down_ * dt, accel_up_ * dt);
  }

  double steer() const {return steer_;}
  double speed() const {return speed_;}
  double targetSteer() const {return target_steer_;}
  double targetSpeed() const {return target_speed_;}

private:
  av_core::VehicleParams p_;
  double steer_{0.0}, speed_{0.0};
  double target_steer_{0.0}, target_speed_{0.0};
  double steer_rate_{0.0}, accel_up_{0.0}, accel_down_{0.0};
};

}  // namespace av_vehicle_interface
