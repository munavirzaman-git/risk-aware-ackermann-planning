#pragma once

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "av_control/tracking.hpp"

namespace av_control
{

// Delay compensation for ANY tracking controller (Phase 8 M3b).
//
// A command issued now acts only after the transport delay d. The commands issued during the last d
// seconds are already "in flight" and fix what the vehicle will do until then. So: predict the state at
// t + d by replaying those commands through the known actuator model, then let the inner controller
// compute the command for t + d from that predicted state (and the reference at tau + d).
//
// Actuator model (the vehicle interface, as in tracking_sim): steering rate-limited towards the active
// command; speed setpoint slewed towards the active command at the acceleration limits; the vehicle
// follows the setpoint (first-order with speed_tau, or exactly when speed_tau = 0, keeping the measured
// offset). Steering angle and setpoint are not measured on the Gazebo vehicle, so they are ESTIMATED
// by running the same model on the issued commands from the first call on.
//
// It is a wrapper so that every controller can be given the same knowledge (fair comparison). With
// delay = 0 it forwards the call unchanged.
struct DelayCompensationConfig
{
  double delay{0.0};          // [s] modelled transport delay
  double wheelbase{2.865};
  double max_steer{0.55};
  double max_steer_rate{0.6};
  double max_accel{2.5};
  double max_decel{6.0};
  double speed_tau{0.0};      // [s] modelled speed lag (as told to the controllers)
  double dt{0.002};           // integration step of the prediction
};

class DelayCompensated : public TrackingController
{
public:
  DelayCompensated(std::unique_ptr<TrackingController> inner, const DelayCompensationConfig & cfg);
  std::optional<TrackingCommand> compute(
    const TrackState & s, double tau, const std::vector<RefPoint> & ref) override;
  void reset() override;
  std::string name() const override {return inner_->name();}

  // The state predicted for t + delay at the last call (for tests).
  const TrackState & lastPrediction() const {return predicted_;}

private:
  struct Cmd {double t, steer, speed;};
  // Command acting on the vehicle at time t (issued at or before t - delay).
  bool active(double t, double & steer, double & speed) const;
  void advanceActuators(double t_to);

  std::unique_ptr<TrackingController> inner_;
  DelayCompensationConfig cfg_;
  std::deque<Cmd> hist_;
  bool init_{false};
  double est_t_{0.0}, est_steer_{0.0}, est_setpoint_{0.0};
  double init_steer_{0.0}, init_speed_{0.0};
  TrackState predicted_;
};

}  // namespace av_control
