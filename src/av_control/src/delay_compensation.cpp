#include "av_control/delay_compensation.hpp"

#include <algorithm>
#include <cmath>

namespace av_control
{

DelayCompensated::DelayCompensated(std::unique_ptr<TrackingController> inner,
  const DelayCompensationConfig & cfg)
: inner_(std::move(inner)), cfg_(cfg) {}

void DelayCompensated::reset()
{
  inner_->reset();
  hist_.clear();
  init_ = false;
}

bool DelayCompensated::active(double t, double & steer, double & speed) const
{
  // latest command with issue time + delay <= t
  for (auto it = hist_.rbegin(); it != hist_.rend(); ++it) {
    if (it->t + cfg_.delay <= t + 1e-9) {
      steer = it->steer;
      speed = it->speed;
      return true;
    }
  }
  steer = init_steer_;   // before the first command takes effect: the initial actuator state
  speed = init_speed_;
  return false;
}

void DelayCompensated::advanceActuators(double t_to)
{
  while (est_t_ < t_to - 1e-12) {
    const double h = std::min(cfg_.dt, t_to - est_t_);
    double steer_cmd, speed_cmd;
    active(est_t_, steer_cmd, speed_cmd);
    const double target = std::clamp(steer_cmd, -cfg_.max_steer, cfg_.max_steer);
    est_steer_ += std::clamp(target - est_steer_, -cfg_.max_steer_rate * h, cfg_.max_steer_rate * h);
    est_setpoint_ += std::clamp(std::max(0.0, speed_cmd) - est_setpoint_, -cfg_.max_decel * h,
        cfg_.max_accel * h);
    est_t_ += h;
  }
}

std::optional<TrackingCommand> DelayCompensated::compute(
  const TrackState & s, double tau, const std::vector<RefPoint> & ref)
{
  if (cfg_.delay <= 0.0) {
    return inner_->compute(s, tau, ref);
  }
  if (!init_) {
    init_ = true;
    est_t_ = s.stamp;
    est_steer_ = init_steer_ = s.steer;
    est_setpoint_ = init_speed_ = s.v;
  }
  advanceActuators(s.stamp);   // actuator estimate at "now"

  // Roll the vehicle forward over the delay with the commands already in flight.
  double x = s.x, y = s.y, yaw = s.yaw, v = s.v;
  double steer = est_steer_, sp = est_setpoint_;
  const double sp0 = sp, v0 = v;
  double t = s.stamp;
  const double t_end = s.stamp + cfg_.delay;
  double a_mean = 0.0;
  while (t < t_end - 1e-12) {
    const double h = std::min(cfg_.dt, t_end - t);
    double steer_cmd, speed_cmd;
    active(t, steer_cmd, speed_cmd);
    // same update order as the plant: setpoint, then pose with the OLD speed and steering, then
    // speed and steering
    sp += std::clamp(std::max(0.0, speed_cmd) - sp, -cfg_.max_decel * h, cfg_.max_accel * h);
    const double v_new = cfg_.speed_tau > 0.0 ?
      std::max(0.0, v + h * std::clamp((sp - v) / cfg_.speed_tau, -cfg_.max_decel, cfg_.max_accel)) :
      std::max(0.0, v0 + (sp - sp0));   // follows the setpoint, keeping the measured offset
    x += h * v * std::cos(yaw);
    y += h * v * std::sin(yaw);
    yaw = wrapAngle(yaw + h * v * std::tan(steer) / cfg_.wheelbase);
    a_mean += v_new - v;
    v = v_new;
    const double target = std::clamp(steer_cmd, -cfg_.max_steer, cfg_.max_steer);
    steer += std::clamp(target - steer, -cfg_.max_steer_rate * h, cfg_.max_steer_rate * h);
    t += h;
  }
  predicted_ = s;
  predicted_.stamp = t_end;
  predicted_.x = x;
  predicted_.y = y;
  predicted_.yaw = yaw;
  predicted_.v = v;
  predicted_.steer = steer;
  predicted_.accel = cfg_.delay > 0.0 ? a_mean / cfg_.delay : s.accel;

  auto cmd = inner_->compute(predicted_, tau + cfg_.delay, ref);
  if (cmd) {
    hist_.push_back(Cmd{s.stamp, cmd->steer, cmd->speed});
    // keep what can still act, plus the command currently acting
    while (hist_.size() > 2 && hist_[1].t + cfg_.delay <= est_t_) {
      hist_.pop_front();
    }
    // errors are reported for the MEASURED state, not the prediction
    if (const auto p = projectOnReference(ref, s.x, s.y)) {
      cmd->cross_track = p->cross_track;
      cmd->heading_error = wrapAngle(s.yaw - p->yaw);
    }
  }
  return cmd;
}

}  // namespace av_control
