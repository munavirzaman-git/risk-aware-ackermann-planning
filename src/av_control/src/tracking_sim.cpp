#include "av_control/tracking_sim.hpp"

#include <algorithm>
#include <cmath>

namespace av_control
{

Plant::Plant(const PlantConfig & cfg, const PlantState & init)
: cfg_(cfg), s_(init), steer_cmd_(init.steer), speed_cmd_(init.v) {}

void Plant::step(double steer_cmd, double speed_cmd, double duration)
{
  queue_.push_back(Cmd{t_ + cfg_.delay, steer_cmd, speed_cmd});
  const int n = std::max(1, static_cast<int>(std::lround(duration / cfg_.dt)));
  const double h = duration / n;
  for (int i = 0; i < n; ++i) {
    while (!queue_.empty() && queue_.front().t <= t_ + 1e-12) {
      steer_cmd_ = queue_.front().steer;
      speed_cmd_ = queue_.front().speed;
      queue_.pop_front();
    }
    const double target = std::clamp(steer_cmd_, -cfg_.max_steer, cfg_.max_steer);
    const double desired_rate = cfg_.steer_tau > 0.0 ?
      (target - s_.steer) / cfg_.steer_tau : (target - s_.steer) / h;
    const double rate = std::clamp(desired_rate, -cfg_.max_steer_rate, cfg_.max_steer_rate);
    s_.accel = std::clamp((speed_cmd_ - s_.v) / cfg_.speed_tau, -cfg_.max_decel, cfg_.max_accel);
    s_.x += h * s_.v * std::cos(s_.yaw);
    s_.y += h * s_.v * std::sin(s_.yaw);
    s_.yaw = wrapAngle(s_.yaw + h * s_.v * std::tan(s_.steer) / cfg_.wheelbase);
    s_.v = std::max(0.0, s_.v + h * s_.accel);
    s_.steer += h * rate;
    t_ += h;
  }
}

TrackingLog runTracking(TrackingController & ctrl, const std::vector<RefPoint> & ref,
  const PlantState & init, const TrackingRunConfig & cfg)
{
  Plant plant(cfg.plant, init);
  TrackingLog log;
  const double Ts = 1.0 / cfg.rate_hz;
  const int steps = static_cast<int>(std::lround(cfg.duration / Ts));
  double last_steer = init.steer, last_accel = init.accel;
  double last_speed = init.v;
  for (int i = 0; i < steps; ++i) {
    const PlantState & p = plant.state();
    const double t = plant.now();
    TrackState s;
    s.stamp = t;
    s.x = p.x;
    s.y = p.y;
    s.yaw = p.yaw;
    s.v = p.v;
    s.steer = last_steer;
    s.accel = last_accel;
    const auto cmd = ctrl.compute(s, t, ref);
    double steer = last_steer, speed = last_speed;
    if (cmd) {
      steer = cmd->steer;
      speed = cmd->speed;
      last_accel = cmd->accel;
    } else {
      ++log.failures;
      speed = 0.0;
    }
    last_steer = steer;
    last_speed = speed;
    // log the state at this control instant
    const RefPoint r = sampleReference(ref, t);
    log.t.push_back(t);
    log.x.push_back(p.x);
    log.y.push_back(p.y);
    log.yaw.push_back(p.yaw);
    log.v.push_back(p.v);
    log.steer.push_back(p.steer);
    log.accel.push_back(p.accel);
    log.cmd_steer.push_back(steer);
    log.cmd_speed.push_back(speed);
    const auto proj = projectOnReference(ref, p.x, p.y);
    log.cross_track.push_back(proj ? proj->cross_track : 0.0);
    log.heading_error.push_back(proj ? wrapAngle(p.yaw - proj->yaw) : 0.0);
    log.speed_error.push_back(p.v - r.v);
    log.lag_error.push_back(std::cos(r.yaw) * (p.x - r.x) + std::sin(r.yaw) * (p.y - r.y));
    log.solve_ms.push_back(cmd ? cmd->solve_ms : 0.0);
    log.fallback.push_back(cmd && cmd->fallback ? 1 : 0);
    plant.step(steer, speed, Ts);
  }
  return log;
}

}  // namespace av_control
