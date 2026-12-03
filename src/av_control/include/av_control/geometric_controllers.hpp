#pragma once

#include <string>
#include <vector>

#include "av_control/pure_pursuit.hpp"
#include "av_control/tracking.hpp"

namespace av_control
{

// Pure Pursuit behind the common interface. The control law is the existing purePursuit() function,
// unchanged since Phase 4 (the ROS node still calls it directly).
class PurePursuitController : public TrackingController
{
public:
  PurePursuitController(const ControlLimits & lim, const PurePursuitConfig & cfg = PurePursuitConfig{});
  std::optional<TrackingCommand> compute(
    const TrackState & s, double tau, const std::vector<RefPoint> & ref) override;
  std::string name() const override {return "pure_pursuit";}
  const PurePursuitConfig & config() const {return cfg_;}

private:
  ControlLimits lim_;
  PurePursuitConfig cfg_;
};

// Stanley (Hoffmann et al., 2007; Thrun et al., 2006), front-axle reference:
//   delta = psi_e - atan(k e_f / (k_soft + v))
// psi_e: tangent of the FRONT-axle path minus vehicle yaw; e_f: signed distance (left positive) of
// the front axle from that path. The trajectory is given at the rear axle, so the front-axle path is
// built from it: (x + L cos yaw, y + L sin yaw), with tangent yaw + atan(L kappa) taken from the
// trajectory's own data. If the rear axle follows the trajectory, the front axle follows exactly this
// path, so on a circle the law gives delta = atan(L / R) with e_f = 0 (no steady-state error from
// the change of reference point), also at the first point of a freshly replanned trajectory.
struct StanleyConfig
{
  double k{1.0};               // [1/s] cross-track gain
  double k_soft{1.0};          // [m/s] softening: keeps the gain finite at low speed
  double speed_preview{0.2};   // [s] same speed handling as Pure Pursuit
};

class StanleyController : public TrackingController
{
public:
  StanleyController(const ControlLimits & lim, const StanleyConfig & cfg = StanleyConfig{});
  std::optional<TrackingCommand> compute(
    const TrackState & s, double tau, const std::vector<RefPoint> & ref) override;
  std::string name() const override {return "stanley";}

private:
  ControlLimits lim_;
  StanleyConfig cfg_;
};

}  // namespace av_control
