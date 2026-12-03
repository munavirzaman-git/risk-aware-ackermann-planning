#include "av_control/geometric_controllers.hpp"

#include <algorithm>
#include <cmath>

namespace av_control
{

namespace
{
void fillErrors(TrackingCommand & c, const TrackState & s, const std::vector<RefPoint> & ref)
{
  if (const auto p = projectOnReference(ref, s.x, s.y)) {
    c.cross_track = p->cross_track;
    c.heading_error = wrapAngle(s.yaw - p->yaw);
  }
}
}  // namespace

PurePursuitController::PurePursuitController(const ControlLimits & lim, const PurePursuitConfig & cfg)
: lim_(lim), cfg_(cfg) {}

std::optional<TrackingCommand> PurePursuitController::compute(
  const TrackState & s, double tau, const std::vector<RefPoint> & ref)
{
  std::vector<PathSample> path;
  path.reserve(ref.size());
  for (const auto & r : ref) {
    path.push_back(PathSample{r.t, r.x, r.y, r.v});
  }
  const auto pp = purePursuit(s.x, s.y, s.yaw, s.v, tau, path, lim_.wheelbase, lim_.max_steer, cfg_);
  if (!pp) {
    return std::nullopt;
  }
  TrackingCommand c;
  c.steer = pp->steer;
  c.speed = pp->speed;
  c.accel = sampleReference(ref, tau + cfg_.speed_preview).a;
  fillErrors(c, s, ref);
  c.status = "ok";
  return c;
}

StanleyController::StanleyController(const ControlLimits & lim, const StanleyConfig & cfg)
: lim_(lim), cfg_(cfg) {}

std::optional<TrackingCommand> StanleyController::compute(
  const TrackState & s, double tau, const std::vector<RefPoint> & ref)
{
  if (ref.size() < 2) {
    return std::nullopt;
  }
  const double L = lim_.wheelbase;
  // Front-axle path and its exact tangent: the front axle moves along yaw + delta, tan(delta) = L kappa.
  std::vector<double> fx(ref.size()), fy(ref.size()), fyaw(ref.size());
  for (std::size_t i = 0; i < ref.size(); ++i) {
    fx[i] = ref[i].x + L * std::cos(ref[i].yaw);
    fy[i] = ref[i].y + L * std::sin(ref[i].yaw);
    fyaw[i] = ref[i].yaw + std::atan(L * ref[i].kappa);
  }
  const double xf = s.x + L * std::cos(s.yaw), yf = s.y + L * std::sin(s.yaw);
  const auto p = projectOnPolyline(fx, fy, xf, yf, &fyaw);
  if (!p) {
    return std::nullopt;
  }
  const double psi_e = wrapAngle(p->yaw - s.yaw);
  const double v = std::max(s.v, 0.0);
  TrackingCommand c;
  c.steer = std::clamp(psi_e - std::atan(cfg_.k * p->cross_track / (cfg_.k_soft + v)),
      -lim_.max_steer, lim_.max_steer);
  const RefPoint r = sampleReference(ref, tau + cfg_.speed_preview);
  c.speed = r.v;
  c.accel = r.a;
  fillErrors(c, s, ref);
  c.status = "ok";
  return c;
}

}  // namespace av_control
