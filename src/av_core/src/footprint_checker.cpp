#include "av_core/footprint_checker.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "av_core/footprint.hpp"

namespace av_core
{

FootprintChecker::FootprintChecker(const VehicleParams & params, int n_circles, double margin)
: margin_(margin)
{
  params.validate();
  if (margin < 0.0) {
    throw std::invalid_argument("FootprintChecker: margin must be >= 0");
  }
  const auto circles = circleDecomposition(vehicleBox(params, 0.0, 0.0, 0.0), n_circles);
  radius_ = circles.front().radius;
  for (const auto & c : circles) {
    offsets_.push_back(c.center.x());  // centres lie on the body axis (y = 0)
  }
}

double FootprintChecker::clearance(const DistanceMap & map, const Pose2 & pose) const
{
  const auto & g = map.grid();
  const double res = g.resolution();
  const double xmax = g.originX() + g.width() * res, ymax = g.originY() + g.height() * res;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double best = std::numeric_limits<double>::infinity();
  for (double off : offsets_) {
    const double cx = pose.x + off * c, cy = pose.y + off * s;
    // distance from the circle centre to the grid border (leaving the grid = obstacle)
    const double border = std::min({cx - g.originX(), xmax - cx, cy - g.originY(), ymax - cy});
    const double d = std::min(map.distanceAt(cx, cy), border + std::sqrt(2.0) * res);
    best = std::min(best, d - radius_ - std::sqrt(2.0) * res - margin_);
  }
  return best;
}

bool FootprintChecker::collides(const DistanceMap & map, const Pose2 & pose) const
{
  return clearance(map, pose) <= 0.0;
}

}  // namespace av_core
