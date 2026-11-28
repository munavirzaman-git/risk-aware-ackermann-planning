#include "av_core/footprint_checker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "av_core/footprint.hpp"

namespace av_core
{

FootprintChecker::FootprintChecker(
  const VehicleParams & params, int n_circles, double margin, bool refine)
: params_(params), refine_(refine), margin_(margin)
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
  if (clearance(map, pose) > 0.0) {
    return false;
  }
  return refine_ ? collidesExact(map, pose) : true;
}

bool FootprintChecker::collidesExact(const DistanceMap & map, const Pose2 & pose) const
{
  const auto & g = map.grid();
  OrientedBox car = vehicleBox(params_, pose.x, pose.y, pose.yaw);
  car.half_length += margin_;
  car.half_width += margin_;
  const double res = g.resolution();
  const double xmax = g.originX() + g.width() * res, ymax = g.originY() + g.height() * res;
  double x0 = std::numeric_limits<double>::infinity(), y0 = x0, x1 = -x0, y1 = -x0;
  for (const auto & c : car.corners()) {
    if (c.x() < g.originX() || c.y() < g.originY() || c.x() > xmax || c.y() > ymax) {
      return true;  // leaves the grid
    }
    x0 = std::min(x0, c.x());
    x1 = std::max(x1, c.x());
    y0 = std::min(y0, c.y());
    y1 = std::max(y1, c.y());
  }
  const int ix0 = std::max(0, static_cast<int>(std::floor((x0 - g.originX()) / res)));
  const int iy0 = std::max(0, static_cast<int>(std::floor((y0 - g.originY()) / res)));
  const int ix1 = std::min(g.width() - 1, static_cast<int>(std::floor((x1 - g.originX()) / res)));
  const int iy1 = std::min(g.height() - 1, static_cast<int>(std::floor((y1 - g.originY()) / res)));
  OrientedBox cell;
  cell.half_length = 0.5 * res;
  cell.half_width = 0.5 * res;
  for (int iy = iy0; iy <= iy1; ++iy) {
    for (int ix = ix0; ix <= ix1; ++ix) {
      if (!g.occupied(ix, iy)) {
        continue;
      }
      cell.center = g.cellCenter(ix, iy);
      if (intersects(car, cell)) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace av_core
