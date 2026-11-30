#include "av_local_planning/road.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace av_local_planning
{

int Road::laneOf(double d) const
{
  const int i = static_cast<int>(std::lround(d / lane_width));
  return std::clamp(i, 0, lanes - 1);
}

av_core::OccupancyGrid buildRoadGrid(
  const Road & road, const std::vector<av_core::OrientedBox> & obstacles, double res, double margin)
{
  // Bounding box of the road edges
  double x0 = std::numeric_limits<double>::infinity(), y0 = x0, x1 = -x0, y1 = -x0;
  const double step = 0.5 * res;
  std::vector<Eigen::Vector2d> edge_pts;
  for (double s = 0.0; s <= road.ref.length() + 1e-9; s += step) {
    const auto r = road.ref.at(s);
    const double sn = std::sin(r.theta), cs = std::cos(r.theta);
    for (double d : {road.rightEdge(), road.leftEdge()}) {
      const Eigen::Vector2d p(r.x - sn * d, r.y + cs * d);
      edge_pts.push_back(p);
      x0 = std::min(x0, p.x());
      x1 = std::max(x1, p.x());
      y0 = std::min(y0, p.y());
      y1 = std::max(y1, p.y());
    }
  }
  x0 -= margin;
  y0 -= margin;
  x1 += margin;
  y1 += margin;
  av_core::OccupancyGrid g(static_cast<int>(std::ceil((x1 - x0) / res)),
    static_cast<int>(std::ceil((y1 - y0) / res)), res, x0, y0);
  for (const auto & p : edge_pts) {
    int ix, iy;
    if (g.worldToCell(p.x(), p.y(), ix, iy)) {
      g.setOccupied(ix, iy);
    }
  }
  for (const auto & o : obstacles) {
    g.addBox(o);
  }
  return g;
}

}  // namespace av_local_planning
