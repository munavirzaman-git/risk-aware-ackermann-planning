#pragma once

#include <cmath>
#include <string>

#include "av_core/footprint.hpp"
#include "av_core/kinematic_bicycle.hpp"
#include "av_global_planning/hybrid_astar.hpp"
#include "av_global_planning/scenarios.hpp"
#include "av_global_planning/smoother.hpp"

namespace av_global_planning
{

// Independent check of a planned path against the EXACT obstacle boxes (not the distance map
// the planner used): body rectangle vs every obstacle at every sample, map bounds, curvature,
// sample spacing and the exact goal. Returns an empty string if valid, else the first violation.
inline std::string checkPath(
  const PlanResult & r, const Scenario & s, const av_core::VehicleParams & vp, double kappa_max)
{
  if (!r.success || r.path.empty()) {
    return "no path";
  }
  const double w = s.grid.width() * s.grid.resolution(), h = s.grid.height() * s.grid.resolution();
  for (std::size_t i = 0; i < r.path.size(); ++i) {
    const auto & p = r.path[i];
    const auto car = av_core::vehicleBox(vp, p.pose.x, p.pose.y, p.pose.yaw);
    for (const auto & o : s.obstacles) {
      if (av_core::intersects(car, o)) {
        return "collision at sample " + std::to_string(i);
      }
    }
    for (const auto & c : car.corners()) {
      if (c.x() < s.grid.originX() || c.y() < s.grid.originY() ||
        c.x() > s.grid.originX() + w || c.y() > s.grid.originY() + h)
      {
        return "leaves map at sample " + std::to_string(i);
      }
    }
    if (std::abs(p.curvature) > kCurvatureTolerance * kappa_max) {
      return "curvature limit exceeded at sample " + std::to_string(i);
    }
    if (i > 0 && r.path[i].s - r.path[i - 1].s > s.grid.resolution() + 1e-9) {
      return "sample spacing too large at sample " + std::to_string(i);
    }
  }
  const auto & e = r.path.back().pose;
  if (std::hypot(e.x - s.goal.x, e.y - s.goal.y) > 1e-6 ||
    std::abs(av_core::normalizeAngle(e.yaw - s.goal.yaw)) > 1e-6)
  {
    return "does not end at the goal";
  }
  return "";
}

}  // namespace av_global_planning
