#pragma once

#include <cmath>
#include <limits>
#include <string>

#include "av_core/footprint.hpp"
#include "av_local_planning/frenet_planner.hpp"
#include "av_local_planning/road_scenarios.hpp"

namespace av_local_planning
{

struct TrajCheck
{
  std::string violation;        // empty = valid
  double min_clearance{std::numeric_limits<double>::infinity()};   // [m], SAT lower bound
  double max_lat_accel{0.0};
  double max_abs_accel{0.0};
  double max_abs_jerk{0.0};
};

// Independent check of a planned trajectory against the EXACT scenario geometry: body rectangle
// vs every obstacle (separating-axis test, clearance as a lower bound) and all four body corners
// within the road edges (projected onto the reference), plus the kinematic limits recomputed from
// the trajectory samples.
inline TrajCheck checkTrajectory(
  const Candidate & c, const RoadScenario & sc, const av_core::VehicleParams & vp, double max_lat_accel)
{
  TrajCheck r;
  const double kappa_max = std::tan(vp.max_steer) / vp.wheelbase;
  for (std::size_t i = 0; i < c.points.size(); ++i) {
    const auto & p = c.points[i];
    const auto car = av_core::vehicleBox(vp, p.x, p.y, p.yaw);
    for (const auto & o : sc.obstacles) {
      const double sep = av_core::satSeparation(car, o);
      r.min_clearance = std::min(r.min_clearance, sep);
      if (sep <= 0.0 && r.violation.empty()) {
        r.violation = "collision at t=" + std::to_string(p.t);
      }
    }
    for (const auto & corner : car.corners()) {
      const double s = sc.road.ref.project(corner.x(), corner.y(), p.s, 10.0);
      const auto ref = sc.road.ref.at(s);
      const double d = -std::sin(ref.theta) * (corner.x() - ref.x) + std::cos(ref.theta) * (corner.y() - ref.y);
      if ((d < sc.road.rightEdge() || d > sc.road.leftEdge()) && r.violation.empty()) {
        r.violation = "leaves road at t=" + std::to_string(p.t);
      }
    }
    const double alat = p.v * p.v * std::abs(p.kappa);
    r.max_lat_accel = std::max(r.max_lat_accel, alat);
    r.max_abs_accel = std::max(r.max_abs_accel, std::abs(p.a));
    if (i > 0) {
      r.max_abs_jerk = std::max(r.max_abs_jerk, std::abs(p.a - c.points[i - 1].a) / (p.t - c.points[i - 1].t));
    }
    if (r.violation.empty()) {
      if (alat > max_lat_accel + 1e-9) {
        r.violation = "lateral acceleration limit at t=" + std::to_string(p.t);
      } else if (std::abs(p.kappa) > kappa_max + 1e-9) {
        r.violation = "curvature limit at t=" + std::to_string(p.t);
      } else if (p.v > vp.max_speed + 1e-6 || p.a > vp.max_accel + 1e-6 || p.a < -vp.max_decel - 1e-6) {
        r.violation = "speed/acceleration limit at t=" + std::to_string(p.t);
      }
    }
  }
  return r;
}

}  // namespace av_local_planning
