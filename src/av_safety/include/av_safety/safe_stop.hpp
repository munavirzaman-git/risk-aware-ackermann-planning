#pragma once

#include <vector>

#include "av_safety/validator.hpp"

namespace av_safety
{

// Safe stop (Phase 9 veto policy: "safe stop at once"). From the vehicle's current state, brake along the
// LAST VALIDATED path (the geometry the validator last accepted), with the deceleration ramped up at a
// bounded jerk to a fixed level, until standstill. Beyond the end of that path (or with no path at all)
// the stop continues straight along the last heading. Steering follows the path's curvature, so the stop
// does not leave the lane on a curve.
struct SafeStopConfig
{
  double decel{6.0};     // [m/s^2] target deceleration (the vehicle's max_decel; 4-wheel braking, Phase 8 M4a)
  double jerk{30.0};     // [m/s^3] ramp from the current acceleration to -decel
  double dt{0.1};        // [s] sample spacing
  double max_time{10.0};
};

struct StopStart
{
  double x{0.0}, y{0.0}, yaw{0.0};   // rear axle, measured
  double v{0.0};
  double a{0.0};   // current (commanded) acceleration; the ramp starts here
};

// path: the last validated plan (its geometry is used; its timing is ignored). May be empty.
// Output: plan points with t from 0 (now), ending with one point at v = 0, a = 0.
std::vector<PlanPoint> safeStop(const StopStart & s, const std::vector<PlanPoint> & path,
  const SafeStopConfig & cfg);

// Stopping distance of the ramp-and-hold profile (analytic, for tests and documentation).
double stopDistance(double v0, double a0, double decel, double jerk);

}  // namespace av_safety
