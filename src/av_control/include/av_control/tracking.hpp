#pragma once

#include <optional>
#include <string>
#include <vector>

namespace av_control
{

// Common interface for the Phase 8 tracking controllers (Pure Pursuit, Stanley, MPC).
//
// All controllers track the SAME time-parameterised rear-axle trajectory and produce the SAME
// actuator command (steering angle + speed, as the vehicle interface takes), so differences in the
// results come from the control law, not from the interface.

// One sample of the reference trajectory (rear axle), e.g. a Frenet planner TrajPoint.
struct RefPoint
{
  double t{0.0};      // [s] since trajectory start
  double x{0.0}, y{0.0}, yaw{0.0};
  double v{0.0};      // [m/s]
  double a{0.0};      // [m/s^2]
  double kappa{0.0};  // [1/m]
};

// Vehicle state as the controller sees it. steer and accel are measured if available, otherwise
// the last command (the ROS node and the simulator fill them in).
struct TrackState
{
  double stamp{0.0};  // [s] monotonic time (used by the MPC to shift its warm start)
  double x{0.0}, y{0.0}, yaw{0.0};   // rear axle
  double v{0.0};
  double steer{0.0};  // [rad] bicycle-equivalent
  double accel{0.0};  // [m/s^2]
};

struct TrackingCommand
{
  double steer{0.0};          // [rad]
  double speed{0.0};          // [m/s]
  double accel{0.0};          // [m/s^2] (for interfaces that take acceleration; informative here)
  double cross_track{0.0};    // [m] signed distance rear axle -> reference path, left positive
  double heading_error{0.0};  // [rad] vehicle yaw - path yaw at the closest point
  // MPC only
  bool fallback{false};       // command came from the fallback controller
  double solve_ms{0.0};
  int iterations{0};
  std::string status;
};

// Actuator / vehicle limits shared by all controllers (bicycle-equivalent).
struct ControlLimits
{
  double wheelbase{2.865};
  double max_steer{0.55};       // [rad]
  double max_steer_rate{0.6};   // [rad/s]
  double max_accel{2.5};        // [m/s^2]
  double max_decel{6.0};        // [m/s^2], positive
  double max_jerk{5.0};         // [m/s^3]
  double max_speed{15.0};       // [m/s]
  double max_lat_accel{4.0};    // [m/s^2], configured (mu * g), not estimated
};

class TrackingController
{
public:
  virtual ~TrackingController() = default;
  // tau: time since the reference trajectory's start. nullopt if the reference is unusable.
  virtual std::optional<TrackingCommand> compute(
    const TrackState & s, double tau, const std::vector<RefPoint> & ref) = 0;
  virtual void reset() {}
  virtual std::string name() const = 0;
};

// ---- helpers shared by the controllers and the benchmarks -----------------------------------

// Linear interpolation in time (yaw by the shortest angle); held at the ends.
RefPoint sampleReference(const std::vector<RefPoint> & ref, double t);

struct PathProjection
{
  std::size_t segment{0};
  double u{0.0};           // position along the segment in [0, 1]
  double x{0.0}, y{0.0};   // closest point
  double yaw{0.0};         // path tangent there (interpolated vertex tangents)
  double cross_track{0.0}; // signed, left positive
};

// Closest point on the polyline through (xs, ys). Tangents are central differences at the
// vertices, interpolated along the segment (second-order accurate, unlike the chord direction).
std::optional<PathProjection> projectOnPolyline(
  const std::vector<double> & xs, const std::vector<double> & ys, double px, double py);

std::optional<PathProjection> projectOnReference(const std::vector<RefPoint> & ref, double px, double py);

// Wrap to (-pi, pi].
double wrapAngle(double a);

}  // namespace av_control
