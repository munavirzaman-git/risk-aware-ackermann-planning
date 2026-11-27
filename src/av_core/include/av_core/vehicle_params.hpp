#pragma once

#include <cmath>

namespace av_core
{

// Single source of truth for vehicle geometry and limits.
// Reference point for all poses: centre of the REAR axle.
//
// DEFAULT VALUES ARE ILLUSTRATIVE ONLY (passenger-car scale).
// Replace them with the values of the custom URDF in Phase 2.
struct VehicleParams
{
  // Geometry [m]
  double wheelbase{2.7};
  double track_width{1.6};
  double length{4.5};
  double width{1.8};
  double rear_overhang{0.9};  // rear bumper -> rear axle

  // Steering (bicycle-equivalent front road-wheel angle)
  double max_steer{0.55};       // [rad]
  double max_steer_rate{0.6};   // [rad/s]

  // Longitudinal. These bound the signed acceleration a = dv/dt,
  // not "braking" semantics (see kinematic_bicycle.hpp).
  double max_speed{15.0};          // [m/s]
  double max_reverse_speed{3.0};   // [m/s], positive number
  double max_accel{2.5};           // [m/s^2], upper bound on a
  double max_decel{6.0};           // [m/s^2], positive; lower bound on a is -max_decel

  // Nominal lateral limit. The capability layer (Phase 7) overrides this online.
  double max_lat_accel{4.0};    // [m/s^2]

  // Throws std::invalid_argument with a descriptive message if inconsistent.
  void validate() const;

  double minTurningRadius() const {return wheelbase / std::tan(max_steer);}
  double maxCurvature() const {return std::tan(max_steer) / wheelbase;}
  // Signed distance from rear axle to geometric centre of the body, along heading.
  double rearAxleToCenter() const {return 0.5 * length - rear_overhang;}
};

}  // namespace av_core
