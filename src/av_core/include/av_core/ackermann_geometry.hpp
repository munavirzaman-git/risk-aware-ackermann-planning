#pragma once

namespace av_core
{

// Bicycle-equivalent steering angle -> individual front road-wheel angles.
//   tan(d_left)  = L tan(d) / (L - (W/2) tan(d))
//   tan(d_right) = L tan(d) / (L + (W/2) tan(d))
// W is the distance between steering pivots (approximated by track width).
// Both wheel axes then pass through the same instantaneous centre of rotation,
// which lies on the rear-axle line at lateral offset R = L / tan(d).
// No singularity at d = 0. Throws std::invalid_argument for invalid geometry or
// for a steering angle so large that the inner wheel would pass 90 degrees.
struct SteerPair
{
  double left{0.0};   // [rad]
  double right{0.0};  // [rad]
};
SteerPair ackermannSteerAngles(double steer, double wheelbase, double pivot_spacing);

// Ideal open-differential rear-wheel speeds for rear-axle-centre speed v:
//   w_left  = v (1 - (W/2) k) / r,   w_right = v (1 + (W/2) k) / r,   k = tan(d) / L
struct WheelSpeedPair
{
  double left{0.0};   // [rad/s]
  double right{0.0};  // [rad/s]
};
WheelSpeedPair rearWheelSpeeds(
  double speed, double steer, double wheelbase, double track, double wheel_radius);

// Rolling speeds of the steered FRONT wheels for rear-axle-centre speed v (no slip): each wheel moves on
// a circle about the ICR (0, 1/k), so
//   w_left  = v sqrt((L k)^2 + (1 - (W/2) k)^2) / r,   w_right = v sqrt((L k)^2 + (1 + (W/2) k)^2) / r
// (= v / r when driving straight). Used to drive and brake the front wheels too (Phase 8 M4a: with
// rear-only braking the simulated vehicle was traction-limited to ~4.9 m/s^2).
WheelSpeedPair frontWheelSpeeds(
  double speed, double steer, double wheelbase, double track, double wheel_radius);

}  // namespace av_core
