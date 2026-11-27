#include "av_core/vehicle_params.hpp"

#include <stdexcept>
#include <string>

namespace av_core
{

namespace
{
void requirePositive(double value, const char * name)
{
  if (!(value > 0.0) || !std::isfinite(value)) {
    throw std::invalid_argument(std::string("VehicleParams: ") + name + " must be finite and > 0");
  }
}
}  // namespace

void VehicleParams::validate() const
{
  requirePositive(wheelbase, "wheelbase");
  requirePositive(track_width, "track_width");
  requirePositive(length, "length");
  requirePositive(width, "width");
  requirePositive(max_steer, "max_steer");
  requirePositive(max_steer_rate, "max_steer_rate");
  requirePositive(max_speed, "max_speed");
  requirePositive(max_reverse_speed, "max_reverse_speed");
  requirePositive(max_accel, "max_accel");
  requirePositive(max_decel, "max_decel");
  requirePositive(max_lat_accel, "max_lat_accel");

  if (rear_overhang < 0.0) {
    throw std::invalid_argument("VehicleParams: rear_overhang must be >= 0");
  }
  if (rear_overhang + wheelbase > length) {
    throw std::invalid_argument(
            "VehicleParams: rear_overhang + wheelbase exceeds length (front axle outside body)");
  }
  if (track_width > width) {
    throw std::invalid_argument("VehicleParams: track_width exceeds body width");
  }
  if (max_steer >= M_PI_2) {
    throw std::invalid_argument("VehicleParams: max_steer must be < pi/2");
  }
}

}  // namespace av_core
