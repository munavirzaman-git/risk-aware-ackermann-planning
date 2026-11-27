#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>

#include "av_core/vehicle_params.hpp"

namespace av_core
{

// Oriented rectangle. Closed set: boundary points belong to the box.
struct OrientedBox
{
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double yaw{0.0};
  double half_length{0.0};  // along heading
  double half_width{0.0};

  Eigen::Vector2d axisX() const;  // unit vector along heading
  Eigen::Vector2d axisY() const;  // unit vector to the left
  // Counter-clockwise from rear-right.
  std::array<Eigen::Vector2d, 4> corners() const;
  bool contains(const Eigen::Vector2d & p, double tol = 0.0) const;
};

struct Circle
{
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double radius{0.0};
  bool contains(const Eigen::Vector2d & p, double tol = 0.0) const;
};

// Body rectangle for a rear-axle pose (x, y, yaw).
OrientedBox vehicleBox(const VehicleParams & p, double x, double y, double yaw);

// Splits the box into n equal slices along its heading and returns each slice's
// circumscribed circle: r = sqrt((half_length/n)^2 + half_width^2).
// Guaranteed to cover the box. Conservatism (r - half_width) shrinks as n grows.
std::vector<Circle> circleDecomposition(const OrientedBox & box, int n);

// Separating-axis test over the four edge normals.
// Returns max over axes of (projected gap).
//   > 0 : boxes are disjoint, and the value is a LOWER BOUND on their Euclidean distance.
//   <= 0: boxes intersect (touching included); -value is the smallest overlap
//         found along the tested axes.
double satSeparation(const OrientedBox & a, const OrientedBox & b);

bool intersects(const OrientedBox & a, const OrientedBox & b);

}  // namespace av_core
