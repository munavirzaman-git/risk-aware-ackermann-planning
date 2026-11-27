#include "av_core/footprint.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace av_core
{

Eigen::Vector2d OrientedBox::axisX() const
{
  return {std::cos(yaw), std::sin(yaw)};
}

Eigen::Vector2d OrientedBox::axisY() const
{
  return {-std::sin(yaw), std::cos(yaw)};
}

std::array<Eigen::Vector2d, 4> OrientedBox::corners() const
{
  const Eigen::Vector2d ex = half_length * axisX();
  const Eigen::Vector2d ey = half_width * axisY();
  return {center - ex - ey, center + ex - ey, center + ex + ey, center - ex + ey};
}

bool OrientedBox::contains(const Eigen::Vector2d & p, double tol) const
{
  const Eigen::Vector2d d = p - center;
  return std::abs(d.dot(axisX())) <= half_length + tol &&
         std::abs(d.dot(axisY())) <= half_width + tol;
}

bool Circle::contains(const Eigen::Vector2d & p, double tol) const
{
  return (p - center).norm() <= radius + tol;
}

OrientedBox vehicleBox(const VehicleParams & p, double x, double y, double yaw)
{
  OrientedBox box;
  box.yaw = yaw;
  box.half_length = 0.5 * p.length;
  box.half_width = 0.5 * p.width;
  box.center = Eigen::Vector2d(x, y) + p.rearAxleToCenter() * box.axisX();
  return box;
}

std::vector<Circle> circleDecomposition(const OrientedBox & box, int n)
{
  if (n < 1) {
    throw std::invalid_argument("circleDecomposition: n must be >= 1");
  }
  if (!(box.half_length > 0.0) || !(box.half_width > 0.0)) {
    throw std::invalid_argument("circleDecomposition: box half-extents must be > 0");
  }
  const double slice_half = box.half_length / n;
  const double radius = std::hypot(slice_half, box.half_width);
  const Eigen::Vector2d ex = box.axisX();

  std::vector<Circle> circles;
  circles.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const double offset = -box.half_length + slice_half * (2.0 * i + 1.0);
    circles.push_back(Circle{box.center + offset * ex, radius});
  }
  return circles;
}

double satSeparation(const OrientedBox & a, const OrientedBox & b)
{
  const Eigen::Vector2d d = b.center - a.center;
  const Eigen::Vector2d ax = a.axisX(), ay = a.axisY();
  const Eigen::Vector2d bx = b.axisX(), by = b.axisY();
  const std::array<Eigen::Vector2d, 4> axes{ax, ay, bx, by};

  double best = -std::numeric_limits<double>::infinity();
  for (const auto & u : axes) {
    const double ra = a.half_length * std::abs(u.dot(ax)) + a.half_width * std::abs(u.dot(ay));
    const double rb = b.half_length * std::abs(u.dot(bx)) + b.half_width * std::abs(u.dot(by));
    const double gap = std::abs(u.dot(d)) - (ra + rb);
    best = std::max(best, gap);
  }
  return best;
}

bool intersects(const OrientedBox & a, const OrientedBox & b)
{
  return satSeparation(a, b) <= 0.0;
}

}  // namespace av_core
