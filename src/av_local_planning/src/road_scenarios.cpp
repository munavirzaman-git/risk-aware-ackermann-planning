#include "av_local_planning/road_scenarios.hpp"

#include <cmath>
#include <random>
#include <stdexcept>

namespace av_local_planning
{

using Vec = Eigen::Vector2d;

namespace
{
Road straightRoad(double length)
{
  std::vector<Vec> wp;
  for (double x = 0.0; x <= length + 1e-9; x += 5.0) {
    wp.emplace_back(x, 0.0);
  }
  return Road{av_core::ReferencePath(wp), 2, 3.5};
}

// Straight approach, then a left arc of radius R through `angle`, then straight again.
Road curveRoad(double R, double angle)
{
  std::vector<Vec> wp;
  const double l0 = 80.0, l1 = 60.0, ds = 1.0;
  for (double s = 0.0; s < l0; s += ds) {
    wp.emplace_back(s, 0.0);
  }
  for (double a = 0.0; a < angle; a += ds / R) {
    wp.emplace_back(l0 + R * std::sin(a), R * (1.0 - std::cos(a)));
  }
  const Vec end(l0 + R * std::sin(angle), R * (1.0 - std::cos(angle)));
  const Vec dir(std::cos(angle), std::sin(angle));
  for (double s = 0.0; s <= l1; s += ds) {
    wp.push_back(end + s * dir);
  }
  return Road{av_core::ReferencePath(wp), 2, 3.5};
}

av_core::CartesianState egoAt(const Road & road, double s, double d, double v)
{
  const auto r = road.ref.at(s);
  av_core::CartesianState c;
  c.x = r.x - std::sin(r.theta) * d;
  c.y = r.y + std::cos(r.theta) * d;
  c.theta = r.theta;
  c.kappa = r.kappa / (1.0 - r.kappa * d);   // parallel to the reference
  c.v = v;
  c.a = 0.0;
  return c;
}

av_core::OrientedBox carAt(const Road & road, double s, double d)
{
  const auto r = road.ref.at(s);
  av_core::OrientedBox b;
  b.center = {r.x - std::sin(r.theta) * d, r.y + std::cos(r.theta) * d};
  b.yaw = r.theta;
  b.half_length = 2.3;
  b.half_width = 0.95;
  return b;
}
}  // namespace

std::vector<std::string> roadScenarioNames()
{
  return {"straight", "curve_speed", "blocked_lane", "both_blocked"};
}

RoadScenario makeRoadScenario(const std::string & name, int seed, const av_core::VehicleParams & vp)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  (void)vp;
  if (name == "straight") {
    Road road = straightRoad(300.0);
    const int lane = u(rng) < 0.5 ? 0 : 1;
    const double v = 8.0 + 6.0 * u(rng);
    RoadScenario sc{name, seed, road, {}, egoAt(road, 10.0, road.laneCenter(lane) + 0.4 * (u(rng) - 0.5), v),
      12.0, lane, Expected::KeepLane, lane, 0.0};
    return sc;
  }
  if (name == "curve_speed") {
    // Entering a curve at a speed that would exceed the lateral-acceleration limit.
    const double R = 35.0 + 15.0 * u(rng);
    Road road = curveRoad(R, M_PI / 2);
    const double v = 14.0 + 1.0 * u(rng);
    RoadScenario sc{name, seed, road, {}, egoAt(road, 40.0 + 10.0 * u(rng), 0.0, v),
      v, 0, Expected::KeepLane, 0, 0.0};
    return sc;
  }
  if (name == "blocked_lane") {
    Road road = straightRoad(300.0);
    const int lane = u(rng) < 0.5 ? 0 : 1;
    const double v = 8.0 + 4.0 * u(rng);
    const double s_obs = 10.0 + 30.0 + 15.0 * u(rng);
    RoadScenario sc{name, seed, road, {carAt(road, s_obs, road.laneCenter(lane))},
      egoAt(road, 10.0, road.laneCenter(lane), v), 12.0, lane, Expected::LaneChange, lane, s_obs - 2.3};
    return sc;
  }
  if (name == "both_blocked") {
    Road road = straightRoad(300.0);
    const int lane = u(rng) < 0.5 ? 0 : 1;
    const double v = 6.0 + 4.0 * u(rng);
    const double s_obs = 10.0 + 35.0 + 15.0 * u(rng);
    const double stagger = 3.0 * (u(rng) - 0.5);
    RoadScenario sc{name, seed, road,
      {carAt(road, s_obs, road.laneCenter(0)), carAt(road, s_obs + stagger, road.laneCenter(1))},
      egoAt(road, 10.0, road.laneCenter(lane), v), 12.0, lane, Expected::Stop, lane,
      s_obs + std::min(0.0, stagger) - 2.3};
    return sc;
  }
  throw std::invalid_argument("unknown road scenario: " + name);
}

}  // namespace av_local_planning
