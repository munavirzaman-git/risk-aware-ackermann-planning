#include "av_local_planning/road_scenarios.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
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

// Straight approach, clothoid transition (curvature rising linearly 0 -> 1/R over `spiral` metres),
// circular arc, clothoid back to 0, straight exit; total heading change `angle` (left turn).
// The transitions matter: joining a straight directly to an arc makes the road's own curvature jump,
// and following such a lane at speed demands an infinite steering rate.
Road curveRoad(double R, double angle, double extra)
{
  const double l0 = 80.0, l1 = 60.0 + extra, spiral = 25.0;
  const double arc = R * angle - spiral;   // spirals turn spiral / (2R) each
  const double total = l0 + spiral + arc + spiral + l1;
  auto kappa = [&](double s) {
      if (s < l0) {return 0.0;}
      s -= l0;
      if (s < spiral) {return s / (spiral * R);}
      s -= spiral;
      if (s < arc) {return 1.0 / R;}
      s -= arc;
      if (s < spiral) {return (1.0 - s / spiral) / R;}
      return 0.0;
    };
  std::vector<Vec> wp{Vec(0.0, 0.0)};
  double x = 0.0, y = 0.0, th = 0.0;
  const double h = 0.05;
  double next = 1.0;
  for (double s = 0.0; s < total - 1e-9; s += h) {
    const double km = kappa(s + 0.5 * h);           // midpoint rule for heading and position
    const double thm = th + 0.5 * h * km;
    x += h * std::cos(thm);
    y += h * std::sin(thm);
    th += h * km;
    if (s + h >= next - 1e-9) {
      wp.emplace_back(x, y);
      next += 1.0;
    }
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

RoadScenario makeRoadScenario(
  const std::string & name, int seed, const av_core::VehicleParams & vp, double extra)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  (void)vp;
  if (name == "straight") {
    Road road = straightRoad(300.0 + extra);
    const int lane = u(rng) < 0.5 ? 0 : 1;
    const double v = 8.0 + 6.0 * u(rng);
    RoadScenario sc{name, seed, road, {}, egoAt(road, 10.0, road.laneCenter(lane) + 0.4 * (u(rng) - 0.5), v),
      12.0, lane, Expected::KeepLane, lane, 0.0};
    return sc;
  }
  if (name == "curve_speed") {
    // Entering a curve at a speed that would exceed the lateral-acceleration limit.
    const double R = 35.0 + 15.0 * u(rng);
    Road road = curveRoad(R, M_PI / 2, extra);
    const double v = 14.0 + 1.0 * u(rng);
    RoadScenario sc{name, seed, road, {}, egoAt(road, 40.0 + 10.0 * u(rng), 0.0, v),
      v, 0, Expected::KeepLane, 0, 0.0};
    return sc;
  }
  if (name == "blocked_lane") {
    Road road = straightRoad(300.0 + extra);
    const int lane = u(rng) < 0.5 ? 0 : 1;
    const double v = 8.0 + 4.0 * u(rng);
    const double s_obs = 10.0 + 30.0 + 15.0 * u(rng);
    RoadScenario sc{name, seed, road, {carAt(road, s_obs, road.laneCenter(lane))},
      egoAt(road, 10.0, road.laneCenter(lane), v), 12.0, lane, Expected::LaneChange, lane, s_obs - 2.3};
    return sc;
  }
  if (name == "both_blocked") {
    Road road = straightRoad(300.0 + extra);
    const int lane = u(rng) < 0.5 ? 0 : 1;
    const double v = 6.0 + 4.0 * u(rng);
    const double s_obs = 10.0 + 35.0 + 15.0 * u(rng);
    const double stagger = 3.0 * (u(rng) - 0.5);
    RoadScenario sc{name, seed, road,
      {carAt(road, s_obs, road.laneCenter(0)), carAt(road, s_obs + stagger, road.laneCenter(1))},
      egoAt(road, 10.0, road.laneCenter(lane), v), 12.0, lane, Expected::Stop, lane,
      (lane == 0 ? s_obs : s_obs + stagger) - 2.3};   // rear face of the obstacle in the ego lane
    return sc;
  }
  throw std::invalid_argument("unknown road scenario: " + name);
}

namespace
{
std::string num(double v)
{
  std::ostringstream os;
  os << std::setprecision(12) << v;
  std::string t = os.str();
  if (t.find_first_of(".eEn") == std::string::npos) {
    t += ".0";
  }
  return t;
}
std::string list(const std::vector<double> & v)
{
  std::string out = "[";
  for (std::size_t i = 0; i < v.size(); ++i) {
    out += (i ? ", " : "") + num(v[i]);
  }
  return out + "]";
}
}  // namespace

void writeRoadScenarioYaml(const RoadScenario & sc, const std::string & path, double obstacle_height)
{
  std::vector<double> wx, wy;
  const double L = sc.road.ref.length();
  for (double s = 0.0; s < L; s += 1.0) {
    const auto r = sc.road.ref.at(s);
    wx.push_back(r.x);
    wy.push_back(r.y);
  }
  const auto e = sc.road.ref.at(L);
  wx.push_back(e.x);
  wy.push_back(e.y);
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << "# Road scenario " << sc.name << " seed " << sc.seed << " (exported by frenet_benchmark).\n"
    << "# Loaded by local_planner_node (ROS parameters) and by av_simulation sim.launch.py.\n"
    << "/**:\n  ros__parameters:\n    road:\n"
    << "      name: " << sc.name << "_" << sc.seed << "\n"
    << "      lanes: " << sc.road.lanes << "\n"
    << "      lane_width: " << num(sc.road.lane_width) << "\n"
    << "      target_speed: " << num(sc.target_speed) << "\n"
    << "      preferred_lane: " << sc.preferred_lane << "\n"
    << "      start: " << list({sc.ego.x, sc.ego.y, sc.ego.theta, sc.ego.v}) << "\n"
    << "      x: " << list(wx) << "\n"
    << "      y: " << list(wy) << "\n";
  if (!sc.obstacles.empty()) {   // empty arrays cannot be typed by ROS parameters: omit them
    std::vector<double> ox, oy, oyaw, ol, ow, oh;
    for (const auto & o : sc.obstacles) {
      ox.push_back(o.center.x());
      oy.push_back(o.center.y());
      oyaw.push_back(o.yaw);
      ol.push_back(2.0 * o.half_length);
      ow.push_back(2.0 * o.half_width);
      oh.push_back(obstacle_height);
    }
    f << "      obstacles:\n"
      << "        x: " << list(ox) << "\n" << "        y: " << list(oy) << "\n"
      << "        yaw: " << list(oyaw) << "\n" << "        length: " << list(ol) << "\n"
      << "        width: " << list(ow) << "\n" << "        height: " << list(oh) << "\n";
  }
}

}  // namespace av_local_planning
