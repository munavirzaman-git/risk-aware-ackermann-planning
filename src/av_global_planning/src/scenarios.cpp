#include "av_global_planning/scenarios.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <random>
#include <stdexcept>

#include "av_core/footprint.hpp"

namespace av_global_planning
{

using av_core::OrientedBox;
using av_core::Pose2;

namespace
{
constexpr double kRes = 0.1;

OrientedBox box(double cx, double cy, double yaw, double length, double width)
{
  OrientedBox b;
  b.center = {cx, cy};
  b.yaw = yaw;
  b.half_length = 0.5 * length;
  b.half_width = 0.5 * width;
  return b;
}

void add(Scenario & s, const OrientedBox & b)
{
  s.obstacles.push_back(b);
  s.grid.addBox(b);
}

// Body box of the vehicle at a rear-axle pose overlaps any obstacle (with margin)?
bool poseBlocked(const Scenario & s, const av_core::VehicleParams & vp, const Pose2 & p, double margin)
{
  OrientedBox car = av_core::vehicleBox(vp, p.x, p.y, p.yaw);
  car.half_length += margin;
  car.half_width += margin;
  for (const auto & o : s.obstacles) {
    if (av_core::intersects(car, o)) {
      return true;
    }
  }
  const double w = s.grid.width() * s.grid.resolution(), h = s.grid.height() * s.grid.resolution();
  for (const auto & c : car.corners()) {
    if (c.x() < s.grid.originX() || c.y() < s.grid.originY() ||
      c.x() > s.grid.originX() + w || c.y() > s.grid.originY() + h)
    {
      return true;
    }
  }
  return false;
}
}  // namespace

Scenario makeParking(int seed, const av_core::VehicleParams & vp)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Scenario s{"parking", seed, av_core::OccupancyGrid(400, 300, kRes, 0.0, 0.0), {}, {}, {}, true};
  const double car_l = 4.6, car_w = 1.9;
  const double pitch = 3.0 + 0.4 * u(rng);         // slot width
  const double aisle = 7.0 + 1.0 * u(rng);         // aisle width
  const double top_y = 28.0 - 0.5 * car_l;         // centre of the top (target) row; 2 m to the map edge
  const double bot_y = top_y - 0.5 * car_l - aisle - 0.5 * car_l;
  const int n_slots = 8;
  const int empty = 1 + static_cast<int>(u(rng) * (n_slots - 2));
  const double x0 = 6.0;
  for (int i = 0; i < n_slots; ++i) {
    const double cx = x0 + (i + 0.5) * pitch;
    if (i != empty) {
      add(s, box(cx, top_y, M_PI / 2, car_l, car_w));
    }
    add(s, box(cx, bot_y, M_PI / 2, car_l, car_w));
  }
  const double aisle_mid = 0.5 * ((top_y - 0.5 * car_l) + (bot_y + 0.5 * car_l));
  const bool from_left = u(rng) < 0.5;
  s.start = Pose2{from_left ? 1.0 + 3.0 * u(rng) + vp.rear_overhang : 39.0 - 3.0 * u(rng) - vp.rear_overhang,
    aisle_mid + (u(rng) - 0.5), from_left ? 0.0 : M_PI};
  const double slot_x = x0 + (empty + 0.5) * pitch;
  const double off = vp.rearAxleToCenter();
  const bool nose_in = u(rng) < 0.5;
  s.goal = nose_in ? Pose2{slot_x, top_y - off, M_PI / 2} : Pose2{slot_x, top_y + off, -M_PI / 2};
  return s;
}

Scenario makeNarrowPassage(int seed, const av_core::VehicleParams & vp)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Scenario s{"narrow_passage", seed, av_core::OccupancyGrid(400, 300, kRes, 0.0, 0.0), {}, {}, {}, true};
  const double gap = 3.0 + 0.6 * u(rng);
  const double gap_y = 9.0 + 12.0 * u(rng);
  const double wall_x = 20.0, th = 0.4;
  const double lo = gap_y - 0.5 * gap, hi = gap_y + 0.5 * gap;
  add(s, box(wall_x, 0.5 * lo, 0.0, th, lo));
  add(s, box(wall_x, 0.5 * (hi + 30.0), 0.0, th, 30.0 - hi));
  // clutter, kept away from the gap mouth (needed for alignment) and from the map borders
  for (int i = 0; i < 6; ++i) {
    for (int tries = 0; tries < 50; ++tries) {
      const double side = i % 2 ? 1.0 : -1.0;
      const double cx = wall_x + side * (5.0 + 10.0 * u(rng));
      const double cy = 3.0 + 24.0 * u(rng);
      if (std::abs(cy - gap_y) < 6.0 && std::abs(cx - wall_x) < 10.0) {
        continue;
      }
      add(s, box(cx, cy, M_PI * u(rng), 0.6 + 1.6 * u(rng), 0.6 + 1.6 * u(rng)));
      break;
    }
  }
  for (int tries = 0; tries < 1000; ++tries) {
    s.start = Pose2{3.0 + 9.0 * u(rng), 3.0 + 24.0 * u(rng), M_PI * (2.0 * u(rng) - 1.0)};
    if (!poseBlocked(s, vp, s.start, 1.0)) {
      break;
    }
  }
  for (int tries = 0; tries < 1000; ++tries) {
    s.goal = Pose2{28.0 + 9.0 * u(rng), 3.0 + 24.0 * u(rng), M_PI * (2.0 * u(rng) - 1.0)};
    if (!poseBlocked(s, vp, s.goal, 1.0)) {
      break;
    }
  }
  return s;
}

Scenario makeUTurn(int seed, const av_core::VehicleParams & vp)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Scenario s{"u_turn", seed, av_core::OccupancyGrid(400, 200, kRes, 0.0, 0.0), {}, {}, {}, true};
  const double width = 7.0 + 1.5 * u(rng);          // < 2 R_min + vehicle width
  const double y_lo = 10.0 - 0.5 * width, y_hi = 10.0 + 0.5 * width;
  add(s, box(20.0, 0.5 * y_lo, 0.0, 40.0, y_lo));                  // lower wall block
  add(s, box(20.0, 0.5 * (y_hi + 20.0), 0.0, 40.0, 20.0 - y_hi));  // upper wall block
  const double x = 12.0 + 6.0 * u(rng);
  s.start = Pose2{x, 10.0 + (u(rng) - 0.5), 0.0};
  s.goal = Pose2{x + 2.0 * (u(rng) - 0.5), 10.0 + (u(rng) - 0.5), M_PI};
  (void)vp;
  return s;
}

Scenario makeRandomObstacles(int seed, const av_core::VehicleParams & vp)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Scenario s{"random_obstacles", seed, av_core::OccupancyGrid(400, 400, kRes, 0.0, 0.0), {}, {}, {}, false};
  for (int i = 0; i < 18; ++i) {
    add(s, box(4.0 + 32.0 * u(rng), 4.0 + 32.0 * u(rng), M_PI * u(rng), 0.6 + 3.0 * u(rng),
      0.6 + 3.0 * u(rng)));
  }
  for (int tries = 0; tries < 5000; ++tries) {
    s.start = Pose2{3.0 + 34.0 * u(rng), 3.0 + 34.0 * u(rng), M_PI * (2.0 * u(rng) - 1.0)};
    s.goal = Pose2{3.0 + 34.0 * u(rng), 3.0 + 34.0 * u(rng), M_PI * (2.0 * u(rng) - 1.0)};
    if (std::hypot(s.goal.x - s.start.x, s.goal.y - s.start.y) > 15.0 &&
      !poseBlocked(s, vp, s.start, 0.8) && !poseBlocked(s, vp, s.goal, 0.8))
    {
      break;
    }
  }
  return s;
}

std::vector<std::string> scenarioNames()
{
  return {"parking", "narrow_passage", "u_turn", "random_obstacles"};
}

Scenario makeScenario(const std::string & name, int seed, const av_core::VehicleParams & vp)
{
  if (name == "parking") {return makeParking(seed, vp);}
  if (name == "narrow_passage") {return makeNarrowPassage(seed, vp);}
  if (name == "u_turn") {return makeUTurn(seed, vp);}
  if (name == "random_obstacles") {return makeRandomObstacles(seed, vp);}
  throw std::invalid_argument("unknown scenario: " + name);
}

namespace
{
std::string num(double v)
{
  std::ostringstream os;
  os << std::setprecision(17) << v;
  std::string t = os.str();
  if (t.find_first_of(".eEn") == std::string::npos) {
    t += ".0";   // keep YAML values typed as double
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

void writeScenarioYaml(const Scenario & s, const std::string & path, double obstacle_height)
{
  std::vector<double> x, y, yaw, len, wid, hgt;
  for (const auto & o : s.obstacles) {
    x.push_back(o.center.x());
    y.push_back(o.center.y());
    yaw.push_back(o.yaw);
    len.push_back(2.0 * o.half_length);
    wid.push_back(2.0 * o.half_width);
    hgt.push_back(obstacle_height);
  }
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << "# Scenario " << s.name << " seed " << s.seed << " (exported by hybrid_astar_benchmark).\n"
    << "# Loaded by global_planner_node (ROS parameters) and by av_simulation sim.launch.py.\n"
    << "/**:\n  ros__parameters:\n    scenario:\n"
    << "      name: " << s.name << "_" << s.seed << "\n"
    << "      map:\n"
    << "        width_m: " << num(s.grid.width() * s.grid.resolution()) << "\n"
    << "        height_m: " << num(s.grid.height() * s.grid.resolution()) << "\n"
    << "        resolution: " << num(s.grid.resolution()) << "\n"
    << "        origin_x: " << num(s.grid.originX()) << "\n"
    << "        origin_y: " << num(s.grid.originY()) << "\n"
    << "      obstacles:\n"
    << "        x: " << list(x) << "\n"
    << "        y: " << list(y) << "\n"
    << "        yaw: " << list(yaw) << "\n"
    << "        length: " << list(len) << "\n"
    << "        width: " << list(wid) << "\n"
    << "        height: " << list(hgt) << "\n"
    << "      start: " << list({s.start.x, s.start.y, s.start.yaw}) << "\n"
    << "      goal: " << list({s.goal.x, s.goal.y, s.goal.yaw}) << "\n";
}

}  // namespace av_global_planning
