#pragma once

#include <string>
#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/frenet.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_local_planning/road.hpp"

namespace av_local_planning
{

enum class Expected { KeepLane, LaneChange, Stop };

// Seeded road scenarios for the Frenet planner benchmark.
struct RoadScenario
{
  std::string name;
  int seed{0};
  Road road;
  std::vector<av_core::OrientedBox> obstacles;
  av_core::CartesianState ego;
  double target_speed{12.0};
  int preferred_lane{0};
  Expected expected{Expected::KeepLane};
  int ego_lane{0};
  double obstacle_s{0.0};   // rear face (along the reference) of the blocking obstacle in the ego lane
};

std::vector<std::string> roadScenarioNames();

// Writes the scenario as a ROS 2 parameter file (road.* parameters): lane-0 reference waypoints
// (sampled every 1 m from the reference), lanes, obstacles, start pose and speed, target speed.
// Loaded by local_planner_node and by av_simulation's launch file (which builds the Gazebo world).
void writeRoadScenarioYaml(const RoadScenario & sc, const std::string & path, double obstacle_height = 1.5);
// extra_length appends straight road at the end (closed-loop runs drive further than one horizon);
// 0 reproduces the single-cycle benchmark geometry exactly.
RoadScenario makeRoadScenario(
  const std::string & name, int seed, const av_core::VehicleParams & vp, double extra_length = 0.0);

}  // namespace av_local_planning
