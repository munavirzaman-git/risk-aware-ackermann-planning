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
  double obstacle_s{0.0};   // nearest blocking obstacle (rear face) along the reference, if any
};

std::vector<std::string> roadScenarioNames();
RoadScenario makeRoadScenario(const std::string & name, int seed, const av_core::VehicleParams & vp);

}  // namespace av_local_planning
