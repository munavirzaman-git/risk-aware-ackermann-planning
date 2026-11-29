#pragma once

#include <string>
#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_core/se2.hpp"
#include "av_core/vehicle_params.hpp"

namespace av_global_planning
{

// Randomised benchmark problems (seeded, reproducible). Obstacles are kept as exact boxes
// as well as rasterised into the grid, so paths can be checked against the exact geometry.
struct Scenario
{
  std::string name;
  int seed{0};
  av_core::OccupancyGrid grid;
  std::vector<av_core::OrientedBox> obstacles;
  av_core::Pose2 start;
  av_core::Pose2 goal;
  bool feasible_by_construction{true};
};

// Perpendicular parking: aisle between two rows of parked cars, one empty slot; the goal is
// inside the slot, nose-in or tail-in.
Scenario makeParking(int seed, const av_core::VehicleParams & vp);
// Wall with a single gap (3.0-3.6 m) between start side and goal side, plus clutter.
Scenario makeNarrowPassage(int seed, const av_core::VehicleParams & vp);
// Corridor narrower than a forward U-turn needs: the vehicle must turn round with reversals.
Scenario makeUTurn(int seed, const av_core::VehicleParams & vp);
// Random boxes, random start and goal; not guaranteed feasible.
Scenario makeRandomObstacles(int seed, const av_core::VehicleParams & vp);

std::vector<std::string> scenarioNames();

// Writes the scenario as a ROS 2 parameter file (scenario.* parameters), the format loaded by
// global_planner_node and by av_simulation's launch file (which builds the Gazebo world from it).
void writeScenarioYaml(const Scenario & s, const std::string & path, double obstacle_height = 1.5);
Scenario makeScenario(const std::string & name, int seed, const av_core::VehicleParams & vp);

}  // namespace av_global_planning
