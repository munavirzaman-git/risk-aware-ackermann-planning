#pragma once

#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_core/reference_path.hpp"

namespace av_local_planning
{

// Multi-lane road. The reference path is the centreline of lane 0 (the rightmost lane);
// lane i is centred at d = i * lane_width (d positive to the left).
struct Road
{
  av_core::ReferencePath ref;
  int lanes{2};
  double lane_width{3.5};

  double rightEdge() const {return -0.5 * lane_width;}
  double leftEdge() const {return (lanes - 0.5) * lane_width;}
  double laneCenter(int i) const {return i * lane_width;}
  int laneOf(double d) const;
};

// Occupancy grid covering the road (plus margin) with the obstacles AND both road edges
// rasterised, so the footprint checker keeps the whole vehicle body on the road.
av_core::OccupancyGrid buildRoadGrid(
  const Road & road, const std::vector<av_core::OrientedBox> & obstacles,
  double resolution = 0.1, double margin = 5.0);

}  // namespace av_local_planning
