#pragma once

#include <vector>

#include <Eigen/Core>

#include "av_core/occupancy_grid.hpp"
#include "av_core/se2.hpp"
#include "av_core/vehicle_params.hpp"

namespace av_core
{

// Fast, CONSERVATIVE footprint collision test for search-based planners.
// The body rectangle is covered by n circles (circleDecomposition). A pose collides if, for
// any circle,  d(cell of centre) <= r + sqrt(2) * res + margin,  where d is the distance-map
// value. The sqrt(2)*res term bounds the two discretisation errors (circle centre vs. its cell
// centre, obstacle point vs. its cell centre), so a real overlap with an obstacle cell is never
// missed. Leaving the grid also counts as collision. False positives are possible by design;
// the exact check belongs to the independent validator.
//
// Optional exact refinement (refine = true): when the circle test reports a collision, the body
// rectangle is tested against every occupied cell under it with the separating-axis test.
// Occupied cells cover the obstacles (conservative rasterisation), so this second stage still
// never misses a real collision, but it removes almost all circle-induced false positives.
// It only runs in the borderline cases, so the common case stays a few distance lookups.
class FootprintChecker
{
public:
  FootprintChecker(const VehicleParams & params, int n_circles, double margin = 0.0,
    bool refine = false);

  bool collides(const DistanceMap & map, const Pose2 & rear_axle_pose) const;
  // Exact body rectangle vs occupied cells (and grid bounds). Conservative w.r.t. obstacles.
  bool collidesExact(const DistanceMap & map, const Pose2 & rear_axle_pose) const;
  // Conservative clearance [m]: min over circles of d - r - sqrt(2)*res - margin (< 0 = collision).
  double clearance(const DistanceMap & map, const Pose2 & rear_axle_pose) const;

  double circleRadius() const {return radius_;}
  const std::vector<double> & circleOffsets() const {return offsets_;}  // along heading, from rear axle

private:
  VehicleParams params_;
  bool refine_{false};
  std::vector<double> offsets_;
  double radius_{0.0};
  double margin_{0.0};
};

}  // namespace av_core
