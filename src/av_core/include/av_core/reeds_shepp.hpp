#pragma once

#include <array>
#include <vector>

#include "av_core/se2.hpp"

namespace av_core
{

// Reeds-Shepp paths: shortest paths for a car with minimum turning radius rho that may
// drive forward and backward (Reeds & Shepp, 1990). Every optimal path belongs to one of
// 48 "words" built from at most five segments of type Left / Straight / Right; here they
// are generated from 18 base types plus the timeflip and reflection symmetries.
//
// Lengths are stored NORMALISED by rho (unit turning radius) and SIGNED: negative means
// that segment is driven in reverse. "Left" means steering left (curvature +1/rho) in
// either direction of travel, matching the kinematic model yaw_dot = v * kappa.
enum class RSSegment : signed char { Left, Straight, Right, None };

struct ReedsSheppPath
{
  std::array<RSSegment, 5> types{RSSegment::None, RSSegment::None, RSSegment::None,
    RSSegment::None, RSSegment::None};
  std::array<double, 5> lengths{0.0, 0.0, 0.0, 0.0, 0.0};  // normalised, signed
  int type_index{-1};                                       // 0..17, -1 = invalid

  double normalizedLength() const;
  bool valid() const {return type_index >= 0;}
};

struct RSSample
{
  Pose2 pose;
  int direction{1};       // +1 forward, -1 reverse
  double curvature{0.0};  // steering curvature [1/m]: +1/rho left, 0 straight, -1/rho right
  double s{0.0};          // distance travelled along the path [m]
};

class ReedsShepp
{
public:
  explicit ReedsShepp(double turning_radius);  // throws if radius <= 0

  ReedsSheppPath shortest(const Pose2 & from, const Pose2 & to) const;
  // Every valid candidate (all words whose equations have a solution); for testing.
  std::vector<ReedsSheppPath> candidates(const Pose2 & from, const Pose2 & to) const;
  // Length of the shortest path [m].
  double distance(const Pose2 & from, const Pose2 & to) const;
  // Poses along the path every <= step metres, always including every segment end
  // and the exact final pose. The first sample is `from`.
  std::vector<RSSample> sample(const Pose2 & from, const ReedsSheppPath & path, double step) const;

  double radius() const {return rho_;}

private:
  double rho_;
};

}  // namespace av_core
