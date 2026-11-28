#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/footprint_checker.hpp"
#include "av_core/occupancy_grid.hpp"

using av_core::DistanceMap;
using av_core::FootprintChecker;
using av_core::OccupancyGrid;
using av_core::OrientedBox;
using av_core::Pose2;

TEST(OccupancyGrid, WorldCellRoundTrip)
{
  OccupancyGrid g(100, 50, 0.2, -10.0, -5.0);
  int ix, iy;
  ASSERT_TRUE(g.worldToCell(-9.95, -4.95, ix, iy));
  EXPECT_EQ(ix, 0);
  EXPECT_EQ(iy, 0);
  ASSERT_TRUE(g.worldToCell(9.99, 4.99, ix, iy));
  EXPECT_EQ(ix, 99);
  EXPECT_EQ(iy, 49);
  EXPECT_FALSE(g.worldToCell(10.0, 0.0, ix, iy));
  EXPECT_FALSE(g.worldToCell(-10.01, 0.0, ix, iy));
  EXPECT_NEAR(g.cellCenter(0, 0).x(), -9.9, 1e-12);
}

// Every point of a box must fall in an occupied cell (conservative rasterisation).
TEST(OccupancyGrid, BoxRasterisationCoversBox)
{
  OccupancyGrid g(200, 200, 0.1, 0.0, 0.0);
  OrientedBox b;
  b.center = {10.0, 10.0};
  b.yaw = 0.6;
  b.half_length = 2.0;
  b.half_width = 0.7;
  g.addBox(b);
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  for (int i = 0; i < 20000; ++i) {
    const Eigen::Vector2d p = b.center + u(rng) * b.half_length * b.axisX() +
      u(rng) * b.half_width * b.axisY();
    int ix, iy;
    ASSERT_TRUE(g.worldToCell(p.x(), p.y(), ix, iy));
    ASSERT_TRUE(g.occupied(ix, iy));
  }
}

// Exact EDT against brute force on random grids.
TEST(DistanceMap, MatchesBruteForce)
{
  std::mt19937 rng(3);
  for (int trial = 0; trial < 20; ++trial) {
    OccupancyGrid g(37, 23, 0.25, 0.0, 0.0);
    std::bernoulli_distribution occ(trial % 2 ? 0.03 : 0.2);
    std::vector<std::pair<int, int>> obs;
    for (int iy = 0; iy < g.height(); ++iy) {
      for (int ix = 0; ix < g.width(); ++ix) {
        if (occ(rng)) {
          g.setOccupied(ix, iy);
          obs.emplace_back(ix, iy);
        }
      }
    }
    DistanceMap dm(g);
    for (int iy = 0; iy < g.height(); ++iy) {
      for (int ix = 0; ix < g.width(); ++ix) {
        double best = std::numeric_limits<double>::infinity();
        for (auto [ox, oy] : obs) {
          best = std::min(best, std::hypot(ix - ox, iy - oy) * g.resolution());
        }
        if (std::isinf(best)) {
          ASSERT_TRUE(std::isinf(dm.cellDistance(ix, iy)));
        } else {
          ASSERT_NEAR(dm.cellDistance(ix, iy), best, 1e-9) << ix << "," << iy;
        }
      }
    }
  }
}

TEST(DistanceMap, EmptyGridIsInfinite)
{
  OccupancyGrid g(10, 10, 0.5, 0.0, 0.0);
  DistanceMap dm(g);
  EXPECT_TRUE(std::isinf(dm.cellDistance(3, 4)));
  EXPECT_DOUBLE_EQ(dm.distanceAt(-1.0, 0.0), 0.0);  // outside the grid
}

// The fast checker must never miss a collision that the exact rectangle test finds.
TEST(FootprintChecker, NoFalseNegativesVsExactSAT)
{
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  FootprintChecker checker(vp, 4);

  std::mt19937 rng(11);
  std::uniform_real_distribution<double> pos(5.0, 35.0), ang(-M_PI, M_PI), size(0.3, 2.5);
  int collisions = 0, false_pos = 0, free_poses = 0;
  for (int scene = 0; scene < 40; ++scene) {
    OccupancyGrid g(400, 400, 0.1, 0.0, 0.0);  // 40 m x 40 m
    std::vector<OrientedBox> obstacles;
    for (int i = 0; i < 12; ++i) {
      OrientedBox b;
      b.center = {pos(rng), pos(rng)};
      b.yaw = ang(rng);
      b.half_length = size(rng);
      b.half_width = size(rng);
      obstacles.push_back(b);
      g.addBox(b);
    }
    DistanceMap dm(g);
    for (int k = 0; k < 500; ++k) {
      const Pose2 p{pos(rng), pos(rng), ang(rng)};
      const OrientedBox car = av_core::vehicleBox(vp, p.x, p.y, p.yaw);
      bool exact = false;
      for (const auto & o : obstacles) {
        exact = exact || av_core::intersects(car, o);
      }
      const bool fast = checker.collides(dm, p);
      if (exact) {
        ++collisions;
        ASSERT_TRUE(fast) << "missed collision, scene " << scene << " pose " << k;
      } else {
        ++free_poses;
        false_pos += fast ? 1 : 0;
      }
    }
  }
  std::printf("[ info ] %d exact collisions all detected; false positives %d of %d free poses "
    "(%.1f %%)\n", collisions, false_pos, free_poses, 100.0 * false_pos / free_poses);
  EXPECT_GT(collisions, 100);
}

// Two-stage check: still no missed collisions, far fewer false positives than circles alone.
TEST(FootprintChecker, RefinedCheckNoFalseNegativesFewerFalsePositives)
{
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  FootprintChecker circles(vp, 4), refined(vp, 4, 0.0, true);
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> pos(5.0, 35.0), ang(-M_PI, M_PI), size(0.3, 2.5);
  int collisions = 0, free_poses = 0, fp_circles = 0, fp_refined = 0;
  for (int scene = 0; scene < 40; ++scene) {
    OccupancyGrid g(400, 400, 0.1, 0.0, 0.0);
    std::vector<OrientedBox> obstacles;
    for (int i = 0; i < 12; ++i) {
      OrientedBox b;
      b.center = {pos(rng), pos(rng)};
      b.yaw = ang(rng);
      b.half_length = size(rng);
      b.half_width = size(rng);
      obstacles.push_back(b);
      g.addBox(b);
    }
    DistanceMap dm(g);
    for (int k = 0; k < 500; ++k) {
      const Pose2 p{pos(rng), pos(rng), ang(rng)};
      const OrientedBox car = av_core::vehicleBox(vp, p.x, p.y, p.yaw);
      bool exact = false;
      for (const auto & o : obstacles) {
        exact = exact || av_core::intersects(car, o);
      }
      const bool r = refined.collides(dm, p);
      if (exact) {
        ++collisions;
        ASSERT_TRUE(r) << "refined check missed a collision";
      } else {
        ++free_poses;
        fp_circles += circles.collides(dm, p) ? 1 : 0;
        fp_refined += r ? 1 : 0;
      }
    }
  }
  std::printf("[ info ] %d collisions all detected; false positives: circles %.1f %%, "
    "refined %.1f %%\n", collisions, 100.0 * fp_circles / free_poses,
    100.0 * fp_refined / free_poses);
  EXPECT_LT(fp_refined, fp_circles / 3);
}

TEST(DistanceMap, InterpolationMatchesCellCentres)
{
  OccupancyGrid g(50, 50, 0.2, 0.0, 0.0);
  g.setOccupied(25, 25);
  DistanceMap dm(g);
  const auto c = g.cellCenter(30, 25);
  EXPECT_NEAR(dm.interpolatedDistance(c.x(), c.y()), dm.cellDistance(30, 25), 1e-12);
  const auto c2 = g.cellCenter(31, 25);
  EXPECT_NEAR(dm.interpolatedDistance(0.5 * (c.x() + c2.x()), c.y()),
    0.5 * (dm.cellDistance(30, 25) + dm.cellDistance(31, 25)), 1e-12);
}

TEST(FootprintChecker, LeavingGridIsCollision)
{
  av_core::VehicleParams vp;
  FootprintChecker checker(vp, 3);
  OccupancyGrid g(200, 200, 0.1, 0.0, 0.0);
  DistanceMap dm(g);
  EXPECT_FALSE(checker.collides(dm, Pose2{10.0, 10.0, 0.0}));
  EXPECT_TRUE(checker.collides(dm, Pose2{19.0, 10.0, 0.0}));   // nose past x = 20 m
  EXPECT_TRUE(checker.collides(dm, Pose2{0.2, 10.0, 0.0}));    // tail past x = 0
}
